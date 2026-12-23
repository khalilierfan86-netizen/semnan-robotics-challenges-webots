"""Mission 6 UGV controller: Clearpath Moose terrain navigation, Sick LMS 291 avoidance, and UAV coordination."""

import math
import os
import sys
from typing import List, Tuple

CTRL_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if CTRL_ROOT not in sys.path:
    sys.path.insert(0, CTRL_ROOT)

from stage2_common.comms import RadioLink
from stage2_common.math_utils import clamp, wrap_angle, yaw_from_compass

# Actual Target box coordinates in SUCH6.wbt (line 252)
TARGET_XY: Tuple[float, float] = (69.07, 119.26)

# Offset from Moose bodySlot GPS (z_origin + 0.40 m) to top of 5 kg 'robot cardboard payload'
# Verified in SUCH6.wbt: Moose origin z=7.1219 -> GPS z=7.5219; payload top z=8.1391 => +0.617 m
PAYLOAD_TOP_OFFSET_Z: float = 0.617

# Smooth, tree-free (>= 4.67 m clearance), low-slope route extracted from SUCH6.wbt ElevationGrids
ROUTE_WAYPOINTS: List[Tuple[float, float]] = [
    (4.0, 12.0),
    (10.0, 32.0),
    (12.0, 34.0),
    (18.0, 34.0),
    (20.0, 36.0),
    (18.0, 44.0),
    (32.0, 58.0),
    (34.0, 60.0),
    (40.0, 66.0),
    (54.0, 86.0),
    (58.0, 86.0),
    (60.0, 88.0),
    (66.0, 92.0),
    (70.0, 98.0),
    TARGET_XY,
]

CRUISE_WHEEL_SPEED: float = 4.2
MAX_WHEEL_SPEED: float = 5.4


def main() -> None:
    from controller import Robot

    robot = Robot()
    base_ts = int(robot.getBasicTimeStep())
    # Run Moose logic at 16 ms (multiple of 4 ms world step) for fast LiDAR processing
    ts = max(base_ts, 16)
    if ts % base_ts != 0:
        ts = base_ts

    gps = robot.getDevice("gps")
    gps.enable(ts)
    compass = robot.getDevice("compass")
    compass.enable(ts)
    lidar = robot.getDevice("Sick LMS 291")
    lidar.enable(ts)

    left_names = ["left motor 1", "left motor 2", "left motor 3", "left motor 4"]
    right_names = ["right motor 1", "right motor 2", "right motor 3", "right motor 4"]
    left_motors = [robot.getDevice(n) for n in left_names]
    right_motors = [robot.getDevice(n) for n in right_names]
    for m in left_motors + right_motors:
        m.setPosition(float("inf"))
        m.setVelocity(0.0)

    radio = RadioLink(robot, emitter_name="emitter", receiver_name="receiver", timestep=ts, channel=6)

    lidar_fov = lidar.getFov()
    lidar_max = lidar.getMaxRange()

    phase = "HOLD_FOR_UAV"  # HOLD_FOR_UAV -> NAVIGATING -> ARRIVED -> DONE
    wp_idx = 0
    uav_pos = None
    uav_ready_for_move = False
    uav_landed = False

    cur_l = 0.0
    cur_r = 0.0
    prev_pos = None
    prev_t = None
    vx_est = vy_est = vz_est = 0.0
    settle_timer = 0.0
    turn_lock_until = -1.0
    turn_lock_dir = 1.0
    last_radio_t = -10.0
    last_log_t = -10.0

    def set_wheels_smooth(tgt_l: float, tgt_r: float) -> None:
        nonlocal cur_l, cur_r
        # Gentle ramp protects loose 5 kg cardboard payload on Moose deck
        max_step = 4.0 * (ts / 1000.0)
        cur_l += clamp(tgt_l - cur_l, -max_step, max_step)
        cur_r += clamp(tgt_r - cur_r, -max_step, max_step)
        vl = clamp(cur_l, -MAX_WHEEL_SPEED, MAX_WHEEL_SPEED)
        vr = clamp(cur_r, -MAX_WHEEL_SPEED, MAX_WHEEL_SPEED)
        for m in left_motors:
            m.setVelocity(vl)
        for m in right_motors:
            m.setVelocity(vr)

    while robot.step(ts) != -1:
        t = float(robot.getTime())
        gx, gy, gz = [float(v) for v in gps.getValues()]
        if math.isnan(gx) or math.isnan(gy) or math.isnan(gz):
            continue
        compass_vals = compass.getValues()
        if any(math.isnan(float(v)) for v in compass_vals):
            continue
        yaw = yaw_from_compass(compass_vals)

        if prev_pos is not None and prev_t is not None and (t - prev_t) > 1e-5:
            dt = t - prev_t
            alpha = 0.35
            vx_est = (1.0 - alpha) * vx_est + alpha * ((gx - prev_pos[0]) / dt)
            vy_est = (1.0 - alpha) * vy_est + alpha * ((gy - prev_pos[1]) / dt)
            vz_est = (1.0 - alpha) * vz_est + alpha * ((gz - prev_pos[2]) / dt)
        else:
            dt = ts / 1000.0
        prev_pos = (gx, gy, gz)
        prev_t = t
        speed_xy = math.hypot(vx_est, vy_est)

        for msg in radio.receive_all():
            mtype = msg.get("type")
            if mtype == "uav_state":
                uav_pos = (float(msg["x"]), float(msg["y"]), float(msg["z"]))
                if msg.get("ready_for_move"):
                    uav_ready_for_move = True
                if msg.get("landed"):
                    uav_landed = True

        # Process Sick LMS 291 forward sectors
        ranges = lidar.getRangeImage()
        n_rays = len(ranges)
        n_bins = 18
        bin_min = [lidar_max] * n_bins
        bin_angles = [0.5 * lidar_fov - (b + 0.5) * (lidar_fov / n_bins) for b in range(n_bins)]
        for i, r in enumerate(ranges):
            if math.isnan(r) or math.isinf(r) or r <= 0.45 or r >= lidar_max - 0.5:
                continue
            b = min(n_bins - 1, int((i / max(1, n_rays)) * n_bins))
            if r < bin_min[b]:
                bin_min[b] = r
        front_clear = min(bin_min[5:13])

        dist_goal = math.hypot(TARGET_XY[0] - gx, TARGET_XY[1] - gy)

        if phase == "HOLD_FOR_UAV":
            set_wheels_smooth(0.0, 0.0)
            if uav_ready_for_move:
                phase = "NAVIGATING"
                print(
                    f"[MOOSE T={t:.2f}s] UAV stabilized overhead -> Stage 3: NAVIGATING "
                    f"({len(ROUTE_WAYPOINTS)} waypoints to {TARGET_XY})",
                    flush=True,
                )

        elif phase == "NAVIGATING":
            # Advance waypoints smoothly
            while wp_idx < len(ROUTE_WAYPOINTS) - 1:
                wx, wy = ROUTE_WAYPOINTS[wp_idx]
                if math.hypot(wx - gx, wy - gy) < 2.6:
                    wp_idx += 1
                else:
                    break

            tx, ty = ROUTE_WAYPOINTS[wp_idx]
            if wp_idx == len(ROUTE_WAYPOINTS) - 1 and dist_goal < 0.90:
                phase = "ARRIVED"
                settle_timer = 0.0
                set_wheels_smooth(0.0, 0.0)
                print(
                    f"[MOOSE T={t:.2f}s] Reached Target ({gx:.2f},{gy:.2f},{gz:.2f}) dist={dist_goal:.2f}m -> braking",
                    flush=True,
                )
            else:
                goal_yaw = math.atan2(ty - gy, tx - gx)
                rel_goal = wrap_angle(goal_yaw - yaw)

                # Coordinate pacing with UAV overhead so Mavic stays directly above within 1.0-1.5 m
                escort_scale = 1.0
                if uav_pos is not None:
                    d_uav = math.hypot(uav_pos[0] - gx, uav_pos[1] - gy)
                    alt_err = abs((uav_pos[2] - gz) - 1.26)
                    if d_uav > 1.6 or alt_err > 0.28:
                        escort_scale = 0.0
                    elif d_uav > 0.9 or alt_err > 0.18:
                        escort_scale = 0.45

                if escort_scale == 0.0:
                    set_wheels_smooth(0.0, 0.0)
                elif front_clear < 2.2:
                    if t >= turn_lock_until:
                        left_clr = sum(bin_min[: n_bins // 2])
                        right_clr = sum(bin_min[n_bins // 2 :])
                        turn_lock_dir = 1.0 if left_clr >= right_clr else -1.0
                        turn_lock_until = t + 0.6
                    set_wheels_smooth(-2.0 * turn_lock_dir, 2.0 * turn_lock_dir)
                else:
                    best_ang = rel_goal
                    best_cost = 1e9
                    for ang_b, clr in zip(bin_angles, bin_min):
                        if clr < 2.4:
                            continue
                        obs_pen = max(0.0, (6.0 - min(clr, 6.0)) * 0.40)
                        cost = abs(wrap_angle(ang_b - rel_goal)) + obs_pen
                        if cost < best_cost:
                            best_cost = cost
                            best_ang = ang_b

                    steer_err = best_ang if abs(rel_goal) < 1.2 else rel_goal
                    if abs(steer_err) > 0.70:
                        sgn = 1.0 if steer_err > 0 else -1.0
                        set_wheels_smooth(-2.2 * sgn, 2.2 * sgn)
                    else:
                        base_spd = CRUISE_WHEEL_SPEED if front_clear > 4.2 else 3.0
                        if wp_idx == len(ROUTE_WAYPOINTS) - 1 and dist_goal < 4.0:
                            base_spd = min(base_spd, max(1.6, 0.8 * dist_goal))
                        spd = base_spd * escort_scale
                        turn_w = clamp(2.2 * steer_err, -1.6, 1.6)
                        set_wheels_smooth(spd - turn_w, spd + turn_w)

        elif phase == "ARRIVED":
            set_wheels_smooth(0.0, 0.0)
            if speed_xy < 0.04 and abs(cur_l) < 0.05 and abs(cur_r) < 0.05:
                settle_timer += dt
            else:
                settle_timer = 0.0
            if uav_landed:
                phase = "DONE"
                print(
                    f"[MOOSE T={t:.2f}s] MISSION 6 DONE: UAV landed on payload box at ({gx:.2f},{gy:.2f},{gz:.2f})",
                    flush=True,
                )

        else:  # DONE
            set_wheels_smooth(0.0, 0.0)

        arrived_ready = (phase == "ARRIVED" and settle_timer >= 0.8) or (phase == "DONE")
        if (t - last_radio_t) >= 0.08:
            radio.send(
                {
                    "type": "moose_state",
                    "phase": phase,
                    "x": round(gx, 3),
                    "y": round(gy, 3),
                    "z": round(gz, 3),
                    "vx": round(vx_est, 3),
                    "vy": round(vy_est, 3),
                    "vz": round(vz_est, 3),
                    "yaw": round(yaw, 3),
                    "goal": [TARGET_XY[0], TARGET_XY[1]],
                    "payload_top_z": round(gz + PAYLOAD_TOP_OFFSET_Z, 3),
                    "wp_idx": wp_idx,
                    "dist_goal": round(dist_goal, 2),
                    "arrived": arrived_ready,
                }
            )
            last_radio_t = t

        if (t - last_log_t) >= 5.0:
            last_log_t = t
            print(
                f"[MOOSE T={t:6.2f}s phase={phase:12s}] pos=({gx:6.2f},{gy:6.2f},{gz:5.2f}) "
                f"wp={wp_idx+1}/{len(ROUTE_WAYPOINTS)} dist={dist_goal:5.1f}m front_clr={front_clear:.1f}m",
                flush=True,
            )


if __name__ == "__main__":
    main()
