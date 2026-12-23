"""Mission 4 UGV controller: Pioneer 3-AT autonomous navigation and cooperative tag visiting.

Stages:
  Stage 1: Stationary during UAV takeoff.
  Stage 2-4: Receive communicated tag position (x, y) from UAV.
             - Turn toward target in-place (clean skid-steer odometry).
             - Drive straight to target, avoiding obstacles with sonars.
             - Confirm arrival when distance < threshold, dwell briefly, send 'tag_reached'.
             - Halt and wait for UAV to find next tag or order return home.
  Stage 5-6: Upon command_return_home, navigate back to (-14, -14), halt and stabilize,
             then send 'ugv_ready_for_landing'.
  Stage 7: Remain completely stationary while UAV aligns and lands on top deck.
"""

import math
import os
import sys

CTRL_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if CTRL_ROOT not in sys.path:
    sys.path.insert(0, CTRL_ROOT)

from stage2_common.comms import RadioLink
from stage2_common.math_utils import clamp, wrap_angle

R_WHEEL = 0.11015
TRACK_EFF_SPIN = 0.585
TRACK_EFF_DRIVE = 0.529
MAX_WHEEL_VEL = 6.2


def sonar_dist(val: float) -> float:
    """Convert Pioneer3DistanceSensor reading (0..1024) to meters (0..5m)."""
    return clamp(5.0 * (1.0 - val / 1024.0), 0.0, 5.0)


def main():
    from controller import Robot

    robot = Robot()
    ts = int(robot.getBasicTimeStep())
    radio = RadioLink(robot, emitter_name="emitter", receiver_name="receiver", timestep=ts, channel=4)

    wheel_names = ["front left wheel", "front right wheel", "back left wheel", "back right wheel"]
    motors = [robot.getDevice(n) for n in wheel_names]
    sensors = [robot.getDevice(n + " sensor") for n in wheel_names]
    for m, s in zip(motors, sensors):
        m.setPosition(float("inf"))
        m.setVelocity(0.0)
        s.enable(ts)

    sonars = []
    for i in range(8):
        s = robot.getDevice(f"so{i}")
        if s is not None:
            s.enable(ts)
        sonars.append(s)

    pose_init = False
    x = -14.0
    y = -14.0
    yaw = 0.0
    prev_enc = None

    # States: IDLE_WAIT_UAV -> NAVIGATING_TO_TAG -> DWELL_CONFIRM -> RETURNING_HOME -> READY_FOR_LANDING -> MISSION_DONE
    state = "IDLE_WAIT_UAV"

    active_target = None  # (tag_id, tx, ty)
    visited_tags = []
    dwell_until = None
    last_status_t = -10.0
    dodge_until = -1.0
    dodge_dir = 1.0

    def set_wheels(vl: float, vr: float) -> None:
        vl = clamp(vl, -MAX_WHEEL_VEL, MAX_WHEEL_VEL)
        vr = clamp(vr, -MAX_WHEEL_VEL, MAX_WHEEL_VEL)
        motors[0].setVelocity(vl)
        motors[2].setVelocity(vl)
        motors[1].setVelocity(vr)
        motors[3].setVelocity(vr)

    print("[M4 UGV] Initializing Pioneer 3-AT autonomous mission controller...", flush=True)

    while robot.step(ts) != -1:
        t = robot.getTime()
        enc = [s.getValue() for s in sensors]

        if prev_enc is None:
            if all(not math.isnan(v) for v in enc):
                prev_enc = enc
            continue
        if any(math.isnan(v) for v in enc):
            continue

        # Odometry integration
        dl = 0.5 * ((enc[0] - prev_enc[0]) + (enc[2] - prev_enc[2])) * R_WHEEL
        dr = 0.5 * ((enc[1] - prev_enc[1]) + (enc[3] - prev_enc[3])) * R_WHEEL
        prev_enc = enc
        ds = 0.5 * (dl + dr)
        track_eff = TRACK_EFF_SPIN if (dl * dr <= 0.0 or abs(dl + dr) < 0.3 * abs(dr - dl)) else TRACK_EFF_DRIVE
        dtheta = (dr - dl) / track_eff

        yaw_mid = yaw + 0.5 * dtheta
        x += ds * math.cos(yaw_mid)
        y += ds * math.sin(yaw_mid)
        yaw = wrap_angle(yaw + dtheta)

        # Receive radio messages from UAV
        for msg in radio.receive_all():
            mtype = msg.get("type")
            if mtype == "uav_init" and not pose_init:
                x = float(msg.get("x", -14.0))
                y = float(msg.get("y", -14.0))
                yaw = 0.0
                pose_init = True
                print(f"[UGV T={t:.2f}s] Confirmed start pose ({x:.2f}, {y:.2f}) from UAV", flush=True)

            elif mtype == "target_tag":
                tag_id = msg.get("tag_id")
                tx_raw = msg.get("x")
                ty_raw = msg.get("y")
                if tag_id is None or tx_raw is None or ty_raw is None:
                    continue
                tx = float(tx_raw)
                ty = float(ty_raw)
                if tag_id in visited_tags:
                    # Re-ACK in case the previous tag_reached packet was lost
                    if state == "IDLE_WAIT_UAV":
                        radio.send({"type": "tag_reached", "tag_id": tag_id, "x": round(x, 3), "y": round(y, 3)})
                else:
                    active_target = (tag_id, tx, ty)
                    if state not in ("NAVIGATING_TO_TAG", "DWELL_CONFIRM"):
                        state = "NAVIGATING_TO_TAG"
                        print(f"[UGV T={t:.2f}s] Received new Target Tag #{tag_id} at ({tx:.2f}, {ty:.2f}) -> navigating!", flush=True)

            elif mtype == "command_return_home":
                hx = float(msg.get("home_x", -14.0))
                hy = float(msg.get("home_y", -14.0))
                if state not in ("RETURNING_HOME", "READY_FOR_LANDING", "MISSION_DONE"):
                    active_target = ("HOME", hx, hy)
                    state = "RETURNING_HOME"
                    print(f"[UGV T={t:.2f}s] Received command_return_home to ({hx:.2f}, {hy:.2f}) -> returning!", flush=True)

            elif mtype == "mission_done":
                state = "MISSION_DONE"

            elif mtype == "ugv_fix":
                fx = float(msg.get("x", x))
                fy = float(msg.get("y", y))
                if math.hypot(fx - x, fy - y) < 12.0:
                    x = 0.20 * x + 0.80 * fx
                    y = 0.20 * y + 0.80 * fy
                    if "yaw" in msg:
                        fyaw = float(msg["yaw"])
                        if abs(wrap_angle(fyaw - yaw)) < 0.65:
                            yaw = wrap_angle(yaw + 0.90 * wrap_angle(fyaw - yaw))

        # ----------------- STATE ACTIONS -----------------
        if state == "IDLE_WAIT_UAV":
            set_wheels(0.0, 0.0)

        elif state == "DWELL_CONFIRM":
            set_wheels(0.0, 0.0)
            if t >= dwell_until:
                state = "IDLE_WAIT_UAV"
                active_target = None
                print(f"[UGV T={t:.2f}s] Confirmed visitation. Waiting for next tag from UAV...", flush=True)

        elif state in ("NAVIGATING_TO_TAG", "RETURNING_HOME"):
            if active_target is None:
                set_wheels(0.0, 0.0)
                state = "IDLE_WAIT_UAV"
                continue

            tag_id, tx, ty = active_target
            dx = tx - x
            dy = ty - y
            dist = math.hypot(dx, dy)

            # Check arrival threshold (0.12m for tags, 0.15m for home pad)
            arrival_thresh = 0.12 if tag_id != "HOME" else 0.15
            if dist < arrival_thresh:
                set_wheels(0.0, 0.0)
                if tag_id == "HOME":
                    state = "READY_FOR_LANDING"
                    print(f"[UGV T={t:.2f}s] Arrived at Home landing pad at ({x:.2f}, {y:.2f}). Stabilizing for UAV landing...", flush=True)
                else:
                    visited_tags.append(tag_id)
                    dwell_until = t + 0.8
                    state = "DWELL_CONFIRM"
                    # Notify UAV
                    radio.send({"type": "tag_reached", "tag_id": tag_id, "x": round(x, 3), "y": round(y, 3)})
                    print(f"[UGV T={t:.2f}s] Visited Tag #{tag_id} at ({x:.2f}, {y:.2f}). Sent arrival confirmation to UAV.", flush=True)
                continue

            # Navigation controller
            s_dists = [sonar_dist(s.getValue()) if s is not None else 5.0 for s in sonars]
            front_min = min(s_dists[2], s_dists[3], s_dists[4], s_dists[5])
            desired_yaw = math.atan2(dy, dx)
            heading_err = wrap_angle(desired_yaw - yaw)

            if front_min < 0.60 and dist > 0.6:
                # Sonar reactive obstacle avoidance
                left_clear = min(s_dists[0], s_dists[1], s_dists[2])
                right_clear = min(s_dists[5], s_dists[6], s_dists[7])
                dodge_dir = 1.0 if left_clear >= right_clear else -1.0
                dodge_until = t + 1.2
                set_wheels(-3.0 * dodge_dir, 3.0 * dodge_dir)
            elif t < dodge_until and dist > 0.6:
                set_wheels(3.8 - 0.5 * dodge_dir, 3.8 + 0.5 * dodge_dir)
            elif (abs(heading_err) > 0.08 and dist > 0.35) or abs(heading_err) > 0.6:
                # Rotate in place within calibrated linear spin speed range (<= 2.5 rad/s)
                turn_rate = clamp(2.6 * abs(heading_err), 0.85, 2.5)
                sgn = 1.0 if heading_err > 0.0 else -1.0
                set_wheels(-sgn * turn_rate, sgn * turn_rate)
            else:
                # Drive forward toward target
                v_wheel = clamp(7.5 * dist, 1.2, MAX_WHEEL_VEL)
                w_diff = clamp(2.2 * heading_err, -1.2, 1.2)
                set_wheels(v_wheel - w_diff, v_wheel + w_diff)

        elif state == "READY_FOR_LANDING":
            set_wheels(0.0, 0.0)
            if (t - last_status_t) >= 0.2:
                radio.send({"type": "ugv_ready_for_landing", "x": round(x, 3), "y": round(y, 3), "yaw": round(yaw, 3)})
                last_status_t = t

        elif state == "MISSION_DONE":
            set_wheels(0.0, 0.0)

        # Periodic status transmission
        if (t - last_status_t) >= 0.25 and state != "READY_FOR_LANDING":
            radio.send({
                "type": "ugv_status",
                "x": round(x, 3),
                "y": round(y, 3),
                "yaw": round(yaw, 3),
                "status": state,
                "visited_count": len(visited_tags),
            })
            last_status_t = t


if __name__ == "__main__":
    main()
