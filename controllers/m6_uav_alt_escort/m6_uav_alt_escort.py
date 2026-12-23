"""Mission 6 UAV controller: Mavic 2 Pro coordinated takeoff, terrain-following over Moose, and payload box landing."""

import math
import os
import sys
from typing import Optional, Tuple

import numpy as np

CTRL_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if CTRL_ROOT not in sys.path:
    sys.path.insert(0, CTRL_ROOT)

from stage2_common.comms import RadioLink
from stage2_common.math_utils import clamp
from stage2_common.mavic_pid import MavicFlightController

# Relative altitude above Moose GPS (within 1.0 - 1.5 m; payload top is at +0.617 m above GPS)
REL_ALT_TARGET: float = 1.26
REL_ALT_MIN: float = 1.08
REL_ALT_MAX: float = 1.42

# Safe corridor waypoint between Helipad (0, -37.98) and Moose (-12.08, 2.35), >7 m clear of south trees
APPROACH_CORRIDOR_XY: Tuple[float, float] = (-4.0, -14.0)

# Landing clearance: Mavic body bottom skids sit 0.056 m below Mavic GPS
MAVIC_SKID_OFFSET_Z: float = 0.056


def detect_cardboard_box_pixel(bgr: np.ndarray) -> Optional[Tuple[float, float]]:
    """Detect the tan/brown cardboard payload box centroid in downward BGR image."""
    b = bgr[:, :, 0].astype(np.int16)
    g = bgr[:, :, 1].astype(np.int16)
    r = bgr[:, :, 2].astype(np.int16)
    # Cardboard has warm brownish tone (R > G > B) distinct from dark Moose plate & pale sand
    mask = ((r > 95) & (g > 60) & (b > 30) & ((r - b) > 25) & ((r - g) >= 5) & ((g - b) >= 10)).astype(np.uint8) * 255
    ys, xs = np.where(mask > 0)
    if len(xs) < 400:
        return None
    h, w = bgr.shape[:2]
    cx_img, cy_img = w * 0.5, h * 0.5
    u = float(np.mean(xs))
    v = float(np.mean(ys))
    # Reject edge noise far from center
    if abs(u - cx_img) > 0.38 * w or abs(v - cy_img) > 0.38 * h:
        return None
    return (u, v)


def main() -> None:
    from controller import Robot

    robot = Robot()
    flight = MavicFlightController(robot, camera_ts=None)
    radio = RadioLink(robot, emitter_name="emitter", receiver_name="receiver", timestep=flight.ts, channel=6)

    phase = "WAIT_MOOSE_INIT"
    takeoff_xy = None
    moose = None  # dict from moose_state

    corridor_cleared = False
    stable_s = 0.0
    ready_for_move = False

    cam_enabled = False
    vis_box_xy = None
    land_xy = None
    descend_z = 9.0
    touchdown_s = 0.0
    landed_confirm_s = 0.0
    uav_landed = False

    # Relative altitude telemetry during FOLLOW_MOOSE
    rel_alt_min = 999.0
    rel_alt_max = -999.0
    max_follow_xy_err = 0.0
    last_radio_t = -10.0
    last_log_t = -10.0

    while robot.step(flight.ts) != -1:
        state = flight.get_state()
        t = state["t"]
        dt = state["dt"]
        x, y, z = state["x"], state["y"], state["z"]

        if math.isnan(x) or math.isnan(y) or math.isnan(z):
            continue
        if takeoff_xy is None:
            takeoff_xy = (x, y)

        for msg in radio.receive_all():
            if msg.get("type") == "moose_state":
                moose = msg

        if phase == "WAIT_MOOSE_INIT":
            # Hold on yellow Helipad until Moose broadcasts its actual coordinates
            if moose is not None:
                phase = "TAKEOFF_CLEAR_WALL"
                print(
                    f"[UAV T={t:.2f}s] Received Moose init pos=({moose['x']:.2f},{moose['y']:.2f},{moose['z']:.2f}) "
                    f"goal={moose['goal']} -> Stage 2: TAKEOFF_CLEAR_WALL",
                    flush=True,
                )

        elif phase == "TAKEOFF_CLEAR_WALL":
            # Climb safely above Helipad boxes (1.64 m) and South Wall_1 (6.0 m at y=-23.55)
            z_climb = max(8.5, float(moose["z"]) + REL_ALT_TARGET)
            flight.step_to(state, takeoff_xy[0], takeoff_xy[1], z_climb, target_yaw=0.0, min_xy_alt=4.5)
            if z >= z_climb - 0.35 and abs(state["vz"]) < 0.55:
                phase = "APPROACH_MOOSE"
                print(f"[UAV T={t:.2f}s] Airborne at z={z:.2f}m -> approaching Moose via safe corridor", flush=True)

        elif phase == "APPROACH_MOOSE":
            ux, uy, uz = float(moose["x"]), float(moose["y"]), float(moose["z"])
            if not corridor_cleared:
                tx, ty = APPROACH_CORRIDOR_XY
                if math.hypot(tx - x, ty - y) < 2.2:
                    corridor_cleared = True
            else:
                tx, ty = ux, uy

            # Maintain >= 8.2 m while south of Wall_1 (y < -21.0), then settle to Moose + 1.28 m
            tgt_z = max(uz + REL_ALT_TARGET, 8.2 if y < -21.0 else 0.0)
            d_xy = flight.step_to(state, tx, ty, tgt_z, target_yaw=0.0, min_xy_alt=4.0)
            if corridor_cleared and d_xy < 0.65 and abs((z - uz) - REL_ALT_TARGET) < 0.25:
                phase = "STABILIZE_OVER_MOOSE"
                stable_s = 0.0
                print(f"[UAV T={t:.2f}s] Reached Moose overhead -> STABILIZE_OVER_MOOSE", flush=True)

        elif phase == "STABILIZE_OVER_MOOSE":
            ux, uy, uz = float(moose["x"]), float(moose["y"]), float(moose["z"])
            d_xy = flight.step_to(state, ux, uy, uz + REL_ALT_TARGET, target_yaw=0.0, min_xy_alt=2.0)
            rel_z = z - uz
            if d_xy < 0.35 and abs(rel_z - REL_ALT_TARGET) < 0.18:
                stable_s += dt
            else:
                stable_s = max(0.0, stable_s - 0.5 * dt)

            if stable_s >= 1.0 and not ready_for_move:
                ready_for_move = True
                print(
                    f"[UAV T={t:.2f}s] Stabilized above Moose (d_xy={d_xy:.2f}m, rel_z={rel_z:.2f}m) -> signaling Moose GO",
                    flush=True,
                )
            if ready_for_move and moose.get("phase") == "NAVIGATING":
                phase = "FOLLOW_MOOSE"
                print(f"[UAV T={t:.2f}s] Stage 4: FOLLOW_MOOSE active", flush=True)

        elif phase == "FOLLOW_MOOSE":
            ux, uy, uz = float(moose["x"]), float(moose["y"]), float(moose["z"])
            uvx, uvy, uvz = float(moose["vx"]), float(moose["vy"]), float(moose["vz"])

            # Feedforward tracking keeps UAV locked directly above moving Moose across hills & valleys
            tx = ux + 1.35 * uvx
            ty = uy + 1.35 * uvy
            tgt_z = clamp(uz + REL_ALT_TARGET + 0.35 * uvz, uz + REL_ALT_MIN, uz + REL_ALT_MAX)

            flight.step_to(state, tx, ty, tgt_z, target_yaw=0.0, min_xy_alt=2.0)

            rel_z = z - uz
            err_xy = math.hypot(x - ux, y - uy)
            rel_alt_min = min(rel_alt_min, rel_z)
            rel_alt_max = max(rel_alt_max, rel_z)
            max_follow_xy_err = max(max_follow_xy_err, err_xy)

            if moose.get("arrived"):
                phase = "ALIGN_OVER_BOX"
                stable_s = 0.0
                if not cam_enabled and flight.camera is not None:
                    cam_ts = max(flight.ts, ((64 + flight.ts - 1) // flight.ts) * flight.ts)
                    flight.camera.enable(cam_ts)
                    cam_enabled = True
                print(
                    f"[UAV T={t:.2f}s] Moose arrived! Follow stats: rel_z=[{rel_alt_min:.2f}, {rel_alt_max:.2f}]m, "
                    f"max_xy_err={max_follow_xy_err:.2f}m -> Stage 5: ALIGN_OVER_BOX",
                    flush=True,
                )

        elif phase == "ALIGN_OVER_BOX":
            ux, uy, uz = float(moose["x"]), float(moose["y"]), float(moose["z"])
            box_top_z = float(moose.get("payload_top_z", uz + 0.617))

            # Fuse Moose stationary GPS with bounded downward-camera box centroid refinement
            tx, ty = ux, uy
            if cam_enabled and flight.camera.getImage() is not None:
                bgr = flight.get_bgr_image()
                px = detect_cardboard_box_pixel(bgr)
                if px is not None:
                    proj = flight.pixel_to_ground(px[0], px[1], state, ground_z=box_top_z)
                    if proj is not None and math.hypot(proj[0] - ux, proj[1] - uy) <= 0.30:
                        if vis_box_xy is None:
                            vis_box_xy = proj
                        else:
                            vis_box_xy = (0.8 * vis_box_xy[0] + 0.2 * proj[0], 0.8 * vis_box_xy[1] + 0.2 * proj[1])
            if vis_box_xy is not None:
                tx, ty = vis_box_xy

            d_xy = flight.step_to(state, tx, ty, uz + 1.32, target_yaw=0.0, min_xy_alt=0.0)
            spd_xy = math.hypot(state["vx"], state["vy"])
            if d_xy < 0.12 and spd_xy < 0.10 and abs(z - (uz + 1.32)) < 0.14:
                stable_s += dt
            else:
                stable_s = max(0.0, stable_s - 0.5 * dt)

            if stable_s >= 1.0:
                land_xy = (tx, ty)
                descend_z = z
                touchdown_s = 0.0
                phase = "DESCEND_ON_BOX"
                print(
                    f"[UAV T={t:.2f}s] Aligned above payload box at ({tx:.2f},{ty:.2f}), box_top_z={box_top_z:.2f}m -> DESCEND_ON_BOX",
                    flush=True,
                )

        elif phase == "DESCEND_ON_BOX":
            ux, uy, uz = float(moose["x"]), float(moose["y"]), float(moose["z"])
            box_top_z = float(moose.get("payload_top_z", uz + 0.617))
            target_touch_z = box_top_z + MAVIC_SKID_OFFSET_Z

            descend_z = max(target_touch_z - 0.02, descend_z - 0.20 * dt)
            flight.step_to(state, land_xy[0], land_xy[1], descend_z, target_yaw=0.0, min_xy_alt=0.0)

            # Confirm physical contact on top of the payload box (not the ground)
            if z <= box_top_z + 0.095 and abs(state["vz"]) < 0.07:
                touchdown_s += dt
            elif descend_z <= target_touch_z and abs(state["vz"]) < 0.04 and z > uz + 0.45:
                touchdown_s += dt
            else:
                touchdown_s = max(0.0, touchdown_s - dt)

            if touchdown_s >= 0.55:
                for m in (flight.m_fl, flight.m_fr, flight.m_rl, flight.m_rr):
                    m.setVelocity(0.0)
                landed_confirm_s = 0.0
                phase = "LANDED"
                print(
                    f"[UAV T={t:.2f}s] Touchdown on payload box at ({x:.2f},{y:.2f},{z:.3f}) "
                    f"(box_top_z={box_top_z:.3f}m)",
                    flush=True,
                )

        elif phase == "LANDED":
            for m in (flight.m_fl, flight.m_fr, flight.m_rl, flight.m_rr):
                m.setVelocity(0.0)
            uz = float(moose["z"]) if moose is not None else 0.0
            box_top_z = float(moose.get("payload_top_z", uz + 0.617)) if moose is not None else 0.0
            if not uav_landed:
                if z >= box_top_z + 0.02 and abs(state["vz"]) < 0.05 and abs(state["roll"]) < 0.25 and abs(state["pitch"]) < 0.25:
                    landed_confirm_s += dt
                else:
                    landed_confirm_s = 0.0
                if landed_confirm_s >= 1.2:
                    uav_landed = True
                    print(
                        f"[UAV T={t:.2f}s] MISSION 6 COMPLETED! Mavic stabilized on payload box at ({x:.2f},{y:.2f},{z:.3f}) | "
                        f"follow rel_z=[{rel_alt_min:.2f}, {rel_alt_max:.2f}]m | max_follow_xy_err={max_follow_xy_err:.2f}m",
                        flush=True,
                    )

        if (t - last_radio_t) >= 0.08:
            radio.send(
                {
                    "type": "uav_state",
                    "phase": phase,
                    "x": round(x, 3),
                    "y": round(y, 3),
                    "z": round(z, 3),
                    "ready_for_move": ready_for_move,
                    "landed": uav_landed,
                }
            )
            last_radio_t = t

        if (t - last_log_t) >= 5.0:
            last_log_t = t
            rel_s = f"{(z - float(moose['z'])):.2f}m" if moose is not None else "n/a"
            print(
                f"[UAV T={t:6.2f}s phase={phase:19s}] pos=({x:6.2f},{y:6.2f},{z:5.2f}) rel_z={rel_s}",
                flush=True,
            )


if __name__ == "__main__":
    main()
