"""Mission 4 UAV controller: Mavic 2 Pro visual tag search + sequential UGV coordination + landing.

Mission Stages:
  Stage 1: Autonomous takeoff from top of Pioneer 3-AT to stable search altitude (5.2m).
  Stage 2-4: Systematic arena search; upon detecting a NEW unique tag (ArUco ID=0 green marker):
             - Calculate world coordinate via camera projection (pixel_to_ground).
             - Send (x, y) target coordinate to Pioneer via radio.
             - UAV hovers/waits until Pioneer reaches tag and confirms arrival.
             - Repeat sequentially for all 5 unique tags.
  Stage 5-6: Confirm all 5 tags visited -> Command Pioneer to return to landing pad (-14, -14).
  Stage 7: Return over Pioneer, visually align above top plate, descend & land on top of Pioneer.
"""

import math
import os
import sys

import cv2
import numpy as np

CTRL_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if CTRL_ROOT not in sys.path:
    sys.path.insert(0, CTRL_ROOT)

from stage2_common.comms import RadioLink
from stage2_common.math_utils import clamp
from stage2_common.mavic_pid import MavicFlightController

SEARCH_ALT = 5.2
CRUISE_SPEED = 2.4
TOTAL_TAGS = 5
MAVIC_PIONEER_TOUCH_Z = 0.346


def generate_search_pattern(z_search: float = SEARCH_ALT):
    """Lawnmower search grid covering [-12, 12] x [-12, 12] where targets reside."""
    # Target positions in world: Target_1 (0,0), Target_2 (5,-10), Target_3 (10,5), Target_4 (-10,10), Target_5 (-5,-5)
    # Start pad is at (-14, -14)
    y_lines = [-10.0, -5.0, 0.0, 5.0, 10.0]
    wps = []
    for i, y in enumerate(y_lines):
        if i % 2 == 0:
            wps.append((-11.0, y, z_search))
            wps.append((11.0, y, z_search))
        else:
            wps.append((11.0, y, z_search))
            wps.append((-11.0, y, z_search))
    return wps


def detect_pioneer_top_pixel(bgr: np.ndarray, z_alt: float, focal_px: float):
    """Detect Pioneer 3-AT top chassis centroid from downward BGR camera."""
    b = bgr[:, :, 0].astype(np.int16)
    r = bgr[:, :, 2].astype(np.int16)
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    # Pioneer top deck is matte black / dark neutral, distinguished from greenish/brown parquetry
    neutral_dark = (gray < 50) & (np.abs(r - b) <= 10)
    mask = neutral_dark.astype(np.uint8) * 255
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    px_per_m = focal_px / max(z_alt, 0.5)
    expected_area = (0.48 * px_per_m) * (0.45 * px_per_m)
    best = None
    best_score = 1e9
    h, w = gray.shape
    for c in contours:
        area = cv2.contourArea(c)
        if area < 0.35 * expected_area or area > 2.4 * expected_area:
            continue
        x, y, bw, bh = cv2.boundingRect(c)
        if x <= 2 or y <= 2 or (x + bw) >= (w - 2) or (y + bh) >= (h - 2):
            continue
        aspect = max(bw, bh) / max(1, min(bw, bh))
        if aspect > 1.75:
            continue
        fill_ratio = area / max(1.0, float(bw * bh))
        if fill_ratio < 0.18:
            continue
        m = cv2.moments(c)
        if m["m00"] <= 1e-3:
            continue
        cx = m["m10"] / m["m00"]
        cy = m["m01"] / m["m00"]
        score = abs(area - expected_area)
        if score < best_score:
            best_score = score
            best = (cx, cy)
    return best


def try_visual_ugv_fix(flight, state: dict, pred_x: float, pred_y: float, max_gate: float = 2.5, strict_spd: float = 0.30):
    """Project Pioneer top plate from downward camera only when drone is steady & nearly level (avoids cam lag projection error)."""
    spd_xy = math.hypot(state["vx"], state["vy"])
    if abs(state["roll"]) > 0.025 or abs(state["pitch"]) > 0.025 or abs(state["vz"]) > 0.25 or spd_xy > strict_spd:
        return None
    z_alt = state["z"] - 0.27
    if z_alt < 0.8:
        return None
    bgr = flight.get_bgr_image()
    if bgr is None:
        return None
    px = detect_pioneer_top_pixel(bgr, z_alt, flight.focal_px)
    if px is None:
        return None
    proj = flight.pixel_to_ground(px[0], px[1], state, ground_z=0.27)
    if proj is None:
        return None
    # Arena floor is 30x30 ([-15, 15]^2); reject dark void / wall banner edge projections outside [-14.96, 14.96]
    if abs(proj[0]) > 14.96 or abs(proj[1]) > 14.96:
        return None
    if math.hypot(proj[0] - pred_x, proj[1] - pred_y) > max_gate:
        return None
    return proj


def main():
    from controller import Robot

    robot = Robot()
    flight = MavicFlightController(robot)
    radio = RadioLink(robot, emitter_name="emitter", receiver_name="receiver", timestep=flight.ts, channel=4)

    # ArUco detector for s.jpg (DICT_4X4_50, ID=0)
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    aruco_params = cv2.aruco.DetectorParameters()
    aruco_detector = cv2.aruco.ArucoDetector(aruco_dict, aruco_params)

    search_wps = generate_search_pattern(z_search=SEARCH_ALT)
    search_idx = 0

    # Mission state machine:
    # TAKEOFF -> SEARCH -> WAIT_UGV_VISIT -> SEARCH (loop until 5) -> RETURN_HOME -> ALIGN_OVER_UGV -> DESCEND_LAND -> COMPLETED
    phase = "TAKEOFF"

    takeoff_xy = (-14.0, -14.0)
    ugv_pose = {"x": -14.0, "y": -14.0, "yaw": 0.0, "status": "INITIAL"}
    detected_tags = []  # list of dicts: {'id': 1..5, 'x': float, 'y': float}
    current_active_tag = None

    stable_align_s = 0.0
    touchdown_s = 0.0
    completed_s = 0.0
    mission_complete_logged = False
    descend_z = SEARCH_ALT
    land_xy = takeoff_xy
    vis_pioneer_xy = None
    align_err_ix = 0.0
    align_err_iy = 0.0
    last_vis_fix_t = -10.0
    align_lost_s = 0.0
    ret_track_start = None
    ret_mid1_done = False
    ret_mid2_done = False
    ret_enter_t = None

    last_radio_bcast_t = -10.0
    last_log_t = -10.0

    print("[M4 UAV] Initializing Mavic 2 Pro autonomous mission controller...", flush=True)

    while robot.step(flight.ts) != -1:
        state = flight.get_state()
        t = state["t"]
        dt = state["dt"]
        x, y, z = state["x"], state["y"], state["z"]

        # Parse radio incoming messages from UGV
        for msg in radio.receive_all():
            mtype = msg.get("type")
            if mtype == "ugv_status":
                ugv_pose["x"] = float(msg.get("x", ugv_pose["x"]))
                ugv_pose["y"] = float(msg.get("y", ugv_pose["y"]))
                ugv_pose["yaw"] = float(msg.get("yaw", ugv_pose["yaw"]))
                ugv_pose["status"] = msg.get("status", ugv_pose["status"])
            elif mtype == "tag_reached":
                tag_id = msg.get("tag_id")
                rx = msg.get("x")
                ry = msg.get("y")
                pos_str = f"({float(rx):.2f}, {float(ry):.2f})" if (rx is not None and ry is not None) else "(unknown)"
                print(f"[UAV T={t:.2f}s] UGV confirmed arrival at Tag #{tag_id} at {pos_str}", flush=True)
                if phase == "WAIT_UGV_VISIT":
                    if len(detected_tags) >= TOTAL_TAGS:
                        phase = "RETURN_HOME"
                        print(f"[UAV T={t:.2f}s] All {TOTAL_TAGS} tags visited! Ordering UGV to return home -> UAV entering RETURN_HOME", flush=True)
                    else:
                        phase = "SEARCH"
                        print(f"[UAV T={t:.2f}s] Resuming search for remaining tags ({len(detected_tags)}/{TOTAL_TAGS} completed)", flush=True)
            elif mtype == "ugv_ready_for_landing":
                ugv_pose["x"] = float(msg.get("x", ugv_pose["x"]))
                ugv_pose["y"] = float(msg.get("y", ugv_pose["y"]))
                ugv_pose["status"] = "STATIONARY_AT_HOME"
                print(f"[UAV T={t:.2f}s] UGV reached landing pad and stabilized at ({ugv_pose['x']:.2f}, {ugv_pose['y']:.2f})", flush=True)

        # ----------------- PHASE STATE MACHINE -----------------
        if phase == "TAKEOFF":
            # Stage 1: Autonomous takeoff while UGV stays stationary
            dist_xy = flight.step_to(state, takeoff_xy[0], takeoff_xy[1], SEARCH_ALT, target_yaw=0.0, min_xy_alt=0.5)
            # Inform UGV of initial verified start pose
            if (t - last_radio_bcast_t) >= 0.2:
                radio.send({"type": "uav_init", "x": takeoff_xy[0], "y": takeoff_xy[1], "phase": phase})
                last_radio_bcast_t = t

            if z >= (SEARCH_ALT - 0.4) and abs(state["vz"]) < 0.6:
                phase = "SEARCH"
                print(f"[UAV T={t:.2f}s] Takeoff complete (alt={z:.2f}m). Starting autonomous visual search...", flush=True)

        elif phase == "SEARCH":
            # Stage 2: Move through search pattern
            wx, wy, wz = search_wps[search_idx]
            dist_xy = flight.step_to(state, wx, wy, wz, target_yaw=0.0, v_max=CRUISE_SPEED, min_xy_alt=2.0)
            if dist_xy < 0.8:
                search_idx = (search_idx + 1) % len(search_wps)

            # Vision: Scan downward camera for visual tag (ArUco ID=0 + green background)
            if z > 3.5 and abs(state["roll"]) < 0.08 and abs(state["pitch"]) < 0.08:
                bgr = flight.get_bgr_image()
                if bgr is not None:
                    corners, ids, _ = aruco_detector.detectMarkers(bgr)
                else:
                    corners, ids = (), None
                if ids is not None:
                    for corner, mid in zip(corners, ids.flatten()):
                        if int(mid) != 0:
                            continue
                        pts = corner[0]
                        u = float(pts[:, 0].mean())
                        v = float(pts[:, 1].mean())
                        if u < 10 or u > flight.cam_w - 10 or v < 10 or v > flight.cam_h - 10:
                            continue

                        # Verify green color excess in ROI around marker
                        x0 = max(0, int(pts[:, 0].min()) - 3)
                        x1 = min(flight.cam_w, int(pts[:, 0].max()) + 4)
                        y0 = max(0, int(pts[:, 1].min()) - 3)
                        y1 = min(flight.cam_h, int(pts[:, 1].max()) + 4)
                        roi = bgr[y0:y1, x0:x1].astype(np.int16)
                        if roi.size == 0:
                            continue
                        g_excess = roi[:, :, 1] - np.maximum(roi[:, :, 0], roi[:, :, 2])
                        if float(np.mean(g_excess > 20)) < 0.12:
                            continue

                        proj = flight.pixel_to_ground(u, v, state, ground_z=0.005)
                        if proj is None:
                            continue
                        gx, gy = proj

                        # Discard Start pad at (-14, -14) or out of arena bounds
                        if math.hypot(gx - (-14.0), gy - (-14.0)) < 1.8 or abs(gx) > 14.5 or abs(gy) > 14.5:
                            continue

                        # Check if this tag was already detected
                        is_new = True
                        for dt_tag in detected_tags:
                            if math.hypot(gx - dt_tag["x"], gy - dt_tag["y"]) < 1.3:
                                is_new = False
                                break

                        if is_new and len(detected_tags) < TOTAL_TAGS:
                            new_tag_id = len(detected_tags) + 1
                            tag_entry = {"id": new_tag_id, "x": round(gx, 3), "y": round(gy, 3)}
                            detected_tags.append(tag_entry)
                            current_active_tag = tag_entry
                            print(
                                f"[UAV T={t:.2f}s] DETECTED Tag #{new_tag_id} at ({gx:.2f}, {gy:.2f}) from altitude {z:.2f}m. "
                                f"Communicating to UGV and waiting for visitation...",
                                flush=True,
                            )
                            # Radio transmit immediately
                            radio.send({"type": "target_tag", "tag_id": new_tag_id, "x": tag_entry["x"], "y": tag_entry["y"]})
                            phase = "WAIT_UGV_VISIT"
                            break

        elif phase == "WAIT_UGV_VISIT":
            # Stage 4: Drone hovers above the detected tag at SEARCH_ALT while providing visual UGV fixes when in FOV
            if current_active_tag:
                flight.step_to(state, current_active_tag["x"], current_active_tag["y"], SEARCH_ALT, target_yaw=0.0, min_xy_alt=2.0)
                if (t - last_vis_fix_t) >= 0.15:
                    vis_p = try_visual_ugv_fix(flight, state, ugv_pose["x"], ugv_pose["y"], max_gate=2.2)
                    if vis_p is not None:
                        radio.send({"type": "ugv_fix", "x": round(vis_p[0], 3), "y": round(vis_p[1], 3)})
                        last_vis_fix_t = t
                # Keep broadcasting active target to ensure reliable communication
                if (t - last_radio_bcast_t) >= 0.25:
                    radio.send({
                        "type": "target_tag",
                        "tag_id": current_active_tag["id"],
                        "x": current_active_tag["x"],
                        "y": current_active_tag["y"],
                    })
                    last_radio_bcast_t = t
            else:
                flight.step_to(state, x, y, SEARCH_ALT, target_yaw=0.0, min_xy_alt=2.0)

        elif phase == "RETURN_HOME":
            # Stage 6: Two stationary wide-FOV escort checkpoints (-11.8, 4.5, 7.2) -> (-13.2, -6.5, 6.8) -> (-14.0, -14.0, 5.6)
            if ret_enter_t is None:
                ret_enter_t = t
            if (t - last_radio_bcast_t) >= 0.25:
                radio.send({"type": "command_return_home", "home_x": takeoff_xy[0], "home_y": takeoff_xy[1]})
                last_radio_bcast_t = t

            ugv_rem = math.hypot(takeoff_xy[0] - ugv_pose["x"], takeoff_xy[1] - ugv_pose["y"])
            # Two stationary wide-FOV checkpoints (-11.8, 4.5, 7.2) -> (-13.2, -6.5, 6.8) -> (-14, -14, 5.6)
            if not ret_mid1_done and (t - ret_enter_t) < 28.0:
                tx_h, ty_h, tz_h = -11.8, 4.5, 7.2
            elif not ret_mid2_done and (t - ret_enter_t) < 42.0 and ugv_rem > 5.5:
                ret_mid1_done = True
                tx_h, ty_h, tz_h = -13.2, -6.5, 6.8
            else:
                ret_mid1_done = True
                ret_mid2_done = True
                tx_h, ty_h, tz_h = takeoff_xy[0], takeoff_xy[1], 5.6

            flight.step_to(state, tx_h, ty_h, tz_h, target_yaw=0.0, v_max=2.5, min_xy_alt=1.5)
            if (t - last_vis_fix_t) >= 0.15:
                vis_p = try_visual_ugv_fix(flight, state, ugv_pose["x"], ugv_pose["y"], max_gate=12.0, strict_spd=0.18)
                # Ensure contour isn't near an ArUco tag or outside floor
                if vis_p is not None and (any(math.hypot(vis_p[0] - tg["x"], vis_p[1] - tg["y"]) < 0.8 for tg in detected_tags) or abs(vis_p[0]) > 14.92 or abs(vis_p[1]) > 14.92):
                    vis_p = None
                if vis_p is not None:
                    vis_pioneer_xy = vis_p
                    fix_msg = {"type": "ugv_fix", "x": round(vis_p[0], 3), "y": round(vis_p[1], 3)}
                    if not ret_mid1_done:
                        if ret_track_start is None:
                            ret_track_start = vis_p
                        else:
                            tdx = vis_p[0] - ret_track_start[0]
                            tdy = vis_p[1] - ret_track_start[1]
                            if math.hypot(tdx, tdy) >= 1.2:
                                fix_msg["yaw"] = round(math.atan2(tdy, tdx), 4)
                                ret_mid1_done = True
                                ret_track_start = None
                    elif not ret_mid2_done and tz_h >= 6.5 and math.hypot(x - (-13.2), y - (-6.5)) < 0.8:
                        if ret_track_start is None:
                            ret_track_start = vis_p
                        else:
                            tdx = vis_p[0] - ret_track_start[0]
                            tdy = vis_p[1] - ret_track_start[1]
                            if math.hypot(tdx, tdy) >= 1.2:
                                fix_msg["yaw"] = round(math.atan2(tdy, tdx), 4)
                                ret_mid2_done = True
                    radio.send(fix_msg)
                    last_vis_fix_t = t

            d_home_uav = math.hypot(x - takeoff_xy[0], y - takeoff_xy[1])
            # Only transition to fine visual alignment once UGV has stabilized at home
            if ugv_pose.get("status") == "STATIONARY_AT_HOME" and d_home_uav < 2.2:
                phase = "ALIGN_OVER_UGV"
                stable_align_s = 0.0
                align_lost_s = 0.0
                align_err_ix = 0.0
                align_err_iy = 0.0
                use_vis = (
                    vis_pioneer_xy is not None
                    and (t - last_vis_fix_t) < 2.5
                    and math.hypot(vis_pioneer_xy[0] - ugv_pose["x"], vis_pioneer_xy[1] - ugv_pose["y"]) < 2.0
                )
                land_xy = vis_pioneer_xy if use_vis else (ugv_pose["x"], ugv_pose["y"])
                vis_pioneer_xy = None
                print(f"[UAV T={t:.2f}s] UGV stabilized near pad (odom=({ugv_pose['x']:.2f},{ugv_pose['y']:.2f}), seed=({land_xy[0]:.2f},{land_xy[1]:.2f})). Transitioning to ALIGN_OVER_UGV...", flush=True)

        elif phase == "ALIGN_OVER_UGV":
            # Stage 7: Visual alignment over Pioneer top chassis with slow overdamped XY trim
            target_align_x, target_align_y = land_xy
            align_alt = 1.55 if vis_pioneer_xy is not None else 3.2

            if vis_pioneer_xy is None and align_lost_s > 2.0:
                offsets = [(0.0, 0.0), (0.9, 0.0), (-0.9, 0.0), (0.0, 0.9), (0.0, -0.9), (1.4, 1.4), (-1.4, 1.4)]
                idx_s = int((align_lost_s - 2.0) // 4.5) % len(offsets)
                target_align_x = clamp(ugv_pose["x"] + offsets[idx_s][0], -14.8, 14.8)
                target_align_y = clamp(ugv_pose["y"] + offsets[idx_s][1], -14.8, 14.8)
                align_alt = 4.8

            vis_p = try_visual_ugv_fix(flight, state, target_align_x, target_align_y, max_gate=1.8, strict_spd=0.22)
            if vis_p is not None:
                align_lost_s = 0.0
                if vis_pioneer_xy is None:
                    vis_pioneer_xy = vis_p
                else:
                    vis_pioneer_xy = (0.8 * vis_pioneer_xy[0] + 0.2 * vis_p[0], 0.8 * vis_pioneer_xy[1] + 0.2 * vis_p[1])
                target_align_x, target_align_y = vis_pioneer_xy
                land_xy = vis_pioneer_xy
                align_alt = 1.55
            elif vis_pioneer_xy is None:
                if math.hypot(target_align_x - x, target_align_y - y) < 0.45 and math.hypot(state["vx"], state["vy"]) < 0.25:
                    align_lost_s += dt

            err_x = target_align_x - x
            err_y = target_align_y - y
            d_xy = math.hypot(err_x, err_y)
            spd_xy = math.hypot(state["vx"], state["vy"])
            if vis_pioneer_xy is not None and d_xy < 0.30 and spd_xy < 0.16 and abs(z - align_alt) < 0.20:
                # Overdamped integral trim (tau ~ 5s) cancels Mavic static CG hover offset without limit cycle
                align_err_ix = clamp(align_err_ix + 0.22 * err_x * dt, -0.22, 0.22)
                align_err_iy = clamp(align_err_iy + 0.22 * err_y * dt, -0.22, 0.22)

            cmd_x = target_align_x + align_err_ix
            cmd_y = target_align_y + align_err_iy
            flight.step_to(state, cmd_x, cmd_y, align_alt, target_yaw=0.0, min_xy_alt=0.0)

            if vis_pioneer_xy is not None and d_xy < 0.065 and spd_xy < 0.085 and abs(z - align_alt) < 0.14:
                stable_align_s += dt
            else:
                stable_align_s = max(0.0, stable_align_s - 0.5 * dt)

            if stable_align_s >= 0.8:
                phase = "DESCEND_LAND"
                land_xy = (target_align_x, target_align_y)
                descend_z = z
                touchdown_s = 0.0
                print(f"[UAV T={t:.2f}s] Aligned over Pioneer center at ({land_xy[0]:.2f}, {land_xy[1]:.2f}) trim=({align_err_ix:.3f},{align_err_iy:.3f}). Initiating DESCEND_LAND...", flush=True)

        elif phase == "DESCEND_LAND":
            # Gentle visual update only while high enough & steady; hold trim steady through touchdown
            if z > 1.25:
                vis_p = try_visual_ugv_fix(flight, state, land_xy[0], land_xy[1], max_gate=0.4)
                if vis_p is not None:
                    land_xy = (0.85 * land_xy[0] + 0.15 * vis_p[0], 0.85 * land_xy[1] + 0.15 * vis_p[1])

            descend_z = max(MAVIC_PIONEER_TOUCH_Z - 0.02, descend_z - 0.22 * dt)
            cmd_x = land_xy[0] + align_err_ix
            cmd_y = land_xy[1] + align_err_iy
            flight.step_to(state, cmd_x, cmd_y, descend_z, target_yaw=0.0, min_xy_alt=0.0)

            # Check touchdown on Pioneer chassis (must actually rest near MAVIC_PIONEER_TOUCH_Z)
            if z <= (MAVIC_PIONEER_TOUCH_Z + 0.04) and abs(state["vz"]) < 0.08 and math.hypot(x - land_xy[0], y - land_xy[1]) < 0.20:
                touchdown_s += dt
            elif descend_z <= MAVIC_PIONEER_TOUCH_Z and z > 0.20 and abs(state["vz"]) < 0.05 and z <= (MAVIC_PIONEER_TOUCH_Z + 0.06):
                touchdown_s += dt
            else:
                touchdown_s = max(0.0, touchdown_s - dt)

            if touchdown_s >= 0.5:
                for m in (flight.m_fl, flight.m_fr, flight.m_rl, flight.m_rr):
                    m.setVelocity(0.0)
                phase = "COMPLETED"
                completed_s = 0.0
                print(f"[UAV T={t:.2f}s] Touchdown on Pioneer chassis confirmed at ({x:.2f},{y:.2f},{z:.3f})! Cut motors -> COMPLETED", flush=True)

        elif phase == "COMPLETED":
            for m in (flight.m_fl, flight.m_fr, flight.m_rl, flight.m_rr):
                m.setVelocity(0.0)
            completed_s += dt
            if completed_s >= 1.0 and (t - last_radio_bcast_t) >= 0.5:
                radio.send({"type": "mission_done"})
                last_radio_bcast_t = t
                if not mission_complete_logged:
                    mission_complete_logged = True
                    print(
                        f"[UAV T={t:.2f}s] MISSION 4 COMPLETE! All {len(detected_tags)} tags discovered & visited, "
                        f"UGV returned to start, Mavic 2 Pro successfully landed on Pioneer 3-AT at ({x:.2f}, {y:.2f}, {z:.3f})!",
                        flush=True,
                    )

        if (t - last_log_t) >= 5.0:
            last_log_t = t
            print(
                f"[UAV T={t:.2f}s | {phase}] pos=({x:.2f},{y:.2f},{z:.2f}) "
                f"tags_found={len(detected_tags)}/{TOTAL_TAGS} ugv_status={ugv_pose.get('status')}",
                flush=True,
            )


if __name__ == "__main__":
    main()
