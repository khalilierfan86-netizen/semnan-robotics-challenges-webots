#!/usr/bin/env python3
"""Bitcraze Crazyflie Mission 2 Controller for Cyberbotics Webots.

Competition:
  اولین دوره مسابقه ملی طراحی کنترل‌کننده ربات (دانشگاه سمنان - Webots 2025)
  Mission 2 (محیط ناوبری پهپاد - SUCH2.wbt)

Specification:
  "پرواز پهپاد از روی یک جعبه، حرکت به چهار مختصات تعیین‌شده، توقف ۳ ثانیه‌ای در هر مختصات
   و حرکت به سمت محل نهایی."

Flight Sequence:
  1) TAKEOFF: Climb vertically from Start_box (-8, 8, 0.615) to cruise altitude (1.2m).
  2) NAV_TARGET_1: Fly to Target 1 (-6.0, 4.0, 1.2) [Red].
  3) HOVER_TARGET_1: Maintain stable position for at least 3.0 seconds.
  4) NAV_TARGET_2: Fly to Target 2 (8.0, 8.0, 1.2) [Green].
  5) HOVER_TARGET_2: Maintain stable position for at least 3.0 seconds.
  6) NAV_TARGET_3: Fly to Target 3 (2.0, -1.0, 1.2) [Blue].
  7) HOVER_TARGET_3: Maintain stable position for at least 3.0 seconds.
  8) NAV_TARGET_4: Fly to Target 4 (-8.0, -7.0, 1.2) [Yellow].
  9) HOVER_TARGET_4: Maintain stable position for at least 3.0 seconds.
  10) NAV_FINISH: Fly to Finish_Box (8.0, -8.0, 1.2).
  11) LAND: Smoothly descend to Finish_Box surface (0.615m) and cut motors.
  12) COMPLETED: Hold stationary and signal successful mission completion.
"""

from __future__ import annotations

import math
import sys
from enum import Enum, auto
from typing import List, Optional, Tuple

import numpy as np

try:
    from controller import Robot, GPS, Gyro, InertialUnit, Motor
    WEBOTS_AVAILABLE = True
except ImportError:
    WEBOTS_AVAILABLE = False


# =============================================================================
# Flight Controller Parameters & Waypoints
# =============================================================================
CRUISE_ALTITUDE = 1.20      # Flight altitude in metres
HOVER_DURATION_SEC = 3.00   # 3-second mandatory hover at each waypoint
WAYPOINT_TOLERANCE_M = 0.20 # Arrival position tolerance radius

TARGET_WAYPOINTS = [
    {"name": "Target_1 (Red)",    "pos": (-6.0,  4.0, CRUISE_ALTITUDE)},
    {"name": "Target_2 (Green)",  "pos": ( 8.0,  8.0, CRUISE_ALTITUDE)},
    {"name": "Target_3 (Blue)",   "pos": ( 2.0, -1.0, CRUISE_ALTITUDE)},
    {"name": "Target_4 (Yellow)", "pos": (-8.0, -7.0, CRUISE_ALTITUDE)},
]

FINISH_BOX_POS = (8.0, -8.0, 0.615)
FINISH_APPROACH_POS = (8.0, -8.0, CRUISE_ALTITUDE)


class FlightState(Enum):
    INIT = auto()
    TAKEOFF = auto()
    NAVIGATING_TO_WAYPOINT = auto()
    HOVERING_AT_WAYPOINT = auto()
    NAVIGATING_TO_FINISH = auto()
    LANDING = auto()
    COMPLETED = auto()
    ERROR = auto()


class CrazyfliePID:
    """PID velocity and fixed-height attitude controller for Crazyflie."""

    def __init__(self):
        self.past_vx_error = 0.0
        self.past_vy_error = 0.0
        self.past_alt_error = 0.0
        self.past_pitch_error = 0.0
        self.past_roll_error = 0.0
        self.altitude_integrator = 0.0

        # Tuned gains for smooth, stable transit in Webots R2025a
        self.gains = {
            "kp_att_y": 1.2,
            "kd_att_y": 0.5,
            "kp_att_rp": 0.55,
            "kd_att_rp": 0.12,
            "kp_vel_xy": 2.2,
            "kd_vel_xy": 0.55,
            "kp_z": 12.0,
            "ki_z": 6.0,
            "kd_z": 6.0,
        }

    def compute(
        self,
        dt: float,
        desired_vx: float,
        desired_vy: float,
        desired_yaw_rate: float,
        desired_alt: float,
        roll: float,
        pitch: float,
        yaw_rate: float,
        altitude: float,
        actual_vx: float,
        actual_vy: float,
    ) -> List[float]:
        # Velocity -> Desired pitch and roll
        vx_error = desired_vx - actual_vx
        vx_deriv = (vx_error - self.past_vx_error) / dt if dt > 0 else 0.0
        vy_error = desired_vy - actual_vy
        vy_deriv = (vy_error - self.past_vy_error) / dt if dt > 0 else 0.0

        desired_pitch = self.gains["kp_vel_xy"] * np.clip(vx_error, -1.0, 1.0) + self.gains["kd_vel_xy"] * vx_deriv
        desired_roll = -self.gains["kp_vel_xy"] * np.clip(vy_error, -1.0, 1.0) - self.gains["kd_vel_xy"] * vy_deriv
        self.past_vx_error = vx_error
        self.past_vy_error = vy_error

        # Altitude PID
        alt_error = desired_alt - altitude
        alt_deriv = (alt_error - self.past_alt_error) / dt if dt > 0 else 0.0
        self.altitude_integrator += alt_error * dt
        self.altitude_integrator = float(np.clip(self.altitude_integrator, -2.0, 2.0))

        alt_cmd = (
            self.gains["kp_z"] * alt_error
            + self.gains["kd_z"] * alt_deriv
            + self.gains["ki_z"] * self.altitude_integrator
            + 48.0  # Base hover feedforward
        )
        self.past_alt_error = alt_error

        # Attitude PID
        pitch_error = desired_pitch - pitch
        pitch_deriv = (pitch_error - self.past_pitch_error) / dt if dt > 0 else 0.0
        roll_error = desired_roll - roll
        roll_deriv = (roll_error - self.past_roll_error) / dt if dt > 0 else 0.0
        yaw_rate_error = desired_yaw_rate - yaw_rate

        roll_cmd = self.gains["kp_att_rp"] * np.clip(roll_error, -1.0, 1.0) + self.gains["kd_att_rp"] * roll_deriv
        pitch_cmd = -self.gains["kp_att_rp"] * np.clip(pitch_error, -1.0, 1.0) - self.gains["kd_att_rp"] * pitch_deriv
        yaw_cmd = self.gains["kp_att_y"] * np.clip(yaw_rate_error, -1.0, 1.0)

        self.past_pitch_error = pitch_error
        self.past_roll_error = roll_error

        # Motor mixing (Crazyflie standard layout)
        m1 = alt_cmd - roll_cmd + pitch_cmd + yaw_cmd
        m2 = alt_cmd - roll_cmd - pitch_cmd - yaw_cmd
        m3 = alt_cmd + roll_cmd - pitch_cmd + yaw_cmd
        m4 = alt_cmd + roll_cmd + pitch_cmd - yaw_cmd

        return [
            float(np.clip(m1, 0.0, 600.0)),
            float(np.clip(m2, 0.0, 600.0)),
            float(np.clip(m3, 0.0, 600.0)),
            float(np.clip(m4, 0.0, 600.0)),
        ]


def main():
    if not WEBOTS_AVAILABLE:
        print("[ERROR] Webots controller module not available.")
        return

    robot = Robot()
    timestep = int(robot.getBasicTimeStep())
    dt = timestep / 1000.0

    # Motors
    m1 = robot.getDevice("m1_motor")
    m2 = robot.getDevice("m2_motor")
    m3 = robot.getDevice("m3_motor")
    m4 = robot.getDevice("m4_motor")

    for motor, vel in [(m1, -1), (m2, 1), (m3, -1), (m4, 1)]:
        motor.setPosition(float("inf"))
        motor.setVelocity(vel)

    # Sensors
    imu: InertialUnit = robot.getDevice("inertial_unit")
    imu.enable(timestep)
    gps: GPS = robot.getDevice("gps")
    gps.enable(timestep)
    gyro: Gyro = robot.getDevice("gyro")
    gyro.enable(timestep)

    pid = CrazyfliePID()

    # Wait for sensor stabilization
    for _ in range(10):
        robot.step(timestep)

    state = FlightState.TAKEOFF
    current_wp_idx = 0
    hover_start_time: Optional[float] = None
    target_pos = TARGET_WAYPOINTS[0]["pos"]

    past_x, past_y = gps.getValues()[0], gps.getValues()[1]
    last_log_time = robot.getTime()

    print("\n" + "=" * 70)
    print("  [CRAZYFLIE-MISSION-2] Autonomous Drone Navigation Controller — ACTIVE")
    print("=" * 70)
    print(f"  Target Waypoints: {len(TARGET_WAYPOINTS)}")
    for i, wp in enumerate(TARGET_WAYPOINTS, start=1):
        print(f"    {i}. {wp['name']}: pos={wp['pos'][:2]}, hover={HOVER_DURATION_SEC}s")
    print(f"  Final Landing: Finish_Box at {FINISH_BOX_POS[:2]}")
    print("=" * 70 + "\n")

    while robot.step(timestep) != -1:
        current_time = robot.getTime()

        # Read sensors
        gps_vals = gps.getValues()
        curr_x, curr_y, curr_z = gps_vals[0], gps_vals[1], gps_vals[2]

        rpy = imu.getRollPitchYaw()
        roll, pitch, yaw = rpy[0], rpy[1], rpy[2]

        ang_vel = gyro.getValues()
        yaw_rate = ang_vel[2]

        # Calculate actual velocities in world frame, then rotate to body frame
        vx_world = (curr_x - past_x) / dt if dt > 0 else 0.0
        vy_world = (curr_y - past_y) / dt if dt > 0 else 0.0
        past_x, past_y = curr_x, curr_y

        actual_vx =  vx_world * math.cos(yaw) + vy_world * math.sin(yaw)
        actual_vy = -vx_world * math.sin(yaw) + vy_world * math.cos(yaw)

        desired_vx = 0.0
        desired_vy = 0.0
        desired_yaw_rate = 0.0
        desired_alt = CRUISE_ALTITUDE

        # State Machine
        if state == FlightState.TAKEOFF:
            desired_alt = CRUISE_ALTITUDE
            if abs(curr_z - CRUISE_ALTITUDE) < 0.10:
                print(f"[T={current_time:6.2f}s] Takeoff complete at Z={curr_z:.2f}m. Navigating to {TARGET_WAYPOINTS[0]['name']}.")
                state = FlightState.NAVIGATING_TO_WAYPOINT
                current_wp_idx = 0
                target_pos = TARGET_WAYPOINTS[0]["pos"]

        elif state == FlightState.NAVIGATING_TO_WAYPOINT:
            desired_alt = target_pos[2]
            dx_w = target_pos[0] - curr_x
            dy_w = target_pos[1] - curr_y
            dist_xy = math.hypot(dx_w, dy_w)

            # Convert position error to body coordinates
            err_xb =  dx_w * math.cos(yaw) + dy_w * math.sin(yaw)
            err_yb = -dx_w * math.sin(yaw) + dy_w * math.cos(yaw)

            # Proportional speed guidance with smooth saturation
            kp_nav = 0.85
            max_vel = 0.70
            desired_vx = float(np.clip(kp_nav * err_xb, -max_vel, max_vel))
            desired_vy = float(np.clip(kp_nav * err_yb, -max_vel, max_vel))

            if dist_xy < WAYPOINT_TOLERANCE_M and abs(curr_z - target_pos[2]) < 0.15:
                wp_name = TARGET_WAYPOINTS[current_wp_idx]["name"]
                print(f"[T={current_time:6.2f}s] Reached {wp_name} (pos={curr_x:.2f}, {curr_y:.2f}). Starting {HOVER_DURATION_SEC}s hover.")
                state = FlightState.HOVERING_AT_WAYPOINT
                hover_start_time = current_time

        elif state == FlightState.HOVERING_AT_WAYPOINT:
            desired_alt = target_pos[2]
            dx_w = target_pos[0] - curr_x
            dy_w = target_pos[1] - curr_y
            err_xb =  dx_w * math.cos(yaw) + dy_w * math.sin(yaw)
            err_yb = -dx_w * math.sin(yaw) + dy_w * math.cos(yaw)

            # Tight station-keeping during hover
            desired_vx = float(np.clip(1.2 * err_xb, -0.25, 0.25))
            desired_vy = float(np.clip(1.2 * err_yb, -0.25, 0.25))

            elapsed = current_time - (hover_start_time or current_time)
            if elapsed >= HOVER_DURATION_SEC:
                wp_name = TARGET_WAYPOINTS[current_wp_idx]["name"]
                print(f"[T={current_time:6.2f}s] Hover complete at {wp_name} ({elapsed:.1f}s).")
                current_wp_idx += 1
                if current_wp_idx < len(TARGET_WAYPOINTS):
                    target_pos = TARGET_WAYPOINTS[current_wp_idx]["pos"]
                    state = FlightState.NAVIGATING_TO_WAYPOINT
                    print(f"  --> Proceeding to next: {TARGET_WAYPOINTS[current_wp_idx]['name']} at {target_pos[:2]}")
                else:
                    state = FlightState.NAVIGATING_TO_FINISH
                    target_pos = FINISH_APPROACH_POS
                    print(f"  --> All 4 targets verified! Navigating to Finish_Box approach at {target_pos[:2]}")

        elif state == FlightState.NAVIGATING_TO_FINISH:
            desired_alt = target_pos[2]
            dx_w = target_pos[0] - curr_x
            dy_w = target_pos[1] - curr_y
            dist_xy = math.hypot(dx_w, dy_w)

            err_xb =  dx_w * math.cos(yaw) + dy_w * math.sin(yaw)
            err_yb = -dx_w * math.sin(yaw) + dy_w * math.cos(yaw)

            kp_nav = 0.85
            max_vel = 0.70
            desired_vx = float(np.clip(kp_nav * err_xb, -max_vel, max_vel))
            desired_vy = float(np.clip(kp_nav * err_yb, -max_vel, max_vel))

            if dist_xy < 0.12 and abs(curr_z - target_pos[2]) < 0.15:
                print(f"[T={current_time:6.2f}s] Positioned over Finish_Box. Commencing landing descent.")
                state = FlightState.LANDING

        elif state == FlightState.LANDING:
            # Controlled descent
            dx_w = FINISH_BOX_POS[0] - curr_x
            dy_w = FINISH_BOX_POS[1] - curr_y
            err_xb =  dx_w * math.cos(yaw) + dy_w * math.sin(yaw)
            err_yb = -dx_w * math.sin(yaw) + dy_w * math.cos(yaw)

            desired_vx = float(np.clip(1.0 * err_xb, -0.15, 0.15))
            desired_vy = float(np.clip(1.0 * err_yb, -0.15, 0.15))

            # Desired altitude slowly ramps down to box surface
            desired_alt = max(FINISH_BOX_POS[2], curr_z - 0.20 * dt)

            if curr_z <= FINISH_BOX_POS[2] + 0.05:
                # Touchdown on Finish_Box
                m1.setVelocity(0.0)
                m2.setVelocity(0.0)
                m3.setVelocity(0.0)
                m4.setVelocity(0.0)
                state = FlightState.COMPLETED
                print("\n" + "=" * 70)
                print(f"  MISSION 2 SUCCESSFULLY COMPLETED AT T={current_time:6.2f}s!")
                print(f"  Touchdown on Finish_Box: Pos=({curr_x:.3f}, {curr_y:.3f}, {curr_z:.3f})")
                print("=" * 70 + "\n")
                continue

        elif state == FlightState.COMPLETED:
            m1.setVelocity(0.0)
            m2.setVelocity(0.0)
            m3.setVelocity(0.0)
            m4.setVelocity(0.0)
            continue

        # Compute motor velocities via PID
        motor_speeds = pid.compute(
            dt,
            desired_vx,
            desired_vy,
            desired_yaw_rate,
            desired_alt,
            roll,
            pitch,
            yaw_rate,
            curr_z,
            actual_vx,
            actual_vy,
        )

        m1.setVelocity(-motor_speeds[0])
        m2.setVelocity( motor_speeds[1])
        m3.setVelocity(-motor_speeds[2])
        m4.setVelocity( motor_speeds[3])

        # Periodic logging every 2.0s
        if current_time - last_log_time >= 2.0:
            last_log_time = current_time
            print(
                f"  [DRONE T={current_time:5.1f}s] State={state.name:22s} | "
                f"Pos=({curr_x:5.2f}, {curr_y:5.2f}, {curr_z:4.2f}m) | "
                f"Tgt=({target_pos[0]:5.2f}, {target_pos[1]:5.2f}) | "
                f"Cmd=(vx={desired_vx:4.2f}, vy={desired_vy:4.2f})"
            )


if __name__ == "__main__":
    main()
