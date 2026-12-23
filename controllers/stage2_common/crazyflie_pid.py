"""Velocity & fixed-height attitude PID controller for Bitcraze Crazyflie."""
from __future__ import annotations

from typing import Dict, List, Optional
import numpy as np


class CrazyfliePID:
    """Cascaded velocity -> attitude + altitude PID for Crazyflie in Webots R2025a."""

    def __init__(self, gains: Optional[Dict[str, float]] = None):
        self.past_vx_error = 0.0
        self.past_vy_error = 0.0
        self.past_alt_error = 0.0
        self.past_pitch_error = 0.0
        self.past_roll_error = 0.0
        self.altitude_integrator = 0.0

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
        if gains:
            self.gains.update(gains)

    def reset(self) -> None:
        self.past_vx_error = 0.0
        self.past_vy_error = 0.0
        self.past_alt_error = 0.0
        self.past_pitch_error = 0.0
        self.past_roll_error = 0.0
        self.altitude_integrator = 0.0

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
        vx_error = desired_vx - actual_vx
        vx_deriv = (vx_error - self.past_vx_error) / dt if dt > 1e-6 else 0.0
        vy_error = desired_vy - actual_vy
        vy_deriv = (vy_error - self.past_vy_error) / dt if dt > 1e-6 else 0.0

        desired_pitch = (
            self.gains["kp_vel_xy"] * float(np.clip(vx_error, -1.0, 1.0))
            + self.gains["kd_vel_xy"] * vx_deriv
        )
        desired_roll = (
            -self.gains["kp_vel_xy"] * float(np.clip(vy_error, -1.0, 1.0))
            - self.gains["kd_vel_xy"] * vy_deriv
        )
        self.past_vx_error = vx_error
        self.past_vy_error = vy_error

        alt_error = desired_alt - altitude
        alt_deriv = (alt_error - self.past_alt_error) / dt if dt > 1e-6 else 0.0
        self.altitude_integrator = float(np.clip(self.altitude_integrator + alt_error * dt, -2.0, 2.0))
        alt_cmd = (
            self.gains["kp_z"] * alt_error
            + self.gains["kd_z"] * alt_deriv
            + self.gains["ki_z"] * self.altitude_integrator
            + 48.0
        )
        self.past_alt_error = alt_error

        pitch_error = desired_pitch - pitch
        pitch_deriv = (pitch_error - self.past_pitch_error) / dt if dt > 1e-6 else 0.0
        roll_error = desired_roll - roll
        roll_deriv = (roll_error - self.past_roll_error) / dt if dt > 1e-6 else 0.0
        yaw_rate_error = desired_yaw_rate - yaw_rate

        roll_cmd = self.gains["kp_att_rp"] * float(np.clip(roll_error, -1.0, 1.0)) + self.gains["kd_att_rp"] * roll_deriv
        pitch_cmd = -self.gains["kp_att_rp"] * float(np.clip(pitch_error, -1.0, 1.0)) - self.gains["kd_att_rp"] * pitch_deriv
        yaw_cmd = self.gains["kp_att_y"] * float(np.clip(yaw_rate_error, -1.0, 1.0))

        self.past_pitch_error = pitch_error
        self.past_roll_error = roll_error

        m1 = float(np.clip(alt_cmd - roll_cmd + pitch_cmd + yaw_cmd, 0.0, 600.0))
        m2 = float(np.clip(alt_cmd - roll_cmd - pitch_cmd - yaw_cmd, 0.0, 600.0))
        m3 = float(np.clip(alt_cmd + roll_cmd - pitch_cmd + yaw_cmd, 0.0, 600.0))
        m4 = float(np.clip(alt_cmd + roll_cmd + pitch_cmd - yaw_cmd, 0.0, 600.0))
        return [m1, m2, m3, m4]
