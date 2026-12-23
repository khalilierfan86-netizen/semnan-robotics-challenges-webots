"""Stabilized position, altitude, yaw, and camera-projection controller for DJI Mavic 2 Pro."""

import math
from typing import Optional, Tuple

import numpy as np

from .math_utils import clamp, wrap_angle


class MavicFlightController:
    """Flight and gimbal controller tuned for Webots Mavic2Pro across 4ms-32ms timesteps."""

    K_VERTICAL_THRUST = 68.5
    K_VERTICAL_OFFSET = 0.6

    def __init__(self, robot, timestep: Optional[int] = None, camera_ts: Optional[int] = 64):
        self.robot = robot
        self.ts = int(timestep if timestep is not None else robot.getBasicTimeStep())

        self.imu = robot.getDevice("inertial unit")
        self.imu.enable(self.ts)
        self.gps = robot.getDevice("gps")
        self.gps.enable(self.ts)
        self.gyro = robot.getDevice("gyro")
        self.gyro.enable(self.ts)

        self.camera = robot.getDevice("camera")
        if self.camera is not None:
            if camera_ts is not None:
                cts = max(self.ts, int(camera_ts))
                cts = ((cts + self.ts - 1) // self.ts) * self.ts
                self.camera.enable(cts)
            self.cam_w = self.camera.getWidth()
            self.cam_h = self.camera.getHeight()
            self.cam_fov = self.camera.getFov()
            self.focal_px = (self.cam_w * 0.5) / math.tan(self.cam_fov * 0.5)
        else:
            self.cam_w = self.cam_h = 0
            self.cam_fov = self.focal_px = 0.0

        self.cam_pitch_motor = robot.getDevice("camera pitch")
        self.cam_roll_motor = robot.getDevice("camera roll")
        self.cam_yaw_motor = robot.getDevice("camera yaw")
        self.cam_pitch_sensor = robot.getDevice("camera pitch sensor")
        self.cam_roll_sensor = robot.getDevice("camera roll sensor")
        self.cam_yaw_sensor = robot.getDevice("camera yaw sensor")
        for s in (self.cam_pitch_sensor, self.cam_roll_sensor, self.cam_yaw_sensor):
            if s is not None:
                s.enable(self.ts)

        self.m_fl = robot.getDevice("front left propeller")
        self.m_fr = robot.getDevice("front right propeller")
        self.m_rl = robot.getDevice("rear left propeller")
        self.m_rr = robot.getDevice("rear right propeller")
        for m in (self.m_fl, self.m_fr, self.m_rl, self.m_rr):
            m.setPosition(float("inf"))
            m.setVelocity(1.0)

        # Tune horizontal/rate parameters according to physics timestep
        if self.ts >= 20:
            self.k_roll_p = 40.0
            self.k_pitch_p = 28.0
            self.k_roll_d = 1.2
            self.k_pitch_d = 1.2
            self.max_tilt = 0.048
            self.max_slew = 4.5  # dist units / sec
            self.k_vel = 0.028
            self.a_brake = 0.17
            self.v_max_default = 2.8
        else:
            self.k_roll_p = 46.0
            self.k_pitch_p = 30.0
            self.k_roll_d = 1.0
            self.k_pitch_d = 1.0
            self.max_tilt = 0.075
            self.max_slew = 8.0
            self.k_vel = 0.045
            self.a_brake = 0.45
            self.v_max_default = 4.0

        self._prev_pos = None
        self._prev_t = None
        self._roll_dist = 0.0
        self._pitch_dist = 0.0
        self._cam_pitch_cmd = 1.5707963
        self._cam_roll_cmd = 0.0
        self._cam_yaw_cmd = 0.0

        self.set_gimbal(1.5707963, 0.0, 0.0)

    def set_gimbal(self, pitch: float = 1.5707963, roll: float = 0.0, yaw: float = 0.0) -> None:
        self._cam_pitch_cmd = clamp(pitch, -0.5, 1.7)
        self._cam_roll_cmd = clamp(roll, -0.5, 0.5)
        self._cam_yaw_cmd = clamp(yaw, -1.7, 1.7)
        if self.cam_pitch_motor:
            self.cam_pitch_motor.setPosition(self._cam_pitch_cmd)
        if self.cam_roll_motor:
            self.cam_roll_motor.setPosition(self._cam_roll_cmd)
        if self.cam_yaw_motor:
            self.cam_yaw_motor.setPosition(self._cam_yaw_cmd)

    def get_state(self) -> dict:
        t = self.robot.getTime()
        x, y, z = self.gps.getValues()
        roll, pitch, yaw = self.imu.getRollPitchYaw()
        rv, pv, yv = self.gyro.getValues()
        dt = (t - self._prev_t) if (self._prev_t is not None and t > self._prev_t) else (self.ts / 1000.0)
        if self._prev_pos is not None:
            vx_w = (x - self._prev_pos[0]) / dt
            vy_w = (y - self._prev_pos[1]) / dt
            vz_w = (z - self._prev_pos[2]) / dt
        else:
            vx_w = vy_w = vz_w = 0.0
        self._prev_pos = (x, y, z)
        self._prev_t = t
        return {
            "t": t,
            "dt": dt,
            "x": x,
            "y": y,
            "z": z,
            "roll": roll,
            "pitch": pitch,
            "yaw": yaw,
            "rv": rv,
            "pv": pv,
            "yv": yv,
            "vx": vx_w,
            "vy": vy_w,
            "vz": vz_w,
        }

    def step_to(
        self,
        state: dict,
        target_x: float,
        target_y: float,
        target_z: float,
        target_yaw: float = 0.0,
        v_max: Optional[float] = None,
        min_xy_alt: float = 2.0,
        stabilize_gimbal_down: bool = True,
    ) -> float:
        """Compute and apply motor velocities toward (target_x, target_y, target_z, target_yaw).

        Returns horizontal distance to target.
        """
        dt = state["dt"]
        x, y, z = state["x"], state["y"], state["z"]
        roll, pitch, yaw = state["roll"], state["pitch"], state["yaw"]
        rv, pv, yv = state["rv"], state["pv"], state["yv"]
        vx_w, vy_w, vz_w = state["vx"], state["vy"], state["vz"]

        ex, ey = target_x - x, target_y - y
        dist = math.hypot(ex, ey)

        if stabilize_gimbal_down:
            # Keep camera pointed straight down when hovering/cruising cleanly
            cp = clamp(1.5707963 - pitch, -0.5, 1.7)
            cr = clamp(-roll, -0.5, 0.5)
            self.set_gimbal(cp, cr, 0.0)

        if z < min_xy_alt:
            tgt_roll_dist, tgt_pitch_dist = 0.0, 0.0
        else:
            vmax = self.v_max_default if v_max is None else v_max
            v_brake = math.sqrt(2.0 * self.a_brake * dist) if dist > 0.0 else 0.0
            spd = min(vmax, 1.0 * dist, v_brake) if dist > 0.04 else 0.0
            vx_dw = (ex / dist * spd) if dist > 1e-4 else 0.0
            vy_dw = (ey / dist * spd) if dist > 1e-4 else 0.0

            c, s = math.cos(yaw), math.sin(yaw)
            vx_b = vx_w * c + vy_w * s
            vy_b = -vx_w * s + vy_w * c
            vx_db = vx_dw * c + vy_dw * s
            vy_db = -vx_dw * s + vy_dw * c

            # Verified Mavic2Pro physics signs: pitch > 0 -> +X_body; roll < 0 -> +Y_body
            pitch_des = clamp(self.k_vel * (vx_db - vx_b), -self.max_tilt, self.max_tilt)
            roll_des = clamp(-self.k_vel * (vy_db - vy_b), -self.max_tilt, self.max_tilt)
            tgt_roll_dist = -self.k_roll_p * roll_des
            tgt_pitch_dist = -self.k_pitch_p * pitch_des

        step_lim = self.max_slew * dt
        self._roll_dist += clamp(tgt_roll_dist - self._roll_dist, -step_lim, step_lim)
        self._pitch_dist += clamp(tgt_pitch_dist - self._pitch_dist, -step_lim, step_lim)

        roll_in = self.k_roll_p * clamp(roll, -0.5, 0.5) + self.k_roll_d * rv + self._roll_dist
        pitch_in = self.k_pitch_p * clamp(pitch, -0.5, 0.5) + self.k_pitch_d * pv + self._pitch_dist
        yaw_err = wrap_angle(target_yaw - yaw)
        yaw_in = clamp(1.2 * yaw_err - 0.3 * yv, -1.0, 1.0)

        alt_err = clamp(target_z - z + self.K_VERTICAL_OFFSET, -1.0, 1.0)
        vert_in = 3.2 * (alt_err ** 3) - 1.25 * vz_w

        fl = self.K_VERTICAL_THRUST + vert_in - roll_in + pitch_in - yaw_in
        fr = self.K_VERTICAL_THRUST + vert_in + roll_in + pitch_in + yaw_in
        rl = self.K_VERTICAL_THRUST + vert_in - roll_in - pitch_in + yaw_in
        rr = self.K_VERTICAL_THRUST + vert_in + roll_in - pitch_in - yaw_in

        self.m_fl.setVelocity(clamp(fl, 0.0, 576.0))
        self.m_fr.setVelocity(-clamp(fr, 0.0, 576.0))
        self.m_rl.setVelocity(-clamp(rl, 0.0, 576.0))
        self.m_rr.setVelocity(clamp(rr, 0.0, 576.0))
        return dist

    def get_bgr_image(self) -> Optional[np.ndarray]:
        if self.camera is None:
            return None
        raw = self.camera.getImage()
        if raw is None:
            return None
        arr = np.frombuffer(raw, np.uint8).reshape((self.cam_h, self.cam_w, 4))[:, :, :3]
        return arr.copy()

    def pixel_to_ground(
        self, u: float, v: float, state: dict, ground_z: float = 0.0
    ) -> Optional[Tuple[float, float]]:
        """Project image pixel (u, v) to world (x, y) on horizontal plane z = ground_z."""
        if self.camera is None or self.focal_px <= 1e-6:
            return None
        cx = (self.cam_w - 1) * 0.5
        cy = (self.cam_h - 1) * 0.5
        # Camera frame before gimbal rotation: +X optical forward, +Y left, +Z up
        ray_cam = np.array([1.0, -(u - cx) / self.focal_px, -(v - cy) / self.focal_px], dtype=float)

        cp = self.cam_pitch_sensor.getValue() if self.cam_pitch_sensor else self._cam_pitch_cmd
        cr = self.cam_roll_sensor.getValue() if self.cam_roll_sensor else self._cam_roll_cmd
        cyaw = self.cam_yaw_sensor.getValue() if self.cam_yaw_sensor else self._cam_yaw_cmd

        def rx(a):
            ca, sa = math.cos(a), math.sin(a)
            return np.array([[1, 0, 0], [0, ca, -sa], [0, sa, ca]], dtype=float)

        def ry(a):
            ca, sa = math.cos(a), math.sin(a)
            return np.array([[ca, 0, sa], [0, 1, 0], [-sa, 0, ca]], dtype=float)

        def rz(a):
            ca, sa = math.cos(a), math.sin(a)
            return np.array([[ca, -sa, 0], [sa, ca, 0], [0, 0, 1]], dtype=float)

        # In Mavic2Pro.proto: Yaw -> Pitch -> Roll joint chain on body
        r_body_cam = rz(cyaw) @ ry(cp) @ rx(cr)
        r_world_body = rz(state["yaw"]) @ ry(state["pitch"]) @ rx(state["roll"])
        ray_w = r_world_body @ (r_body_cam @ ray_cam)

        if ray_w[2] >= -1e-3:
            return None
        dz = ground_z - state["z"]
        scale = dz / ray_w[2]
        if scale <= 0.0 or scale > 100.0:
            return None
        return (state["x"] + scale * ray_w[0], state["y"] + scale * ray_w[1])
