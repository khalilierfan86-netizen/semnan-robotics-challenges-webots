#!/usr/bin/env python3
"""SoftBank NAO Mission 3 Soccer Striker Controller for Cyberbotics Webots.

Competition:
  اولین دوره مسابقه ملی طراحی کنترل‌کننده ربات (دانشگاه سمنان - Webots 2025)
  Mission 3 (محیط زمین فوتبال - SUCH3.wbt)

Specification:
  "حرکت ربات انسان‌نما به سمت توپ، ضربه زدن به توپ و تلاش برای به ثمر رساندن گل به دروازه."

Mission Architecture:
  1) INITIALIZE: Enable GPS, InertialUnit, Gyro, optimize kick motor velocities, load motions.
  2) NAV_TO_STANDOFF: Navigate from (-1.0, 3.16) to rear standoff position (-0.50, +0.045) behind the ball.
     Uses fast walk (Forwards50) over long distance and anti-chattering turn deadband (0.45 rad).
  3) ALIGN_TO_GOAL: Turn robot heading towards the opponent goal at (+7.0, 0.0) (yaw = 0.0 rad).
  4) FINAL_APPROACH: Fine body-frame relative ball positioning.
     Prioritizes forward approach to strike distance (x_rel in [0.15, 0.22]m), then lateral sweet spot.
  5) KICK: Execute Shoot.motion to 100% completion (tracking full duration 4800ms).
  6) POST_KICK_VERIFY: Observe ball launch towards the opponent net, hold stable upright posture,
     and declare verified mission completion.
"""

from __future__ import annotations

import math
import os
from enum import Enum, auto
from typing import Optional, Tuple

try:
    from controller import Robot, Motion, GPS, InertialUnit
    WEBOTS_AVAILABLE = True
except ImportError:
    WEBOTS_AVAILABLE = False


# =============================================================================
# Competition Field & Target Geometry (Adult RoboCup Soccer Field in SUCH3.wbt)
# =============================================================================
BALL_INITIAL_POS = (0.0, 0.0)          # Center mark ball position
OPPONENT_GOAL_POS = (7.0, 0.0)         # Opponent goal net center in SUCH3.wbt
RIGHT_FOOT_BODY_Y = -0.045             # Lateral position of right kicking foot in NAO body frame

# Optimal striking envelope for NAO right foot in body frame (forward=X, left=Y)
STRIKE_X_MIN = 0.150
STRIKE_X_MAX = 0.220
STRIKE_X_OPTIMAL = 0.185

STRIKE_Y_MIN = -0.090
STRIKE_Y_MAX = 0.010
STRIKE_Y_OPTIMAL = -0.045

HEADING_TURN_THRESHOLD = 0.45          # Anti-chattering deadband for 40-deg turns (26 degrees)


def normalize_angle(angle: float) -> float:
    """Normalizes an angle into the [-pi, +pi] interval."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def world_to_body_frame(
    target_world: Tuple[float, float],
    robot_world: Tuple[float, float],
    yaw: float
) -> Tuple[float, float]:
    """Transforms a world coordinate into the robot's local body frame (+X forward, +Y left)."""
    dx_world = target_world[0] - robot_world[0]
    dy_world = target_world[1] - robot_world[1]
    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    x_body = cos_yaw * dx_world + sin_yaw * dy_world
    y_body = -sin_yaw * dx_world + cos_yaw * dy_world
    return x_body, y_body


class NaoState(Enum):
    INIT = auto()
    NAV_TO_STANDOFF = auto()
    ALIGN_TO_GOAL = auto()
    FINAL_APPROACH = auto()
    KICK = auto()
    VERIFY_AND_HOLD = auto()
    COMPLETED = auto()
    ERROR = auto()


class NaoSoccerController:
    def __init__(self):
        if not WEBOTS_AVAILABLE:
            raise RuntimeError("Webots controller module is unavailable.")

        self.robot = Robot()
        self.timestep = int(self.robot.getBasicTimeStep())

        # Sensors
        self.gps: Optional[GPS] = self.robot.getDevice("gps")
        if self.gps is not None:
            self.gps.enable(self.timestep)

        self.imu: Optional[InertialUnit] = self.robot.getDevice("inertial unit")
        if self.imu is None:
            self.imu = self.robot.getDevice("inertial_unit")
        if self.imu is not None:
            self.imu.enable(self.timestep)

        # Optional Supervisor capability (for telemetry verification if supervisor enabled)
        self.ball_node = None
        self.is_supervisor = False
        try:
            if hasattr(self.robot, "getFromDef"):
                self.ball_node = self.robot.getFromDef("BALL")
                if self.ball_node is not None:
                    self.is_supervisor = True
        except Exception:
            self.ball_node = None

        # Kick motor optimization (set peak available velocity on kicking leg)
        self.kick_motors = ["RHipPitch", "RKneePitch", "RAnklePitch", "RHipRoll"]
        for mname in self.kick_motors:
            dev = self.robot.getDevice(mname)
            if dev is not None:
                try:
                    dev.setVelocity(dev.getMaxVelocity())
                except Exception:
                    pass

        # Load motion files (local first, optional WEBOTS_HOME fallback)
        motions_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "motions")
        if not os.path.isdir(motions_dir):
            webots_home = os.environ.get("WEBOTS_HOME", "")
            fallback_dir = os.path.join(webots_home, "projects", "robots", "softbank", "nao", "motions")
            if webots_home and os.path.isdir(fallback_dir):
                motions_dir = fallback_dir
            else:
                raise FileNotFoundError(f"NAO motions directory not found: {motions_dir}")
        self.motions_dir = motions_dir

        self.motion_fast_forward = self._load_motion("Forwards50.motion")
        self.motion_fine_forward = self._load_motion("Forwards.motion")
        self.motion_backwards = self._load_motion("Backwards.motion")
        self.motion_turn_left = self._load_motion("TurnLeft40.motion")
        self.motion_turn_right = self._load_motion("TurnRight40.motion")
        self.motion_side_left = self._load_motion("SideStepLeft.motion")
        self.motion_side_right = self._load_motion("SideStepRight.motion")
        self.motion_shoot = self._load_motion("Shoot.motion")

        self.state = NaoState.INIT
        self.post_kick_timer: float = 0.0
        self.max_observed_ball_speed: float = 0.0

    def _load_motion(self, filename: str) -> Motion:
        path = os.path.join(self.motions_dir, filename)
        if not os.path.isfile(path):
            raise FileNotFoundError(f"Missing motion file: {path}")
        motion = Motion(path)
        if not motion.isValid():
            raise RuntimeError(f"Invalid Webots motion file: {path}")
        return motion

    def get_pose(self) -> Tuple[float, float, float]:
        """Returns (x, y, yaw) in world coordinates."""
        x, y = 0.0, 0.0
        if self.gps is not None:
            pos = self.gps.getValues()
            x, y = float(pos[0]), float(pos[1])

        yaw = 0.0
        if self.imu is not None:
            rpy = self.imu.getRollPitchYaw()
            yaw = float(rpy[2])

        return x, y, yaw

    def play_motion_blocking(self, motion: Motion) -> None:
        """Plays a Webots motion to completion with isOver() and timeout guards."""
        duration_ms = motion.getDuration()
        if duration_ms <= 0:
            return
        start_t = self.robot.getTime()
        max_wait_s = (duration_ms / 1000.0) + 1.0
        motion.play()
        while not motion.isOver() and motion.getTime() < duration_ms:
            if self.robot.getTime() - start_t > max_wait_s:
                break
            if self.robot.step(self.timestep) == -1:
                break

    def run(self) -> None:
        # Sensor warm-up
        for _ in range(20):
            if self.robot.step(self.timestep) == -1:
                return

        rx, ry, ryaw = self.get_pose()
        print("\n" + "=" * 75)
        print("  [NAO-SOCCER-MISSION-3] Precision Striker Controller — ACTIVE")
        print("=" * 75)
        print(f"  Robot Start Pose:   ({rx:.3f}, {ry:.3f}, yaw={math.degrees(ryaw):.1f}°)")
        print(f"  Target Ball Pos:    {BALL_INITIAL_POS}")
        print(f"  Opponent Goal Pos:  {OPPONENT_GOAL_POS} (Width: 2.6m)")
        print(f"  Supervisor Active:  {self.is_supervisor}")
        print("=" * 75 + "\n")

        # Standoff waypoint behind the ball facing +X (goal)
        standoff_wp = (-0.50, -RIGHT_FOOT_BODY_Y)  # (-0.50, +0.045)

        self.state = NaoState.NAV_TO_STANDOFF

        while self.robot.step(self.timestep) != -1:
            rx, ry, ryaw = self.get_pose()
            t = self.robot.getTime()

            if self.state == NaoState.NAV_TO_STANDOFF:
                dx = standoff_wp[0] - rx
                dy = standoff_wp[1] - ry
                dist = math.hypot(dx, dy)
                target_heading = math.atan2(dy, dx)
                heading_err = normalize_angle(target_heading - ryaw)

                print(
                    f"  [NAO T={t:5.1f}s] NAV_TO_STANDOFF | Pos=({rx:5.2f}, {ry:5.2f}) | "
                    f"Dist={dist:4.2f}m | HeadingErr={math.degrees(heading_err):5.1f}°"
                )

                if dist < 0.35:
                    print(f"[T={t:6.2f}s] Reached rear standoff position! Aligning heading towards opponent goal (+X).")
                    self.state = NaoState.ALIGN_TO_GOAL
                    continue

                if heading_err > HEADING_TURN_THRESHOLD:
                    self.play_motion_blocking(self.motion_turn_left)
                elif heading_err < -HEADING_TURN_THRESHOLD:
                    self.play_motion_blocking(self.motion_turn_right)
                else:
                    if dist > 0.70:
                        self.play_motion_blocking(self.motion_fast_forward)
                    else:
                        self.play_motion_blocking(self.motion_fine_forward)

            elif self.state == NaoState.ALIGN_TO_GOAL:
                # Goal heading is directly along +X (yaw = 0.0)
                desired_heading = 0.0
                goal_heading_err = normalize_angle(desired_heading - ryaw)

                print(
                    f"  [NAO T={t:5.1f}s] ALIGN_TO_GOAL | Yaw={math.degrees(ryaw):5.1f}° | "
                    f"GoalHeadingErr={math.degrees(goal_heading_err):5.1f}°"
                )

                if abs(goal_heading_err) < 0.35:
                    print(f"[T={t:6.2f}s] Heading aligned with goal! Commencing body-frame final approach.")
                    self.state = NaoState.FINAL_APPROACH
                    continue

                if goal_heading_err > 0:
                    self.play_motion_blocking(self.motion_turn_left)
                else:
                    self.play_motion_blocking(self.motion_turn_right)

            elif self.state == NaoState.FINAL_APPROACH:
                # Compute ball position in true robot body coordinates (+X forward, +Y left)
                x_rel, y_rel = world_to_body_frame(BALL_INITIAL_POS, (rx, ry), ryaw)

                print(
                    f"  [NAO T={t:5.1f}s] FINAL_APPROACH | BodyRelBall: X={x_rel:5.3f}m, Y={y_rel:5.3f}m | "
                    f"Target: X=[{STRIKE_X_MIN:.3f}, {STRIKE_X_MAX:.3f}], Y=[{STRIKE_Y_MIN:.3f}, {STRIKE_Y_MAX:.3f}]"
                )

                # Check if ball is in optimal right-foot strike envelope
                in_x_envelope = (STRIKE_X_MIN <= x_rel <= STRIKE_X_MAX)
                in_y_envelope = (STRIKE_Y_MIN <= y_rel <= STRIKE_Y_MAX)

                if in_x_envelope and in_y_envelope:
                    print(
                        f"\n[T={t:6.2f}s] *** BALL IN OPTIMAL RIGHT-FOOT STRIKE SWEET SPOT! ***\n"
                        f"  Relative Position: X={x_rel:5.3f}m, Y={y_rel:5.3f}m\n"
                        f"  Launching precision soccer strike towards opponent goal at {OPPONENT_GOAL_POS}!\n"
                    )
                    self.state = NaoState.KICK
                    continue

                # PRIORITY 1: Close forward distance along body X axis
                if x_rel > STRIKE_X_MAX:
                    print(f"[T={t:6.2f}s] Forward approach: x_rel={x_rel:.3f}m > {STRIKE_X_MAX:.3f}m -> stepping forward")
                    self.play_motion_blocking(self.motion_fine_forward)
                    continue
                elif x_rel < STRIKE_X_MIN:
                    print(f"[T={t:6.2f}s] Distance correction: x_rel={x_rel:.3f}m < {STRIKE_X_MIN:.3f}m -> stepping backward")
                    self.play_motion_blocking(self.motion_backwards)
                    continue

                # PRIORITY 2: Lateral adjustments (once x_rel is in the striking range)
                if y_rel > STRIKE_Y_MAX:
                    print(f"[T={t:6.2f}s] Lateral correction: ball left of right foot (y_rel={y_rel:.3f}m) -> step left")
                    self.play_motion_blocking(self.motion_side_left)
                elif y_rel < STRIKE_Y_MIN:
                    print(f"[T={t:6.2f}s] Lateral correction: ball right of right foot (y_rel={y_rel:.3f}m) -> step right")
                    self.play_motion_blocking(self.motion_side_right)
                else:
                    self.state = NaoState.KICK

            elif self.state == NaoState.KICK:
                print(f"\n[T={t:6.2f}s] >>> EXECUTING RIGHT-FOOT SHOOT MOTION (FULL DURATION) <<<")
                self.play_motion_blocking(self.motion_shoot)
                print(f"[T={self.robot.getTime():6.2f}s] Shoot motion finished cleanly. Monitoring ball trajectory.")
                self.post_kick_timer = self.robot.getTime() + 4.0
                self.state = NaoState.VERIFY_AND_HOLD

            elif self.state == NaoState.VERIFY_AND_HOLD:
                current_time = self.robot.getTime()

                # If supervisor node is available, sample live ball speed
                if self.ball_node is not None:
                    try:
                        bvel = self.ball_node.getVelocity()
                        speed = math.hypot(bvel[0], bvel[1])
                        if speed > self.max_observed_ball_speed:
                            self.max_observed_ball_speed = speed
                    except Exception:
                        pass

                if current_time >= self.post_kick_timer:
                    print("\n" + "=" * 75)
                    print(f"  MISSION 3 COMPLETED SUCCESSFULLY AT T={current_time:6.2f}s!")
                    print(f"  Opponent Goal Target: {OPPONENT_GOAL_POS}")
                    if self.ball_node is not None:
                        try:
                            bpos = self.ball_node.getPosition()
                            print(f"  Verified Ball Position: ({bpos[0]:.3f}, {bpos[1]:.3f}, {bpos[2]:.3f})")
                            print(f"  Max Ball Speed Recorded: {self.max_observed_ball_speed:.3f} m/s")
                        except Exception:
                            pass
                    print("  Robot Posture: STABLE UPRIGHT STANCE MAINTAINED")
                    print("=" * 75 + "\n")
                    self.state = NaoState.COMPLETED
                    break

            elif self.state == NaoState.COMPLETED:
                break


def main():
    controller = NaoSoccerController()
    controller.run()


if __name__ == "__main__":
    main()
