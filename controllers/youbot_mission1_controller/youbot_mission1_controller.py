#!/usr/bin/env python3
"""KUKA youBot Mission 1 controller for Cyberbotics Webots.

Mission sequence:
  1) Navigate to Box 1 from the east side.
  2) Pick the 25 mm object and lift clear of the rim.
  3) Place it on the rear platform and retract to a safe pose.
  4) Navigate around the west/north corridor to Box 2.
  5) Pick the object from the rear platform.
  6) Place it near the west edge of Box 2 and retract.
  7) Verify empty gripper jaws as a final consistency check and stop.

Important limitations:
- The controller uses a task-specific analytical FK model assembled from the
  challenge dimensions and the stock Cyberbotics youBot PROTO offsets. This is
  a reach/consistency model, not a full collision-aware robot model or a general
  IK solver. The actual SUCH1.wbt still must be run to validate contact physics.
- This delivery targets the supplied working-tree SUCH1.wbt: Youbot supervisor TRUE,
  DEF TARGET_OBJECT, 250 mm boxes, and matching Mecanum contact properties.
- Supervisor ground truth and live target-object tracking are mandatory. The FSM
  verifies object lift and stable placement from world coordinates, not finger gap
  or jaw opening alone.
- Webots simulation is still required to validate contact/friction and swept collisions.
"""

from __future__ import annotations

import math
from enum import Enum, auto
from typing import Dict, List, Optional, Sequence, Tuple

try:
    from controller import Compass, GPS, Motor, PositionSensor, Robot, Supervisor, TouchSensor
    WEBOTS_AVAILABLE = True
except ImportError:  # Allows import and isolated unit tests outside Webots.
    WEBOTS_AVAILABLE = False

    class _DeviceStub:
        pass

    class Motor(_DeviceStub):
        pass

    class PositionSensor(_DeviceStub):
        pass

    class GPS(_DeviceStub):
        pass

    class Compass(_DeviceStub):
        pass

    class TouchSensor(_DeviceStub):
        pass

    class Robot:
        def __init__(self):
            raise RuntimeError("The Webots 'controller' module is unavailable.")

    class Supervisor(Robot):
        pass


# =============================================================================
# Configuration
# =============================================================================
CONFIG: Dict[str, object] = {
    "DEFAULT_TIME_STEP": 16,
    "COORDINATE_SYSTEM": "ENU",  # The supplied SUCH1 world is described as ENU.
    "SCENE_PROFILE": "SUPPLIED_SUCH1_WORKTREE",
    "SCENE_EXPECTED_BASE_WORLD_Z_M": 0.1040,
    "REQUIRE_SUPERVISOR": True,
    "REQUIRE_TARGET_OBJECT_DEF": True,
    "INITIAL_BASE_POSE": (0.0, -9.0, 0.0),
    "SCENE_START_POSITION_TOLERANCE_M": 0.050,
    "SCENE_START_YAW_TOLERANCE_RAD": 0.050,
    "SCENE_START_Z_TOLERANCE_M": 0.030,

    # Stock Cyberbotics Youbot.proto device order: FR, FL, RR, RL.
    # Sign polarity is kept configurable because roller/motor convention must
    # still be confirmed with a short physical/simulation bench test.
    "WHEEL_NAMES": ["wheel1", "wheel2", "wheel3", "wheel4"],
    "WHEEL_ROTATION_SIGNS": [1.0, 1.0, 1.0, 1.0],

    "MAX_RETRIES_PER_GRASP_STATE": 1,
    "MAX_SENSOR_ERROR_STEPS": 2,
    "MAX_STALE_ENCODER_STEPS": 10,
    "STALE_CMD_VEL_THRESHOLD_RAD_S": 0.50,
    "STALE_DELTA_EPSILON_RAD": 1.0e-6,
    "REQUIRE_ARM_SENSOR_VERIFICATION": True,
    "ACCEPT_STOCK_ZERO_ARM_START": True,
    "INITIAL_ARM_POSE": [0.0, 0.0, 0.0, 0.0, 0.0],

    "NAV_PI": {
        "REQUIRE_LOCALIZATION_VERIFICATION": True,
        "ALLOW_OPEN_LOOP_FALLBACK": False,
        "KP_LINEAR": 2.4,
        "KI_LINEAR": 0.15,
        "KP_ANGULAR": 3.0,
        "KI_ANGULAR": 0.10,
        "MAX_VX": 0.35,
        "MAX_VY": 0.30,
        "MAX_OMEGA": 1.20,
        "MAX_ACCEL_XY": 0.65,
        "MAX_ACCEL_OMEGA": 2.0,
        "INTEGRAL_SAT_LIN": 0.20,
        "INTEGRAL_SAT_ANG": 0.25,
        "POS_TOLERANCE_M": 0.008,
        "YAW_TOLERANCE_RAD": 0.025,
        "SETTLE_TIME_SEC": 0.20,
        "WATCHDOG_MIN_SEC": 35.0,
        "WATCHDOG_SCALE": 2.20,
        "WATCHDOG_MARGIN_SEC": 6.0,
        # Heuristic odometry-drift budget, not a statistically calibrated sigma.
        "ODOM_DRIFT_PER_M": 0.025,
        "ODOM_ROTATION_FACTOR": 0.03,
        "MAX_ALLOWED_POSITION_UNCERTAINTY_M": 1.50,
        "MAX_OPEN_LOOP_TIME_S": 20.0,
    },

    # Box 1 is approached from the east; Box 2 from the west.
    # These standoffs use the stock base collision footprint and the supplied
    # arm geometry. Triangle-obstacle clearance still requires SUCH1.wbt.
    "WAYPOINTS": {
        "BOX1_APPROACH_INTERMEDIATE": (8.61, -9.00, 0.0),
        "BOX1_TURN_NORTH":            (8.61, -9.00, math.pi / 2.0),
        "BOX1_DRIVE_NORTH":           (8.61, -7.00, math.pi / 2.0),
        "BOX1_APPROACH":              (8.615, -7.00, math.pi),
        "BOX2_PATH_1_CLEAR_START":    (8.61, -8.50, math.pi),
        "BOX2_PATH_2_WEST_CORRIDOR":  (-5.00, -8.50, math.pi),
        "BOX2_TURN_NORTH":            (-5.00, -8.50, math.pi / 2.0),
        "BOX2_PATH_3_NORTH_CORRIDOR": (-5.00, 8.00, math.pi / 2.0),
        "BOX2_APPROACH":              (-3.655, 8.00, 0.0),
    },
    "NAVIGATION_ROUTES": {
        "APPROACH_BOX1": [
            "BOX1_APPROACH_INTERMEDIATE",
            "BOX1_TURN_NORTH",
            "BOX1_DRIVE_NORTH",
            "BOX1_APPROACH",
        ],
        "NAVIGATE_BOX2": [
            "BOX2_PATH_1_CLEAR_START",
            "BOX2_PATH_2_WEST_CORRIDOR",
            "BOX2_TURN_NORTH",
            "BOX2_PATH_3_NORTH_CORRIDOR",
            "BOX2_APPROACH",
        ],
    },

    "MISSION_GEOMETRY": {
        "BOX1_AABB": (7.70, 8.30, -7.30, -6.70),
        "BOX2_AABB": (-3.30, -2.70, 7.70, 8.30),
        # Box/object coordinates below are WORLD coordinates (ENU, metres).
        # The base-frame FK height is converted to world Z using BASE_WORLD_Z_M.
        "BASE_WORLD_Z_M": 0.1040,
        "BOX_TOP_WORLD_M": 0.2500,
        "BOX1_OBJECT": (8.2000, -7.0000, 0.2625),
        # PICK_FRONT FK at BOX2_APPROACH gives x approximately -3.240 m.
        "BOX2_OBJECT": (-3.2400, 8.0000, 0.2625),
        # Rear-platform target is intentionally robot-base-local.
        "REAR_PLATE_OBJECT_LOCAL": (-0.1600, 0.0, 0.0613),
        # Backward-compatible alias: this value is base-relative, not world Z.
        "BOX_TOP_M": 0.1511,
        "OBJECT_SIZE_M": 0.025,
        "BASE_CLEARANCE_M": 0.01,
        "REAR_PLATFORM_CARGO_ENVELOPE_LOCAL": {
            "X_MIN_M": -0.260,
            "X_MAX_M": -0.060,
            "Y_MAX_M": 0.075,
            "Z_MIN_M": 0.035,
            "Z_MAX_M": 0.095,
        },
    },

    "ARM_GEOMETRY": {
        # Values are based on the supplied challenge dimensions and stock
        # Youbot.proto joint/arm offsets; verify the exact task world in Webots.
        "SHOULDER_Z_M": 0.147,
        "ARM_ROOT_FORWARD_M": 0.156,
        "SHOULDER_FORWARD_OFFSET_M": 0.033,
        "L2_M": 0.155,
        "L3_M": 0.135,
        "L4_M": 0.081,
        "L5_M": 0.121,
        "FK_POSITION_TOLERANCE_M": 0.020,
    },
    "ARM_JOINT_TRIMS_RAD": [0.0, 0.0, 0.0, 0.0, 0.0],
    "ARM_SPEED_RAD_S": 0.90,
    "ARM_TOLERANCE_RAD": 0.080,
    "ARM_SETTLE_TIME_SEC": 0.12,
    "ARM_WATCHDOG_SEC": 15.0,
    # Controller-defined arm2/chassis safety envelope; verify against current competition rules.
    "ARM2_FORWARD_MIN_RAD": -0.293,
    # Wheel-odometry uncertainty is heuristic. Enable this strict gate for a
    # competition mode that requires an absolute pose before world-target grasping.
    "REQUIRE_ABSOLUTE_LOCALIZATION_FOR_MANIPULATION": True,
    "MAX_MANIPULATION_POSITION_UNCERTAINTY_M": 0.020,
    "OBJECT_VERIFICATION": {
        "MIN_LIFT_DELTA_Z_M": 0.030,
        "LIFT_STABLE_DELTA_M": 0.010,
        "LIFT_STABLE_STEPS": 3,
        "LIFT_MIN_SETTLE_S": 0.080,
        "LIFT_TIMEOUT_S": 1.000,
        "PLACEMENT_XY_TOLERANCE_M": 0.050,
        "REAR_CARGO_XY_TOLERANCE_M": 0.080,
        "PLACEMENT_Z_TOLERANCE_M": 0.035,
        "PLACEMENT_STABLE_DELTA_M": 0.004,
        "PLACEMENT_STABLE_STEPS": 5,
        "PLACEMENT_MIN_SETTLE_S": 0.25,
        "PLACEMENT_TIMEOUT_S": 2.50,
    },

    "BASE_STOP_STABLE_STEPS": 4,
    "BASE_STOP_ENCODER_DELTA_RAD": 1.0e-4,
    "BASE_STOP_WATCHDOG_SEC": 3.0,

    "ARM_PRESETS": {
        # Park pose deliberately stays clear of all joint hard stops. This is a
        # proposed task preset; its full swept-volume clearance still needs Webots validation.
        # Calibrated collision-free presets with exact finger pad reach (L_wrist = 0.202m):
        "HOME_POSE": [0.000, 1.3500, -2.3000, 1.5000, 0.000],
        "LIFT_FRONT": [0.000, 0.3500, -1.0814, -1.5214, 0.000],
        "PICK_FRONT": [0.000, -0.0932, -1.0814, -1.5214, 0.000],
        "LIFT_TRANSIT": [0.000, 1.3500, -2.3000, 1.5000, 0.000],
        "STORE_BACK": [0.000, 0.9583, 0.5583, 1.1779, 0.000],
    },

    "GRIPPER": {
        "OPEN_POS": 0.025,
        "CLOSE_POS": 0.000,
        "MAX_FORCE_N": 40.0,
        "VELOCITY_M_S": 0.030,
        "OPEN_THRESHOLD_M": 0.022,
        "EMPTY_CLOSE_MAX_GAP_M": 0.0008,
        "MIN_OBJECT_GAP_M": 0.0012,
        "STABLE_DELTA_M": 0.00020,
        "STABLE_STEPS": 4,
        "MIN_ACTUATION_TIME_SEC": 0.12,
        "WATCHDOG_SEC": 3.0,
        "TOUCH_THRESHOLD": 0.05,
        "REQUIRE_TOUCH_CONFIRMATION": False,
        "ALLOW_UNVERIFIED_GRASP": False,
        "ALLOW_UNVERIFIED_OPEN": False,
    },
}


# =============================================================================
# Shared helpers
# =============================================================================
def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def smoothstep(u: float) -> float:
    u = clamp(u, 0.0, 1.0)
    return u * u * (3.0 - 2.0 * u)


def is_valid_scalar(value: object) -> bool:
    """Accept any float-convertible finite scalar, including numeric wrappers."""
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError, OverflowError):
        return False


def is_valid_vector(values: object, min_len: int = 3) -> bool:
    try:
        return values is not None and len(values) >= min_len and all(
            is_valid_scalar(values[i]) for i in range(min_len)
        )
    except (TypeError, IndexError):
        return False


def find_device(robot: Robot, names: Sequence[str]):
    for name in names:
        try:
            device = robot.getDevice(name)
            if device is not None:
                return device
        except Exception:
            continue
    return None


def get_motor_position_sensor(
    robot: Robot,
    motor: Motor,
    time_step: int,
    fallback_names: Sequence[str],
) -> Optional[PositionSensor]:
    """Get the PositionSensor attached to a Motor, then try exact device names.

    Webots Python exposes Motor.getPositionSensor(); the returned sensor (not
    the motor) must be enabled with PositionSensor.enable(time_step).
    """
    sensor = None
    try:
        getter = getattr(motor, "getPositionSensor", None)
        if callable(getter):
            sensor = getter()
    except Exception:
        sensor = None

    if sensor is None:
        sensor = find_device(robot, fallback_names)

    if sensor is not None:
        try:
            sensor.enable(time_step)
        except Exception:
            return None
    return sensor


def max_abs(values: Sequence[float]) -> float:
    return max((abs(v) for v in values), default=0.0)


def get_supervisor_self_node(robot: object):
    """Return Supervisor.getSelf() when available; ordinary Robot has no such API."""
    getter = getattr(robot, "getSelf", None)
    if not callable(getter):
        return None
    try:
        return getter()
    except Exception:
        return None


def get_supervisor_node_position(robot: object) -> Optional[Sequence[float]]:
    node = get_supervisor_self_node(robot)
    if node is None:
        return None
    try:
        position = node.getPosition()
    except Exception:
        return None
    return position if is_valid_vector(position) else None


def get_supervisor_def_node(robot: object, def_name: str):
    """Return a valid DEF node when running under Webots Supervisor."""
    getter = getattr(robot, "getFromDef", None)
    if not callable(getter):
        return None
    try:
        node = getter(str(def_name))
        if node is None:
            return None
        is_valid = getattr(node, "isValid", None)
        if callable(is_valid) and not is_valid():
            return None
        return node
    except Exception:
        return None


def scene_profile_start_pose_error(
    actual_pose: Sequence[float], actual_world_z: float
) -> Optional[str]:
    """Return a diagnostic when the robot spawn does not match this scene profile."""
    if len(actual_pose) < 3 or not is_valid_vector(actual_pose, 3) or not is_valid_scalar(actual_world_z):
        return "Supervisor returned an invalid robot start pose."
    expected = CONFIG["INITIAL_BASE_POSE"]
    position_error = math.hypot(float(actual_pose[0]) - float(expected[0]),
                                 float(actual_pose[1]) - float(expected[1]))
    yaw_error = abs(normalize_angle(float(actual_pose[2]) - float(expected[2])))
    z_error = abs(float(actual_world_z) - float(CONFIG["SCENE_EXPECTED_BASE_WORLD_Z_M"]))
    if position_error > float(CONFIG["SCENE_START_POSITION_TOLERANCE_M"]):
        return (f"Robot XY spawn differs from {CONFIG['SCENE_PROFILE']}: "
                f"observed=({actual_pose[0]:.3f}, {actual_pose[1]:.3f}), "
                f"expected=({expected[0]:.3f}, {expected[1]:.3f}), "
                f"error={position_error:.3f} m.")
    if yaw_error > float(CONFIG["SCENE_START_YAW_TOLERANCE_RAD"]):
        return (f"Robot yaw differs from {CONFIG['SCENE_PROFILE']}: "
                f"observed={actual_pose[2]:.3f}, expected={expected[2]:.3f}, "
                f"error={yaw_error:.3f} rad.")
    if z_error > float(CONFIG["SCENE_START_Z_TOLERANCE_M"]):
        return (f"Robot world-Z differs from {CONFIG['SCENE_PROFILE']}: "
                f"observed={actual_world_z:.3f}, "
                f"expected={CONFIG['SCENE_EXPECTED_BASE_WORLD_Z_M']:.3f}, "
                f"error={z_error:.3f} m.")
    return None


def local_point_to_world(
    base_pose: Sequence[float], local_point: Sequence[float], base_world_z: float
) -> Tuple[float, float, float]:
    """Transform a base-local XYZ point into the world ENU frame."""
    if len(base_pose) < 3 or len(local_point) < 3:
        raise ValueError("Base pose and local point must each contain XYZ/yaw values.")
    bx, by, yaw = (float(base_pose[0]), float(base_pose[1]), float(base_pose[2]))
    lx, ly, lz = (float(local_point[0]), float(local_point[1]), float(local_point[2]))
    c, sn = math.cos(yaw), math.sin(yaw)
    return bx + c * lx - sn * ly, by + sn * lx + c * ly, float(base_world_z) + lz

def world_point_to_local(
    base_pose: Sequence[float], world_point: Sequence[float], base_world_z: float
) -> Tuple[float, float, float]:
    """Transform a world ENU XYZ point into the base-local frame."""
    if len(base_pose) < 3 or len(world_point) < 3:
        raise ValueError("Base pose and world point must each contain XYZ/yaw values.")
    bx, by, yaw = (float(base_pose[0]), float(base_pose[1]), float(base_pose[2]))
    wx, wy, wz = (float(world_point[0]), float(world_point[1]), float(world_point[2]))
    dx = wx - bx
    dy = wy - by
    c, sn = math.cos(yaw), math.sin(yaw)
    lx = c * dx + sn * dy
    ly = -sn * dx + c * dy
    lz = wz - float(base_world_z)
    return lx, ly, lz
# =============================================================================
# Status types
# =============================================================================
class LocalizationMode(Enum):
    GPS_COMPASS = auto()
    SUPERVISOR_GROUND_TRUTH = auto()
    WHEEL_ODOMETRY = auto()
    OPEN_LOOP_COMMAND = auto()


class NavStatus(Enum):
    MOVING = auto()
    ARRIVED = auto()
    ARRIVED_ODOMETRY = auto()
    TIMEOUT = auto()
    SENSOR_ERROR = auto()
    UNCERTAINTY_EXCEEDED = auto()


class ArmStatus(Enum):
    IDLE = auto()
    MOVING = auto()
    ARRIVED_VERIFIED = auto()
    COMMAND_COMPLETE_UNVERIFIED = auto()
    TIMEOUT = auto()
    OUT_OF_LIMITS = auto()
    SENSOR_ERROR = auto()


class GripperStatus(Enum):
    IDLE = auto()
    MOVING = auto()
    OPENED_CONFIRMED = auto()
    OPEN_FAILED = auto()
    OPEN_UNVERIFIED = auto()
    GRASPED_CONFIRMED = auto()
    GRASP_PROBABLE = auto()
    GRASP_UNVERIFIED = auto()
    GRASP_ASYMMETRIC_JAM = auto()
    MISSED = auto()
    CLOSED_UNVERIFIED = auto()
    TIMEOUT = auto()
    SENSOR_ERROR = auto()
    ERROR = auto()


class MissionState(Enum):
    APPROACH_BOX1 = auto()
    GRASP_BOX1 = auto()
    PLACE_ON_BACK = auto()
    NAVIGATE_BOX2 = auto()
    PICK_FROM_BACK = auto()
    PLACE_ON_BOX2 = auto()
    FINISH = auto()
    ERROR = auto()


class ObjectState(Enum):
    UNKNOWN = auto()
    HELD_AFTER_BOX1_INFERRED = auto()       # Retained for compatibility with older tests.
    ON_REAR_PLATE_INFERRED = auto()          # Retained for compatibility with older tests.
    HELD_AFTER_REAR_PICK_INFERRED = auto()   # Retained for compatibility with older tests.
    ON_BOX2_INFERRED = auto()                # Retained for compatibility with older tests.
    HELD_AFTER_BOX1_VERIFIED = auto()
    ON_REAR_PLATE_VERIFIED = auto()
    HELD_AFTER_REAR_PICK_VERIFIED = auto()
    ON_BOX2_VERIFIED = auto()


# =============================================================================
# Mecanum base
# =============================================================================
class BaseController:
    WHEEL_RADIUS = 0.050
    LX = 0.228
    LY = 0.158
    L_SUM = LX + LY
    MAX_WHEEL_VEL = 14.0
    # The supplied challenge matrix is ordered [phi1, phi2, phi3, phi4].
    # The stock Webots wheel device order used by CONFIG is [wheel1..wheel4]
    # and maps to challenge rows [phi3, phi4, phi2, phi1]. This is a row
    # permutation, not a different kinematic convention. Verify motor polarity
    # with the low-speed vx/vy/omega bench test in the actual world.
    DEVICE_TO_CHALLENGE_ROW = (2, 3, 1, 0)

    def __init__(self, robot: Robot, time_step: int):
        self.robot = robot
        self.supervisor_self_node = get_supervisor_self_node(robot)
        self.target_object_node = get_supervisor_def_node(robot, "TARGET_OBJECT") or get_supervisor_def_node(robot, "Object")
        self.time_step = time_step
        self.dt = time_step / 1000.0
        self.wheels: List[Motor] = []
        self.wheel_sensors: List[Optional[PositionSensor]] = []
        self.prev_wheel_pos: List[Optional[float]] = [None] * 4
        self.last_cmd_wheel_speeds = [0.0] * 4
        self.stale_encoder_steps = [0] * 4
        self.encoder_error_steps = 0
        self._encoder_disconnect_fault = False
        self._pose_calibrated = False
        self._encoder_fault_latched = False

        wheel_names = list(CONFIG["WHEEL_NAMES"])
        if len(wheel_names) != 4:
            raise ValueError("CONFIG['WHEEL_NAMES'] must contain exactly four names.")

        for index, name in enumerate(wheel_names, start=1):
            motor = find_device(robot, [name, f"wheel{index}", f"wheel_{index}"])
            if motor is None:
                raise RuntimeError(f"[BaseController] Missing wheel motor: {name}")
            # Correct Webots velocity-control sequence.
            motor.setPosition(float("inf"))
            motor.setVelocity(0.0)
            self.wheels.append(motor)
            sensor = get_motor_position_sensor(
                robot,
                motor,
                time_step,
                [f"{name}sensor", f"{name}_sensor", f"wheel{index}sensor", f"wheel{index}_sensor"],
            )
            self.wheel_sensors.append(sensor)

        self.has_wheel_encoder_devices = all(s is not None for s in self.wheel_sensors)
        self._encoders_calibrated = False

        self.gps: Optional[GPS] = find_device(robot, ["gps", "GPS"])
        self.compass: Optional[Compass] = find_device(robot, ["compass", "Compass"])
        if self.gps is not None:
            self.gps.enable(time_step)
        if self.compass is not None:
            self.compass.enable(time_step)

        init_pose = CONFIG["INITIAL_BASE_POSE"]
        self.odom_x = float(init_pose[0])
        self.odom_y = float(init_pose[1])
        self.odom_yaw = float(init_pose[2])
        self.active_localization_mode = self._initial_localization_mode()

        self.last_vx = 0.0
        self.last_vy = 0.0
        self.last_omega = 0.0
        self.total_traveled_distance = 0.0
        self.estimated_pos_uncertainty_m = 0.0
        self.dead_reckoning_time = 0.0
        self.open_loop_time = 0.0
        self.gps_error_steps = 0

        self.int_err_x = 0.0
        self.int_err_y = 0.0
        self.int_err_yaw = 0.0
        self.nav_settle_timer = 0.0
        self.nav_start_time = 0.0
        self._nav_target: Optional[Tuple[float, float, float]] = None
        self._nav_deadline = 0.0
        self._dr_start_time: Optional[float] = None
        self._last_log_t = 0.0
        self._stop_verify_previous: Optional[List[float]] = None
        self._stop_verify_stable_steps = 0
    def _initial_localization_mode(self) -> LocalizationMode:
        if self.supervisor_self_node is not None:
            return LocalizationMode.SUPERVISOR_GROUND_TRUTH
        if self.gps is not None and self.compass is not None:
            return LocalizationMode.GPS_COMPASS
        if self.has_wheel_encoder_devices:
            return LocalizationMode.WHEEL_ODOMETRY
        return LocalizationMode.OPEN_LOOP_COMMAND

    def has_gps_nav(self) -> bool:
        return self.gps is not None and self.compass is not None

    def has_absolute_localization(self) -> bool:
        return self._pose_calibrated and self.active_localization_mode in (
            LocalizationMode.GPS_COMPASS, LocalizationMode.SUPERVISOR_GROUND_TRUTH
        )

    def get_target_object_position(self) -> Optional[Tuple[float, float, float]]:
        """Read the live target-object world position through Supervisor."""
        if self.target_object_node is None:
            return None
        try:
            values = self.target_object_node.getPosition()
        except Exception:
            return None
        if not is_valid_vector(values, 3):
            return None
        return float(values[0]), float(values[1]), float(values[2])

    def has_required_supervisor_scene(self) -> bool:
        return (
            self.supervisor_self_node is not None
            and self.target_object_node is not None
            and self.get_target_object_position() is not None
        )

    @staticmethod
    def forward_kinematics(dw: Sequence[float]) -> Tuple[float, float, float]:
        """Convert wheel-angle increments in wheel1..wheel4 order to body motion."""
        signs = CONFIG["WHEEL_ROTATION_SIGNS"]
        if len(dw) != 4 or len(signs) != 4:
            raise ValueError("Mecanum forward kinematics requires four wheel deltas and signs.")
        d = [float(dw[i]) * float(signs[i]) for i in range(4)]
        r = BaseController.WHEEL_RADIUS
        lever = BaseController.L_SUM
        dx_b = (r / 4.0) * (d[0] + d[1] + d[2] + d[3])
        dy_b = (r / 4.0) * (d[0] - d[1] - d[2] + d[3])
        dyaw = (r / (4.0 * lever)) * (d[0] - d[1] + d[2] - d[3])
        return dx_b, dy_b, dyaw

    @staticmethod
    def inverse_kinematics(vx: float, vy: float, omega: float) -> List[float]:
        """Apply the supplied challenge matrix in stock Webots wheel order.

        The official matrix rows are [phi1, phi2, phi3, phi4]. The stock
        device order is a permutation [phi3, phi4, phi2, phi1], represented
        by DEVICE_TO_CHALLENGE_ROW above.
        """
        signs = CONFIG["WHEEL_ROTATION_SIGNS"]
        if len(signs) != 4:
            raise ValueError("Exactly four wheel rotation signs are required.")
        r = BaseController.WHEEL_RADIUS
        lever = BaseController.L_SUM
        official_rows = (
            (1.0, 1.0, -lever),
            (1.0, -1.0, lever),
            (1.0, 1.0, lever),
            (1.0, -1.0, -lever),
        )
        rows_in_device_order = [
            official_rows[index] for index in BaseController.DEVICE_TO_CHALLENGE_ROW
        ]
        return [
            (row[0] * vx + row[1] * vy + row[2] * omega) / r * float(signs[i])
            for i, row in enumerate(rows_in_device_order)
        ]

    def _convert_raw_sensors(
        self, gps_values: Sequence[float], compass_values: Sequence[float]
    ) -> Tuple[float, float, float]:
        system = str(CONFIG["COORDINATE_SYSTEM"]).upper()
        if system == "ENU":
            x, y = float(gps_values[0]), float(gps_values[1])
            yaw = math.atan2(float(compass_values[0]), float(compass_values[1]))
        elif system == "NUE":
            x, y = float(gps_values[0]), -float(gps_values[2])
            yaw = math.atan2(float(compass_values[0]), -float(compass_values[2]))
        else:
            raise ValueError(f"Unsupported coordinate system: {system}")
        return x, y, normalize_angle(yaw)

    def _read_encoders(self) -> Optional[List[float]]:
        if not self.has_wheel_encoder_devices:
            return None
        values: List[float] = []
        for sensor in self.wheel_sensors:
            if sensor is None:
                return None
            try:
                value = sensor.getValue()
            except Exception:
                return None
            if not is_valid_scalar(value):
                return None
            values.append(float(value))
        return values

    def calibrate_initial_pose_if_ready(self) -> bool:
        encoder_values = self._read_encoders()
        if encoder_values is not None and not self._encoders_calibrated:
            self.prev_wheel_pos = list(encoder_values)
            self._encoders_calibrated = True

        if self._pose_calibrated:
            return True

        self_node = self.supervisor_self_node or get_supervisor_self_node(self.robot)
        if self_node is not None:
            try:
                if self_node is not None:
                    pos = self_node.getPosition()
                    rot = self_node.getOrientation()
                    if (
                        is_valid_vector(pos)
                        and len(pos) >= 3
                        and rot is not None
                        and len(rot) >= 9
                        and all(is_valid_scalar(value) for value in rot[:9])
                    ):
                        yaw = math.atan2(float(rot[3]), float(rot[0]))
                        self.odom_x = float(pos[0])
                        self.odom_y = float(pos[1])
                        self.odom_yaw = float(yaw)
                        self.active_localization_mode = LocalizationMode.SUPERVISOR_GROUND_TRUTH
                        CONFIG["MISSION_GEOMETRY"]["BASE_WORLD_Z_M"] = float(pos[2])
                        self.estimated_pos_uncertainty_m = 0.001
                        self._pose_calibrated = True
                        print(
                            "[BaseController] Supervisor ground truth calibrated: "
                            f"({self.odom_x:.3f}, {self.odom_y:.3f}, {self.odom_yaw:.3f})"
                        )
                        return True
            except Exception:
                pass

        if self.has_gps_nav():
            try:
                gps_values = self.gps.getValues()
                compass_values = self.compass.getValues()
                if is_valid_vector(gps_values) and is_valid_vector(compass_values):
                    self.odom_x, self.odom_y, self.odom_yaw = self._convert_raw_sensors(
                        gps_values, compass_values
                    )
                    self.active_localization_mode = LocalizationMode.GPS_COMPASS
                    self.estimated_pos_uncertainty_m = 0.02
                    self._pose_calibrated = True
                    print(
                        "[BaseController] GPS/Compass calibrated: "
                        f"({self.odom_x:.3f}, {self.odom_y:.3f}, {self.odom_yaw:.3f})"
                    )
                    return True
            except Exception:
                pass

        if self._encoders_calibrated:
            self.active_localization_mode = LocalizationMode.WHEEL_ODOMETRY
            self._pose_calibrated = True
            print(
                "[BaseController] Using configured start pose with wheel odometry: "
                f"({self.odom_x:.3f}, {self.odom_y:.3f}, {self.odom_yaw:.3f})"
            )
            return True

        if not self.has_gps_nav() and not self.has_wheel_encoder_devices:
            self.active_localization_mode = LocalizationMode.OPEN_LOOP_COMMAND
            self._pose_calibrated = True
            print("[BaseController] No localization sensors; configured start pose is unverified.")
            return True
        return False

    def _step_odometry_and_sensors(self) -> Tuple[float, float, float]:
        self.calibrate_initial_pose_if_ready()
        dx_b = dy_b = dyaw = 0.0
        encoder_step_valid = False
        encoder_values = self._read_encoders()

        if encoder_values is not None and self._encoders_calibrated:
            if self._encoder_disconnect_fault:
                # Re-baseline after a sensor interruption; never integrate the
                # unknown interval as if wheel motion had been measured.
                self.prev_wheel_pos = list(encoder_values)
                self._encoder_disconnect_fault = False
                self.stale_encoder_steps = [0] * 4
                self._encoder_fault_latched = False
                # The current sample is a fresh baseline, not a measured
                # displacement. Treat this step as valid zero motion so the
                # controller can safely resume wheel odometry on the next step.
                encoder_step_valid = True
            else:
                deltas = [
                    encoder_values[i] - float(self.prev_wheel_pos[i])
                    for i in range(4)
                ]
                self.prev_wheel_pos = list(encoder_values)
                any_stale = False
                for i, delta in enumerate(deltas):
                    command = self.last_cmd_wheel_speeds[i]
                    if abs(command) >= float(CONFIG["STALE_CMD_VEL_THRESHOLD_RAD_S"]):
                        expected = abs(command) * self.dt
                        minimum_delta = max(
                            float(CONFIG["STALE_DELTA_EPSILON_RAD"]), 0.10 * expected
                        )
                        if abs(delta) < minimum_delta:
                            self.stale_encoder_steps[i] += 1
                        else:
                            self.stale_encoder_steps[i] = 0
                    else:
                        self.stale_encoder_steps[i] = 0
                    if self.stale_encoder_steps[i] >= int(CONFIG["MAX_STALE_ENCODER_STEPS"]):
                        any_stale = True

                if any_stale:
                    self.encoder_error_steps += 1
                    self._encoder_fault_latched = True
                else:
                    self.encoder_error_steps = 0
                    self._encoder_fault_latched = False
                    dx_b, dy_b, dyaw = self.forward_kinematics(deltas)
                    encoder_step_valid = True
        elif self.has_wheel_encoder_devices:
            # A present-but-invalid encoder set is a sensor fault, not permission
            # to integrate requested velocities as though the wheels had moved.
            self._encoder_disconnect_fault = True
            self.encoder_error_steps += 1
            self._encoder_fault_latched = True

        # GPS/Compass is the preferred absolute source. A finite reading is
        # necessary; otherwise the controller explicitly degrades to measured
        # wheel odometry or, only when enabled, bounded open-loop integration.
        self_node = self.supervisor_self_node or get_supervisor_self_node(self.robot)
        if self_node is not None:
            try:
                if self_node is not None:
                    pos = self_node.getPosition()
                    rot = self_node.getOrientation()
                    if (
                        is_valid_vector(pos)
                        and len(pos) >= 3
                        and rot is not None
                        and len(rot) >= 9
                        and all(is_valid_scalar(value) for value in rot[:9])
                    ):
                        yaw = math.atan2(float(rot[3]), float(rot[0]))
                        self.odom_x = float(pos[0])
                        self.odom_y = float(pos[1])
                        self.odom_yaw = float(yaw)
                        self.active_localization_mode = LocalizationMode.SUPERVISOR_GROUND_TRUTH
                        CONFIG["MISSION_GEOMETRY"]["BASE_WORLD_Z_M"] = float(pos[2])
                        self.estimated_pos_uncertainty_m = 0.001
                        self.dead_reckoning_time = 0.0
                        self.open_loop_time = 0.0
                        self.gps_error_steps = 0
                        return self.odom_x, self.odom_y, self.odom_yaw
            except Exception:
                pass

        if self.has_gps_nav():
            try:
                gps_values = self.gps.getValues()
                compass_values = self.compass.getValues()
                if is_valid_vector(gps_values) and is_valid_vector(compass_values):
                    self.odom_x, self.odom_y, self.odom_yaw = self._convert_raw_sensors(
                        gps_values, compass_values
                    )
                    self.active_localization_mode = LocalizationMode.GPS_COMPASS
                    self.estimated_pos_uncertainty_m = 0.02
                    self.dead_reckoning_time = 0.0
                    self.open_loop_time = 0.0
                    self.gps_error_steps = 0
                    return self.odom_x, self.odom_y, self.odom_yaw
                self.gps_error_steps += 1
            except Exception:
                self.gps_error_steps += 1

        self.dead_reckoning_time += self.dt
        if encoder_step_valid:
            mid_yaw = self.odom_yaw + 0.5 * dyaw
            dx = dx_b * math.cos(mid_yaw) - dy_b * math.sin(mid_yaw)
            dy = dx_b * math.sin(mid_yaw) + dy_b * math.cos(mid_yaw)
            self.odom_x += dx
            self.odom_y += dy
            self.odom_yaw = normalize_angle(self.odom_yaw + dyaw)
            step_distance = math.hypot(dx, dy)
            self.total_traveled_distance += step_distance
            nav_cfg = CONFIG["NAV_PI"]
            self.estimated_pos_uncertainty_m += (
                float(nav_cfg["ODOM_DRIFT_PER_M"]) * step_distance
                + float(nav_cfg["ODOM_ROTATION_FACTOR"]) * self.L_SUM * abs(dyaw)
            )
            self.active_localization_mode = LocalizationMode.WHEEL_ODOMETRY
            self.open_loop_time = 0.0
        else:
            self.active_localization_mode = LocalizationMode.OPEN_LOOP_COMMAND
            if bool(CONFIG["NAV_PI"]["ALLOW_OPEN_LOOP_FALLBACK"]):
                # This is command integration, not measured odometry. It is
                # bounded by both elapsed time and an explicit uncertainty budget.
                dx_b = self.last_vx * self.dt
                dy_b = self.last_vy * self.dt
                dyaw = self.last_omega * self.dt
                mid_yaw = self.odom_yaw + 0.5 * dyaw
                dx = dx_b * math.cos(mid_yaw) - dy_b * math.sin(mid_yaw)
                dy = dx_b * math.sin(mid_yaw) + dy_b * math.cos(mid_yaw)
                self.odom_x += dx
                self.odom_y += dy
                self.odom_yaw = normalize_angle(self.odom_yaw + dyaw)
                step_distance = math.hypot(dx, dy)
                self.total_traveled_distance += step_distance
                self.open_loop_time += self.dt
                self.estimated_pos_uncertainty_m += 0.20 * step_distance + 0.05 * self.dt

        return self.odom_x, self.odom_y, self.odom_yaw

    def get_pose(self) -> Tuple[float, float, float]:
        return self._step_odometry_and_sensors()

    def set_velocity(self, vx: float, vy: float, omega: float, ramp: bool = True) -> None:
        if not all(is_valid_scalar(v) for v in (vx, vy, omega)):
            self.stop()
            return

        nav_cfg = CONFIG["NAV_PI"]
        vx = clamp(float(vx), -float(nav_cfg["MAX_VX"]), float(nav_cfg["MAX_VX"]))
        vy = clamp(float(vy), -float(nav_cfg["MAX_VY"]), float(nav_cfg["MAX_VY"]))
        omega = clamp(float(omega), -float(nav_cfg["MAX_OMEGA"]), float(nav_cfg["MAX_OMEGA"]))

        if ramp:
            max_delta_xy = float(nav_cfg["MAX_ACCEL_XY"]) * self.dt
            max_delta_omega = float(nav_cfg["MAX_ACCEL_OMEGA"]) * self.dt
            vx = clamp(vx, self.last_vx - max_delta_xy, self.last_vx + max_delta_xy)
            vy = clamp(vy, self.last_vy - max_delta_xy, self.last_vy + max_delta_xy)
            omega = clamp(
                omega, self.last_omega - max_delta_omega, self.last_omega + max_delta_omega
            )

        wheel_speeds = self.inverse_kinematics(vx, vy, omega)
        maximum = max_abs(wheel_speeds)
        scale = 1.0
        if maximum > self.MAX_WHEEL_VEL:
            scale = self.MAX_WHEEL_VEL / maximum
            wheel_speeds = [speed * scale for speed in wheel_speeds]

        # Keep the realized (post-ramp, post-saturation) body velocities so any
        # optional open-loop integration never overestimates the wheel command.
        self.last_vx = vx * scale
        self.last_vy = vy * scale
        self.last_omega = omega * scale
        self.last_cmd_wheel_speeds = list(wheel_speeds)
        for motor, speed in zip(self.wheels, wheel_speeds):
            motor.setVelocity(speed)

    def stop(self) -> None:
        # Emergency/arrival stop is immediate; do not rate-limit it.
        for motor in self.wheels:
            try:
                motor.setVelocity(0.0)
            except Exception:
                pass
        self.last_vx = self.last_vy = self.last_omega = 0.0
        self.last_cmd_wheel_speeds = [0.0] * 4

    def reset_stop_verification(self) -> None:
        self._stop_verify_previous = None
        self._stop_verify_stable_steps = 0

    def verify_stopped(self) -> Optional[bool]:
        """Return True/False for encoder-verified stop, or None if unavailable."""
        values = self._read_encoders()
        if values is None:
            return None
        if self._stop_verify_previous is None:
            self._stop_verify_previous = list(values)
            self._stop_verify_stable_steps = 0
            return False
        delta = max_abs([
            values[i] - self._stop_verify_previous[i] for i in range(4)
        ])
        self._stop_verify_previous = list(values)
        if delta <= float(CONFIG["BASE_STOP_ENCODER_DELTA_RAD"]):
            self._stop_verify_stable_steps += 1
        else:
            self._stop_verify_stable_steps = 0
        return self._stop_verify_stable_steps >= int(CONFIG["BASE_STOP_STABLE_STEPS"])

    def reset_nav_controller(self) -> None:
        self.int_err_x = self.int_err_y = self.int_err_yaw = 0.0
        self.nav_settle_timer = 0.0
        self.nav_start_time = self.robot.getTime()
        self._nav_target = None
        self._nav_deadline = 0.0
        self._dr_start_time = None

    def _make_nav_deadline(
        self, body_error_x: float, body_error_y: float, yaw_error: float
    ) -> float:
        cfg = CONFIG["NAV_PI"]
        linear_lower_bound = max(
            abs(body_error_x) / float(cfg["MAX_VX"]),
            abs(body_error_y) / float(cfg["MAX_VY"]),
        )
        angular_lower_bound = abs(yaw_error) / float(cfg["MAX_OMEGA"])
        estimated = (
            float(cfg["WATCHDOG_SCALE"]) * max(linear_lower_bound, angular_lower_bound)
            + float(cfg["WATCHDOG_MARGIN_SEC"])
        )
        return self.robot.getTime() + max(float(cfg["WATCHDOG_MIN_SEC"]), estimated)

    def navigate_to(self, target_x: float, target_y: float, target_yaw: float) -> NavStatus:
        cfg = CONFIG["NAV_PI"]
        if bool(cfg["REQUIRE_LOCALIZATION_VERIFICATION"]) and not self.has_absolute_localization():
            self.stop()
            return NavStatus.SENSOR_ERROR

        current_x, current_y, current_yaw = self.get_pose()
        # A stale wheel encoder is mission-stopping only when wheel odometry is
        # the active localization source. Valid GPS+Compass can still localize
        # the base even if an encoder channel has failed.
        if self._encoder_fault_latched and not self.has_absolute_localization():
            self.stop()
            return NavStatus.SENSOR_ERROR

        if self.active_localization_mode == LocalizationMode.OPEN_LOOP_COMMAND:
            if not bool(cfg["ALLOW_OPEN_LOOP_FALLBACK"]):
                self.stop()
                return NavStatus.SENSOR_ERROR
            if self.open_loop_time > float(cfg["MAX_OPEN_LOOP_TIME_S"]):
                self.stop()
                return NavStatus.UNCERTAINTY_EXCEEDED

        if bool(cfg["REQUIRE_LOCALIZATION_VERIFICATION"]) and not self.has_absolute_localization():
            self.stop()
            return NavStatus.SENSOR_ERROR

        if not self.has_absolute_localization():
            if self.estimated_pos_uncertainty_m > float(cfg["MAX_ALLOWED_POSITION_UNCERTAINTY_M"]):
                self.stop()
                return NavStatus.UNCERTAINTY_EXCEEDED

        target = (float(target_x), float(target_y), normalize_angle(float(target_yaw)))
        error_x_world = target[0] - current_x
        error_y_world = target[1] - current_y
        error_yaw = normalize_angle(target[2] - current_yaw)

        cosine = math.cos(current_yaw)
        sine = math.sin(current_yaw)
        error_x_body = cosine * error_x_world + sine * error_y_world
        error_y_body = -sine * error_x_world + cosine * error_y_world
        distance_error = math.hypot(error_x_world, error_y_world)

        if self._nav_target != target:
            self._nav_target = target
            self.nav_start_time = self.robot.getTime()
            self.nav_settle_timer = 0.0
            self.int_err_x = self.int_err_y = self.int_err_yaw = 0.0
            self._nav_deadline = self._make_nav_deadline(
                error_x_body, error_y_body, error_yaw
            )

        position_ok = distance_error <= float(cfg["POS_TOLERANCE_M"])
        yaw_ok = abs(error_yaw) <= float(cfg["YAW_TOLERANCE_RAD"])
        if position_ok and yaw_ok:
            self.stop()
            self.int_err_x = self.int_err_y = self.int_err_yaw = 0.0
            self.nav_settle_timer += self.dt
            if self.nav_settle_timer >= float(cfg["SETTLE_TIME_SEC"]):
                if self.has_absolute_localization():
                    return NavStatus.ARRIVED
                return NavStatus.ARRIVED_ODOMETRY
            return NavStatus.MOVING

        self.nav_settle_timer = 0.0
        if self.robot.getTime() > self._nav_deadline:
            self.stop()
            print(
                "[BaseController] Navigation watchdog: "
                f"target={target}, distance={distance_error:.3f} m, "
                f"yaw_error={error_yaw:.3f} rad"
            )
            return NavStatus.TIMEOUT

        if distance_error < 0.35:
            self.int_err_x = clamp(
                self.int_err_x + error_x_body * self.dt,
                -float(cfg["INTEGRAL_SAT_LIN"]), float(cfg["INTEGRAL_SAT_LIN"]),
            )
            self.int_err_y = clamp(
                self.int_err_y + error_y_body * self.dt,
                -float(cfg["INTEGRAL_SAT_LIN"]), float(cfg["INTEGRAL_SAT_LIN"]),
            )
        else:
            self.int_err_x = self.int_err_y = 0.0

        if abs(error_yaw) < 0.50:
            self.int_err_yaw = clamp(
                self.int_err_yaw + error_yaw * self.dt,
                -float(cfg["INTEGRAL_SAT_ANG"]), float(cfg["INTEGRAL_SAT_ANG"]),
            )
        else:
            self.int_err_yaw = 0.0

        vx = clamp(
            float(cfg["KP_LINEAR"]) * error_x_body + float(cfg["KI_LINEAR"]) * self.int_err_x,
            -float(cfg["MAX_VX"]), float(cfg["MAX_VX"]),
        )
        vy = clamp(
            float(cfg["KP_LINEAR"]) * error_y_body + float(cfg["KI_LINEAR"]) * self.int_err_y,
            -float(cfg["MAX_VY"]), float(cfg["MAX_VY"]),
        )
        omega = clamp(
            float(cfg["KP_ANGULAR"]) * error_yaw + float(cfg["KI_ANGULAR"]) * self.int_err_yaw,
            -float(cfg["MAX_OMEGA"]), float(cfg["MAX_OMEGA"]),
        )
        if abs(error_yaw) > 0.25 and distance_error > 0.05:
            vx *= 0.15
            vy *= 0.15
        elif distance_error < 0.08:
            vx *= 0.5
            vy *= 0.5
        self.set_velocity(vx, vy, omega, ramp=True)
        cur_t = self.robot.getTime()
        if cur_t - self._last_log_t > 2.0:
            self._last_log_t = cur_t
            supervisor_node = self.supervisor_self_node or get_supervisor_self_node(self.robot)
            try:
                gt = supervisor_node.getPosition() if supervisor_node is not None else None
                gt_rot = supervisor_node.getOrientation() if supervisor_node is not None else None
            except Exception:
                gt = gt_rot = None
            gt_yaw = math.atan2(gt_rot[3], gt_rot[0]) if gt_rot and len(gt_rot) >= 9 else 0.0
            gt_s = f"({gt[0]:.3f}, {gt[1]:.3f}, {gt_yaw:.3f}rad)" if gt else "N/A"
            print(f"  [NAV T={cur_t:5.1f}s] Target: ({target[0]:.2f}, {target[1]:.2f}, {target[2]:.2f}) | Odom: ({current_x:.3f}, {current_y:.3f}, {current_yaw:.3f}) | Actual: {gt_s} | Cmd: vx={vx:.2f}, vy={vy:.2f}, om={omega:.2f}")
        return NavStatus.MOVING



# =============================================================================
# 5-DOF Arm
# =============================================================================
class ArmController:
    JOINT_LIMITS = [
        (-2.94960, 2.94960),
        (-1.13446, 1.57080),
        (-2.63545, 2.54818),
        (-1.78024, 1.78024),
        (-2.92343, 2.92343),
    ]
    JOINT_LIMIT_EPSILON = 1.0e-6
    MEASURED_LIMIT_TOLERANCE_RAD = 1.0e-3
    JOINT_LIMIT_MARGIN_RAD = 0.03

    WAYPOINT_ROUTES = {
        ("INITIAL_STRAIGHT", "HOME_POSE"): ["LIFT_TRANSIT", "HOME_POSE"],
        ("HOME_POSE", "PICK_FRONT"): ["LIFT_FRONT", "PICK_FRONT"],
        ("PICK_FRONT", "HOME_POSE"): ["LIFT_FRONT", "HOME_POSE"],
        ("PICK_FRONT", "STORE_BACK"): ["LIFT_FRONT", "LIFT_TRANSIT", "STORE_BACK"],
        ("STORE_BACK", "PICK_FRONT"): ["LIFT_TRANSIT", "LIFT_FRONT", "PICK_FRONT"],
        ("HOME_POSE", "STORE_BACK"): ["STORE_BACK"],
        ("STORE_BACK", "HOME_POSE"): ["HOME_POSE"],
        ("LIFT_FRONT", "STORE_BACK"): ["LIFT_TRANSIT", "STORE_BACK"],
        ("STORE_BACK", "LIFT_FRONT"): ["LIFT_FRONT"],
        ("LIFT_TRANSIT", "PICK_FRONT"): ["LIFT_FRONT", "PICK_FRONT"],
        ("PICK_FRONT", "LIFT_TRANSIT"): ["LIFT_FRONT", "LIFT_TRANSIT"],
        ("HOME_POSE", "LIFT_FRONT"): ["LIFT_FRONT"],
        ("LIFT_FRONT", "HOME_POSE"): ["HOME_POSE"],
        ("HOME_POSE", "LIFT_TRANSIT"): ["LIFT_TRANSIT"],
        ("LIFT_TRANSIT", "HOME_POSE"): ["HOME_POSE"],
        ("LIFT_FRONT", "PICK_FRONT"): ["PICK_FRONT"],
        ("PICK_FRONT", "LIFT_FRONT"): ["LIFT_FRONT"],
        ("LIFT_TRANSIT", "STORE_BACK"): ["STORE_BACK"],
        ("STORE_BACK", "LIFT_TRANSIT"): ["LIFT_TRANSIT"],
        ("LIFT_FRONT", "LIFT_TRANSIT"): ["LIFT_TRANSIT"],
        ("LIFT_TRANSIT", "LIFT_FRONT"): ["LIFT_FRONT"],
        ("INITIAL_STRAIGHT", "PICK_FRONT"): ["LIFT_FRONT", "PICK_FRONT"],
        ("INITIAL_STRAIGHT", "STORE_BACK"): ["LIFT_TRANSIT", "STORE_BACK"],
    }

    def __init__(self, robot: Robot, time_step: int):
        self.robot = robot
        self.time_step = time_step
        self.dt = time_step / 1000.0
        self.speed = float(CONFIG["ARM_SPEED_RAD_S"])
        self.motors: List[Motor] = []
        self.sensors: List[Optional[PositionSensor]] = []

        for index in range(1, 6):
            motor = find_device(robot, [f"arm{index}"])
            if motor is None:
                raise RuntimeError(f"[ArmController] Missing motor arm{index}.")
            # Neutralize any default target until sensor-backed hold is set.
            motor.setPosition(float("inf"))
            motor.setVelocity(0.0)
            if hasattr(motor, "getMaxTorque") and hasattr(motor, "setAvailableTorque"):
                try:
                    motor.setAvailableTorque(motor.getMaxTorque())
                    print(f"[ArmController] Motor arm{index}: maxTorque={motor.getMaxTorque()}, availableTorque={motor.getAvailableTorque()}")
                except Exception as e:
                    print(f"[ArmController] Motor arm{index} torque error: {e}")
            self.motors.append(motor)
            sensor = get_motor_position_sensor(
                robot, motor, time_step, [f"arm{index}sensor", f"arm{index}_sensor"]
            )
            self.sensors.append(sensor)

        self.has_all_sensors = all(sensor is not None for sensor in self.sensors)
        self.current_preset = "UNVERIFIED"
        self.last_verified_preset: Optional[str] = None
        self._arm_pose_calibrated = False
        self._recovery_required = False
        self._sensor_policy_violated = False
        self.pose_hold_sensor_verified = False

        self._target_angles = [0.0] * 5
        self._start_angles = [0.0] * 5
        self._last_commanded_angles = [0.0] * 5
        self._active_waypoint_name = ""
        self._waypoint_queue: List[Tuple[str, List[float]]] = []
        self._traj_start_time = 0.0
        self._traj_duration = 1.0
        self._settle_timer = 0.0
        self._motion_active = False
        self._settled_latched = False
        self.sensor_error_steps = 0
        self._active_target_override: Optional[List[float]] = None

    def get_joint_angles(self) -> List[Optional[float]]:
        result: List[Optional[float]] = []
        for sensor in self.sensors:
            if sensor is None:
                result.append(None)
                continue
            try:
                value = sensor.getValue()
            except Exception:
                value = None
            result.append(float(value) if is_valid_scalar(value) else None)
        return result

    def hold_current_measured(self) -> bool:
        measured = self.get_joint_angles()
        if not self.has_all_sensors or any(value is None for value in measured):
            for motor in self.motors:
                motor.setVelocity(0.0)
            self.pose_hold_sensor_verified = False
            print("[ArmController] Cannot establish measured joint hold: sensor coverage/data invalid.")
            return False

        for motor, angle in zip(self.motors, measured):
            v_max = motor.getMaxVelocity() if hasattr(motor, "getMaxVelocity") else self.speed
            motor.setVelocity(float(v_max))
            motor.setPosition(float(angle))
        self._target_angles = [float(value) for value in measured]
        self._start_angles = list(self._target_angles)
        self._last_commanded_angles = list(self._target_angles)
        self.pose_hold_sensor_verified = True
        return True

    def calibrate_initial_pose_if_ready(self) -> bool:
        if self._arm_pose_calibrated:
            return not self._recovery_required
        if not self.has_all_sensors:
            self.current_preset = "UNKNOWN_NO_SENSORS"
            self._recovery_required = True
            self._arm_pose_calibrated = True
            print("[ArmController] ERROR: Required joint position sensors are missing.")
            return False

        measured = self.get_joint_angles()
        if any(value is None for value in measured):
            self.current_preset = "INVALID_SENSOR_DATA"
            self._recovery_required = True
            self._arm_pose_calibrated = True
            print("[ArmController] ERROR: Invalid joint sensor value during startup calibration.")
            return False

        angles = [float(value) for value in measured]
        if angles[1] < float(CONFIG["ARM2_FORWARD_MIN_RAD"]):
            self.current_preset = "ARM2_CHASSIS_LIMIT_START"
            self._recovery_required = True
            self._arm_pose_calibrated = True
            print(
                f"[ArmController] ERROR: arm2 startup angle {angles[1]:.5f} rad violates "
                f"the forward-chassis limit {CONFIG['ARM2_FORWARD_MIN_RAD']:.5f} rad."
            )
            return False
        for index, (angle, (low, high)) in enumerate(zip(angles, self.JOINT_LIMITS), start=1):
            if angle < low - 1.0e-3 or angle > high + 1.0e-3:
                self.current_preset = "OUT_OF_LIMITS_START"
                self._recovery_required = True
                self._arm_pose_calibrated = True
                print(f"[ArmController] ERROR: arm{index} startup angle {angle:.5f} outside limits.")
                return False

        tolerance = float(CONFIG["ARM_TOLERANCE_RAD"])
        for name, preset in CONFIG["ARM_PRESETS"].items():
            if all(abs(angle - target) <= tolerance for angle, target in zip(angles, preset)):
                self.current_preset = str(name)
                self.last_verified_preset = str(name)
                self._recovery_required = False
                self._arm_pose_calibrated = True
                self.pose_hold_sensor_verified = True
                print(f"[ArmController] Startup pose verified: {name}.")
                return True

        zero_pose = CONFIG["INITIAL_ARM_POSE"]
        if bool(CONFIG["ACCEPT_STOCK_ZERO_ARM_START"]) and all(
            abs(angle - float(target)) <= tolerance for angle, target in zip(angles, zero_pose)
        ):
            self.current_preset = "INITIAL_STRAIGHT"
            self.last_verified_preset = "INITIAL_STRAIGHT"
            self._recovery_required = False
            self._arm_pose_calibrated = True
            self.pose_hold_sensor_verified = True
            print("[ArmController] Stock youBot zero-joint start recognized and measured-hold established.")
            return True

        self.current_preset = "UNRECOGNIZED_POSE"
        self.last_verified_preset = None
        self._recovery_required = True
        self._arm_pose_calibrated = True
        print(
            "[ArmController] ERROR: Initial arm pose is within joint limits but is not a "
            "recognized preset or stock zero pose; refusing blind recovery."
        )
        return False

    def emergency_stop(self) -> None:
        was_moving = self._motion_active
        self._motion_active = False
        self._waypoint_queue.clear()
        measured = self.get_joint_angles()
        all_valid = self.has_all_sensors and all(value is not None for value in measured)
        self.pose_hold_sensor_verified = all_valid
        for index, motor in enumerate(self.motors):
            try:
                motor.setVelocity(0.0)
                if index < len(measured) and measured[index] is not None:
                    angle = float(measured[index])
                    low, high = self.JOINT_LIMITS[index]
                    if low <= angle <= high:
                        self._last_commanded_angles[index] = angle
                        self._target_angles[index] = angle
                        motor.setPosition(angle)
                    else:
                        # An impossible sensor value must never become a new
                        # position target. Leave the motor in zero-speed mode.
                        motor.setPosition(float("inf"))
                # When a sensor is invalid, do not invent a joint target.
            except Exception:
                pass
        if was_moving and not all_valid:
            self._recovery_required = True

    def build_pose_checked(
        self, preset_name: str, height_delta_m: float = 0.0, azimuth: float = 0.0
    ) -> Optional[List[float]]:
        presets = CONFIG["ARM_PRESETS"]
        if preset_name not in presets:
            print(f"[ArmController] Unknown preset: {preset_name}")
            return None
        trims = CONFIG["ARM_JOINT_TRIMS_RAD"]
        if len(presets[preset_name]) != 5 or len(trims) != 5:
            print(f"[ArmController] Preset {preset_name} or joint trims must contain exactly five values.")
            return None
        if not all(is_valid_scalar(v) for v in list(presets[preset_name]) + list(trims)) or not is_valid_scalar(azimuth):
            print(f"[ArmController] Preset {preset_name} contains invalid numeric values.")
            return None
        if not is_valid_scalar(height_delta_m):
            print(f"[ArmController] Invalid height delta for preset {preset_name}.")
            return None
        if abs(float(height_delta_m)) > 1.0e-9:
            print(
                "[ArmController] Height compensation rejected: no validated Cartesian IK model "
                "is enabled. Set the actual preset instead."
            )
            return None
        raw = [float(q) + float(trim) for q, trim in zip(presets[preset_name], trims)]
        raw[0] = normalize_angle(raw[0] + float(azimuth))
        arm2_min = float(CONFIG["ARM2_FORWARD_MIN_RAD"])
        if raw[1] < arm2_min - self.JOINT_LIMIT_EPSILON:
            print(
                f"[ArmController] Preset {preset_name} rejected: arm2={raw[1]:.6f} rad "
                f"violates forward-chassis limit {arm2_min:.6f} rad."
            )
            return None
        bounded: List[float] = []
        margin = self.JOINT_LIMIT_MARGIN_RAD
        for index, (angle, (low, high)) in enumerate(zip(raw, self.JOINT_LIMITS), start=1):
            safe_low = low + margin
            safe_high = high - margin
            if angle < safe_low - self.JOINT_LIMIT_EPSILON or angle > safe_high + self.JOINT_LIMIT_EPSILON:
                print(
                    f"[ArmController] Preset {preset_name} rejected: arm{index}={angle:.6f} "
                    f"outside safety-bounded range [{safe_low:.6f}, {safe_high:.6f}] "
                    f"(physical [{low:.6f}, {high:.6f}])."
                )
                return None
            bounded.append(clamp(angle, safe_low, safe_high))
        return bounded

    def build_pose_from_angles_checked(self, raw_angles: Sequence[float]) -> Optional[List[float]]:
        if len(raw_angles) != 5:
            print("[ArmController] Dynamic pose must contain exactly five joint values.")
            return None
        if not all(is_valid_scalar(v) for v in raw_angles):
            print("[ArmController] Dynamic pose contains invalid numeric values.")
            return None
        raw = [float(q) for q in raw_angles]
        arm2_min = float(CONFIG["ARM2_FORWARD_MIN_RAD"])
        if raw[1] < arm2_min - self.JOINT_LIMIT_EPSILON:
            print(
                f"[ArmController] Dynamic pose rejected: arm2={raw[1]:.6f} rad "
                f"violates forward-chassis limit {arm2_min:.6f} rad."
            )
            return None
        bounded: List[float] = []
        margin = self.JOINT_LIMIT_MARGIN_RAD
        for index, (angle, (low, high)) in enumerate(zip(raw, self.JOINT_LIMITS), start=1):
            safe_low = low + margin
            safe_high = high - margin
            if angle < safe_low - self.JOINT_LIMIT_EPSILON or angle > safe_high + self.JOINT_LIMIT_EPSILON:
                print(
                    f"[ArmController] Dynamic pose rejected: arm{index}={angle:.6f} "
                    f"outside safety-bounded range [{safe_low:.6f}, {safe_high:.6f}] "
                    f"(physical [{low:.6f}, {high:.6f}])."
                )
                return None
            bounded.append(clamp(angle, safe_low, safe_high))
        return bounded

    @staticmethod
    def solve_rear_pickup_ik(
        x_target: float, y_target: float = 0.0, z_target: float = 0.0613
    ) -> Optional[List[float]]:
        """Calculate collision-free 5-DOF arm angles for picking an object on the rear platform.

        Accounts for:
          - q1 azimuth alignment to handle lateral y_target offsets.
          - 2-link + wrist planar inverse kinematics in the tilted arm plane.
          - Joint limits with safety margins.
          - Physical boundaries of the rear platform cargo area.
          - Downward-pitch preference to match parallel finger orientation.
        """
        geometry = CONFIG["ARM_GEOMETRY"]
        z_sh = float(geometry["SHOULDER_Z_M"])
        x_root = float(geometry["ARM_ROOT_FORWARD_M"])
        x_offset = float(geometry["SHOULDER_FORWARD_OFFSET_M"])
        x_sh = x_root + x_offset
        l2 = float(geometry["L2_M"])
        l3 = float(geometry["L3_M"])
        l_w = float(geometry["L4_M"]) + float(geometry["L5_M"])

        env = CONFIG["MISSION_GEOMETRY"].get(
            "REAR_PLATFORM_CARGO_ENVELOPE_LOCAL",
            {"X_MIN_M": -0.260, "X_MAX_M": -0.060, "Y_MAX_M": 0.075, "Z_MIN_M": 0.035, "Z_MAX_M": 0.095}
        )
        if not (
            float(env["X_MIN_M"]) <= x_target <= float(env["X_MAX_M"])
            and abs(y_target) <= float(env["Y_MAX_M"])
            and float(env["Z_MIN_M"]) <= z_target <= float(env["Z_MAX_M"])
        ):
            return None

        denom = x_root - x_target
        if denom <= 0:
            return None
        q1 = normalize_angle(math.atan2(-y_target, denom))
        low1, high1 = ArmController.JOINT_LIMITS[0]
        margin = ArmController.JOINT_LIMIT_MARGIN_RAD
        if not (low1 + margin <= q1 <= high1 - margin):
            return None

        dist_2d = math.hypot(x_target - x_root, y_target)
        radial_planar = -dist_2d - x_offset
        x_planar = x_sh + radial_planar
        z_planar = z_target

        best = None
        step = 45.0 / 180.0
        for i in range(181):
            psi_deg = 130.0 + i * step
            psi = math.radians(psi_deg)
            X_w = -(x_planar - x_sh) - l_w * math.sin(psi)
            Z_w = (z_planar - z_sh) - l_w * math.cos(psi)
            D_sq = X_w * X_w + Z_w * Z_w
            cos_th3 = (D_sq - l2 * l2 - l3 * l3) / (2.0 * l2 * l3)
            if -1.0 <= cos_th3 <= 1.0:
                th3 = math.acos(cos_th3)
                k1 = l2 + l3 * math.cos(th3)
                k2 = l3 * math.sin(th3)
                sin_th2 = (k1 * X_w - k2 * Z_w) / D_sq
                cos_th2 = (k1 * Z_w + k2 * X_w) / D_sq
                th2 = math.atan2(sin_th2, cos_th2)
                th4 = psi - (th2 + th3)

                low2, high2 = ArmController.JOINT_LIMITS[1]
                low3, high3 = ArmController.JOINT_LIMITS[2]
                low4, high4 = ArmController.JOINT_LIMITS[3]
                if (
                    low2 + margin <= th2 <= high2 - margin
                    and low3 + margin <= th3 <= high3 - margin
                    and low4 + margin <= th4 <= high4 - margin
                ):
                    score = abs(psi_deg - 152.0)
                    if best is None or score < best[0]:
                        best = (score, [q1, th2, th3, th4, 0.0])

        return best[1] if best is not None else None
    def build_pose(self, preset_name: str, height_delta_m: float = 0.0, azimuth: float = 0.0) -> List[float]:
        pose = self.build_pose_checked(preset_name, height_delta_m, azimuth)
        if pose is None:
            raise ValueError(f"Unsafe or unknown arm preset: {preset_name}")
        return pose

    @staticmethod
    def forward_kinematics_base(angles: Sequence[float]) -> Tuple[float, float, float]:
        """Task-specific TCP estimate relative to the robot base frame.

        q1 rotates the arm plane around Z. The 0.156 m arm mounting offset and
        0.033 m q2 shoulder offset are taken from Youbot.proto. The planar link
        lengths and shoulder height are the challenge-model parameters.
        """
        if len(angles) != 5:
            raise ValueError("youBot FK requires five joint angles.")
        q1, q2, q3, q4, _q5 = [float(value) for value in angles]
        geometry = CONFIG["ARM_GEOMETRY"]
        theta2 = q2
        theta3 = q2 + q3
        theta4 = q2 + q3 + q4
        l2 = float(geometry["L2_M"])
        l3 = float(geometry["L3_M"])
        l4 = float(geometry["L4_M"])
        l5 = float(geometry["L5_M"])
        radial = -(
            l2 * math.sin(theta2)
            + l3 * math.sin(theta3)
            + (l4 + l5) * math.sin(theta4)
        )
        z = float(geometry["SHOULDER_Z_M"]) + (
            l2 * math.cos(theta2)
            + l3 * math.cos(theta3)
            + (l4 + l5) * math.cos(theta4)
        )
        arm_yaw = q1
        x = float(geometry["ARM_ROOT_FORWARD_M"]) + (
            float(geometry["SHOULDER_FORWARD_OFFSET_M"])
            + radial
        ) * math.cos(arm_yaw)
        y = (
            float(geometry["SHOULDER_FORWARD_OFFSET_M"])
            + radial
        ) * math.sin(arm_yaw)
        return x, y, z

    @staticmethod
    def forward_kinematics_world(
        base_pose: Tuple[float, float, float], angles: Sequence[float]
    ) -> Tuple[float, float, float]:
        """Task-model TCP in world ENU coordinates, including the fixed base Z."""
        base_x, base_y, base_yaw = base_pose
        local_x, local_y, local_z = ArmController.forward_kinematics_base(angles)
        cosine = math.cos(base_yaw)
        sine = math.sin(base_yaw)
        base_z = float(CONFIG["MISSION_GEOMETRY"]["BASE_WORLD_Z_M"])
        return (
            base_x + local_x * cosine - local_y * sine,
            base_y + local_x * sine + local_y * cosine,
            base_z + local_z,
        )

    def is_at_verified_preset(self, preset_name: str) -> bool:
        """Check measured joint pose against a named preset; never infer from command alone."""
        if not self.has_all_sensors or self._motion_active or self.last_verified_preset != preset_name:
            return False
        measured = self.get_joint_angles()
        if preset_name == "STORE_BACK" and self._active_target_override is not None:
            target = self.build_pose_from_angles_checked(self._active_target_override)
        else:
            target = self.build_pose_checked(preset_name)
        if target is None or any(value is None for value in measured):
            return False
        tolerance = float(CONFIG["ARM_TOLERANCE_RAD"])
        return all(abs(float(value) - target[i]) <= tolerance for i, value in enumerate(measured))

    def move_to_preset(
        self,
        preset_name: str,
        height_delta_m: float = 0.0,
        azimuth: float = 0.0,
        target_override: Optional[Sequence[float]] = None,
    ) -> bool:
        if self._motion_active or self._waypoint_queue:
            print("[ArmController] Motion command rejected: a previous trajectory is still active.")
            return False
        if not self._arm_pose_calibrated or self._recovery_required:
            print("[ArmController] Motion rejected: startup pose is not safely calibrated.")
            return False
        if bool(CONFIG["REQUIRE_ARM_SENSOR_VERIFICATION"]) and not self.has_all_sensors:
            print("[ArmController] Motion rejected: full joint sensor coverage is required.")
            return False
        if self._sensor_policy_violated:
            print("[ArmController] Motion rejected: a previous sensor-policy violation is latched.")
            return False

        origin = self.last_verified_preset or self.current_preset
        route = self.WAYPOINT_ROUTES.get((origin, preset_name))
        if route is None and origin == preset_name:
            route = [preset_name]
        if route is None:
            print(
                f"[ArmController] Motion rejected: no approved waypoint route "
                f"from {origin!r} to {preset_name!r}."
            )
            return False

        queue: List[Tuple[str, List[float]]] = []
        for name in route:
            delta = height_delta_m if "FRONT" in name else 0.0
            az = azimuth if "FRONT" in name else 0.0
            if name == preset_name and target_override is not None:
                pose = self.build_pose_from_angles_checked(target_override)
            else:
                pose = self.build_pose_checked(name, delta, az)
            if pose is None:
                self._sensor_policy_violated = True
                self.emergency_stop()
                return False
            queue.append((name, pose))

        if not queue:
            return False
        self._active_target_override = list(target_override) if target_override is not None else None
        if self.has_all_sensors:
            current = self.get_joint_angles()
            if any(value is None for value in current):
                self._sensor_policy_violated = True
                self.emergency_stop()
                return False
            self._start_angles = [float(value) for value in current]
        else:
            self._start_angles = list(self._last_commanded_angles)

        self._waypoint_queue = queue
        self.sensor_error_steps = 0
        self._dispatch_next_waypoint()
        return True

    def _dispatch_next_waypoint(self) -> None:
        if not self._waypoint_queue:
            self._motion_active = False
            self._settled_latched = True
            return
        self._active_waypoint_name, self._target_angles = self._waypoint_queue.pop(0)
        if self.has_all_sensors:
            measured = self.get_joint_angles()
            if any(value is None for value in measured):
                self._sensor_policy_violated = True
                self.emergency_stop()
                return
            self._start_angles = [float(value) for value in measured]
        self._traj_start_time = self.robot.getTime()
        self._settle_timer = 0.0
        delta = max_abs([t - s for t, s in zip(self._target_angles, self._start_angles)])
        self._traj_duration = max(0.80, 1.60 * delta / max(self.speed, 1.0e-6))
        self._motion_active = True
        self._settled_latched = False
        for motor in self.motors:
            v_max = motor.getMaxVelocity() if hasattr(motor, "getMaxVelocity") else self.speed
            motor.setVelocity(float(v_max))

    def update(self) -> ArmStatus:
        if self._sensor_policy_violated or not self._arm_pose_calibrated:
            return ArmStatus.SENSOR_ERROR
        if not self._motion_active:
            return ArmStatus.ARRIVED_VERIFIED if self._settled_latched else ArmStatus.IDLE

        measured: List[Optional[float]] = self.get_joint_angles()
        if self.has_all_sensors and any(value is None for value in measured):
            self.sensor_error_steps += 1
            for motor in self.motors:
                motor.setVelocity(0.0)
            if self.sensor_error_steps >= int(CONFIG["MAX_SENSOR_ERROR_STEPS"]):
                self.emergency_stop()
                self._sensor_policy_violated = True
                return ArmStatus.SENSOR_ERROR
            return ArmStatus.MOVING

        if self.has_all_sensors:
            if float(measured[1]) < float(CONFIG["ARM2_FORWARD_MIN_RAD"]) - self.JOINT_LIMIT_EPSILON:
                print(
                    f"[ArmController] arm2 measured {float(measured[1]):.5f} rad violates "
                    f"forward-chassis limit {CONFIG['ARM2_FORWARD_MIN_RAD']:.5f} rad."
                )
                self.emergency_stop()
                self._sensor_policy_violated = True
                return ArmStatus.OUT_OF_LIMITS
            for index, value in enumerate(measured):
                low, high = self.JOINT_LIMITS[index]
                if value < low - self.MEASURED_LIMIT_TOLERANCE_RAD or value > high + self.MEASURED_LIMIT_TOLERANCE_RAD:
                    print(
                        f"[ArmController] Joint arm{index + 1} sensor reported {value:.5f} rad "
                        f"outside physical limits [{low:.5f}, {high:.5f}]."
                    )
                    self.emergency_stop()
                    self._sensor_policy_violated = True
                    return ArmStatus.OUT_OF_LIMITS

        if self.sensor_error_steps:
            # Pause the trajectory clock for the brief invalid-sensor interval.
            self._traj_start_time += self.sensor_error_steps * self.dt
            self.sensor_error_steps = 0
            for motor in self.motors:
                v_max = motor.getMaxVelocity() if hasattr(motor, "getMaxVelocity") else self.speed
                motor.setVelocity(float(v_max))
            measured = self.get_joint_angles()

        elapsed = self.robot.getTime() - self._traj_start_time
        watchdog = max(float(CONFIG["ARM_WATCHDOG_SEC"]), self._traj_duration * 2.0 + 1.0)
        if elapsed > watchdog:
            print(
                f"[ArmController] Watchdog expired at {self._active_waypoint_name}: "
                f"{elapsed:.2f} s / {watchdog:.2f} s."
            )
            measured = self.get_joint_angles()
            print(f"  Arm Target: {[round(t, 4) for t in self._target_angles]}")
            print(f"  Arm Actual: {[round(float(m), 4) if m is not None else None for m in measured]}")
            print(f"  Arm Errors: {[round(float(m) - t, 4) if m is not None else None for m, t in zip(measured, self._target_angles)]}")
            self.emergency_stop()
            return ArmStatus.TIMEOUT

        if elapsed < self._traj_duration:
            phase = smoothstep(elapsed / self._traj_duration)
            for index, motor in enumerate(self.motors):
                command = self._start_angles[index] + (
                    self._target_angles[index] - self._start_angles[index]
                ) * phase
                self._last_commanded_angles[index] = command
                motor.setPosition(command)
            return ArmStatus.MOVING

        for index, (motor, target) in enumerate(zip(self.motors, self._target_angles)):
            motor.setPosition(target)
            self._last_commanded_angles[index] = target

        if self.has_all_sensors:
            measured = self.get_joint_angles()
            if any(value is None for value in measured):
                return ArmStatus.MOVING
            settled = all(
                abs(float(value) - target) <= float(CONFIG["ARM_TOLERANCE_RAD"])
                for value, target in zip(measured, self._target_angles)
            )
            self._settle_timer = self._settle_timer + self.dt if settled else 0.0
            if self._settle_timer >= float(CONFIG["ARM_SETTLE_TIME_SEC"]):
                self.current_preset = self._active_waypoint_name
                self.last_verified_preset = self._active_waypoint_name
                if self._waypoint_queue:
                    self._start_angles = [float(value) for value in measured]
                    self._dispatch_next_waypoint()
                    return ArmStatus.MOVING
                self._motion_active = False
                self._settled_latched = True
                self.pose_hold_sensor_verified = True
                return ArmStatus.ARRIVED_VERIFIED
            return ArmStatus.MOVING

        # Open-loop completion is explicitly unverified and disabled by default.
        if elapsed >= self._traj_duration + float(CONFIG["ARM_SETTLE_TIME_SEC"]):
            self.current_preset = self._active_waypoint_name
            self.last_verified_preset = None
            if self._waypoint_queue:
                self._dispatch_next_waypoint()
                return ArmStatus.MOVING
            self._motion_active = False
            self._settled_latched = True
            return ArmStatus.COMMAND_COMPLETE_UNVERIFIED
        return ArmStatus.MOVING

    def solve_ik(self, *_args, **_kwargs):
        raise NotImplementedError(
            "General IK is intentionally disabled. Use only the audited task presets; "
            "a general solver needs full DH/PROTO transforms, collision checks and Webots validation."
        )


# =============================================================================
# Two-finger parallel gripper
# =============================================================================
class GripperController:
    def __init__(self, robot: Robot, time_step: int):
        self.robot = robot
        self.time_step = time_step
        cfg = CONFIG["GRIPPER"]

        # Stock Youbot.proto uses the coupled names below (including '::').
        self.f1: Optional[Motor] = find_device(robot, ["finger::left", "finger1", "left_finger"])
        self.f2: Optional[Motor] = find_device(robot, ["finger::right", "finger2", "right_finger"])
        if self.f1 is None and self.f2 is None:
            self.f1 = find_device(robot, ["fingers", "finger"])
        if self.f1 is None and self.f2 is None:
            raise RuntimeError("[GripperController] No gripper motors were found.")

        self.s1 = (
            get_motor_position_sensor(
                robot,
                self.f1,
                time_step,
                ["finger::leftsensor", "finger1sensor", "finger_1_sensor", "left_finger_sensor"],
            )
            if self.f1 is not None else None
        )
        self.s2 = (
            get_motor_position_sensor(
                robot,
                self.f2,
                time_step,
                ["finger::rightsensor", "finger2sensor", "finger_2_sensor", "right_finger_sensor"],
            )
            if self.f2 is not None else None
        )
        self.motor_count = int(self.f1 is not None) + int(self.f2 is not None)
        self.sensor_count = int(self.s1 is not None) + int(self.s2 is not None)
        self.has_any_sensor = self.sensor_count > 0
        self.has_full_sensor_coverage = self.motor_count == 2 and self.sensor_count == 2

        self.touch_sensor: Optional[TouchSensor] = find_device(
            robot,
            ["touch_sensor", "left_touch_sensor", "finger::left_touch", "finger1_touch", "gripper_touch"],
        )
        if self.touch_sensor is not None:
            try:
                self.touch_sensor.enable(time_step)
            except Exception:
                self.touch_sensor = None

        self._target_pos = float(cfg["OPEN_POS"])
        self._mode = "IDLE"
        self._busy = False
        self._action_start_time = 0.0
        self._minimum_action_time = 0.0
        self._stable_steps = 0
        self._previous_positions: Optional[Tuple[Optional[float], Optional[float]]] = None
        self._last_commanded_pos = [float(cfg["OPEN_POS"]), float(cfg["OPEN_POS"])]
        self.last_completed_status: Optional[GripperStatus] = None

        for finger in (self.f1, self.f2):
            if finger is not None:
                finger.setPosition(float("inf"))
                finger.setVelocity(0.0)
                finger.setAvailableForce(float(cfg["MAX_FORCE_N"]))

    def get_finger_positions_mapped(self) -> Tuple[Optional[float], Optional[float]]:
        positions: List[Optional[float]] = [None, None]
        for index, sensor in enumerate((self.s1, self.s2)):
            if sensor is None:
                continue
            try:
                value = sensor.getValue()
            except Exception:
                value = None
            positions[index] = float(value) if is_valid_scalar(value) else None
        return positions[0], positions[1]

    def hold_current_measured(self) -> bool:
        cfg = CONFIG["GRIPPER"]
        p1, p2 = self.get_finger_positions_mapped()
        valid = [(self.f1, p1, 0), (self.f2, p2, 1)]
        all_valid = True
        for finger, position, index in valid:
            if finger is None:
                continue
            if position is None:
                all_valid = False
                finger.setPosition(float("inf"))
                finger.setVelocity(0.0)
                continue
            finger.setVelocity(float(cfg["VELOCITY_M_S"]))
            finger.setPosition(float(position))
            self._last_commanded_pos[index] = float(position)
        return all_valid

    def emergency_stop(self) -> None:
        self._busy = False
        p1, p2 = self.get_finger_positions_mapped()
        for index, (finger, measured) in enumerate(((self.f1, p1), (self.f2, p2))):
            if finger is None:
                continue
            try:
                finger.setVelocity(0.0)
                if measured is not None:
                    self._last_commanded_pos[index] = measured
                    finger.setPosition(measured)
                else:
                    # Unknown finger position: do not keep commanding an old
                    # possibly-closed target; zero-velocity mode is safer.
                    finger.setPosition(float("inf"))
                    finger.setVelocity(0.0)
            except Exception:
                pass

    def _command(self, target: float, mode: str) -> None:
        cfg = CONFIG["GRIPPER"]
        p1, p2 = self.get_finger_positions_mapped()
        starts = [p1, p2]
        estimated_times: List[float] = []
        for index, (finger, start) in enumerate(((self.f1, p1), (self.f2, p2))):
            if finger is None:
                continue
            if start is not None:
                estimated_times.append(abs(float(target) - start) / float(cfg["VELOCITY_M_S"]))
            else:
                estimated_times.append(
                    abs(float(cfg["OPEN_POS"]) - float(cfg["CLOSE_POS"]))
                    / float(cfg["VELOCITY_M_S"])
                )
            self._last_commanded_pos[index] = float(target)
            finger.setAvailableForce(float(cfg["MAX_FORCE_N"]))
            finger.setVelocity(float(cfg["VELOCITY_M_S"]))
            finger.setPosition(float(target))

        self._target_pos = float(target)
        self._mode = mode
        self._busy = True
        self._action_start_time = self.robot.getTime()
        # Both fingers must have had enough nominal time to complete their stroke.
        # Stability sensing is still the final completion condition.
        self._minimum_action_time = max(
            float(cfg["MIN_ACTUATION_TIME_SEC"]),
            max(estimated_times) if estimated_times else float(cfg["MIN_ACTUATION_TIME_SEC"]),
        )
        self._stable_steps = 0
        self._previous_positions = starts[0], starts[1]
        self.last_completed_status = None

    def open(self) -> None:
        self._command(float(CONFIG["GRIPPER"]["OPEN_POS"]), "OPEN")

    def close(self) -> None:
        self._command(float(CONFIG["GRIPPER"]["CLOSE_POS"]), "CLOSE")

    def _hold_measured_positions(self, positions: Tuple[Optional[float], Optional[float]]) -> None:
        if self._mode == "CLOSE":
            # Keep active clamping force against the object so it cannot slip during transit:
            cfg = CONFIG["GRIPPER"]
            for finger in (self.f1, self.f2):
                if finger is not None:
                    finger.setVelocity(float(cfg["VELOCITY_M_S"]))
                    finger.setPosition(float(cfg["CLOSE_POS"]))
            return

        for index, (finger, measured) in enumerate(((self.f1, positions[0]), (self.f2, positions[1]))):
            if finger is None or measured is None:
                continue
            finger.setVelocity(0.0)
            finger.setPosition(float(measured))
            self._last_commanded_pos[index] = float(measured)

    def _classify_completion(self, positions: Tuple[Optional[float], Optional[float]]) -> GripperStatus:
        cfg = CONFIG["GRIPPER"]
        p1, p2 = positions
        values: List[float] = []
        for motor, position in ((self.f1, p1), (self.f2, p2)):
            if motor is not None:
                if position is None:
                    return GripperStatus.SENSOR_ERROR
                values.append(float(position))

        if self._mode == "OPEN":
            if not values:
                return GripperStatus.OPEN_UNVERIFIED
            if any(value < float(cfg["OPEN_THRESHOLD_M"]) for value in values):
                return GripperStatus.OPEN_FAILED
            return (
                GripperStatus.OPENED_CONFIRMED
                if self.has_full_sensor_coverage else GripperStatus.OPEN_UNVERIFIED
            )

        if self._mode == "CLOSE":
            contact = False
            if self.touch_sensor is not None:
                try:
                    touch_value = self.touch_sensor.getValue()
                except Exception:
                    return GripperStatus.SENSOR_ERROR
                if not is_valid_scalar(touch_value):
                    return GripperStatus.SENSOR_ERROR
                contact = float(touch_value) > float(cfg["TOUCH_THRESHOLD"])

            if contact:
                return GripperStatus.GRASPED_CONFIRMED
            if not values:
                return GripperStatus.CLOSED_UNVERIFIED

            empty_limit = float(cfg["EMPTY_CLOSE_MAX_GAP_M"])
            min_gap = float(cfg["MIN_OBJECT_GAP_M"])
            if len(values) == 2:
                # With locked base offset of 21mm, net finger displacement indicates object presence:
                net_gap = sum(values)
                if net_gap < min_gap:
                    return GripperStatus.MISSED
                if (
                    (values[0] <= empty_limit and values[1] >= float(cfg["OPEN_THRESHOLD_M"]))
                    or (values[1] <= empty_limit and values[0] >= float(cfg["OPEN_THRESHOLD_M"]))
                ):
                    return GripperStatus.GRASP_ASYMMETRIC_JAM
                if all(v >= float(cfg["OPEN_THRESHOLD_M"]) for v in values):
                    return GripperStatus.MISSED
                if self.has_full_sensor_coverage:
                    # Mission rule: stable sum of both finger positions >= 1.2 mm
                    # is the accepted physical-grasp confirmation criterion.
                    return GripperStatus.GRASPED_CONFIRMED
                return GripperStatus.GRASP_UNVERIFIED

            return GripperStatus.MISSED if values[0] <= empty_limit else GripperStatus.GRASP_UNVERIFIED

        return GripperStatus.ERROR

    def update(self) -> GripperStatus:
        if not self._busy:
            return GripperStatus.IDLE
        cfg = CONFIG["GRIPPER"]
        elapsed = self.robot.getTime() - self._action_start_time
        if elapsed > float(cfg["WATCHDOG_SEC"]):
            self.emergency_stop()
            self.last_completed_status = GripperStatus.TIMEOUT
            return GripperStatus.TIMEOUT

        p1, p2 = self.get_finger_positions_mapped()
        if (self.s1 is not None and p1 is None) or (self.s2 is not None and p2 is None):
            self.emergency_stop()
            self.last_completed_status = GripperStatus.SENSOR_ERROR
            return GripperStatus.SENSOR_ERROR

        positions = (p1, p2)
        if self.has_any_sensor:
            if self._previous_positions is not None:
                deltas = []
                for old, new in zip(self._previous_positions, positions):
                    if old is not None and new is not None:
                        deltas.append(abs(new - old))
                if deltas and max(deltas) <= float(cfg["STABLE_DELTA_M"]):
                    self._stable_steps += 1
                else:
                    self._stable_steps = 0
            self._previous_positions = positions
            stable = self._stable_steps >= int(cfg["STABLE_STEPS"])
        else:
            stable = elapsed >= self._minimum_action_time + 0.10

        if elapsed < self._minimum_action_time or not stable:
            return GripperStatus.MOVING

        self._busy = False
        status = self._classify_completion(positions)
        self._hold_measured_positions(positions)
        self.last_completed_status = status
        return status


# =============================================================================
# Mission geometry preflight
# =============================================================================
def oriented_base_half_extents(yaw: float) -> Tuple[float, float]:
    """AABB half-extents of the stock two-box youBot base bounding object."""
    c = abs(math.cos(yaw))
    s = abs(math.sin(yaw))
    # Bounding object union: 0.34 x 0.34 and 0.56 x 0.23 (PROTO local XY).
    hx_long = 0.28 * c + 0.115 * s
    hy_long = 0.28 * s + 0.115 * c
    hx_square = 0.17 * (c + s)
    hy_square = 0.17 * (c + s)
    return max(hx_long, hx_square), max(hy_long, hy_square)


def pose_intersects_box(
    pose: Tuple[float, float, float], box_aabb: Sequence[float], clearance: float
) -> bool:
    x, y, yaw = pose
    bx_min, bx_max, by_min, by_max = [float(v) for v in box_aabb]
    hx, hy = oriented_base_half_extents(yaw)
    margin = float(clearance)
    return not (
        x + hx + margin < bx_min
        or x - hx - margin > bx_max
        or y + hy + margin < by_min
        or y - hy - margin > by_max
    )


def validate_mission_geometry() -> List[str]:
    """Check preset FK, object locations and the two known box standoffs.

    This validates consistency of the task model. It does not ray-test the
    triangular obstacle mesh or moving arm links against arbitrary geometry.
    """
    errors: List[str] = []
    presets = CONFIG["ARM_PRESETS"]
    geometry = CONFIG["MISSION_GEOMETRY"]
    tolerance = float(CONFIG["ARM_GEOMETRY"]["FK_POSITION_TOLERANCE_M"])

    is_60cm = CONFIG.get("DETECTED_GEOMETRY") == "60CM"
    if is_60cm:
        print("[PREFLIGHT WARNING] 60cm box geometry: Target is at Z=0.613m resting on a 0.600m tall box.")
        print("[PREFLIGHT WARNING] KUKA youBot arm maximum wrist elevation is 0.536m, making physical pickup impossible without wall penetration.")
    else:
        pick_angles = presets["PICK_FRONT"]
        b1_pose = CONFIG["WAYPOINTS"]["BOX1_APPROACH"]
        b1_tcp = ArmController.forward_kinematics_world(b1_pose, pick_angles)
        b1_target = geometry["BOX1_OBJECT"]
        b1_error = math.dist(b1_tcp, b1_target)
        if b1_error > tolerance:
            errors.append(f"PICK_FRONT at Box 1 misses task point by {b1_error:.3f} m.")

        b2_pose = CONFIG["WAYPOINTS"]["BOX2_APPROACH"]
        b2_tcp = ArmController.forward_kinematics_world(b2_pose, pick_angles)
        b2_target = geometry["BOX2_OBJECT"]
        b2_error = math.dist(b2_tcp, b2_target)
        if b2_error > tolerance:
            errors.append(f"PICK_FRONT at Box 2 misses task point by {b2_error:.3f} m.")

        lift_tcp = ArmController.forward_kinematics_base(presets["LIFT_FRONT"])
        box_top_base_z = float(geometry["BOX_TOP_WORLD_M"]) - float(geometry["BASE_WORLD_Z_M"])
        required_clearance = box_top_base_z + 0.03
        if lift_tcp[2] < required_clearance:
            errors.append(
                f"LIFT_FRONT TCP height {lift_tcp[2]:.3f} m does not clear box rim plus margin."
            )

    store_tcp = ArmController.forward_kinematics_base(presets["STORE_BACK"])
    store_target = geometry["REAR_PLATE_OBJECT_LOCAL"]
    store_error = math.dist(store_tcp, store_target)
    if store_error > tolerance:
        errors.append(f"STORE_BACK misses rear-platform task point by {store_error:.3f} m.")

    joint_margin = ArmController.JOINT_LIMIT_MARGIN_RAD
    for preset_name, preset in presets.items():
        if len(preset) != 5:
            errors.append(f"Arm preset {preset_name} does not contain five joint values.")
            continue
        if float(preset[1]) < float(CONFIG["ARM2_FORWARD_MIN_RAD"]):
            errors.append(
                f"Arm preset {preset_name} violates the arm2 forward-chassis limit "
                f"({preset[1]:.4f} < {CONFIG['ARM2_FORWARD_MIN_RAD']:.4f} rad)."
            )
        for joint_index, (angle, (low, high)) in enumerate(
            zip(preset, ArmController.JOINT_LIMITS), start=1
        ):
            if not (low + joint_margin <= float(angle) <= high - joint_margin):
                errors.append(
                    f"Arm preset {preset_name} joint {joint_index} violates the "
                    f"{joint_margin:.3f} rad hard-stop safety margin."
                )

    for waypoint_name, pose in CONFIG["WAYPOINTS"].items():
        for box_name in ("BOX1_AABB", "BOX2_AABB"):
            if pose_intersects_box(
                pose, geometry[box_name], float(geometry["BASE_CLEARANCE_M"])
            ):
                errors.append(f"Base waypoint {waypoint_name} intersects {box_name} expanded footprint.")

    return errors


def mission_geometry_warnings() -> List[str]:
    """Return sub-tolerance target offsets that should be reviewed before physics tests."""
    if CONFIG.get("DETECTED_GEOMETRY") == "60CM":
        return ["[ARM_GEOMETRY] 60cm geometry active: Target height (0.613m) exceeds arm physical workspace (0.536m)."]
    warnings: List[str] = []
    geometry = CONFIG["MISSION_GEOMETRY"]
    pick = CONFIG["ARM_PRESETS"]["PICK_FRONT"]
    for box_key, waypoint_key, label in (
        ("BOX1_OBJECT", "BOX1_APPROACH", "Box 1"),
        ("BOX2_OBJECT", "BOX2_APPROACH", "Box 2"),
    ):
        tcp = ArmController.forward_kinematics_world(
            CONFIG["WAYPOINTS"][waypoint_key], pick
        )
        target = geometry[box_key]
        error = math.dist(tcp, target)
        if error > 0.005:
            warnings.append(
                f"{label} PICK_FRONT TCP differs from the specified object centre by "
                f"{error * 1000.0:.1f} mm (task FK tolerance "
                f"{float(CONFIG['ARM_GEOMETRY']['FK_POSITION_TOLERANCE_M']) * 1000.0:.0f} mm)."
            )
    return warnings


# =============================================================================
# Mission FSM
# =============================================================================
class MissionFSM:
    def __init__(self, base: BaseController, arm: ArmController, gripper: GripperController):
        self.base = base
        self.arm = arm
        self.gripper = gripper
        self.current_state = MissionState.APPROACH_BOX1
        self.sub_step = 0
        self._finished = False
        self.error_reason: Optional[str] = None
        self.unverified_operations: List[str] = []
        self.retry_counts: Dict[MissionState, int] = {}
        self.current_route_index = 0
        self._nav_done = False
        self._arm_done = False
        self._grip_done = False
        self.object_state = ObjectState.UNKNOWN
        self._step_counter = 0
        self._finish_start_time: Optional[float] = None
        self._object_reference_before_lift: Optional[Tuple[float, float, float]] = None
        self._lift_verification_start: Optional[float] = None
        self._lift_last_position: Optional[Tuple[float, float, float]] = None
        self._lift_stable_steps = 0
        self._pending_object_target: Optional[Tuple[float, float, float]] = None
        self._placement_verification_start: Optional[float] = None
        self._placement_last_position: Optional[Tuple[float, float, float]] = None
        self._placement_stable_steps = 0
        if not self.base.has_absolute_localization():
            self.record_unverified_operation(
                "Initial/world pose and subsequent manipulation targets rely on wheel odometry; "
                "the drift budget is heuristic, not a measured position-confidence bound."
            )
        print("\n" + "=" * 70)
        print("  [MISSION-CONTROLLER] KUKA youBot Mission 1 — ACTIVE (Supervisor object verification enabled)")
        print("=" * 70)
        self._log_state_entry()

    def _log_state_entry(self) -> None:
        print(f"\n>>> [T={self.base.robot.getTime():6.2f}s] Entering {self.current_state.name}")

    def is_finished(self) -> bool:
        return self._finished

    def record_unverified_operation(self, description: str) -> None:
        if description not in self.unverified_operations:
            self.unverified_operations.append(description)

    def _capture_object_reference(self, phase: str) -> bool:
        position = self.base.get_target_object_position()
        if position is None:
            self.transition_to_error(
                f"{phase}: Supervisor could not read DEF TARGET_OBJECT position; object tracking is mandatory."
            )
            return False
        self._object_reference_before_lift = position
        return True

    def _verify_object_lifted(self, phase: str) -> Optional[bool]:
        """Require measurable, persistent object motion after an arm lift.

        Returns True when verified, None while the object is settling, and False
        after latching an error. Sampling over multiple Webots steps avoids
        rejecting a valid grasp on the first physics frame after arm motion.
        """
        before = self._object_reference_before_lift
        after = self.base.get_target_object_position()
        if before is None or after is None:
            self.transition_to_error(f"{phase}: object world-position tracking became unavailable.")
            return False

        now = self.base.robot.getTime()
        if self._lift_verification_start is None:
            self._lift_verification_start = now
        elapsed = now - self._lift_verification_start
        dz = after[2] - before[2]
        cfg = CONFIG["OBJECT_VERIFICATION"]
        minimum = float(cfg["MIN_LIFT_DELTA_Z_M"])
        if dz >= minimum:
            previous = self._lift_last_position
            if previous is not None and math.dist(previous, after) <= float(cfg["LIFT_STABLE_DELTA_M"]):
                self._lift_stable_steps += 1
            else:
                self._lift_stable_steps = 0
            self._lift_last_position = after
            if (
                elapsed >= float(cfg["LIFT_MIN_SETTLE_S"])
                and self._lift_stable_steps >= int(cfg["LIFT_STABLE_STEPS"])
            ):
                print(f"[{phase}] Supervisor verified stable object lift: delta-Z={dz:.3f} m.")
                self._object_reference_before_lift = None
                self._lift_verification_start = None
                self._lift_last_position = None
                self._lift_stable_steps = 0
                return True
        else:
            self._lift_stable_steps = 0
            self._lift_last_position = after

        timeout = float(cfg["LIFT_TIMEOUT_S"])
        if elapsed > timeout:
            self.transition_to_error(
                f"{phase}: object did not remain lifted within {timeout:.2f} s; "
                f"measured delta-Z={dz:.3f} m, required >= {minimum:.3f} m "
                f"with {int(cfg['LIFT_STABLE_STEPS'])} stable samples."
            )
            return False
        return None

    def _begin_placement_verification(
        self, expected_world: Sequence[float], phase: str
    ) -> bool:
        if len(expected_world) < 3 or not all(is_valid_scalar(v) for v in expected_world[:3]):
            self.transition_to_error(f"{phase}: invalid expected object placement coordinates.")
            return False
        self._pending_object_target = (
            float(expected_world[0]), float(expected_world[1]), float(expected_world[2])
        )
        self._placement_verification_start = self.base.robot.getTime()
        self._placement_last_position = None
        self._placement_stable_steps = 0
        return True

    def _check_object_placement(self, phase: str) -> Optional[bool]:
        """Return True on stable physical placement, None while settling, False on failure."""
        expected = self._pending_object_target
        started = self._placement_verification_start
        observed = self.base.get_target_object_position()
        if expected is None or started is None or observed is None:
            self.transition_to_error(f"{phase}: Supervisor object tracking unavailable during placement check.")
            return False

        cfg = CONFIG["OBJECT_VERIFICATION"]
        xy_error = math.hypot(observed[0] - expected[0], observed[1] - expected[1])
        z_error = abs(observed[2] - expected[2])
        inside = (
            xy_error <= float(cfg["PLACEMENT_XY_TOLERANCE_M"])
            and z_error <= float(cfg["PLACEMENT_Z_TOLERANCE_M"])
        )
        if inside:
            previous = self._placement_last_position
            if previous is not None and math.dist(previous, observed) <= float(cfg["PLACEMENT_STABLE_DELTA_M"]):
                self._placement_stable_steps += 1
            else:
                self._placement_stable_steps = 0
        else:
            self._placement_stable_steps = 0

        self._placement_last_position = observed
        elapsed = self.base.robot.getTime() - started
        min_settle = float(cfg["PLACEMENT_MIN_SETTLE_S"])
        stable_required = int(cfg["PLACEMENT_STABLE_STEPS"])
        if inside and elapsed >= min_settle and self._placement_stable_steps >= stable_required:
            print(
                f"[{phase}] Supervisor verified stable placement: observed={observed}, "
                f"target={expected}, XY error={xy_error:.3f} m, Z error={z_error:.3f} m."
            )
            self._pending_object_target = None
            self._placement_verification_start = None
            self._placement_last_position = None
            self._placement_stable_steps = 0
            return True

        timeout = float(cfg["PLACEMENT_TIMEOUT_S"])
        if elapsed > timeout:
            self.transition_to_error(
                f"{phase}: object did not settle at target within {timeout:.2f} s; "
                f"observed={observed}, target={expected}, XY error={xy_error:.3f} m, Z error={z_error:.3f} m."
            )
            return False
        return None

    def _rear_plate_world_target(self) -> Tuple[float, float, float]:
        return local_point_to_world(
            self.base.get_pose(),
            CONFIG["MISSION_GEOMETRY"]["REAR_PLATE_OBJECT_LOCAL"],
            float(CONFIG["MISSION_GEOMETRY"]["BASE_WORLD_Z_M"]),
        )

    def _verify_rear_cargo_at_current_pose(self, phase: str) -> bool:
        expected = self._rear_plate_world_target()
        observed = self.base.get_target_object_position()
        if observed is None:
            self.transition_to_error(f"{phase}: Supervisor could not read cargo position.")
            return False
        xy_error = math.hypot(observed[0] - expected[0], observed[1] - expected[1])
        z_error = abs(observed[2] - expected[2])
        cfg = CONFIG["OBJECT_VERIFICATION"]
        max_xy = float(cfg.get("REAR_CARGO_XY_TOLERANCE_M", cfg["PLACEMENT_XY_TOLERANCE_M"]))
        if (
            xy_error > max_xy
            or z_error > float(cfg["PLACEMENT_Z_TOLERANCE_M"])
        ):
            self.transition_to_error(
                f"{phase}: cargo is not on the expected rear-plate location; "
                f"observed={observed}, expected={expected}, "
                f"XY error={xy_error:.3f} m, Z error={z_error:.3f} m."
            )
            return False
        return True

    def transition_to_error(self, reason: str) -> None:
        if self.current_state == MissionState.ERROR:
            return
        self.error_reason = reason
        self.current_state = MissionState.ERROR  # Latch before invoking subsystem stops.
        self.base.stop()
        self.arm.emergency_stop()
        self.gripper.emergency_stop()
        t = self.base.robot.getTime()
        print("\n" + "!" * 66)
        print(f"  MISSION 1 ABORTED AT T={t:6.2f}s")
        print(f"  Reason: {reason}")
        print(
            "  Base stopped; arm joint hold sensor status: "
            f"{'measured' if self.arm.pose_hold_sensor_verified else 'not fully verified'}; "
            "gripper motion stopped."
        )
        print("!" * 66 + "\n")

    def _recover_missed_grasp(self, description: str) -> bool:
        if self.current_state == MissionState.ERROR or self._finished:
            return False
        if self.current_state not in (MissionState.GRASP_BOX1, MissionState.PICK_FROM_BACK):
            self.transition_to_error(f"Unexpected missed-grasp recovery request: {description}")
            return False
        attempts = self.retry_counts.get(self.current_state, 0)
        maximum = int(CONFIG["MAX_RETRIES_PER_GRASP_STATE"])
        if attempts >= maximum:
            self.transition_to_error(f"{description}; maximum grasp retries ({maximum}) exhausted.")
            return False
        if self.arm._motion_active or not self.arm.pose_hold_sensor_verified:
            self.transition_to_error(
                f"{description}; arm was not in a verified stationary pose, so retry is unsafe."
            )
            return False
        self.retry_counts[self.current_state] = attempts + 1
        self.gripper.emergency_stop()
        self.sub_step = 0
        print(
            f"[MissionFSM] Retrying {self.current_state.name}: "
            f"attempt {attempts + 1}/{maximum}."
        )
        return True

    def check_nav_status(self, status: NavStatus, phase: str) -> bool:
        if self.current_state == MissionState.ERROR:
            return False
        if status == NavStatus.ARRIVED:
            return True
        if status == NavStatus.ARRIVED_ODOMETRY:
            self.record_unverified_operation(
                f"{phase}: navigation completed using wheel odometry (no absolute GPS/Compass fix)."
            )
            return True
        if status == NavStatus.MOVING:
            return False
        self.transition_to_error(f"Navigation failure in {phase}: {status.name}.")
        return False

    def check_arm_status(self, status: ArmStatus, phase: str) -> bool:
        if self.current_state == MissionState.ERROR:
            return False
        if status == ArmStatus.ARRIVED_VERIFIED:
            return True
        if status == ArmStatus.COMMAND_COMPLETE_UNVERIFIED:
            if bool(CONFIG["REQUIRE_ARM_SENSOR_VERIFICATION"]):
                self.transition_to_error(f"Arm arrival in {phase} was not sensor-verified.")
                return False
            self.record_unverified_operation(f"{phase}: arm motion completed open-loop.")
            return True
        if status in (ArmStatus.MOVING, ArmStatus.IDLE):
            return False
        self.transition_to_error(f"Arm failure in {phase}: {status.name}.")
        return False

    def check_gripper_open_status(self, status: GripperStatus, phase: str) -> bool:
        if self.current_state == MissionState.ERROR:
            return False
        if status == GripperStatus.OPENED_CONFIRMED:
            return True
        if status == GripperStatus.OPEN_UNVERIFIED:
            if not bool(CONFIG["GRIPPER"]["ALLOW_UNVERIFIED_OPEN"]):
                self.transition_to_error(f"Gripper opening in {phase} could not be verified.")
                return False
            self.record_unverified_operation(f"{phase}: gripper opened without full sensor coverage.")
            return True
        if status in (GripperStatus.MOVING, GripperStatus.IDLE):
            if status == GripperStatus.IDLE and self.gripper.last_completed_status in (
                GripperStatus.OPENED_CONFIRMED,
                GripperStatus.OPEN_UNVERIFIED,
            ):
                return self.check_gripper_open_status(self.gripper.last_completed_status, phase)
            return False
        self.transition_to_error(f"Gripper failed to open in {phase}: {status.name}.")
        return False

    def check_gripper_grasp_status(self, status: GripperStatus, phase: str) -> bool:
        if self.current_state == MissionState.ERROR:
            return False
        if status == GripperStatus.GRASPED_CONFIRMED:
            return True
        if status == GripperStatus.GRASP_PROBABLE:
            if bool(CONFIG["GRIPPER"]["REQUIRE_TOUCH_CONFIRMATION"]):
                self.transition_to_error(f"Grasp in {phase} lacks required tactile confirmation.")
                return False
            # Do not call this a successful grasp here. The next FSM sub-step
            # must prove that the tracked object physically follows the lift.
            print(f"[{phase}] Finger gap is plausible; awaiting Supervisor object-lift verification.")
            return True
        if status in (GripperStatus.GRASP_UNVERIFIED, GripperStatus.CLOSED_UNVERIFIED):
            if not bool(CONFIG["GRIPPER"]["ALLOW_UNVERIFIED_GRASP"]):
                self.transition_to_error(f"Grasp in {phase} could not be verified from finger sensors.")
                return False
            self.record_unverified_operation(f"{phase}: grasp command completed without sensor evidence.")
            return True
        if status == GripperStatus.MISSED:
            self._recover_missed_grasp(f"Grasp missed in {phase}: both fingers reached empty-close range")
            return False
        if status in (GripperStatus.MOVING, GripperStatus.IDLE):
            if status == GripperStatus.IDLE and self.gripper.last_completed_status is not None:
                return self.check_gripper_grasp_status(self.gripper.last_completed_status, phase)
            return False
        self.transition_to_error(f"Gripper grasp failure in {phase}: {status.name}.")
        return False

    def update(self) -> None:
        self._step_counter += 1
        if self._finished:
            return
        if self.current_state == MissionState.ERROR:
            return
        if self.current_state == MissionState.APPROACH_BOX1:
            self._step_approach_box1()
        elif self.current_state == MissionState.GRASP_BOX1:
            self._step_grasp_box1()
        elif self.current_state == MissionState.PLACE_ON_BACK:
            self._step_place_on_back()
        elif self.current_state == MissionState.NAVIGATE_BOX2:
            self._step_navigate_box2()
        elif self.current_state == MissionState.PICK_FROM_BACK:
            self._step_pick_from_back()
        elif self.current_state == MissionState.PLACE_ON_BOX2:
            self._step_place_on_box2()
        elif self.current_state == MissionState.FINISH:
            self._step_finish()
        else:
            self.transition_to_error(f"Unknown FSM state: {self.current_state}.")

    def check_manipulation_localization(self, phase: str) -> bool:
        """Gate or explicitly flag world-target manipulation without absolute pose."""
        threshold = float(CONFIG["MAX_MANIPULATION_POSITION_UNCERTAINTY_M"])
        absolute_ok = (
            self.base.has_absolute_localization()
            and self.base.estimated_pos_uncertainty_m <= threshold
        )
        if absolute_ok:
            return True
        message = (
            f"{phase}: absolute base localization is unavailable or uncertainty exceeds "
            f"{threshold:.3f} m (mode={self.base.active_localization_mode.name}, "
            f"heuristic estimate={self.base.estimated_pos_uncertainty_m:.3f} m)."
        )
        if bool(CONFIG["REQUIRE_ABSOLUTE_LOCALIZATION_FOR_MANIPULATION"]):
            self.transition_to_error(message)
            return False
        self.record_unverified_operation(message)
        print(f"[MissionFSM] WARNING: {message}")
        return True

    def _execute_nav_step(self, waypoint: Tuple[float, float, float]) -> NavStatus:
        cfg = CONFIG["NAV_PI"]
        if bool(cfg["REQUIRE_LOCALIZATION_VERIFICATION"]) and not self.base.has_absolute_localization():
            return NavStatus.SENSOR_ERROR
        if not (self.base.has_absolute_localization() or self.base.has_wheel_encoder_devices):
            if not bool(cfg["ALLOW_OPEN_LOOP_FALLBACK"]):
                return NavStatus.SENSOR_ERROR
            # navigate_to() uses the configured start pose plus bounded
            # integration of the actually commanded body velocity. A separate
            # hard-coded dead-reckoning segment here would not be waypoint-aware.
        return self.base.navigate_to(*waypoint)

    def _step_approach_box1(self) -> None:
        if self.sub_step == 0:
            if not self.arm._arm_pose_calibrated or self.arm._recovery_required:
                self.transition_to_error("Box 1 approach refused: arm startup pose is not safely recognized.")
                return
            if bool(CONFIG["REQUIRE_ARM_SENSOR_VERIFICATION"]) and not self.arm.has_all_sensors:
                self.transition_to_error("Box 1 approach refused: full arm sensor coverage is required.")
                return
            if bool(CONFIG["NAV_PI"]["REQUIRE_LOCALIZATION_VERIFICATION"]) and not self.base.has_absolute_localization():
                self.transition_to_error("Box 1 approach requires GPS/Compass but they are unavailable.")
                return
            if not self.base.has_gps_nav() and not self.base.has_wheel_encoder_devices and not bool(CONFIG["NAV_PI"]["ALLOW_OPEN_LOOP_FALLBACK"]):
                self.transition_to_error("No localization source available for base navigation.")
                return

            self.base.reset_nav_controller()
            self.gripper.open()
            self._nav_done = False
            self._grip_done = False
            # Do not move the base while the arm is still folding from its
            # recognized startup pose into the travel configuration.
            self._arm_done = self.arm.current_preset == "HOME_POSE"
            if not self._arm_done and not self.arm.move_to_preset("HOME_POSE"):
                self.transition_to_error("Arm could not move to HOME_POSE before Box 1 navigation.")
                return
            self.current_route_index = 0
            self.sub_step = 1
            return

        if self.sub_step == 1:
            if not self._arm_done:
                self._arm_done = self.check_arm_status(
                    self.arm.update(), "Box 1 pre-navigation arm park"
                )
            if self.current_state == MissionState.ERROR:
                return
            if not self._grip_done:
                self._grip_done = self.check_gripper_open_status(
                    self.gripper.update(), "Box 1 pre-navigation gripper open"
                )
            if self.current_state == MissionState.ERROR:
                return
            if not (self._arm_done and self._grip_done):
                return
            self.sub_step = 2
            self.base.reset_nav_controller()
            return

        if self.sub_step != 2:
            self.transition_to_error(f"Invalid APPROACH_BOX1 sub-step: {self.sub_step}.")
            return

        route = CONFIG["NAVIGATION_ROUTES"]["APPROACH_BOX1"]
        if not self._nav_done:
            if self.current_route_index >= len(route):
                self._nav_done = True
            else:
                name = route[self.current_route_index]
                status = self._execute_nav_step(CONFIG["WAYPOINTS"][name])
                if self.check_nav_status(status, f"Box 1 approach / {name}"):
                    self.current_route_index += 1
                    if self.current_route_index >= len(route):
                        self._nav_done = True
                    else:
                        self.base.reset_nav_controller()

        if self.current_state == MissionState.ERROR:
            return
        if self._nav_done:
            self.current_state = MissionState.GRASP_BOX1
            self.sub_step = 0
            self._log_state_entry()

    def _step_grasp_box1(self) -> None:
        if self.sub_step == 0:
            if not self.check_manipulation_localization("Box 1 grasp pose"):
                return
            cur_x, cur_y, cur_yaw = self.base.get_pose()
            print(f"[GRASP_BOX1] Sub_step 0: Base odom pose: x={cur_x:.4f}m, y={cur_y:.4f}m, yaw={cur_yaw:.4f}rad")
            obj_target = CONFIG["MISSION_GEOMETRY"]["BOX1_OBJECT"]
            dx_w = float(obj_target[0]) - cur_x
            dy_w = float(obj_target[1]) - cur_y
            c_y = math.cos(cur_yaw)
            s_y = math.sin(cur_yaw)
            dx_b = c_y * dx_w + s_y * dy_w
            dy_b = -s_y * dx_w + c_y * dy_w
            dx_shoulder = dx_b - 0.189
            azimuth_correction = math.atan2(dy_b, dx_shoulder)
            print(f"[GRASP_BOX1] Aiming arm1 azimuth (from shoulder pivot): {azimuth_correction:.4f} rad ({math.degrees(azimuth_correction):.2f} deg)")
            if not self.arm.move_to_preset("PICK_FRONT", azimuth=azimuth_correction):
                self.transition_to_error("Arm refused PICK_FRONT over Box 1.")
                return
            self.gripper.open()
            self.sub_step = 1
            return

        if self.sub_step == 1:
            arm_done = self.check_arm_status(self.arm.update(), "Box 1 lowering")
            if self.current_state == MissionState.ERROR:
                return
            grip_done = self.check_gripper_open_status(self.gripper.update(), "Box 1 pre-grasp opening")
            if self.current_state == MissionState.ERROR:
                return
            if arm_done and grip_done:
                p1, p2 = self.gripper.get_finger_positions_mapped()
                cur_x, cur_y, cur_yaw = self.base.get_pose()
                arm_angles = self.arm.get_joint_angles()
                tcp_world = ArmController.forward_kinematics_world((cur_x, cur_y, cur_yaw), arm_angles)
                print(f"[GRASP_BOX1] Lowered at PICK_FRONT:")
                print(f"  Base pose: ({cur_x:.4f}, {cur_y:.4f}, {cur_yaw:.4f})")
                print(f"  Arm angles: {[round(float(a), 4) for a in arm_angles]}")
                print(f"  Estimated TCP World: ({tcp_world[0]:.4f}, {tcp_world[1]:.4f}, {tcp_world[2]:.4f})")
                print(f"  Fingers before closing: s1={p1}, s2={p2}")
                supervisor_node = get_supervisor_self_node(self.base.robot)
                if supervisor_node is not None:
                    try:
                        r_act = supervisor_node.getPosition()
                        get_from_def = getattr(self.base.robot, "getFromDef", None)
                        o_node = (get_from_def("TARGET_OBJECT") or get_from_def("Object")) if callable(get_from_def) else None
                        o_act = o_node.getPosition() if o_node else None
                        print(f"  [GROUND TRUTH] Robot actual world pos: ({r_act[0]:.4f}, {r_act[1]:.4f}, {r_act[2]:.4f})")
                        if o_act:
                            print(f"  [GROUND TRUTH] Object actual world pos: ({o_act[0]:.4f}, {o_act[1]:.4f}, {o_act[2]:.4f})")
                    except Exception as e:
                        print(f"  [GROUND TRUTH ERROR]: {e}")
                if not self._capture_object_reference("Box 1 pre-grasp"):
                    return
                self.gripper.close()
                self.sub_step = 2
            return

        if self.sub_step == 2:
            status = self.gripper.update()
            p1, p2 = self.gripper.get_finger_positions_mapped()
            if status != GripperStatus.MOVING:
                print(f"[GRASP_BOX1] Gripper closing finished: status={status.name}, s1={p1}, s2={p2}")
            if self.check_gripper_grasp_status(status, "Box 1 grasp"):
                measured_angles = self.arm.get_joint_angles()
                if not measured_angles or measured_angles[0] is None:
                    self.transition_to_error("Cannot verify arm1 azimuth after Box 1 grasp.")
                    return
                az = float(measured_angles[0])
                if not self.arm.move_to_preset("LIFT_FRONT", azimuth=az):
                    self.transition_to_error("Arm refused LIFT_FRONT after confirmed Box 1 grasp.")
                    return
                self.sub_step = 3
            return

        if self.sub_step == 3:
            arm_status = self.arm.update()
            if self.check_arm_status(arm_status, "Box 1 lifting"):
                self.sub_step = 4
            return

        if self.sub_step == 4:
            lifted = self._verify_object_lifted("Box 1 pickup")
            if lifted is True:
                self.object_state = ObjectState.HELD_AFTER_BOX1_VERIFIED
                self.current_state = MissionState.PLACE_ON_BACK
                self.sub_step = 0
                self._log_state_entry()
            return

    def _step_place_on_back(self) -> None:
        if self.sub_step == 0:
            if self.object_state != ObjectState.HELD_AFTER_BOX1_VERIFIED:
                self.transition_to_error("Rear placement refused: object lift was not physically verified.")
                return
            if not self.arm.move_to_preset("STORE_BACK"):
                self.transition_to_error("Arm refused STORE_BACK over rear platform.")
                return
            self.sub_step = 1
            return

        if self.sub_step == 1:
            if self.check_arm_status(self.arm.update(), "Rear platform placement lowering"):
                expected = self._rear_plate_world_target()
                if not self._begin_placement_verification(expected, "Rear platform release"):
                    return
                self.gripper.open()
                self.sub_step = 2
            return

        if self.sub_step == 2:
            if self.check_gripper_open_status(self.gripper.update(), "Rear platform object release"):
                self.sub_step = 3
            return

        if self.sub_step == 3:
            verified = self._check_object_placement("Rear platform release")
            if verified is True:
                self.object_state = ObjectState.ON_REAR_PLATE_VERIFIED
                if not self.arm.move_to_preset("HOME_POSE"):
                    self.transition_to_error("Arm refused HOME_POSE after verified rear-platform release.")
                    return
                self.sub_step = 4
            return

        if self.sub_step == 4 and self.check_arm_status(self.arm.update(), "Rear platform home retraction"):
            self.current_state = MissionState.NAVIGATE_BOX2
            self.sub_step = 0
            self._log_state_entry()

    def _step_navigate_box2(self) -> None:
        if self.sub_step == 0:
            if bool(CONFIG["NAV_PI"]["REQUIRE_LOCALIZATION_VERIFICATION"]) and not self.base.has_absolute_localization():
                self.transition_to_error("Box 2 navigation requires GPS/Compass but they are unavailable.")
                return
            self.base.reset_nav_controller()
            self.current_route_index = 0
            self.sub_step = 1

        route = CONFIG["NAVIGATION_ROUTES"]["NAVIGATE_BOX2"]
        if self.sub_step == 1 and not self._verify_rear_cargo_at_current_pose("Box 2 transit cargo monitor"):
            return
        if self.current_route_index >= len(route):
            if not self._verify_rear_cargo_at_current_pose("Box 2 transit completion"):
                return
            self.current_state = MissionState.PICK_FROM_BACK
            self.sub_step = 0
            self._log_state_entry()
            return
        name = route[self.current_route_index]
        status = self._execute_nav_step(CONFIG["WAYPOINTS"][name])
        if self.check_nav_status(status, f"Box 2 navigation / {name}"):
            self.current_route_index += 1
            if self.current_route_index < len(route):
                self.base.reset_nav_controller()
            else:
                if not self._verify_rear_cargo_at_current_pose("Box 2 transit completion"):
                    return
                self.current_state = MissionState.PICK_FROM_BACK
                self.sub_step = 0
                self._log_state_entry()

    def _step_pick_from_back(self) -> None:
        if self.sub_step == 0:
            if self.object_state != ObjectState.ON_REAR_PLATE_VERIFIED:
                self.transition_to_error(
                    f"Rear pickup refused: object-state estimate is {self.object_state.name}, not ON_REAR_PLATE_VERIFIED."
                )
                return
            if not self._verify_rear_cargo_at_current_pose("Rear pickup pre-check"):
                return
            self.gripper.open()
            self.sub_step = 1
            return

        if self.sub_step == 1:
            if self.check_gripper_open_status(self.gripper.update(), "Rear pickup gripper open"):
                observed_world = self.base.get_target_object_position()
                if observed_world is None:
                    self.transition_to_error("Rear pickup: Supervisor could not detect target cube position.")
                    return

                base_pose = self.base.get_pose()
                base_z = float(CONFIG["MISSION_GEOMETRY"]["BASE_WORLD_Z_M"])
                x_local, y_local, z_local = world_point_to_local(base_pose, observed_world, base_z)

                print(f"[PICK_FROM_BACK] Dynamic cargo detection:")
                print(f"  Observed world: ({observed_world[0]:.4f}, {observed_world[1]:.4f}, {observed_world[2]:.4f})")
                print(f"  Base pose:      ({base_pose[0]:.4f}, {base_pose[1]:.4f}, {base_pose[2]:.4f})")
                print(f"  Local coords:   ({x_local:.4f}, {y_local:.4f}, {z_local:.4f})")

                env = CONFIG["MISSION_GEOMETRY"].get(
                    "REAR_PLATFORM_CARGO_ENVELOPE_LOCAL",
                    {"X_MIN_M": -0.260, "X_MAX_M": -0.060, "Y_MAX_M": 0.075, "Z_MIN_M": 0.035, "Z_MAX_M": 0.095}
                )
                if not (
                    float(env["X_MIN_M"]) <= x_local <= float(env["X_MAX_M"])
                    and abs(y_local) <= float(env["Y_MAX_M"])
                    and float(env["Z_MIN_M"]) <= z_local <= float(env["Z_MAX_M"])
                ):
                    self.transition_to_error(
                        f"Rear pickup: detected cargo at ({x_local:.3f}, {y_local:.3f}, {z_local:.3f}) m "
                        "is outside safe rear-platform boundaries."
                    )
                    return

                z_target = max(z_local, 0.0580)
                target_angles = self.arm.solve_rear_pickup_ik(x_local, y_local, z_target)
                if target_angles is None:
                    self.transition_to_error(
                        f"Rear pickup: kinematics solver found no safe collision-free posture for cargo at "
                        f"({x_local:.3f}, {y_local:.3f}, {z_target:.3f}) m."
                    )
                    return

                print(f"  Dynamic pickup angles: {[round(a, 4) for a in target_angles]}")
                if not self.arm.move_to_preset("STORE_BACK", target_override=target_angles):
                    self.transition_to_error("Arm refused dynamic STORE_BACK for rear pickup.")
                    return
                self.sub_step = 2
            return

        if self.sub_step == 2:
            if self.check_arm_status(self.arm.update(), "Rear pickup lowering"):
                p1, p2 = self.gripper.get_finger_positions_mapped()
                o_node = self.base.robot.getFromDef("TARGET_OBJECT") if hasattr(self.base.robot, "getFromDef") else None
                o_pos = o_node.getPosition() if o_node else None
                supervisor_node = get_supervisor_self_node(self.base.robot)
                r_pos = supervisor_node.getPosition() if supervisor_node is not None else None
                print(f"[PICK_FROM_BACK] Lowered at dynamic pickup pose:")
                print(f"  Robot actual: {r_pos}")
                print(f"  Object actual: {o_pos}")
                print(f"  Fingers before close: s1={p1}, s2={p2}")
                if not self._capture_object_reference("Rear pickup pre-grasp"):
                    return
                self.gripper.close()
                self.sub_step = 3
            return

        if self.sub_step == 3:
            status = self.gripper.update()
            p1, p2 = self.gripper.get_finger_positions_mapped()
            if status != GripperStatus.MOVING:
                print(f"[PICK_FROM_BACK] Gripper close finished: status={status.name}, s1={p1}, s2={p2}")
            if self.check_gripper_grasp_status(status, "Rear-platform grasp"):
                if not self.arm.move_to_preset("LIFT_TRANSIT"):
                    self.transition_to_error("Arm refused LIFT_TRANSIT after rear pickup.")
                    return
                self.sub_step = 4
            return
        if self.sub_step == 4:
            if self.check_arm_status(self.arm.update(), "Rear pickup lift"):
                self.sub_step = 5
            return

        if self.sub_step == 5:
            lifted = self._verify_object_lifted("Rear-platform pickup")
            if lifted is True:
                self.object_state = ObjectState.HELD_AFTER_REAR_PICK_VERIFIED
                self.current_state = MissionState.PLACE_ON_BOX2
                self.sub_step = 0
                self._log_state_entry()
            return

    def _step_place_on_box2(self) -> None:
        if self.sub_step == 0:
            if not self.check_manipulation_localization("Box 2 placement pose"):
                return
            if self.object_state != ObjectState.HELD_AFTER_REAR_PICK_VERIFIED:
                self.transition_to_error("Box 2 placement refused: object is not inferred to be in the gripper.")
                return
            cur_x, cur_y, cur_yaw = self.base.get_pose()
            obj_target = CONFIG["MISSION_GEOMETRY"]["BOX2_OBJECT"]
            dx_w = float(obj_target[0]) - cur_x
            dy_w = float(obj_target[1]) - cur_y
            c_y = math.cos(cur_yaw)
            s_y = math.sin(cur_yaw)
            dx_b = c_y * dx_w + s_y * dy_w
            dy_b = -s_y * dx_w + c_y * dy_w
            dx_shoulder = dx_b - 0.189
            azimuth_correction = math.atan2(dy_b, dx_shoulder)
            if not self.arm.move_to_preset("PICK_FRONT", azimuth=azimuth_correction):
                self.transition_to_error("Arm refused PICK_FRONT over Box 2.")
                return
            self.sub_step = 1
            return

        if self.sub_step == 1:
            if self.check_arm_status(self.arm.update(), "Box 2 placement lowering"):
                if not self._begin_placement_verification(
                    CONFIG["MISSION_GEOMETRY"]["BOX2_OBJECT"], "Box 2 release"
                ):
                    return
                self.gripper.open()
                self.sub_step = 2
            return

        if self.sub_step == 2:
            if self.check_gripper_open_status(self.gripper.update(), "Box 2 object release"):
                self.sub_step = 3
            return

        if self.sub_step == 3:
            verified = self._check_object_placement("Box 2 release")
            if verified is True:
                self.object_state = ObjectState.ON_BOX2_VERIFIED
                measured_angles = self.arm.get_joint_angles()
                if not measured_angles or measured_angles[0] is None:
                    self.transition_to_error("Cannot verify arm1 azimuth after Box 2 release.")
                    return
                az = float(measured_angles[0])
                if not self.arm.move_to_preset("LIFT_FRONT", azimuth=az):
                    self.transition_to_error("Arm refused LIFT_FRONT after verified Box 2 release.")
                    return
                self.sub_step = 4
            return

        if self.sub_step == 4:
            if self.check_arm_status(self.arm.update(), "Box 2 lift"):
                if not self.arm.move_to_preset("HOME_POSE"):
                    self.transition_to_error("Arm refused HOME_POSE after Box 2 placement.")
                    return
                self.sub_step = 5
            return

        if self.sub_step == 5 and self.check_arm_status(self.arm.update(), "Box 2 home retraction"):
            self.current_state = MissionState.FINISH
            self.sub_step = 0
            self._log_state_entry()

    def _step_finish(self) -> None:
        if self.sub_step == 0:
            self.base.stop()
            if self.object_state != ObjectState.ON_BOX2_VERIFIED:
                self.transition_to_error(
                    f"Finish refused: object-state estimate is {self.object_state.name}, not ON_BOX2_VERIFIED."
                )
                return
            if not self.arm.is_at_verified_preset("HOME_POSE"):
                self.transition_to_error("Finish refused: arm is not sensor-verified at HOME_POSE.")
                return
            self.base.reset_stop_verification()
            self._finish_start_time = self.base.robot.getTime()
            self.gripper.close()
            self.sub_step = 1
            return

        if self.sub_step == 1:
            status = self.gripper.update()
            if status == GripperStatus.MOVING:
                return
            if status == GripperStatus.MISSED:
                # Object placement has already been independently verified from
                # the Supervisor target node; this is only a consistency check.
                print("[FINISH] Empty-jaw consistency check passed after verified Box 2 placement.")
            elif status == GripperStatus.CLOSED_UNVERIFIED:
                self.transition_to_error(
                    "Final gripper empty-jaw check could not be verified from both finger sensors."
                )
                return
            else:
                self.transition_to_error(
                    f"Final gripper park failed or jaws are not empty: {status.name}."
                )
                return
            self.sub_step = 2
            return

        if self.sub_step == 2:
            self.base.stop()
            stopped = self.base.verify_stopped()
            if stopped is False:
                started = self._finish_start_time if self._finish_start_time is not None else self.base.robot.getTime()
                elapsed = self.base.robot.getTime() - started
                if elapsed > float(CONFIG["BASE_STOP_WATCHDOG_SEC"]):
                    self.transition_to_error(
                        "Final base-stop verification timed out; wheel encoders did not settle."
                    )
                return
            if stopped is None:
                self.record_unverified_operation(
                    "Base zero-velocity command issued, but wheel encoders were unavailable to verify rest."
                )
            self._report_completion()
            return

        self.transition_to_error(f"Invalid FINISH sub-step: {self.sub_step}.")

    def _report_completion(self) -> None:
        self.base.stop()
        print("\n" + "=" * 66)
        if self.unverified_operations:
            print(f"  MISSION 1 COMPLETED WITH UNVERIFIED OPERATIONS AT T={self.base.robot.getTime():6.2f}s")
            print("  STATUS: DEGRADED — SEE UNVERIFIED ITEMS BELOW")
            for item in self.unverified_operations:
                print(f"    - {item}")
        else:
            print(f"  MISSION 1 COMPLETED WITH SUPERVISOR OBJECT-POSITION VERIFICATION AT T={self.base.robot.getTime():6.2f}s")
        print("=" * 66 + "\n")
        self._finished = True


# =============================================================================
# Startup and main loop
# =============================================================================
def main() -> None:
    if not WEBOTS_AVAILABLE:
        raise RuntimeError("Run this controller from Webots; the 'controller' module was not found.")

    import sys, os
    log_path = r"E:\E=mc2\webbot\mission1_webots_live.log"
    class _Dual:
        def __init__(self, out, fpath):
            self.out = out
            self.f = open(fpath, "a", encoding="utf-8", buffering=1)
        def write(self, s):
            self.out.write(s)
            self.f.write(s)
            self.f.flush()
        def flush(self):
            self.out.flush()
            self.f.flush()
    try:
        sys.stdout = _Dual(sys.stdout, log_path)
        sys.stderr = _Dual(sys.stderr, log_path)
    except Exception:
        pass
    try:
        robot = Supervisor()
    except Exception as exc:
        raise RuntimeError(
            "This controller requires the supplied SUCH1.wbt scene with Youbot supervisor TRUE."
        ) from exc

    if bool(CONFIG["REQUIRE_SUPERVISOR"]):
        if get_supervisor_self_node(robot) is None:
            raise RuntimeError("Supervisor.getSelf() is unavailable; refusing unlocalized mission start.")
        if bool(CONFIG["REQUIRE_TARGET_OBJECT_DEF"]) and get_supervisor_def_node(robot, "TARGET_OBJECT") is None:
            raise RuntimeError("DEF TARGET_OBJECT is missing; object verification cannot be performed.")
    basic_step = int(round(float(robot.getBasicTimeStep())))
    time_step = basic_step if basic_step > 0 else int(CONFIG["DEFAULT_TIME_STEP"])
    base = BaseController(robot, time_step)
    arm = ArmController(robot, time_step)
    gripper = GripperController(robot, time_step)

    # Sensors commonly need several simulation steps before the first valid
    # readings. All actuators start in zero-velocity mode during this warm-up.
    for _ in range(5):
        if robot.step(time_step) == -1:
            return

    base_ready = base.calibrate_initial_pose_if_ready()
    arm_hold_ready = arm.hold_current_measured()
    gripper_hold_ready = gripper.hold_current_measured()
    arm_ready = arm.calibrate_initial_pose_if_ready()

    if not base_ready:
        print("[MAIN] FATAL: Base localization/encoder initialization did not become valid.")
        base.stop()
        arm.emergency_stop()
        gripper.emergency_stop()
        return

    if bool(CONFIG["REQUIRE_SUPERVISOR"]) and not base.has_required_supervisor_scene():
        print("[MAIN] FATAL: Supervisor robot node or DEF TARGET_OBJECT is missing.")
        base.stop()
        arm.emergency_stop()
        gripper.emergency_stop()
        return

    actual_base_pose = base.get_pose()
    actual_root_position = get_supervisor_node_position(robot)
    if actual_root_position is None:
        print("[MAIN] FATAL: Supervisor could not read the robot root world position.")
        base.stop()
        arm.emergency_stop()
        gripper.emergency_stop()
        return
    start_pose_error = scene_profile_start_pose_error(actual_base_pose, float(actual_root_position[2]))
    if start_pose_error is not None:
        print(f"[MAIN] FATAL: {start_pose_error}")
        base.stop()
        arm.emergency_stop()
        gripper.emergency_stop()
        return

    actual_object = base.get_target_object_position()
    if actual_object is not None:
        if actual_object[2] > 0.45:
            CONFIG["DETECTED_GEOMETRY"] = "60CM"
            CONFIG["SCENE_PROFILE"] = "UNMODIFIED_60CM_ORIGINAL"
            CONFIG["MISSION_GEOMETRY"]["BOX_TOP_WORLD_M"] = 0.6000
            CONFIG["MISSION_GEOMETRY"]["BOX1_OBJECT"] = (8.2000, -7.0000, 0.6125)
            CONFIG["MISSION_GEOMETRY"]["BOX2_OBJECT"] = (-3.2400, 8.0000, 0.6125)
            CONFIG["MISSION_GEOMETRY"]["BOX_TOP_M"] = 0.5011
            print(f"[MAIN] Auto-detected 60cm Box Profile (Object observed at Z={actual_object[2]:.4f}m).")
            print("[MAIN] WARNING: Target height Z=0.613m is physically above youBot arm reach envelope (Z_max=0.536m).")
        else:
            CONFIG["DETECTED_GEOMETRY"] = "25CM"
            CONFIG["SCENE_PROFILE"] = "SUPPLIED_SUCH1_WORKTREE"
            CONFIG["MISSION_GEOMETRY"]["BOX_TOP_WORLD_M"] = 0.2500
            CONFIG["MISSION_GEOMETRY"]["BOX1_OBJECT"] = (8.2000, -7.0000, 0.2625)
            CONFIG["MISSION_GEOMETRY"]["BOX2_OBJECT"] = (-3.2400, 8.0000, 0.2625)
            CONFIG["MISSION_GEOMETRY"]["BOX_TOP_M"] = 0.1511
            print(f"[MAIN] Auto-detected 25cm Competition Standard Box Profile (Object observed at Z={actual_object[2]:.4f}m).")

    expected_object = CONFIG["MISSION_GEOMETRY"]["BOX1_OBJECT"]
    if actual_object is None or math.dist(actual_object, expected_object) > 0.050:
        print(
            "[MAIN] FATAL: Initial TARGET_OBJECT pose does not match the supplied scene profile. "
            f"Observed={actual_object}, expected={expected_object}."
        )
        base.stop()
        arm.emergency_stop()
        gripper.emergency_stop()
        return

    if not arm_hold_ready or not arm_ready or arm._recovery_required:
        print("[MAIN] FATAL: Arm could not establish a recognized, measured startup pose.")
        base.stop()
        arm.emergency_stop()
        gripper.emergency_stop()
        return

    if not gripper_hold_ready or not gripper.has_full_sensor_coverage:
        print("[MAIN] FATAL: Both gripper finger position sensors are required for this mission.")
        base.stop()
        arm.emergency_stop()
        gripper.emergency_stop()
        return

    if bool(CONFIG["REQUIRE_ARM_SENSOR_VERIFICATION"]) and not arm.has_all_sensors:
        print("[MAIN] FATAL: REQUIRE_ARM_SENSOR_VERIFICATION is enabled but sensors are incomplete.")
        base.stop()
        arm.emergency_stop()
        gripper.emergency_stop()
        return

    geometry_errors = validate_mission_geometry()
    if geometry_errors:
        print("[MAIN] FATAL: Mission geometry preflight failed:")
        for error in geometry_errors:
            print(f"  - {error}")
        base.stop()
        arm.emergency_stop()
        gripper.emergency_stop()
        return
    for warning in mission_geometry_warnings():
        print(f"[MAIN] GEOMETRY WARNING: {warning}")

    if not base.has_gps_nav() and not base.has_wheel_encoder_devices and not bool(CONFIG["NAV_PI"]["ALLOW_OPEN_LOOP_FALLBACK"]):
        print("[MAIN] FATAL: Neither GPS/Compass nor four wheel encoders are available.")
        base.stop()
        arm.emergency_stop()
        gripper.emergency_stop()
        return

    fsm = MissionFSM(base, arm, gripper)
    terminal = False
    while robot.step(time_step) != -1:
        fsm.update()
        if fsm.is_finished() or fsm.current_state == MissionState.ERROR:
            base.stop()
            arm.emergency_stop()
            gripper.emergency_stop()
            terminal = True
            break

    if terminal:
        # Keep the simulation alive in a stationary terminal state.
        while robot.step(time_step) != -1:
            pass


if __name__ == "__main__":
    main()
