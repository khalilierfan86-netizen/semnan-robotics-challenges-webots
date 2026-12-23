"""Coordinated 4-UAV swarm flight controller for Mission 5 (SUCH5.wbt).

Each Crazyflie runs an identical instance (`CCN1`..`CCN4`) identified by
`robot.getName()`. Coordination is achieved via Webots `Emitter`/`Receiver`
radio state sharing plus local GPS, IMU, Gyro, and 4-way range sensors.

Mission sequence:
1. TAKEOFF          - Synchronized vertical takeoff to 0.50 m.
2. LINE_FORMATION   - Arrange into a straight line along Y=0.45 m with 0.35 m spacing.
3. SPIRAL_PASSAGE   - Synchronized 3D helical passage around/between the two columns.
4. REFORM_LINE      - Return to straight-line formation after Column 2 and stabilize.
5. WALL_PASSAGE     - Traverse the 0.45 m corridor between the two walls in line formation.
6. SQUARE_FORMATION - Transition from straight line to airborne 1.0x1.0 m square formation.
7. LAND             - Coordinated square-formation descent until all 4 drones land.
8. COMPLETED        - Mission verified complete once all 4 drones are safely landed.
"""
from __future__ import annotations

import bisect
import math
from enum import Enum
from typing import Any, Dict, List, Optional, Tuple

from .comms import RadioLink
from .crazyflie_pid import CrazyfliePID
from .math_utils import clamp, world_vel_to_body_2d, wrap_angle


class SwarmPhase(Enum):
    TAKEOFF = 0
    LINE_FORMATION = 1
    SPIRAL_PASSAGE = 2
    REFORM_LINE = 3
    WALL_PASSAGE = 4
    SQUARE_FORMATION = 5
    LAND = 6
    COMPLETED = 7
    FAILED = 8


# Actual SUCH5.wbt initial coordinates, queue order (lead=0 -> tail=3), and final square slots
DRONE_SPECS: Dict[str, Dict[str, Any]] = {
    "Crazyflie_N1": {"start": (0.0, 1.0), "order": 3, "square_xy": (6.80, 0.95)},
    "Crazyflie_N2": {"start": (0.0, 0.0), "order": 2, "square_xy": (6.80, -0.05)},
    "Crazyflie_N3": {"start": (1.0, 0.0), "order": 0, "square_xy": (7.80, -0.05)},
    "Crazyflie_N4": {"start": (1.0, 1.0), "order": 1, "square_xy": (7.80, 0.95)},
}

# Actual SUCH5.wbt obstacle centers/bounds (z in [0, 1.0] m)
COLUMN_CENTERS: Tuple[Tuple[float, float], ...] = ((2.0, 0.5), (3.0, 0.5))
WALL_X_RANGE: Tuple[float, float] = (4.5, 5.5)
CORRIDOR_CENTER_Y: float = 0.45


def _smoothstep(t: float) -> float:
    t = clamp(t, 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


class SpiralColumnPath:
    """Arc-length parameterized 3D helical trajectory passing the two columns.

    Outside [x_start, x_end], the path lies cleanly on the straight line
    (y=0.45, z=0.50) aligned with the wall corridor. Across [1.45, 3.39],
    it traces a smooth 3D spiral around/between Column 1 (2.0, 0.5) and
    Column 2 (3.0, 0.5) with >= 0.285 m center clearance from both columns.
    """

    def __init__(
        self,
        x_start: float = 1.45,
        x_end: float = 3.39,
        line_y: float = CORRIDOR_CENTER_Y,
        cruise_z: float = 0.50,
        amp_y: float = 0.46,
        amp_z: float = 0.20,
        samples: int = 800,
    ):
        self.x_start = x_start
        self.x_end = x_end
        self.line_y = line_y
        self.cruise_z = cruise_z
        self.amp_y = amp_y
        self.amp_z = amp_z

        self._pts: List[Tuple[float, float, float]] = []
        self._arc: List[float] = [0.0]
        for i in range(samples + 1):
            u = i / float(samples)
            pt = self._eval_raw(u)
            self._pts.append(pt)
            if i > 0:
                prev = self._pts[i - 1]
                ds = math.sqrt(
                    (pt[0] - prev[0]) ** 2
                    + (pt[1] - prev[1]) ** 2
                    + (pt[2] - prev[2]) ** 2
                )
                self._arc.append(self._arc[-1] + ds)
        self.total_arc = self._arc[-1]

    def _eval_raw(self, u: float) -> Tuple[float, float, float]:
        x = self.x_start + (self.x_end - self.x_start) * u
        w_in = _smoothstep((x - self.x_start) / 0.42)
        w_out = _smoothstep((self.x_end - x) / 0.24)
        w = w_in * w_out
        theta = 0.5 * math.pi + math.pi * (x - 2.0)
        y_center = self.line_y + (0.50 - self.line_y) * w
        y = y_center + w * self.amp_y * math.sin(theta)
        z = self.cruise_z + w * self.amp_z * math.cos(theta)
        return (x, y, z)

    def sample(self, s: float) -> Tuple[float, float, float]:
        """Sample 3D waypoint by arc parameter s (s=0 is x_start, s=total_arc is x_end)."""
        if s <= 0.0:
            return (self.x_start + s, self.line_y, self.cruise_z)
        if s >= self.total_arc:
            return (self.x_end + (s - self.total_arc), self.line_y, self.cruise_z)
        idx = bisect.bisect_right(self._arc, s) - 1
        idx = max(0, min(idx, len(self._arc) - 2))
        s0, s1 = self._arc[idx], self._arc[idx + 1]
        frac = (s - s0) / max(1e-9, s1 - s0)
        p0, p1 = self._pts[idx], self._pts[idx + 1]
        return (
            p0[0] + frac * (p1[0] - p0[0]),
            p0[1] + frac * (p1[1] - p0[1]),
            p0[2] + frac * (p1[2] - p0[2]),
        )


def run_swarm_agent(robot: Any, config: Optional[Dict[str, Any]] = None) -> None:
    cfg: Dict[str, Any] = {
        "cruise_alt": 0.50,
        "line_y": CORRIDOR_CENTER_Y,
        "line_spacing": 0.35,
        "line_start_lead_x": 1.35,      # Slots before Column 1: [0.30, 0.65, 1.00, 1.35]
        "line_reform_lead_x": 4.44,     # Slots after Column 2 & before walls: [3.39, 3.74, 4.09, 4.44]
        "wall_exit_lead_x": 6.90,       # Tail clears 5.5 + 0.35 = 5.85 m
        "hold_line_s": 1.2,
        "hold_reform_s": 1.0,
        "hold_square_s": 2.0,
        "max_speed_formation": 0.44,
        "max_speed_spiral": 0.42,
        "max_speed_wall": 0.42,
        "peer_repulse_dist": 0.27,      # Safe below 0.35 m line spacing; blocks closer approach
        "peer_repulse_gain": 1.4,
        "obs_avoid_dist": 0.25,
        "obs_avoid_gain": 0.65,
        "land_descent_rate": 0.16,
        "land_alt_target": 0.02,
        "land_z_thresh": 0.048,
        "phase_timeouts": {
            SwarmPhase.TAKEOFF.value: 15.0,
            SwarmPhase.LINE_FORMATION.value: 18.0,
            SwarmPhase.SPIRAL_PASSAGE.value: 45.0,
            SwarmPhase.REFORM_LINE.value: 15.0,
            SwarmPhase.WALL_PASSAGE.value: 25.0,
            SwarmPhase.SQUARE_FORMATION.value: 18.0,
            SwarmPhase.LAND.value: 18.0,
        },
        "max_mission_s": 135.0,
    }
    if config:
        cfg.update(config)

    name = robot.getName()
    if name not in DRONE_SPECS:
        raise RuntimeError(f"Unexpected drone name '{name}', expected one of {list(DRONE_SPECS)}")
    spec = DRONE_SPECS[name]
    my_order = int(spec["order"])
    ts = int(robot.getBasicTimeStep())

    # Motors
    m_names = ["m1_motor", "m2_motor", "m3_motor", "m4_motor"]
    m_signs = [-1.0, 1.0, -1.0, 1.0]
    motors = []
    for mn, sg in zip(m_names, m_signs):
        m = robot.getDevice(mn)
        m.setPosition(float("inf"))
        m.setVelocity(sg * 1.0)
        motors.append((m, sg))

    # Sensors
    imu = robot.getDevice("inertial_unit")
    imu.enable(ts)
    gps = robot.getDevice("gps")
    gps.enable(ts)
    gyro = robot.getDevice("gyro")
    gyro.enable(ts)
    ranges = {}
    for rn in ["range_front", "range_left", "range_back", "range_right"]:
        dev = robot.getDevice(rn)
        if dev is not None:
            dev.enable(ts)
        ranges[rn] = dev

    radio = RadioLink(robot, timestep=ts, channel=1)
    pid = CrazyfliePID()
    spiral_path = SpiralColumnPath(
        x_start=1.45,
        x_end=3.39,
        line_y=float(cfg["line_y"]),
        cruise_z=float(cfg["cruise_alt"]),
    )

    line_spacing = float(cfg["line_spacing"])
    s_start_lead = float(cfg["line_start_lead_x"]) - spiral_path.x_start
    s_reform_lead = spiral_path.total_arc + (float(cfg["line_reform_lead_x"]) - spiral_path.x_end)

    peers: Dict[str, Dict[str, Any]] = {}
    peer_last_t: Dict[str, float] = {}
    phase = SwarmPhase.TAKEOFF
    phase_start_t = 0.0
    ready_phase = -1
    stable_timer_s = 0.0

    virtual_s = s_start_lead
    virtual_wall_x = float(cfg["line_reform_lead_x"])
    virtual_land_z = float(cfg["cruise_alt"])
    landed = False
    post_land_steps = 0

    min_peer_dist = float("inf")
    min_obs_dist = float("inf")
    past_x: Optional[float] = None
    past_y: Optional[float] = None
    past_t: Optional[float] = None
    last_log_t = -10.0

    # Warm up sensors for 2 steps
    for _ in range(2):
        if robot.step(ts) == -1:
            return

    def get_ranges_m() -> Dict[str, float]:
        out = {}
        for k, dev in ranges.items():
            out[k] = (float(dev.getValue()) / 1000.0) if dev is not None else 2.0
        return out

    def all_peers_at_least(req_phase: int) -> bool:
        if len(peers) < len(DRONE_SPECS) - 1:
            return False
        for p_name in DRONE_SPECS:
            if p_name == name:
                continue
            pdata = peers.get(p_name)
            if pdata is None:
                return False
            p_phase = int(pdata.get("phase", 0))
            if p_phase == SwarmPhase.FAILED.value:
                return False
            if p_phase < req_phase:
                return False
            if p_phase == req_phase and int(pdata.get("ready_phase", -1)) < req_phase:
                return False
        return ready_phase >= req_phase

    def all_peers_landed() -> bool:
        if not landed or len(peers) < len(DRONE_SPECS) - 1:
            return False
        for p_name in DRONE_SPECS:
            if p_name == name:
                continue
            pdata = peers.get(p_name)
            if pdata is None or not bool(pdata.get("landed", False)):
                return False
        return True

    def enter_phase(new_phase: SwarmPhase, t_now: float, log_msg: Optional[str] = None) -> None:
        nonlocal phase, phase_start_t, stable_timer_s
        phase = new_phase
        phase_start_t = t_now
        stable_timer_s = 0.0
        if log_msg and name == "Crazyflie_N3":
            print(f"[SWARM T={t_now:.2f}s] {log_msg}", flush=True)

    print(
        f"[{name}] Mission 5 agent initialized (order={my_order}, "
        f"spiral_arc={spiral_path.total_arc:.2f}m, radio={radio.has_emitter and radio.has_receiver})",
        flush=True,
    )

    while robot.step(ts) != -1:
        t = float(robot.getTime())
        gx, gy, gz = [float(v) for v in gps.getValues()]
        roll, pitch, yaw = [float(v) for v in imu.getRollPitchYaw()]
        yaw_rate = float(gyro.getValues()[2])

        if past_t is None or t - past_t <= 1e-6:
            dt = ts / 1000.0
            vx_w, vy_w = 0.0, 0.0
        else:
            dt = t - past_t
            vx_w = (gx - past_x) / dt
            vy_w = (gy - past_y) / dt
        past_x, past_y, past_t = gx, gy, t

        # Receive peer broadcasts
        for msg in radio.receive_all():
            if msg.get("kind") == "swarm_state":
                src = msg.get("src")
                if src in DRONE_SPECS and src != name:
                    peers[src] = msg
                    peer_last_t[src] = t

        # Abort cleanly if any peer reports FAILED or flips critically
        peer_failed = any(int(p.get("phase", 0)) == SwarmPhase.FAILED.value for p in peers.values())
        if peer_failed or (t > 1.0 and (abs(roll) > 0.95 or abs(pitch) > 0.95)):
            phase = SwarmPhase.FAILED
            for m, _ in motors:
                m.setVelocity(0.0)
            fail_msg = {"kind": "swarm_state", "x": round(gx, 4), "y": round(gy, 4), "z": round(gz, 4), "phase": phase.value, "ready_phase": ready_phase, "landed": landed}
            for _ in range(3):
                radio.send(fail_msg)
            print(
                f"[{name}] FAILED at T={t:.2f}s (roll={roll:.2f}, pitch={pitch:.2f}, peer_failed={peer_failed})",
                flush=True,
            )
            break

        # Telemetry: minimum 3D inter-drone distance and obstacle clearance
        if phase not in (SwarmPhase.COMPLETED, SwarmPhase.FAILED) and t > 1.0:
            for pdata in peers.values():
                d3 = math.sqrt((gx - pdata["x"]) ** 2 + (gy - pdata["y"]) ** 2 + (gz - pdata["z"]) ** 2)
                min_peer_dist = min(min_peer_dist, d3)

        rm = get_ranges_m()
        min_r = min(rm.values())
        if phase in (SwarmPhase.SPIRAL_PASSAGE, SwarmPhase.REFORM_LINE, SwarmPhase.WALL_PASSAGE):
            min_obs_dist = min(min_obs_dist, min_r)

        # Phase timeout check
        phase_limit = cfg["phase_timeouts"].get(phase.value)
        if phase_limit is not None and (t - phase_start_t) > float(phase_limit):
            print(f"[{name}] PHASE TIMEOUT in {phase.name} at T={t:.2f}s", flush=True)
            phase = SwarmPhase.FAILED
            for m, _ in motors:
                m.setVelocity(0.0)
            break

        # Default control targets
        desired_alt = float(cfg["cruise_alt"])
        target_x, target_y = gx, gy
        max_spd = float(cfg["max_speed_formation"])
        skip_wall_repulse = False

        if phase == SwarmPhase.TAKEOFF:
            target_x, target_y = spec["start"]
            if abs(gz - desired_alt) < 0.06 and math.hypot(gx - target_x, gy - target_y) < 0.12:
                stable_timer_s += dt
            else:
                stable_timer_s = max(0.0, stable_timer_s - dt)
            if stable_timer_s >= 0.6:
                ready_phase = max(ready_phase, SwarmPhase.TAKEOFF.value)
            if all_peers_at_least(SwarmPhase.TAKEOFF.value):
                enter_phase(
                    SwarmPhase.LINE_FORMATION,
                    t,
                    f"Step 1 complete (airborne Z={gz:.2f}m) -> Step 2: LINE_FORMATION",
                )

        elif phase == SwarmPhase.LINE_FORMATION:
            target_x = float(cfg["line_start_lead_x"]) - my_order * line_spacing
            target_y = float(cfg["line_y"])
            err = math.hypot(gx - target_x, gy - target_y)
            if err < 0.08 and abs(gz - desired_alt) < 0.05:
                stable_timer_s += dt
            else:
                stable_timer_s = max(0.0, stable_timer_s - 0.5 * dt)
            if stable_timer_s >= float(cfg["hold_line_s"]):
                ready_phase = max(ready_phase, SwarmPhase.LINE_FORMATION.value)
            if all_peers_at_least(SwarmPhase.LINE_FORMATION.value):
                virtual_s = s_start_lead
                enter_phase(
                    SwarmPhase.SPIRAL_PASSAGE,
                    t,
                    f"Step 2 complete (line stable, min_peer={min_peer_dist:.3f}m) -> Step 3: SPIRAL_PASSAGE",
                )

        elif phase == SwarmPhase.SPIRAL_PASSAGE:
            max_spd = float(cfg["max_speed_spiral"])
            skip_wall_repulse = True  # Spiral path guarantees >= 0.285 m column clearance; avoid fighting curve

            # Consensus pacing along arc parameter s
            peer_s = [virtual_s]
            for pdata in peers.values():
                if int(pdata.get("phase", 0)) == SwarmPhase.SPIRAL_PASSAGE.value and "vs" in pdata:
                    peer_s.append(float(pdata["vs"]))
            avg_s = sum(peer_s) / len(peer_s)

            # Check worst 3D tracking error across all 4 drones before advancing virtual_s
            my_ref = spiral_path.sample(virtual_s - my_order * line_spacing)
            max_err = math.sqrt((gx - my_ref[0]) ** 2 + (gy - my_ref[1]) ** 2 + (gz - my_ref[2]) ** 2)
            for pname, pdata in peers.items():
                po = int(DRONE_SPECS[pname]["order"])
                pref = spiral_path.sample(virtual_s - po * line_spacing)
                pe = math.sqrt(
                    (float(pdata["x"]) - pref[0]) ** 2
                    + (float(pdata["y"]) - pref[1]) ** 2
                    + (float(pdata["z"]) - pref[2]) ** 2
                )
                max_err = max(max_err, pe)

            if max_err < 0.125:
                advance_rate = 0.30
            elif max_err < 0.20:
                advance_rate = 0.14
            else:
                advance_rate = 0.0

            virtual_s = min(s_reform_lead, 0.5 * virtual_s + 0.5 * avg_s + advance_rate * dt)
            target_x, target_y, desired_alt = spiral_path.sample(virtual_s - my_order * line_spacing)

            if virtual_s >= s_reform_lead - 0.01 and max_err < 0.12:
                ready_phase = max(ready_phase, SwarmPhase.SPIRAL_PASSAGE.value)
            if all_peers_at_least(SwarmPhase.SPIRAL_PASSAGE.value):
                enter_phase(
                    SwarmPhase.REFORM_LINE,
                    t,
                    f"Columns cleared via 3D spiral (min_peer={min_peer_dist:.3f}m, min_obs={min_obs_dist:.3f}m) -> REFORM_LINE",
                )

        elif phase == SwarmPhase.REFORM_LINE:
            target_x = float(cfg["line_reform_lead_x"]) - my_order * line_spacing
            target_y = float(cfg["line_y"])
            desired_alt = float(cfg["cruise_alt"])
            err = math.hypot(gx - target_x, gy - target_y)
            if err < 0.08 and abs(gz - desired_alt) < 0.05:
                stable_timer_s += dt
            else:
                stable_timer_s = max(0.0, stable_timer_s - 0.5 * dt)
            if stable_timer_s >= float(cfg["hold_reform_s"]):
                ready_phase = max(ready_phase, SwarmPhase.REFORM_LINE.value)
            if all_peers_at_least(SwarmPhase.REFORM_LINE.value):
                virtual_wall_x = float(cfg["line_reform_lead_x"])
                enter_phase(
                    SwarmPhase.WALL_PASSAGE,
                    t,
                    f"Step 3 complete (straight line reformed) -> Step 4: WALL_PASSAGE",
                )

        elif phase == SwarmPhase.WALL_PASSAGE:
            max_spd = float(cfg["max_speed_wall"])
            skip_wall_repulse = True  # Use symmetric wall-centering inside 0.45 m corridor

            peer_wx = [virtual_wall_x]
            for pdata in peers.values():
                if int(pdata.get("phase", 0)) == SwarmPhase.WALL_PASSAGE.value and "vwx" in pdata:
                    peer_wx.append(float(pdata["vwx"]))
            avg_wx = sum(peer_wx) / len(peer_wx)

            max_err = math.hypot(
                gx - (virtual_wall_x - my_order * line_spacing),
                gy - float(cfg["line_y"]),
            )
            for pname, pdata in peers.items():
                po = int(DRONE_SPECS[pname]["order"])
                pe = math.hypot(
                    float(pdata["x"]) - (virtual_wall_x - po * line_spacing),
                    float(pdata["y"]) - float(cfg["line_y"]),
                )
                max_err = max(max_err, pe)

            if max_err < 0.13:
                advance_rate = 0.34
            elif max_err < 0.22:
                advance_rate = 0.12
            else:
                advance_rate = 0.0

            wall_goal_x = float(cfg["wall_exit_lead_x"])
            virtual_wall_x = min(wall_goal_x, 0.5 * virtual_wall_x + 0.5 * avg_wx + advance_rate * dt)
            target_x = virtual_wall_x - my_order * line_spacing
            target_y = float(cfg["line_y"])

            if virtual_wall_x >= wall_goal_x - 0.01 and max_err < 0.12:
                ready_phase = max(ready_phase, SwarmPhase.WALL_PASSAGE.value)
            if all_peers_at_least(SwarmPhase.WALL_PASSAGE.value):
                enter_phase(
                    SwarmPhase.SQUARE_FORMATION,
                    t,
                    f"Step 4 complete (walls cleared, min_obs={min_obs_dist:.3f}m) -> Step 5: SQUARE_FORMATION",
                )

        elif phase == SwarmPhase.SQUARE_FORMATION:
            target_x, target_y = spec["square_xy"]
            err = math.hypot(gx - target_x, gy - target_y)
            if err < 0.08 and abs(gz - desired_alt) < 0.05:
                stable_timer_s += dt
            else:
                stable_timer_s = max(0.0, stable_timer_s - 0.5 * dt)
            if stable_timer_s >= float(cfg["hold_square_s"]):
                ready_phase = max(ready_phase, SwarmPhase.SQUARE_FORMATION.value)
            if all_peers_at_least(SwarmPhase.SQUARE_FORMATION.value):
                virtual_land_z = float(cfg["cruise_alt"])
                enter_phase(
                    SwarmPhase.LAND,
                    t,
                    f"Step 5 complete (square formation stable) -> Step 6: LAND",
                )

        elif phase == SwarmPhase.LAND:
            target_x, target_y = spec["square_xy"]
            # Coordinated descent: keep all 4 drones aligned in Z while descending
            peer_lz = [virtual_land_z]
            max_z_lag = 0.0
            for pdata in peers.values():
                if int(pdata.get("phase", 0)) == SwarmPhase.LAND.value:
                    if "vlz" in pdata:
                        peer_lz.append(float(pdata["vlz"]))
                    if not bool(pdata.get("landed", False)):
                        max_z_lag = max(max_z_lag, abs(float(pdata["z"]) - virtual_land_z))
            avg_lz = sum(peer_lz) / len(peer_lz)
            if not landed:
                max_z_lag = max(max_z_lag, abs(gz - virtual_land_z))

            desc_rate = float(cfg["land_descent_rate"]) if max_z_lag < 0.08 else 0.04
            virtual_land_z = max(
                float(cfg["land_alt_target"]),
                0.5 * virtual_land_z + 0.5 * avg_lz - desc_rate * dt,
            )
            desired_alt = virtual_land_z

            if gz <= float(cfg["land_z_thresh"]):
                landed = True

            if all_peers_landed():
                post_land_steps += 1
                if post_land_steps >= 5:
                    phase = SwarmPhase.COMPLETED
                    for m, _ in motors:
                        m.setVelocity(0.0)
                    print(
                        f"[{name}] MISSION 5 COMPLETED AT T={t:.2f}s | final=({gx:.2f}, {gy:.2f}, {gz:.3f}) | "
                        f"min_peer_dist={min_peer_dist:.3f}m | min_obs_dist={min_obs_dist:.3f}m",
                        flush=True,
                    )
                    break

        # Compute motor commands (cut motors once touched down in LAND)
        if phase == SwarmPhase.LAND and landed:
            for m, _ in motors:
                m.setVelocity(0.0)
        else:
            ex = target_x - gx
            ey = target_y - gy
            dist = math.hypot(ex, ey)
            spd = clamp(1.45 * dist, 0.0, max_spd)
            vx_des_w = (ex / dist) * spd if dist > 1e-4 else 0.0
            vy_des_w = (ey / dist) * spd if dist > 1e-4 else 0.0

            # Symmetric wall-centering inside the 0.45 m corridor [4.5, 5.5]
            if phase == SwarmPhase.WALL_PASSAGE and 4.35 <= gx <= 5.65:
                if rm["range_left"] < 0.65 and rm["range_right"] < 0.65:
                    vy_des_w += clamp(1.3 * (rm["range_left"] - rm["range_right"]), -0.22, 0.22)

            # Pairwise radio repulsion safety layer
            if phase in (
                SwarmPhase.LINE_FORMATION,
                SwarmPhase.SPIRAL_PASSAGE,
                SwarmPhase.REFORM_LINE,
                SwarmPhase.WALL_PASSAGE,
                SwarmPhase.SQUARE_FORMATION,
            ):
                r_th = float(cfg["peer_repulse_dist"])
                r_gain = float(cfg["peer_repulse_gain"])
                for pdata in peers.values():
                    dx = gx - float(pdata["x"])
                    dy = gy - float(pdata["y"])
                    dz = gz - float(pdata["z"])
                    d3 = math.sqrt(dx * dx + dy * dy + dz * dz)
                    dxy = math.hypot(dx, dy)
                    if 1e-4 < d3 < r_th and dxy > 1e-4:
                        push = r_gain * (r_th - d3) / r_th
                        vx_des_w += (dx / dxy) * push
                        vy_des_w += (dy / dxy) * push

            # Reactive local range-sensor repulsion outside scripted spiral/wall zones
            if not skip_wall_repulse and phase in (SwarmPhase.LINE_FORMATION, SwarmPhase.REFORM_LINE, SwarmPhase.SQUARE_FORMATION):
                d_th = float(cfg["obs_avoid_dist"])
                g_obs = float(cfg["obs_avoid_gain"])
                c_y, s_y = math.cos(yaw), math.sin(yaw)
                fx_b = 0.0
                fy_b = 0.0
                if rm["range_front"] < d_th:
                    fx_b -= g_obs * (d_th - rm["range_front"]) / d_th
                if rm["range_back"] < d_th:
                    fx_b += g_obs * (d_th - rm["range_back"]) / d_th
                if rm["range_left"] < d_th:
                    fy_b -= g_obs * (d_th - rm["range_left"]) / d_th
                if rm["range_right"] < d_th:
                    fy_b += g_obs * (d_th - rm["range_right"]) / d_th
                vx_des_w += fx_b * c_y - fy_b * s_y
                vy_des_w += fx_b * s_y + fy_b * c_y

            cmd_norm = math.hypot(vx_des_w, vy_des_w)
            if cmd_norm > 0.65:
                vx_des_w *= 0.65 / cmd_norm
                vy_des_w *= 0.65 / cmd_norm

            vx_des_b, vy_des_b = world_vel_to_body_2d(vx_des_w, vy_des_w, yaw)
            vx_act_b, vy_act_b = world_vel_to_body_2d(vx_w, vy_w, yaw)
            desired_yaw_rate = clamp(1.5 * wrap_angle(0.0 - yaw), -1.0, 1.0)

            motor_pwr = pid.compute(
                dt=dt,
                desired_vx=vx_des_b,
                desired_vy=vy_des_b,
                desired_yaw_rate=desired_yaw_rate,
                desired_alt=desired_alt,
                roll=roll,
                pitch=pitch,
                yaw_rate=yaw_rate,
                altitude=gz,
                actual_vx=vx_act_b,
                actual_vy=vy_act_b,
            )
            for (m, sg), pwr in zip(motors, motor_pwr):
                m.setVelocity(sg * pwr)

        # Broadcast live state
        radio.send({
            "kind": "swarm_state",
            "x": round(gx, 4),
            "y": round(gy, 4),
            "z": round(gz, 4),
            "phase": phase.value,
            "ready_phase": ready_phase,
            "vs": round(virtual_s, 4),
            "vwx": round(virtual_wall_x, 4),
            "vlz": round(virtual_land_z, 4),
            "landed": landed,
        })

        if t - last_log_t >= 4.0:
            last_log_t = t
            print(
                f"[{name} T={t:5.2f}s] {phase.name:16s} pos=({gx:5.2f},{gy:5.2f},{gz:4.2f}) "
                f"tgt=({target_x:5.2f},{target_y:5.2f},{desired_alt:4.2f}) min_peer={min_peer_dist:.2f}m",
                flush=True,
            )

        if t >= float(cfg["max_mission_s"]):
            print(f"[{name}] MISSION TIMEOUT at T={t:.2f}s in {phase.name}", flush=True)
            phase = SwarmPhase.FAILED
            for m, _ in motors:
                m.setVelocity(0.0)
            break
