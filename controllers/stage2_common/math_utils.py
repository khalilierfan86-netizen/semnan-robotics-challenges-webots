"""Shared math, geometry, and navigation helpers for Stage 2 controllers."""
from __future__ import annotations

import math
from typing import Iterable, List, Sequence, Tuple


def clamp(val: float, low: float, high: float) -> float:
    return low if val < low else (high if val > high else val)


def wrap_angle(angle: float) -> float:
    """Wrap angle to (-pi, pi]."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle <= -math.pi:
        angle += 2.0 * math.pi
    return angle


def yaw_from_compass(compass_vals: Sequence[float]) -> float:
    """Compute ENU heading (rad, 0=+X, +pi/2=+Y) from Webots Compass values.

    Webots Compass returns vector toward +North in robot local frame.
    In default ENU world where +Y is North (northDirection = [0, 1, 0]) or
    default Compass where robot facing +X reads north = [0, 1, 0] or [1, 0, 0]?
    NOTE: Verified per robot via math.atan2(c[0], c[1]) in Webots moose_path_following.c:
      const double robot_angle = atan2(north_3d[0], north_3d[1]);
    Wait: Let's verify Webots ENU compass axis empirically!
    """
    return math.atan2(float(compass_vals[0]), float(compass_vals[1]))


def world_vel_to_body_2d(vx_w: float, vy_w: float, yaw: float) -> Tuple[float, float]:
    """Rotate world-frame (vx, vy) into robot body-frame (forward, left)."""
    c = math.cos(yaw)
    s = math.sin(yaw)
    return vx_w * c + vy_w * s, -vx_w * s + vy_w * c


def nearest_neighbor_tour(
    start_xy: Tuple[float, float],
    points: Sequence[Tuple[float, float]],
) -> List[int]:
    """Greedy nearest-neighbor tour followed by 2-opt refinement for short paths."""
    n = len(points)
    if n <= 1:
        return list(range(n))

    unvisited = set(range(n))
    order: List[int] = []
    cur = start_xy
    while unvisited:
        nxt = min(unvisited, key=lambda idx: math.hypot(points[idx][0] - cur[0], points[idx][1] - cur[1]))
        order.append(nxt)
        unvisited.remove(nxt)
        cur = points[nxt]

    # Simple 2-opt improvement with fixed start
    def total_len(seq: List[int]) -> float:
        d = math.hypot(points[seq[0]][0] - start_xy[0], points[seq[0]][1] - start_xy[1])
        for i in range(len(seq) - 1):
            a, b = points[seq[i]], points[seq[i + 1]]
            d += math.hypot(b[0] - a[0], b[1] - a[1])
        return d

    improved = True
    while improved:
        improved = False
        best_d = total_len(order)
        for i in range(n - 1):
            for j in range(i + 1, n):
                cand = order[:i] + list(reversed(order[i : j + 1])) + order[j + 1 :]
                cand_d = total_len(cand)
                if cand_d + 1e-6 < best_d:
                    order = cand
                    best_d = cand_d
                    improved = True
                    break
            if improved:
                break
    return order
