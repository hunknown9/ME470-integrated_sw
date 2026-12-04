"""Joint-space moves: all joints start and stop together on one trapezoidal profile.

For predefined waypoints this is all the arm needs (no path planning): each move is
a straight line in joint space, timed so that no joint exceeds its speed or
acceleration limit. Every joint follows the same normalised profile s(t) in [0, 1],
so they all arrive at the same moment.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class JointMove:
    q0: np.ndarray        # rad
    q1: np.ndarray        # rad
    duration: float       # s
    t_accel: float        # s, acceleration (and deceleration) phase of s(t)

    @property
    def delta(self) -> np.ndarray:
        return self.q1 - self.q0

    def s(self, t: float) -> float:
        """Normalised position 0..1 at time t (s)."""
        T, ta = self.duration, self.t_accel
        if T <= 0 or t >= T:
            return 1.0
        if t <= 0:
            return 0.0
        v = 1.0 / (T - ta)                 # normalised cruise speed
        acc = v / ta if ta > 0 else math.inf
        if t < ta:
            return 0.5 * acc * t * t
        if t <= T - ta:
            return 0.5 * v * ta + v * (t - ta)
        rem = T - t
        return 1.0 - 0.5 * acc * rem * rem

    def q(self, t: float) -> np.ndarray:
        return self.q0 + self.delta * self.s(t)

    def peak_speed(self) -> np.ndarray:
        if self.duration <= 0:
            return np.zeros_like(self.q0)
        return np.abs(self.delta) / (self.duration - self.t_accel)

    def peak_accel(self) -> np.ndarray:
        if self.duration <= 0 or self.t_accel <= 0:
            return np.zeros_like(self.q0)
        return np.abs(self.delta) / (self.t_accel * (self.duration - self.t_accel))

    def samples(self, step_s: float = 0.05) -> list[np.ndarray]:
        n = max(2, int(math.ceil(self.duration / step_s)) + 1)
        return [self.q(t) for t in np.linspace(0.0, self.duration, n)]


def plan_move(q0, q1, v_max, a_max) -> JointMove:
    """Shortest synchronised trapezoidal move from q0 to q1 (rad) within the limits.

    A joint moving d with cruise speed v and acceleration a over time T with accel time
    ta needs d / (T - ta) <= v and d / (ta (T - ta)) <= a. The fastest T for which one ta
    satisfies every joint is found by bisection.
    """
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    dist = np.abs(q1 - q0)
    v_max, a_max = np.asarray(v_max, float), np.asarray(a_max, float)
    if not np.any(dist > 1e-12):
        return JointMove(q0, q1, 0.0, 0.0)

    def feasible_ta(T: float):
        lo, hi = 0.0, T / 2.0
        for d, v, a in zip(dist, v_max, a_max):
            if d <= 1e-12:
                continue
            hi = min(hi, T - d / v)                   # speed limit
            # accel limit: ta (T - ta) >= d / a  ->  ta between the roots of ta^2 - T ta + d/a
            disc = T * T - 4.0 * d / a
            if disc < 0:
                return None
            lo = max(lo, (T - math.sqrt(disc)) / 2.0)
        return lo if lo <= hi + 1e-12 else None

    # Lower bound: each joint alone; upper bound: double until feasible.
    T_lo = max(max(d / v + v / a if d >= v * v / a else 2.0 * math.sqrt(d / a), 0.0)
               for d, v, a in zip(dist, v_max, a_max))
    T_hi = T_lo
    while feasible_ta(T_hi) is None:
        T_hi *= 1.5
    if feasible_ta(T_lo) is not None:
        T_hi = T_lo
    else:
        for _ in range(60):
            mid = 0.5 * (T_lo + T_hi)
            if feasible_ta(mid) is None:
                T_lo = mid
            else:
                T_hi = mid
    T = T_hi
    return JointMove(q0, q1, T, feasible_ta(T))
