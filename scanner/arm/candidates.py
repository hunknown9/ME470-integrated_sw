"""Candidate camera views: a grid of points on the scan sphere, each with the joint
solutions that put the camera there looking at the scan centre.

A candidate is reachable when at least one solution is within the joint limits and
keeps the table / object clearances. The object used for that check is the model's
``[scene]`` box, which should be the largest object to be scanned (11 in cube), so a
candidate stays safe for every smaller object. Moves between candidates are still
checked along their whole path before they run (``ArmBackend.move_to``).
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .kinematics import ik_look_at, sphere_point, wrap
from .model import ArmModel
from .safety import pose_problems

JOINT_WEIGHTS = np.array([1.0, 1.0, 1.0, 0.5, 0.5, 0.25])   # as ik_look_at: prefer moving the wrist


@dataclass
class Candidate:
    elevation_deg: float
    azimuth_deg: float
    point: np.ndarray                                         # camera position, mm
    solutions: list[np.ndarray] = field(default_factory=list)   # valid joint sets, rad

    @property
    def reachable(self) -> bool:
        return bool(self.solutions)

    @property
    def name(self) -> str:
        return f"cand_e{self.elevation_deg:g}_a{self.azimuth_deg:g}"

    def closest_to(self, q) -> np.ndarray:
        """The solution needing the least joint motion from ``q``."""
        q = np.asarray(q, float)
        return min(self.solutions, key=lambda s: float(np.sum(JOINT_WEIGHTS * np.abs(wrap(s - q)))))


def grid_angles(m: ArmModel) -> list[tuple[float, float]]:
    """(elevation, azimuth) of every grid point, from ``[candidates]``; one point at 90."""
    out = []
    for e in m.cand_elevations:
        if e >= 90.0 - 1e-9:
            out.append((90.0, 180.0))
            continue
        for a in np.arange(0.0, 360.0 - 1e-9, m.cand_azimuth_step):
            out.append((float(e), float(a)))
    return out


def solve_candidate(m: ArmModel, elevation_deg: float, azimuth_deg: float) -> Candidate:
    p = sphere_point(m, elevation_deg, azimuth_deg)
    c = Candidate(elevation_deg, azimuth_deg, p)
    if p[2] < m.table_z + m.table_clearance:
        return c
    for q in ik_look_at(m, p, m.scan_center, None, roll_step_deg=m.cand_roll_step):
        if not pose_problems(m, q):
            c.solutions.append(q)
    return c


def candidate_grid(m: ArmModel) -> list[Candidate]:
    return [solve_candidate(m, e, a) for e, a in grid_angles(m)]
