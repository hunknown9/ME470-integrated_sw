"""Checks of a pose or a planned move: joint limits, table and object clearance.

The arm is modelled as line segments through the joint origins (upper arm, forearm,
wrist-to-flange) plus the camera lens point. Self-collision is not checked.
"""

from __future__ import annotations

import numpy as np

from .kinematics import camera_pose, fk_frames, limit_violations
from .model import ArmModel
from .trajectory import JointMove

SEGMENT_STEP_MM = 20.0


def arm_points(m: ArmModel, q) -> dict[str, np.ndarray]:
    """Named key points (mm) of the arm at ``q``."""
    f = fk_frames(m, q)
    return {"base": f[0][:3, 3], "shoulder": f[1][:3, 3], "elbow": f[2][:3, 3],
            "wrist": f[4][:3, 3], "flange": f[6][:3, 3], "camera": camera_pose(m, q)[:3, 3]}


def _segments(m: ArmModel, q):
    p = arm_points(m, q)
    return [("upper arm", p["shoulder"], p["elbow"]), ("forearm", p["elbow"], p["wrist"]),
            ("wrist", p["wrist"], p["flange"]), ("camera", p["flange"], p["camera"])]


def pose_problems(m: ArmModel, q) -> list[str]:
    problems = limit_violations(m, q)
    lo = m.box_min - m.object_clearance
    hi = m.box_min + m.box_size + m.object_clearance
    floor = m.table_z + m.table_clearance
    for name, a, b in _segments(m, q):
        n = max(2, int(np.linalg.norm(b - a) / SEGMENT_STEP_MM) + 1)
        pts = np.linspace(a, b, n)
        if np.any(pts[:, 2] < floor):
            problems.append(f"{name} closer than {m.table_clearance:.0f} mm to the table")
        if np.any(np.all((pts >= lo) & (pts <= hi), axis=1)):
            problems.append(f"{name} within {m.object_clearance:.0f} mm of the object")
    return problems


def move_problems(m: ArmModel, move: JointMove, step_s: float = 0.05) -> list[str]:
    """Problems anywhere along a planned move (first time each one shows up)."""
    seen: list[str] = []
    for q in move.samples(step_s):
        for p in pose_problems(m, q):
            if p not in seen:
                seen.append(p)
    return seen
