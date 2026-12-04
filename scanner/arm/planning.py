"""Scan planning from the object's size: the operator gives the edge of a cube that
covers the object with some margin; the cube stands on the table at the configured
x / y. The scan sphere is centred on the cube with the camera ``camera_to_surface_mm``
from the face it looks at, and a few candidate views are chosen to scan as much of
the cube as possible, as head-on as possible, each overlapping the views before it.

Greedy choice: each step takes the view that most improves the per-patch best viewing
angle (sum over patches of the increase in cos(incidence), so a new patch seen head-on
counts 1, an already seen patch seen more head-on counts the difference). After the
first, a view must share at least ``min_overlap`` of its scanned patches with the views
already chosen (for ICP between scans). Stops at ``max_views`` or when no view adds
``min_gain`` (fraction of the cube's patches). The chosen views are then ordered by
nearest joint-space neighbour from the zero pose, and every move (zero -> views ->
zero) is checked along its path.
"""

from __future__ import annotations

from dataclasses import dataclass, replace

import numpy as np

from .candidates import JOINT_WEIGHTS, Candidate
from .coverage import face_patches, seen_from, view_cos
from .kinematics import camera_pose, wrap
from .model import ArmModel
from .safety import move_problems
from .trajectory import plan_move


def model_for_cube(m: ArmModel, edge_mm: float) -> ArmModel:
    """The model with the object set to a cube of ``edge_mm`` on the table at the
    configured x / y and the scan sphere fitted around it."""
    centre_xy = (m.box_min + m.box_size / 2)[:2]
    box_min = np.array([centre_xy[0] - edge_mm / 2, centre_xy[1] - edge_mm / 2, m.table_z])
    centre = np.array([centre_xy[0], centre_xy[1], m.table_z + edge_mm / 2])
    return replace(m, box_min=box_min, box_size=np.full(3, float(edge_mm)), scan_center=centre,
                   scan_radius=m.camera_to_surface + edge_mm / 2)


@dataclass
class PlannedView:
    candidate: Candidate
    q: np.ndarray                 # rad
    gain: float                   # what it added when chosen (fraction of all patches)
    overlap: float                # share of its scanned patches already scanned before it


@dataclass
class ScanPlan:
    views: list[PlannedView]
    move_problems: list[str]      # empty when every move of the scan is safe
    covered: float                # fraction of all patches scanned by at least one view

    @property
    def poses(self) -> list[np.ndarray]:
        return [v.q for v in self.views]


def _option_cos(m: ArmModel, q, faces) -> np.ndarray:
    T = camera_pose(m, q)
    out = []
    for _, pts, n in faces:
        ok = seen_from(m, T, pts, n, m.max_incidence_deg)
        out.append(np.where(ok, view_cos(m, T, pts, n), 0.0))
    return np.concatenate(out)


def plan_views(m: ArmModel, candidates: list[Candidate]) -> ScanPlan:
    faces = face_patches(m, m.patch_mm)
    options = [(c, q) for c in candidates if c.reachable for q in c.solutions]
    if not options:
        return ScanPlan([], ["no reachable candidate"], 0.0)
    cos = np.array([_option_cos(m, q, faces) for _, q in options])        # (options, patches)
    n_patches = cos.shape[1]
    best = np.zeros(n_patches)
    chosen: list[tuple[int, float, float]] = []
    used: set[int] = set()
    for _ in range(m.plan_max_views):
        gain = np.maximum(cos - best, 0.0).sum(axis=1) / n_patches
        scanned_before = best > 0
        sees = cos > 0
        overlap = (sees & scanned_before).sum(axis=1) / np.maximum(sees.sum(axis=1), 1)
        ok = np.array([id(options[i][0]) not in used for i in range(len(options))])
        if chosen:
            ok &= overlap >= m.plan_min_overlap
        gain = np.where(ok, gain, -1.0)
        i = int(np.argmax(gain))
        if gain[i] < m.plan_min_gain:
            break
        chosen.append((i, float(gain[i]), float(overlap[i]) if chosen else 0.0))
        used.add(id(options[i][0]))
        best = np.maximum(best, cos[i])

    # order: nearest neighbour in joint space, starting from zero
    left = list(chosen)
    q_prev = np.zeros(6)
    ordered = []
    while left:
        k = min(range(len(left)), key=lambda j: float(np.sum(JOINT_WEIGHTS * np.abs(wrap(options[left[j][0]][1] - q_prev)))))
        i, g, o = left.pop(k)
        ordered.append(PlannedView(options[i][0], options[i][1], g, o))
        q_prev = options[i][1]

    problems = []
    seq = [np.zeros(6)] + [v.q for v in ordered] + [np.zeros(6)]
    for a, b in zip(seq, seq[1:]):
        for p in move_problems(m, plan_move(a, b, m.v_max, m.a_max)):
            if p not in problems:
                problems.append(p)
    return ScanPlan(ordered, problems, float(np.mean(best > 0)))
