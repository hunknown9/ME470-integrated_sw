"""Predefined scan poses per object size, read from the teammate's pose file.

The file (``config/scan_waypoints_<set>.csv``, made by ``MultiPose_CSV.m``) lists joint angles in
degrees for cube sizes 1, 1.5, ... 11 in. The pose set of size ``s`` serves every object
whose longest side is over the previous size and at most ``s``: an object of 5.2 in uses the
5.5 in poses.

Two layouts are accepted, both with the columns ``size_in, index, ...``:

* one row per pose: ``size_in, pose, q1 .. q6`` (what the header says), and
* one row per joint: ``size_in, joint, pose1 .. poseN`` (what ``MultiPose_CSV.m`` of commit
  5bf19cf writes: it labels the six joint rows 1..6 as "pose").

A size group is read as joint rows when its rows do not have exactly 8 fields and there are
exactly six of them.
"""

from __future__ import annotations

import csv
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np

from .model import ArmModel

INCH_MM = 25.4
POSE_ROWS, JOINT_ROWS = "one row per pose", "one row per joint (columns = poses)"


@dataclass(frozen=True)
class SizeRange:
    size_in: float                # the cube the poses were computed for
    lower_in: float               # objects longer than this (and up to size_in) use it

    @property
    def label(self) -> str:
        if self.lower_in <= 0:
            return f"up to {self.size_in:g} in"
        return f"{self.lower_in:g} - {self.size_in:g} in"

    @property
    def edge_mm(self) -> float:
        return self.size_in * INCH_MM


@dataclass
class WaypointTable:
    path: Path
    poses: dict[float, list[np.ndarray]]   # size (in) -> joint poses (rad), in file order
    layout: str

    @property
    def ranges(self) -> list[SizeRange]:
        sizes = sorted(self.poses)
        return [SizeRange(s, sizes[i - 1] if i else 0.0) for i, s in enumerate(sizes)]

    def range_for(self, longest_mm: float) -> SizeRange | None:
        """The smallest size range that holds an object with this longest side, or None
        if the object is larger than every size in the file."""
        for r in self.ranges:
            if longest_mm <= r.edge_mm + 1e-6:
                return r
        return None


def _number(text: str) -> float | None:
    try:
        return float(text)
    except ValueError:
        return None


def load_waypoints(path: Path | str) -> WaypointTable:
    path = Path(path)
    groups: dict[float, list[list[float]]] = {}
    with open(path, newline="") as f:
        for n, row in enumerate(csv.reader(f), 1):
            row = [c.strip() for c in row if c.strip()]
            if not row:
                continue
            values = [_number(c) for c in row]
            if None in values:
                if n == 1:
                    continue          # header
                raise ValueError(f"{path.name} line {n}: not a number: {row}")
            if len(values) < 3:
                raise ValueError(f"{path.name} line {n}: too few columns")
            groups.setdefault(values[0], []).append(values)
    if not groups:
        raise ValueError(f"{path.name}: no poses")

    poses: dict[float, list[np.ndarray]] = {}
    layouts = set()
    for size, rows in groups.items():
        widths = {len(r) for r in rows}
        if widths == {8}:
            layouts.add(POSE_ROWS)
            poses[size] = [np.radians(r[2:]) for r in rows]
        elif len(rows) == 6 and len(widths) == 1:
            layouts.add(JOINT_ROWS)
            q = np.array([r[2:] for r in rows])          # 6 joints x N poses
            poses[size] = [np.radians(q[:, k]) for k in range(q.shape[1])]
        else:
            raise ValueError(f"{path.name}: size {size:g} in: rows are neither 'size, pose, "
                             f"q1..q6' nor six joint rows")
    return WaypointTable(path, poses, " + ".join(sorted(layouts)))


def scene_for_range(m: ArmModel, r: SizeRange) -> ArmModel:
    """The model with the object and scan sphere the poses of ``r`` were computed for:
    a cube of the range's size on the table at the [waypoints] position, the camera on a
    sphere of radius edge + standoff about its centre."""
    e = r.edge_mm
    x, y = m.wp_object_xy
    return replace(m, box_min=np.array([x - e / 2, y - e / 2, m.table_z]), box_size=np.full(3, e),
                   scan_center=np.array([x, y, m.table_z + e / 2]), scan_radius=e + m.wp_standoff)
