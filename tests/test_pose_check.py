"""tools/check_poses.py / scanner.arm.pose_check: a MATLAB pose set made to pass the app checks."""

import os

import numpy as np
import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from dataclasses import replace  # noqa: E402
from pathlib import Path  # noqa: E402

from scanner.arm import load_model, pose_problems  # noqa: E402
from scanner.arm.pose_check import make_safe, write_csv  # noqa: E402
from scanner.arm.safety import move_problems  # noqa: E402
from scanner.arm.trajectory import plan_move  # noqa: E402
from scanner.arm.waypoints import load_waypoints, scene_for_range  # noqa: E402

# MultiPose_CSV.m output for the object at 1 m, as the MATLAB wrote it (2026-12-05).
MATLAB_1M = Path(__file__).parent / "data" / "matlab_poses_1m.csv"
J2 = np.radians([0, -2.5, 0, 0, 0, 0])


def _passes(scene, poses, offsets=(np.zeros(6), J2)):
    seq = [np.zeros(6), *poses, np.zeros(6)]
    for o in offsets:
        assert not [q for q in poses if pose_problems(scene, q + o)]
        for a, b in zip(seq, seq[1:]):
            assert not move_problems(scene, plan_move(a + o, b + o, scene.v_max, scene.a_max))


@pytest.mark.parametrize("size, want", [
    (2.0, ["view 5 raised 1 deg", "view 8 raised 1 deg"]),        # camera 25 mm above the table
    (2.5, ["reordered (old view numbers): 4, 1, 8, 6, 3, 2, 5, 7"]),  # wrist swept near the table
    (3.0, []),                                                     # passes as the MATLAB made it
])
def test_matlab_1m_set_is_fixed_as_by_hand(size, want, tmp_path):
    """The same fixes as made by hand for config/scan_waypoints_1m.csv (2026-12-07)."""
    m = replace(load_model(), wp_object_xy=(1000.0, 0.0))
    table = load_waypoints(MATLAB_1M)
    r = next(r for r in table.ranges if r.size_in == size)
    scene = scene_for_range(m, r)
    poses, notes = make_safe(scene, table.poses[size], (-2.5,))
    assert [n.split(" (")[0] if "raised" in n else n for n in notes] == want
    _passes(scene, poses)
    if not want:
        assert all(np.allclose(a, b) for a, b in zip(poses, table.poses[size]))
    shipped = load_waypoints(Path(__file__).parents[1] / "config" / "scan_waypoints_1m.csv").poses[size]
    assert np.degrees(np.abs(np.array(poses) - np.array(shipped))).max() < 2.0   # raised views: new IK

    write_csv(tmp_path / "out.csv", {size: poses}, j2_offset_deg=-2.5)
    back = load_waypoints(tmp_path / "out.csv").poses[size]
    assert np.allclose(np.array(back), np.array(poses) + J2)
