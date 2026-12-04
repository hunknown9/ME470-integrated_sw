"""Scan planning for a covering cube (no hardware, no display)."""

import numpy as np
import pytest

from scanner.arm import camera_pose, load_model, pose_problems
from scanner.arm.candidates import candidate_grid
from scanner.arm.coverage import seen_counts
from scanner.arm.planning import model_for_cube, plan_views

from pathlib import Path as _Path  # noqa: E402

SIM_CONFIG = _Path(__file__).parent / "data" / "robot_sim_test.toml"


@pytest.mark.parametrize("edge", [279.4, 100.0])
def test_plan_covers_the_reachable_faces_with_overlap(edge):
    m = model_for_cube(load_model(SIM_CONFIG), edge)
    assert m.scan_center[2] == pytest.approx(edge / 2)
    assert m.scan_radius == pytest.approx(m.camera_to_surface + edge / 2)
    plan = plan_views(m, candidate_grid(m))
    assert 2 <= len(plan.views) <= m.plan_max_views
    assert not plan.move_problems
    # every view but the first one chosen overlaps the views chosen before it
    assert sum(v.overlap < m.plan_min_overlap for v in plan.views) <= 1
    for v in plan.views:
        assert not pose_problems(m, v.q)
    counts = seen_counts(m, [camera_pose(m, q) for q in plan.poses])
    for face in ("front (robot side)", "left (+y)", "right (-y)", "top"):
        assert np.mean(counts[face] > 0) > 0.6, face
    assert plan.covered > 0.6
