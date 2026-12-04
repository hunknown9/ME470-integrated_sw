"""Candidate camera views on the scan sphere (no hardware, no display)."""

import numpy as np

from scanner.arm import camera_pose, load_model, pose_problems, within_limits
from scanner.arm.candidates import candidate_grid, grid_angles, solve_candidate

from pathlib import Path as _Path  # noqa: E402

SIM_CONFIG = _Path(__file__).parent / "data" / "robot_sim_test.toml"


def test_grid_follows_the_config():
    m = load_model(SIM_CONFIG)
    angles = grid_angles(m)
    n_az = round(360 / m.cand_azimuth_step)
    n_full = sum(1 for e in m.cand_elevations if e < 90)
    assert len(angles) == n_full * n_az + (1 if 90.0 in m.cand_elevations else 0)


def test_reachable_candidates_are_safe_views_of_the_centre():
    m = load_model(SIM_CONFIG)
    for e, a in [(45, 150), (35, 135), (55, 210)]:
        c = solve_candidate(m, e, a)
        assert c.reachable, (e, a)
        for q in c.solutions:
            assert within_limits(m, q) and not pose_problems(m, q)
            T = camera_pose(m, q)
            assert np.allclose(T[:3, 3], c.point, atol=1e-6)
            to_c = (m.scan_center - c.point) / np.linalg.norm(m.scan_center - c.point)
            assert np.dot(T[:3, 2], to_c) > 1 - 1e-9
        q_now = c.solutions[-1]
        assert np.allclose(c.closest_to(q_now), q_now)


def test_far_side_is_out_of_reach():
    m = load_model(SIM_CONFIG)
    assert not solve_candidate(m, 15, 0).reachable      # behind the object, low


def test_whole_grid_has_both_kinds():
    cands = candidate_grid(load_model(SIM_CONFIG))
    n_ok = sum(c.reachable for c in cands)
    assert 0 < n_ok < len(cands)
