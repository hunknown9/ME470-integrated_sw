"""Arm model, kinematics, trajectory and safety checks (no hardware, no display)."""

import math
from pathlib import Path

import numpy as np
import pytest

from scanner.arm import (camera_pose, fk, fk_frames, ik, ik_look_at, load_model, move_problems,
                         plan_move, pose_problems, sphere_point, within_limits)
from scanner.arm.kinematics import wrap

from pathlib import Path as _Path  # noqa: E402

SIM_CONFIG = _Path(__file__).parent / "data" / "robot_sim_test.toml"

REFERENCE = Path(__file__).parent / "data" / "crs_fk_reference.csv"


@pytest.fixture(scope="module")
def m():
    return load_model(SIM_CONFIG)


def test_config_loads_with_every_section(m):
    assert m.n == 6 and m.names[0] == "J1"
    assert np.degrees(m.q_max[1]) == pytest.approx(65) and np.degrees(m.q_min[1]) == pytest.approx(-65)
    assert "zero" in m.poses and all(n in m.poses for n in m.scan_order)
    assert m.fov_deg == (31.0, 24.0)


def test_zero_pose_is_straight_up_with_the_camera_looking_forward(m):
    f = fk_frames(m, np.zeros(6))
    assert np.allclose(f[6][:3, 3], [74.048, 0, 154.375 + 616 + 184 + 141], atol=1e-6)
    view = camera_pose(m, np.zeros(6))[:3, 2]
    assert np.allclose(view, [1, 0, 0], atol=1e-9)          # towards the object, horizontal
    down = camera_pose(m, np.zeros(6))[:3, 1]
    assert np.allclose(down, [0, 0, -1], atol=1e-9)         # image down = world down


@pytest.mark.skipif(not REFERENCE.exists(), reason="run tools/gen_fk_reference.m in MATLAB")
def test_fk_matches_the_teammates_matlab_crs_fk(m):
    data = np.loadtxt(REFERENCE, delimiter=",")
    worst = 0.0
    for row in data:
        H = row[6:].reshape(4, 4)
        worst = max(worst, np.max(np.abs(fk(m, row[:6]) - H)))
    assert worst < 1e-6, worst


def test_ik_returns_the_pose_it_came_from(m):
    rng = np.random.default_rng(1)
    for _ in range(300):
        q = rng.uniform(-np.pi, np.pi, 6)
        q[4] = rng.uniform(0.1, 3.0) * rng.choice([-1, 1])   # away from the wrist singularity
        sols = ik(m, fk(m, q))
        assert sols, q
        assert any(np.allclose(wrap(s - q), 0, atol=1e-6) for s in sols), q
        for s in sols:
            assert np.allclose(fk(m, s), fk(m, q), atol=1e-6)


def test_ik_look_at_puts_the_camera_on_the_sphere_looking_at_the_centre(m):
    target = sphere_point(m, 50, 160)
    sols = ik_look_at(m, target, m.scan_center)
    assert sols
    for q in sols:
        assert within_limits(m, q)
        T = camera_pose(m, q)
        assert np.allclose(T[:3, 3], target, atol=1e-6)
        to_c = (m.scan_center - target) / np.linalg.norm(m.scan_center - target)
        assert np.dot(T[:3, 2], to_c) > 1 - 1e-9


def test_config_scan_poses_are_valid_scan_views(m):
    for name in m.scan_order:
        q = m.poses[name]
        assert not pose_problems(m, q), name
        T = camera_pose(m, q)
        assert np.linalg.norm(T[:3, 3] - m.scan_center) == pytest.approx(m.scan_radius, abs=0.5)
        to_c = m.scan_center - T[:3, 3]
        assert math.degrees(math.acos(np.dot(T[:3, 2], to_c / np.linalg.norm(to_c)))) < 0.1


def test_moves_are_synchronised_and_within_speed_and_acceleration(m):
    rng = np.random.default_rng(2)
    for _ in range(200):
        q0 = rng.uniform(m.q_min, m.q_max)
        q1 = rng.uniform(m.q_min, m.q_max)
        mv = plan_move(q0, q1, m.v_max, m.a_max)
        assert np.all(mv.peak_speed() <= m.v_max * (1 + 1e-6))
        assert np.all(mv.peak_accel() <= m.a_max * (1 + 1e-6))
        assert np.allclose(mv.q(0.0), q0) and np.allclose(mv.q(mv.duration), q1)
        # all joints at the same fraction of their way at any time
        t = mv.duration * 0.37
        frac = (mv.q(t) - q0)[np.abs(q1 - q0) > 1e-9] / (q1 - q0)[np.abs(q1 - q0) > 1e-9]
        assert np.allclose(frac, frac[0])
        # numerically: speed never above the limit
        ts = np.linspace(0, mv.duration, 400)
        qs = np.array([mv.q(t) for t in ts])
        speed = np.abs(np.diff(qs, axis=0)) / np.diff(ts)[:, None]
        assert np.all(speed <= m.v_max * 1.01)


def test_a_single_joint_move_takes_the_textbook_trapezoid_time(m):
    q1 = np.zeros(6)
    q1[1] = math.radians(62)                     # J2 62 deg at 10 deg/s, 20 deg/s^2
    mv = plan_move(np.zeros(6), q1, m.v_max, m.a_max)
    assert mv.duration == pytest.approx(62 / 10 + 10 / 20, rel=1e-6)


def test_safety_flags_table_object_and_limits(m):
    from dataclasses import replace
    folded = np.radians([0, 65, 95, 0, 0, 0])   # flange about 109 mm above the table
    m = replace(m, box_min=np.array([860.3, -139.7, 0.0]))   # object at x = 1000 (out of reach)
    assert not pose_problems(m, np.zeros(6))
    assert not pose_problems(m, folded)          # within the limits the arm cannot reach the table
    high_table = replace(m, table_z=150.0)
    assert any("table" in p for p in pose_problems(high_table, folded))
    near_box = replace(m, box_min=np.array([650.0, -100.0, 0.0]))
    assert any("object" in p for p in pose_problems(near_box, folded))
    assert any("J1" in p for p in pose_problems(m, np.radians([60, 0, 0, 0, 0, 0])))
    mv = plan_move(np.zeros(6), folded, m.v_max, m.a_max)
    assert move_problems(high_table, mv) and not move_problems(m, mv)
    # with the object at x = 925 (config) the path to the folded pose passes through it
    assert any("object" in p for p in move_problems(load_model(SIM_CONFIG), mv))
