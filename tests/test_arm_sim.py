"""Simulated arm and scan runner, offscreen."""

import os
import time

import numpy as np
import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytest.importorskip("PySide6")

from PySide6 import QtWidgets  # noqa: E402

from scanner.arm import MoveRefused, ScanRunner, SimArm, load_model  # noqa: E402

from pathlib import Path as _Path  # noqa: E402

SIM_CONFIG = _Path(__file__).parent / "data" / "robot_sim_test.toml"


def app():
    return QtWidgets.QApplication.instance() or QtWidgets.QApplication([])


def wait_until(a, cond, timeout_s=20.0):
    end = time.monotonic() + timeout_s
    while not cond():
        assert time.monotonic() < end, "timed out"
        a.processEvents()
        time.sleep(0.005)


def test_sim_arm_moves_in_real_time_and_arrives():
    a = app()
    m = load_model(SIM_CONFIG)
    arm = SimArm(m)
    arm.speed_factor = 20.0
    done = []
    arm.move_finished.connect(done.append)
    target = m.poses["front_left"]
    mv = arm.move_to(target)
    assert arm.is_moving
    t0 = time.monotonic()
    wait_until(a, lambda: done)
    assert done == [True] and np.allclose(arm.joints(), target)
    assert time.monotonic() - t0 == pytest.approx(mv.duration / 20.0, abs=0.3)


def test_sim_arm_refuses_moves_through_the_table_and_beyond_limits():
    from dataclasses import replace
    m = replace(load_model(SIM_CONFIG), table_z=150.0)     # a raised table the folded arm would hit
    arm = SimArm(m)
    with pytest.raises(MoveRefused):
        arm.move_to(np.radians([0, 64, 94, 0, 0, 0]))
    with pytest.raises(MoveRefused):
        arm.move_to(np.radians([90, 0, 0, 0, 0, 0]))
    assert not arm.is_moving and np.allclose(arm.joints(), 0)


def test_stop_halts_the_arm_where_it_is():
    a = app()
    m = load_model(SIM_CONFIG)
    arm = SimArm(m)
    done = []
    arm.move_finished.connect(done.append)
    arm.move_to(m.poses["front_top"])
    wait_until(a, lambda: np.any(np.abs(arm.joints()) > 0.05))
    arm.stop()
    q = arm.joints()
    assert done == [False] and not arm.is_moving
    assert 0 < abs(q[1]) < abs(m.poses["front_top"][1])


def test_scan_runner_visits_every_pose_and_returns_to_zero():
    a = app()
    m = load_model(SIM_CONFIG)
    arm = SimArm(m)
    arm.speed_factor = 50.0
    visited = []
    arm.move_finished.connect(lambda ok: visited.append(arm.joints()))
    poses = [(n, m.poses[n]) for n in m.scan_order] + [("zero", np.zeros(6))]
    runner = ScanRunner(arm, poses, dwell_s=1.0)
    result = []
    runner.finished.connect(result.append)
    runner.start()
    wait_until(a, lambda: result, timeout_s=30)
    assert result == [True]
    assert len(visited) == len(poses)
    for (_, q), got in zip(poses, visited):
        assert np.allclose(got, q)


def test_estop_during_a_scan_stops_it():
    a = app()
    m = load_model(SIM_CONFIG)
    arm = SimArm(m)
    arm.speed_factor = 5.0
    runner = ScanRunner(arm, [(n, m.poses[n]) for n in m.scan_order], dwell_s=1.0)
    result = []
    runner.finished.connect(result.append)
    runner.start()
    wait_until(a, lambda: np.any(np.abs(arm.joints()) > 0.05))
    runner.stop()
    assert result == [False] and not arm.is_moving and not runner.running
