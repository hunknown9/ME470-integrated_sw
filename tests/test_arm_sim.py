"""Simulated arm, scan runner and simulator window, offscreen."""

import os
import time

import numpy as np
import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytest.importorskip("PySide6")

from PySide6 import QtCore, QtWidgets  # noqa: E402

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


def test_sim_window_pose_ik_and_scan():
    a = app()
    from scanner.ui.sim_window import SimWindow
    w = SimWindow(SIM_CONFIG)
    w.show()
    try:
        w._speed.setCurrentIndex(3)                  # 10x
        names = list(w.model.poses)
        w._pose_list.setCurrentRow(names.index("front_left"))
        w.go_selected_pose()
        wait_until(a, lambda: not w.arm.is_moving and np.allclose(w.arm.joints(), w.model.poses["front_left"]))
        counts = w.coverage_counts()
        assert counts["front (robot side)"].max() >= 2 and counts["back (far side)"].max() == 0
        cur = w.coverage_counts(current=True)        # front_left: front, left and top, not right
        assert cur["front (robot side)"].any() and cur["left (+y)"].any() and cur["top"].any()
        assert not cur["right (-y)"].any()
        w._cov_mode.setCurrentText("Scan poses: views per patch")
        w._cov_mode.setCurrentText("Current camera view")
        centre = w.model.box_min + w.model.box_size / 2
        w._obj_size.setValue(400)                    # bigger cube, same x / y, on the table
        assert np.allclose(w.model.box_size, 400) and w.model.box_min[2] == w.model.table_z
        assert np.allclose((w.model.box_min + w.model.box_size / 2)[:2], centre[:2])
        assert len(w._patch_verts) == 4 * 5 * 20 * 20
        w._obj_size.setValue(279.4)
        w._elev.setValue(40)
        w._azim.setValue(160)
        w.solve_ik()
        assert w.ik_solutions and w._ik_list.count() == len(w.ik_solutions)
        w.add_ik_solution()
        assert "ik_e40_a160" in w.model.poses
        w.go_ik_solution()
        wait_until(a, lambda: not w.arm.is_moving)
        assert np.allclose(w.arm.joints(), w.ik_solutions[0])
        w._joint_spins[0].setValue(60)               # beyond the J1 limit
        w.move_to_spins()
        assert "REFUSED" in w.last_message
        w.run_scan()
        wait_until(a, lambda: w.arm.is_moving)
        w.emergency_stop()
        assert not w.arm.is_moving and not w.runner.running
    finally:
        w.close()


def test_candidate_dots_select_and_go():
    a = app()
    from scanner.ui.sim_window import SimWindow
    w = SimWindow(SIM_CONFIG)
    w.show()
    try:
        w.arm.speed_factor = 50.0
        wait_until(a, lambda: w.candidates_ready, timeout_s=60)
        ok = [c for c in w.candidates if c.reachable]
        assert ok and len(ok) < len(w.candidates)
        target = next(c for c in ok if c.elevation_deg == 45 and c.azimuth_deg == 150)
        # click on its dot on screen
        xy, depth = w._view.project(target.point[None, :])
        assert depth[0] > 0
        pos = QtCore.QPointF(*xy[0])
        assert w.candidate_at(pos) is not None
        w.select_candidate(target)
        assert w._cov_mode.currentText() == "Selected candidate view"
        assert any(v.any() for v in w.coverage_counts(mode="Selected candidate view").values())
        w.go_candidate()
        wait_until(a, lambda: not w.arm.is_moving)
        from scanner.arm import camera_pose
        assert np.allclose(camera_pose(w.model, w.arm.joints())[:3, 3], target.point, atol=1e-6)
        w.add_candidate()
        assert target.name in w.model.poses
        far = next(c for c in w.candidates if not c.reachable)
        w.select_candidate(far)
        before = w.arm.joints()
        w.go_candidate()
        assert not w.arm.is_moving and np.allclose(w.arm.joints(), before)
    finally:
        w.close()


def test_click_again_deselects_and_wheel_does_not_change_settings():
    a = app()
    from PySide6 import QtGui
    from scanner.ui.sim_window import SimWindow
    w = SimWindow(SIM_CONFIG)
    w.show()
    try:
        wait_until(a, lambda: w.candidates_ready, timeout_s=60)
        c = next(c for c in w.candidates if c.reachable)
        pos = QtCore.QPointF(*w._view.project(c.point[None, :])[0][0])
        w._on_view_clicked(pos)
        assert w.selected_candidate is c and w._cand_cam_item.visible()
        w._on_view_clicked(pos)
        assert w.selected_candidate is None and not w._cand_cam_item.visible()
        assert w._cov_mode.currentText() == "Current camera view"
        before = (w._cov_mode.currentIndex(), w._obj_size.value(), w._speed.currentIndex())
        for widget in (w._cov_mode, w._obj_size, w._speed):
            p = QtCore.QPointF(5, 5)
            ev = QtGui.QWheelEvent(p, widget.mapToGlobal(p), QtCore.QPoint(0, -40), QtCore.QPoint(0, -120),
                                   QtCore.Qt.MouseButton.NoButton, QtCore.Qt.KeyboardModifier.NoModifier,
                                   QtCore.Qt.ScrollPhase.NoScrollPhase, False)
            QtWidgets.QApplication.sendEvent(widget, ev)
        assert (w._cov_mode.currentIndex(), w._obj_size.value(), w._speed.currentIndex()) == before
    finally:
        w.close()


def test_plan_views_for_a_smaller_cube_and_run_it():
    a = app()
    from scanner.ui.sim_window import SimWindow
    w = SimWindow(SIM_CONFIG)
    w.show()
    try:
        w.arm.speed_factor = 50.0
        wait_until(a, lambda: w.candidates_ready, timeout_s=60)
        w._obj_size.setValue(150)
        w.plan_for_cube()
        wait_until(a, lambda: w.plan is not None, timeout_s=60)
        m = w.model
        assert m.scan_center[2] == pytest.approx(75) and m.scan_radius == pytest.approx(575)
        assert 2 <= len(m.scan_order) <= m.plan_max_views and not w.plan.move_problems
        assert w.plan.covered > 0.75
        w.model.dwell_s = 0.1
        w.run_scan()
        wait_until(a, lambda: not w.runner.running, timeout_s=60)
        assert np.allclose(w.arm.joints(), 0)
        w.reload_config()
        assert w.plan is None and "front_top" in w.model.scan_order
    finally:
        w.close()
