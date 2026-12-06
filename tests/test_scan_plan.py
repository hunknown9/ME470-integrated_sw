"""Predefined waypoint file, size ranges, scan pause, and the Scan plan part of the app."""

import os
import time

import numpy as np
import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from scanner.arm import ScanRunner, SimArm, camera_pose, load_model  # noqa: E402
from scanner.arm.waypoints import (INCH_MM, JOINT_ROWS, POSE_ROWS, load_waypoints,  # noqa: E402
                                   scene_for_range)


def write(path, text):
    path.write_text(text)
    return path


def test_both_file_layouts_give_the_same_poses(tmp_path):
    q = np.arange(12.0).reshape(2, 6)                       # two poses of size 2 in
    rows = "".join(f"2,{k + 1}," + ",".join(f"{v:g}" for v in q[k]) + "\n" for k in range(2))
    a = load_waypoints(write(tmp_path / "a.csv", "size_in,pose,q1_deg,q2_deg,q3_deg,q4_deg,"
                                                 "q5_deg,q6_deg\n" + rows))
    cols = "".join(f"2,{j + 1}," + ",".join(f"{v:g}" for v in q[:, j]) + "\n" for j in range(6))
    b = load_waypoints(write(tmp_path / "b.csv", "size_in,pose,q1\n" + cols))
    assert a.layout == POSE_ROWS and b.layout == JOINT_ROWS
    for pa, pb, want in zip(a.poses[2.0], b.poses[2.0], q):
        assert np.allclose(pa, np.radians(want)) and np.allclose(pb, np.radians(want))


def test_a_broken_file_is_reported(tmp_path):
    with pytest.raises(ValueError):
        load_waypoints(write(tmp_path / "c.csv", "size_in,pose\n1,1,2,3\n1,2,2,3\n"))


def test_size_ranges_pick_the_smallest_cube_that_holds_the_object():
    t = load_waypoints(load_model().waypoint_file)
    assert [r.size_in for r in t.ranges][:3] == [1.0, 1.5, 2.0] and t.ranges[-1].size_in == 11.0
    assert t.ranges[0].label == "up to 1 in" and t.ranges[1].label == "1 - 1.5 in"
    assert t.range_for(1.0 * INCH_MM).size_in == 1.0          # exactly 1 in: the 1 in poses
    assert t.range_for(1.01 * INCH_MM).size_in == 1.5
    assert t.range_for(5.2 * INCH_MM).size_in == 5.5
    assert t.range_for(11.0 * INCH_MM).size_in == 11.0
    assert t.range_for(11.2 * INCH_MM) is None
    assert all(len(p) == 8 for p in t.poses.values())


@pytest.mark.parametrize("pose_set", ["1m", "p8m"])
def test_the_file_poses_aim_the_camera_at_the_cube_centre(pose_set, tmp_path):
    """Each pose set (MATLAB MultiPose_CSV.m with the measured lengths, one per object distance),
    with the config's DH and camera mount, puts the camera on the scan sphere looking at the cube
    centre at that set's object position: the files and the app's model agree."""
    from scanner.arm.model import DEFAULT_CONFIG
    text = DEFAULT_CONFIG.read_text()
    cfg = tmp_path / "config" / "robot.toml"
    cfg.parent.mkdir()
    cfg.write_text(text.replace('use = "1m"', f'use = "{pose_set}"').replace(
        'file = "config/', f'file = "{DEFAULT_CONFIG.parent.parent}/config/'))
    m = load_model(cfg)
    assert m.waypoint_set == pose_set and m.waypoint_file.name == f"scan_waypoints_{pose_set}.csv"
    _check_aim(m, load_waypoints(m.waypoint_file))


def test_an_unknown_pose_set_is_refused(tmp_path):
    from scanner.arm.model import DEFAULT_CONFIG
    cfg = tmp_path / "robot.toml"
    cfg.write_text(DEFAULT_CONFIG.read_text().replace('use = "1m"', 'use = "2m"'))
    with pytest.raises(ValueError, match="2m"):
        load_model(cfg)


def _check_aim(m, t, tol_mm=0.5):
    for r in t.ranges:
        s = scene_for_range(m, r)
        assert s.scan_radius == pytest.approx(r.edge_mm + 500.0)
        for q in t.poses[r.size_in]:
            T = camera_pose(s, q)
            v = s.scan_center - T[:3, 3]
            assert np.linalg.norm(v) == pytest.approx(s.scan_radius, abs=tol_mm)
            assert np.degrees(np.arccos(np.clip(T[:3, 2] @ v / np.linalg.norm(v), -1, 1))) < 0.1


def _app():
    pytest.importorskip("PySide6")
    pytest.importorskip("pyqtgraph")
    from PySide6 import QtWidgets
    return QtWidgets.QApplication.instance() or QtWidgets.QApplication([])


def wait_until(app, condition, timeout_s=20.0):
    deadline = time.monotonic() + timeout_s
    while not condition():
        assert time.monotonic() < deadline, "timed out"
        app.processEvents()
        time.sleep(0.005)


def test_pause_holds_at_the_next_pose_until_resumed():
    app = _app()
    m = load_model()
    arm = SimArm(m)
    arm.speed_factor = 50.0
    poses = [("a", np.radians([10, 0, 0, 0, 0, 0])), ("b", np.radians([20, 0, 0, 0, 0, 0])),
             ("zero", np.zeros(6))]
    runner = ScanRunner(arm, poses, dwell_s=0.5)
    msgs = []
    runner.progress.connect(msgs.append)
    runner.start()
    runner.pause()
    wait_until(app, lambda: runner._held)
    assert runner.index == 0 and runner.running and not arm.is_moving   # stopped at "a"
    assert any(t == "paused at a" for t in msgs)
    runner.resume()
    wait_until(app, lambda: not runner.running)
    assert runner.index == len(poses) and np.allclose(arm.joints(), 0)


def test_scan_plan_picks_the_range_and_previews_the_ticked_views():
    app = _app()
    from scanner.ui.scan_plan import ScanPlan

    plan = ScanPlan(load_model())
    try:
        plan.set_object_size_mm(5.2 * INCH_MM)
        assert plan.range.size_in == 5.5 and len(plan.poses) == 8
        # views with a joint-limit or clearance problem start unticked, the others ticked
        assert plan.enabled == [not p for p in plan.problems]
        # X / Y / Z: the longest side counts
        for spin, v in zip(plan._xyz, (2.0, 7.3, 3.0)):
            spin.setValue(v)
        assert plan.range.size_in == 7.5
        # switching units keeps the size
        plan._unit.setCurrentText("mm")
        assert plan._xyz[1].value() == pytest.approx(7.3 * INCH_MM, abs=0.05)   # 0.1 mm steps
        assert plan.range.size_in == 7.5
        # too large: no views
        plan._xyz[1].setValue(300.0)
        assert plan.range is None and not plan.poses
        assert not plan._preview_button.isEnabled()
        # a range chosen by hand
        plan._range_combo.setCurrentIndex(0)
        plan._on_range_chosen(0)
        assert plan.range.size_in == 1.0 and plan.manual_range
        assert "by hand" in plan._object_section.info.text_shown

        plan.set_object_size_mm(6.0 * INCH_MM)
        # click a view: the arm shows it; click again: back to all views
        k = plan.enabled.index(True)
        plan.select(k)
        assert np.allclose(plan.arm.joints(), plan.poses[k]) and len(plan.coverage_poses()) == 1
        plan.select(None)
        assert len(plan.coverage_poses()) == sum(plan.enabled)
        # tick only two OK views and preview them fast
        ok = [i for i, p in enumerate(plan.problems) if not p][:2]
        for i in range(len(plan.poses)):
            plan.set_enabled(i, i in ok)
        assert plan.enabled == [i in ok for i in range(len(plan.poses))]
        assert sum(plan.coverage().values()) > 0
        plan.arm.speed_factor = 100.0
        plan.preview()
        assert plan.previewing and not plan._list.isEnabled()
        wait_until(app, lambda: not plan.previewing, timeout_s=60)
        assert plan.status  # done or a refused move, either way reported
        if plan.status.startswith("Preview done"):
            assert np.allclose(plan.arm.joints(), 0)
    finally:
        plan.shutdown()


def test_the_wheel_never_changes_a_value(tmp_path, capfd):
    app = _app()
    from PySide6 import QtCore, QtGui, QtWidgets
    from scanner.camera import SimulatedCamera
    from scanner.ui.main_window import MainWindow

    window = MainWindow(SimulatedCamera(fps=30, seed=0), tmp_path)
    window.show()
    try:
        plan = window.scan_plan
        boxes = [(plan._range_combo, plan._range_combo.currentIndex),
                 (plan._xyz[0], plan._xyz[0].value), (window._clip_min_slider, window._clip_min_slider.value)]
        for widget, value in boxes:
            before = value()
            pos = QtCore.QPointF(5, 5)
            for delta in (-120, 120, -120):
                wheel = QtGui.QWheelEvent(pos, widget.mapToGlobal(pos), QtCore.QPoint(0, 0),
                                          QtCore.QPoint(0, delta), QtCore.Qt.MouseButton.NoButton,
                                          QtCore.Qt.KeyboardModifier.NoModifier,
                                          QtCore.Qt.ScrollPhase.NoScrollPhase, False)
                QtWidgets.QApplication.sendEvent(widget, wheel)
            assert value() == before, widget
        # the wheel over the panel's own scroll bar scrolls it (no endless forwarding)
        wait_until(app, lambda: window._control_widgets)   # the camera's settings are listed
        window._side_tabs.setCurrentIndex(2)   # Camera page: tall enough to scroll
        window.resize(1560, 500)
        app.processEvents()
        area = window._side_tabs.currentWidget()
        bar = area.verticalScrollBar()
        assert bar.maximum() > 0
        bar.setValue(0)
        pos = QtCore.QPointF(3, 3)
        wheel = QtGui.QWheelEvent(pos, bar.mapToGlobal(pos), QtCore.QPoint(0, 0),
                                  QtCore.QPoint(0, -120), QtCore.Qt.MouseButton.NoButton,
                                  QtCore.Qt.KeyboardModifier.NoModifier,
                                  QtCore.Qt.ScrollPhase.NoScrollPhase, False)
        QtWidgets.QApplication.sendEvent(bar, wheel)
        assert bar.value() > 0
        assert "eventFilter" not in capfd.readouterr().err   # no error loop
    finally:
        window.close()


def test_home_moves_the_simulated_arm_back_to_zero():
    app = _app()
    from scanner.ui.scan_plan import ScanPlan

    plan = ScanPlan(load_model())
    try:
        plan.set_object_size_mm(6.0 * INCH_MM)
        k = plan.enabled.index(True)
        plan.select(k)
        assert not np.allclose(plan.arm.joints(), 0)
        plan.arm.speed_factor = 100.0
        plan._home_button.click()
        assert plan.selected is None
        assert plan.arm.is_moving and plan._stop_button.isEnabled() and not plan._home_button.isEnabled()
        wait_until(app, lambda: not plan.arm.is_moving)
        app.processEvents()
        assert np.allclose(plan.arm.joints(), 0) and plan.status.startswith("At home")
        assert plan._home_button.isEnabled() and not plan._stop_button.isEnabled()
    finally:
        plan.shutdown()


def test_views_with_a_problem_cannot_be_ticked():
    app = _app()
    from PySide6 import QtCore
    from scanner.ui.scan_plan import ScanPlan

    plan = ScanPlan(load_model())
    try:
        plan.set_object_size_mm(2.0 * INCH_MM)
        bad = [i for i, p in enumerate(plan.problems) if p]
        assert bad, "2 in should have a view too close to the table"
        k = bad[0]
        item = plan._list.topLevelItem(k)
        assert not item.flags() & QtCore.Qt.ItemFlag.ItemIsUserCheckable
        plan.set_enabled(k, True)                  # forced tick is undone
        assert not plan.enabled[k]
        assert item.checkState(0) == QtCore.Qt.CheckState.Unchecked
        for i in range(len(plan.poses)):           # tick everything: locked ones stay off
            plan.set_enabled(i, True)
        assert plan.enabled == [not p for p in plan.problems]
    finally:
        plan.shutdown()


def test_every_4_5_and_5_in_view_is_usable():
    app = _app()
    from scanner.ui.scan_plan import ScanPlan

    plan = ScanPlan(load_model())
    try:
        for size in (4.5, 5.0):
            plan.set_object_size_mm(size * INCH_MM)
            assert plan.range.size_in == size and all(plan.enabled) and not any(plan.problems)
    finally:
        plan.shutdown()


@pytest.mark.parametrize("up, image_up_base", [([0, 0, 1], [0, 0, 1]), ([0, 1, 0], [0, -1, 0]),
                                                ([0, -1, 0], [0, 1, 0]), ([0, 0, -1], [0, 0, -1])])
def test_camera_axes_follow_the_up_axis(up, image_up_base):
    """At the zero pose the camera looks along -x of the base; up_axis_in_flange turns it about
    that axis, as the robot.toml comment says, and the drawn axes follow."""
    from dataclasses import replace

    from scanner.arm.model import camera_mount
    from scanner.ui.scan_plan import camera_axes_lines
    m = load_model()
    m = replace(m, T_flange_cam=camera_mount([1, 0, 0], up, [39.25, 0, 0]))
    T = camera_pose(m, np.zeros(6))
    assert np.allclose(T[:3, 2], [-1, 0, 0], atol=1e-9)              # view: away from the object
    assert np.allclose(-T[:3, 1], image_up_base, atol=1e-9)           # image up
    seg = camera_axes_lines(T, 100.0)
    drawn = [seg[2 * i + 1] - seg[2 * i] for i in range(3)]        # X, Y, Z as drawn
    assert all(np.allclose(seg[2 * i], T[:3, 3]) for i in range(3))
    assert np.allclose(drawn[0], 100 * T[:3, 2])                    # X out of the lens
    assert np.allclose(drawn[2], 100 * np.array(image_up_base))     # Z up = camera top
    assert np.allclose(np.cross(drawn[0], drawn[1]), 100 * drawn[2])   # right-handed: Y = right
