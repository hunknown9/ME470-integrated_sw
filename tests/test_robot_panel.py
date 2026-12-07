"""The Robot box in the operator window, against a fake Teensy and fake CAN motors."""

import os
import time
from dataclasses import replace

import numpy as np
import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

pytest.importorskip("PySide6")
pytest.importorskip("pyqtgraph")

from PySide6 import QtWidgets  # noqa: E402

from fake_damiao import MODES, FakeDamiao, chain_opener_for  # noqa: E402
from fake_teensy import FakeTeensy  # noqa: E402
from scanner.arm.waypoints import INCH_MM  # noqa: E402
from scanner.camera import SimulatedCamera  # noqa: E402
from scanner.robot.hardware import load_hardware  # noqa: E402
from scanner.ui.main_window import MainWindow  # noqa: E402
from test_real_arm import ZEROS, calibrated, uncalibrated  # noqa: E402


def wait_until(app, condition, timeout_s=20.0):
    deadline = time.monotonic() + timeout_s
    while not condition():
        assert time.monotonic() < deadline, "timed out waiting for the UI"
        app.processEvents()
        time.sleep(0.005)


def make_window(tmp_path, hardware=None, fused_cloud=None):
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    teensy = FakeTeensy(move_s=0.1)
    motors = {n: FakeDamiao(pos_deg=z) for n, (z, _) in ZEROS.items()}
    window = MainWindow(SimulatedCamera(fps=30, seed=0), tmp_path, fused_cloud=fused_cloud,
                        robot_port="FAKE", serial_opener=lambda port: teensy, can_port="FAKECAN",
                        chain_opener=chain_opener_for(motors), chain_modes=lambda: MODES,
                        hardware=hardware or calibrated())
    window.show()
    panel = window._robot_panel
    # faster moves and short waits for the test. Only 2x: the CAN motors (and the fake) follow at
    # most VLIM_MAX_RAD_S = 57 deg/s, and the scan poses swing J4 by up to ~150 deg, so a bigger
    # speed-up makes the fake fall behind its profile (tracking stop) on wrist moves.
    plan = window.scan_plan
    plan.base_model = replace(plan.base_model, v_max=plan.base_model.v_max * 2,
                              a_max=plan.base_model.a_max * 2)
    panel.model = replace(panel.model, dwell_s=0.05, capture_at_s=0.02)
    panel.arm.hw = replace(panel.arm.hw, teensy_pulses_per_deg=(0.5, 0.5))
    plan.set_object_size_mm(4.5 * INCH_MM)
    return app, window, panel, teensy, motors


def connect(app, panel):
    panel._connect_button.click()
    wait_until(app, lambda: panel.state == "connected" and panel.arm.teensy_version == "v20")


def test_uncalibrated_joints_block_the_run(tmp_path):
    app, window, panel, teensy, motors = make_window(tmp_path, hardware=uncalibrated())
    try:
        connect(app, panel)
        assert "Not calibrated yet" in panel._status_label.text()
        wait_until(app, lambda: "motor" in panel._joints_label.text())   # raw encoder readout
        assert "J3 motor -123.0 (not calibrated)" in panel._joints_label.text()
        panel._run_button.click()
        wait_until(app, lambda: panel.state == "connected")
        assert "not set in [hardware" in panel._status_label.text()
        assert not any(m.enabled for m in motors.values()) and not teensy.gotos
    finally:
        window.close()


def test_run_scan_visits_the_ticked_views_then_home(tmp_path):
    app, window, panel, teensy, motors = make_window(tmp_path)
    try:
        plan = window.scan_plan
        for k in range(len(plan.poses)):
            plan.set_enabled(k, k in (0, 2))                       # tick views 1 and 3
        connect(app, panel)
        panel._run_button.click()
        wait_until(app, lambda: panel.state == "scanning", 15)
        assert plan.followed is panel.arm and not plan._preview_button.isEnabled()
        wait_until(app, lambda: panel.state == "ready", 60)
        assert "Scan finished" in panel._status_label.text()
        want = [np.degrees(plan.poses[0][:2]), np.degrees(plan.poses[2][:2]), [0, 0]]
        assert [g[:2] for g in teensy.gotos] == [pytest.approx(list(w), abs=1e-3) for w in want]
        assert np.allclose(panel.arm.joints(), 0, atol=np.radians(0.6))
        assert all(m.enabled for m in motors.values())            # holding at home
        assert plan.followed is None and plan._preview_button.isEnabled()
    finally:
        window.close()


def test_run_scan_saves_a_capture_and_the_robot_state_at_each_view(tmp_path):
    import json

    from scanner.arm.kinematics import fk
    from scanner.camera import load_capture

    app, window, panel, teensy, motors = make_window(tmp_path)
    try:
        plan = window.scan_plan
        for k in range(len(plan.poses)):
            plan.set_enabled(k, k in (0, 2))                       # views 1 and 3
        connect(app, panel)
        wait_until(app, lambda: window._capture_button.isEnabled())   # camera streaming
        panel._run_button.click()
        wait_until(app, lambda: panel.state == "scanning", 15)
        wait_until(app, lambda: panel.state == "ready", 90)
        rec = window.scan_recorder
        assert rec.saved == ["view_000", "view_002"]               # file number = plan view - 1
        folder = rec.folder
        job = json.loads((folder / "job.json").read_text())
        assert job["object"]["height"] == pytest.approx(4.5 * INCH_MM, abs=0.01)
        for name, k in (("view_000", 0), ("view_002", 2)):
            for ext in ("ply", "npz", "json"):
                assert (folder / f"{name}.{ext}").exists(), (name, ext)
            meta = json.loads((folder / f"{name}.json").read_text())
            q = np.radians(meta["q_deg"])
            assert np.allclose(q, plan.poses[k], atol=np.radians(0.6))    # measured, at the view
            assert np.allclose(np.array(meta["T_base_ee"]), fk(panel.arm.model, q), atol=1e-3)
            assert meta["view"] == f"view {k + 1}" and meta["j3_approach"] in (-1, 0, 1)
            assert "j3_gravity_proxy" in meta and meta["capture_id"] == name and meta["id"] == k
            load_capture(folder / f"{name}.npz")
        assert "saved view_002" in panel._log.toPlainText()
    finally:
        window.close()


def test_pause_then_resume(tmp_path):
    app, window, panel, teensy, motors = make_window(tmp_path)
    try:
        plan = window.scan_plan
        for k in range(len(plan.poses)):
            plan.set_enabled(k, k in (0, 2))       # 4.5 in views 1 and 3 (2 is locked)
        connect(app, panel)
        panel._run_button.click()
        wait_until(app, lambda: panel.state == "scanning", 15)
        panel._pause_button.click()
        wait_until(app, lambda: panel.state == "paused" and panel.runner._held, 30)
        n = len(teensy.gotos)
        app.processEvents()
        time.sleep(0.3)
        assert len(teensy.gotos) == n                             # nothing new while paused
        panel._pause_button.click()                               # resume
        wait_until(app, lambda: panel.state == "ready", 60)
        assert len(teensy.gotos) == 3
    finally:
        window.close()


def test_estop_during_a_scan_disables_the_can_motors(tmp_path):
    app, window, panel, teensy, motors = make_window(tmp_path)
    try:
        connect(app, panel)
        panel._run_button.click()
        wait_until(app, lambda: panel.state == "scanning" and panel.arm.is_moving, 15)
        window._estop_button.click()
        wait_until(app, lambda: not any(m.enabled for m in motors.values()))
        assert panel.state == "stopped" and not panel.runner.running
        assert "stop" in teensy.received and window.scan_plan.followed is None
    finally:
        window.close()


def test_home_button(tmp_path):
    app, window, panel, teensy, motors = make_window(tmp_path)
    try:
        connect(app, panel)
        panel._home_button.click()                      # enables, then already at home
        wait_until(app, lambda: panel.state == "ready", 15)
        assert "Already at home" in panel._status_label.text() and not teensy.gotos
        panel.arm.move_to(np.radians([5.0, 10.0, 5.0, 5.0, -5.0, 5.0]))
        wait_until(app, lambda: not panel.arm.is_moving, 15)
        panel._home_button.click()
        wait_until(app, lambda: panel.state == "ready" and "At home" in panel._status_label.text(), 15)
        assert teensy.gotos[-1][:2] == pytest.approx((0, 0))
    finally:
        window.close()


def test_finish_shows_the_fused_cloud(tmp_path):
    o3d = pytest.importorskip("open3d")
    rng = np.random.default_rng(0)
    points = rng.normal(size=(2000, 3)) * [60.0, 40.0, 30.0] + [400.0, 0.0, 100.0]
    cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(points))
    cloud.estimate_normals()
    path = tmp_path / "fused_cloud.ply"
    o3d.io.write_point_cloud(str(path), cloud)

    app, window, panel, teensy, motors = make_window(tmp_path, fused_cloud=path)
    try:
        panel._finish_button.click()
        assert window.fused_window is not None
        viewer = window.fused_window
        assert viewer.isVisible() and len(viewer.cloud.points) == 2000
        app.processEvents()
    finally:
        window.close()


def test_job_json_always_has_the_object(tmp_path):
    """Without a scan plan the recorder still writes "object" (the pipeline crops with it)."""
    import json
    import types

    from PySide6 import QtCore

    from scanner.arm import load_model
    from scanner.ui.scan_recorder import ScanRecorder

    class Acq(QtCore.QObject):
        tagged_capture_saved = QtCore.Signal(object, object)
        tagged_capture_failed = QtCore.Signal(object, str)

    QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    m = load_model()

    class Runner(QtCore.QObject):
        arrived_at = QtCore.Signal(int, str, object)

    runner = Runner()
    runner.arm = types.SimpleNamespace(model=m)
    rec = ScanRecorder(Acq(), tmp_path, scan_plan=None)
    rec.start(runner)
    job = json.loads((rec.folder / "job.json").read_text())
    assert job["object"] == {"length": pytest.approx(m.box_size[0]), "width": pytest.approx(m.box_size[1]),
                             "height": pytest.approx(m.box_size[2])}
    assert job["object_centre_xy_mm"] == pytest.approx(list(m.box_min[:2] + m.box_size[:2] / 2))
