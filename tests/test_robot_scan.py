"""Robot scan box and Finish viewer, against a fake Teensy (no hardware)."""

import os
import time

import numpy as np
import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

pytest.importorskip("PySide6")
pytest.importorskip("pyqtgraph")

from PySide6 import QtWidgets  # noqa: E402

from fake_teensy import FakeTeensy  # noqa: E402
from scanner.camera import SimulatedCamera  # noqa: E402
from scanner.robot.teensy import parse_line  # noqa: E402
from scanner.ui.main_window import MainWindow  # noqa: E402


def wait_until(app, condition, timeout_s=10.0):
    deadline = time.monotonic() + timeout_s
    while not condition():
        assert time.monotonic() < deadline, "timed out waiting for the UI"
        app.processEvents()
        time.sleep(0.01)


def make_window(tmp_path, teensy, fused_cloud=None):
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    window = MainWindow(SimulatedCamera(fps=30, seed=0), tmp_path, fused_cloud=fused_cloud,
                        robot_port="FAKE", serial_opener=lambda port: teensy)
    window.show()
    return app, window


def test_parse_the_sketch_lines():
    assert parse_line("=== scan: 4 stops, 10.0 s wait between moves. Send anything to stop. ===")\
        .stops == 4
    moving = parse_line("--- scan 2/4 wp3: J1 +0.00 deg, J2 +62.00 deg ---")
    assert (moving.kind, moving.index, moving.stops, moving.name) == ("moving", 2, 4, "wp3")
    waiting = parse_line("waiting 10.0 s at wp6")
    assert (waiting.kind, waiting.wait_s, waiting.name) == ("waiting", 10.0, "wp6")
    position = parse_line("position: J1 -30.00 deg, J2 +62.00 deg")
    assert (position.kind, position.j1, position.j2) == ("position", -30.0, 62.0)
    assert parse_line("=== scan done ===").kind == "scan_done"
    assert parse_line("STOPPED by user").kind == "stopped"
    assert parse_line("Stepper bench test (v18). Waypoints").version == "v18"
    assert parse_line("--- home: J1 +0.00 deg, J2 +0.00 deg ---").kind == "home_started"
    assert parse_line("done").kind == "move_done"
    assert parse_line("already there").kind == "move_done"
    lead = parse_line("lead axis J2, up to 1389 pulses/s (v18)")
    assert (lead.kind, lead.name, lead.rate) == ("lead_axis", "J2", 1389.0)
    plan = parse_line("J1: +30.00 -> +0.00 deg, -1061 pulses")
    assert (plan.kind, plan.name, plan.pulses) == ("axis_plan", "J1", -1061)
    assert parse_line("STOPPED by user extra").kind == "stopped"
    assert parse_line("Drivers at 1000 pulses/rev. Anything sent during a move = stop.").kind == "other"


def test_move_duration_matches_the_sketch_simulation():
    from scanner.robot.teensy import move_duration_s
    # Simulated earlier for v17/v18: home -> wp3 (J2 +62 deg) 8.5 s, J1 30 deg 3.4 s.
    assert move_duration_s(8611, 1389) == pytest.approx(8.59, abs=0.05)
    assert move_duration_s(-1061, 354) == pytest.approx(3.37, abs=0.05)
    assert move_duration_s(0, 1000) == 0.0


def test_start_scan_runs_the_whole_sequence(tmp_path):
    teensy = FakeTeensy()
    app, window = make_window(tmp_path, teensy)
    panel = window._robot_panel
    try:
        assert not panel._start_button.isEnabled() and not panel._estop_button.isEnabled()
        panel._connect_button.click()
        wait_until(app, lambda: panel.state == "idle" and "J1 +0.00" in panel._position_label.text())
        assert teensy.received == ["pos"]
        assert panel._start_button.isEnabled() and panel._estop_button.isEnabled()

        panel._start_button.click()
        wait_until(app, lambda: panel.state == "scanning")
        assert teensy.received[-1] == "start_scan"
        assert not panel._start_button.isEnabled() and not panel._finish_button.isEnabled()
        wait_until(app, lambda: "aim the camera" in panel._status_label.text())
        assert "wp6" in panel._status_label.text()
        wait_until(app, lambda: panel.state == "idle")
        assert "Scan finished" in panel._status_label.text()
        assert teensy.received == ["pos", "start_scan"]  # nothing else was sent
        assert "J1 +0.00" in panel._position_label.text()
        assert panel._finish_button.isEnabled()
    finally:
        window.close()
    assert teensy.closed


def test_estop_stops_a_move_and_a_wait(tmp_path):
    teensy = FakeTeensy(move_s=1.0, wait_s=1.0)
    app, window = make_window(tmp_path, teensy)
    panel = window._robot_panel
    try:
        panel.connect_port("FAKE")
        wait_until(app, lambda: panel.state == "idle")

        panel.start_scan()
        wait_until(app, lambda: "Moving to wp6" in panel._status_label.text())
        panel._estop_button.click()
        assert panel.state == "stopped" and teensy.received[-1] == "stop"
        wait_until(app, lambda: not teensy.busy)
        wait_until(app, lambda: "STOPPED by user" in panel._log.toPlainText())

        # Start again; stop during the wait at wp6 this time.
        panel.start_scan()
        wait_until(app, lambda: "aim the camera" in panel._status_label.text())
        panel.emergency_stop()
        wait_until(app, lambda: not teensy.busy)
        assert panel.state == "stopped" and panel._start_button.isEnabled()
    finally:
        window.close()


def test_home_after_an_estop(tmp_path):
    teensy = FakeTeensy(move_s=0.5, wait_s=5.0)
    app, window = make_window(tmp_path, teensy)
    panel = window._robot_panel
    try:
        panel.connect_port("FAKE")
        wait_until(app, lambda: panel.state == "idle")
        assert panel._home_button.isEnabled()

        panel.start_scan()
        wait_until(app, lambda: "aim the camera" in panel._status_label.text())
        assert not panel._home_button.isEnabled()  # not during a scan
        panel.emergency_stop()
        wait_until(app, lambda: not teensy.busy)
        assert panel._home_button.isEnabled()

        panel._home_button.click()
        wait_until(app, lambda: panel.state == "homing")
        assert not panel._start_button.isEnabled() and panel._estop_button.isEnabled()
        wait_until(app, lambda: panel.state == "idle")
        assert "At home" in panel._status_label.text()
        assert "J1 +0.00" in panel._position_label.text()
        assert teensy.received == ["pos", "start_scan", "stop", "home"]

        # Already home: the Teensy answers "already there".
        panel.go_home()
        wait_until(app, lambda: panel.state == "idle" and teensy.received[-1] == "home")
        wait_until(app, lambda: "At home" in panel._status_label.text())

        # E-Stop during the home move.
        teensy.j1 = 30.0
        panel.go_home()
        wait_until(app, lambda: panel.state == "homing")
        panel.emergency_stop()
        wait_until(app, lambda: not teensy.busy)
        assert panel.state == "stopped" and teensy.received[-1] == "stop"
    finally:
        window.close()


def test_closing_the_window_stops_a_running_scan(tmp_path):
    teensy = FakeTeensy(move_s=2.0)
    app, window = make_window(tmp_path, teensy)
    panel = window._robot_panel
    panel.connect_port("FAKE")
    wait_until(app, lambda: panel.state == "idle")
    panel.start_scan()
    wait_until(app, lambda: panel.state == "scanning")
    window.close()
    assert teensy.received[-1] == "stop" and teensy.closed


def test_old_sketch_without_start_scan_is_reported(tmp_path):
    teensy = FakeTeensy(version="v17")
    app, window = make_window(tmp_path, teensy)
    panel = window._robot_panel
    try:
        panel.connect_port("FAKE")
        wait_until(app, lambda: panel.state == "idle")
        panel.start_scan()
        wait_until(app, lambda: panel.state == "idle" and "v18" in panel._status_label.text(),
                   timeout_s=5)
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

    app, window = make_window(tmp_path, FakeTeensy(), fused_cloud=path)
    try:
        window._robot_panel._finish_button.click()
        assert window.fused_window is not None
        viewer = window.fused_window
        assert viewer.isVisible()
        assert len(viewer.cloud.points) == 2000
        assert np.allclose(viewer.cloud.centre, 0.5 * (points.max(0) + points.min(0)), atol=1e-3)
        app.processEvents()
    finally:
        window.close()
