"""J3 servo in the scan, against a fake Teensy and a fake Damiao motor (no hardware)."""

import math
import os
import time

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

pytest.importorskip("PySide6")
pytest.importorskip("pyqtgraph")

from PySide6 import QtWidgets  # noqa: E402

from fake_damiao import MODES, FakeDamiao, opener_for  # noqa: E402
from fake_teensy import FakeTeensy  # noqa: E402
from scanner.camera import SimulatedCamera  # noqa: E402
from scanner.robot.servo import J3_POS_MAX_DEG  # noqa: E402
from scanner.ui.main_window import MainWindow  # noqa: E402

HIGH = math.radians(J3_POS_MAX_DEG)


def wait_until(app, condition, timeout_s=20.0):
    deadline = time.monotonic() + timeout_s
    while not condition():
        assert time.monotonic() < deadline, "timed out waiting for the UI"
        app.processEvents()
        time.sleep(0.005)


def setup(tmp_path, teensy, motor):
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    window = MainWindow(SimulatedCamera(fps=10, seed=0), tmp_path, robot_port="FAKE",
                        serial_opener=lambda port: teensy, servo_port="FAKECAN",
                        servo_opener=opener_for(motor), servo_modes=lambda: MODES)
    window.show()
    panel = window._robot_panel
    assert panel.servo_used
    panel.connect_port("FAKE")
    wait_until(app, lambda: panel.state == "idle" and panel.servo_state is not None)
    return app, window, panel


def test_j3_goes_to_the_limit_with_j1_j2_and_back(tmp_path):
    teensy = FakeTeensy(wait_s=0.3, pulse_scale=10)
    motor = FakeDamiao(pos_deg=-123.0)
    app, window, panel = setup(tmp_path, teensy, motor)
    arrivals = []
    try:
        assert "at zero" in panel._servo_label.text()
        panel._servo.arrived.connect(lambda target: arrivals.append((target, time.monotonic())))
        panel._start_button.click()
        wait_until(app, lambda: panel.state == "idle" and "Scan finished" in panel._status_label.text())
        wait_until(app, lambda: not motor.enabled)

        # Mode switch MIT -> POS_VEL came before the one enable; disabled at the end.
        assert motor.log == ["mode1", "mode2", "enable", "disable"]
        assert teensy.received == ["pos", "start_scan"]
        # Out to the high limit on the first leg, back to the start on the last.
        assert [round(math.degrees(t), 2) for t in motor.move_targets] == [J3_POS_MAX_DEG, -123.0]
        assert math.isclose(math.degrees(motor.pos), -123.0, abs_tol=0.6)
        # J3 arrives together with J1/J2 on both legs it moves in.
        (out_target, out_t), (back_target, back_t) = arrivals
        assert out_target == pytest.approx(HIGH)
        first_leg, last_leg = teensy.leg_times[0], teensy.leg_times[-1]
        assert abs(out_t - first_leg[2]) < 0.3, (out_t - first_leg[2])
        assert abs(back_t - last_leg[2]) < 0.3, (back_t - last_leg[2])
        assert motor.max_vlim < 1.0
    finally:
        window.close()
    assert motor.closed and not motor.enabled


def test_refuses_when_j3_is_not_at_zero(tmp_path):
    teensy = FakeTeensy()
    motor = FakeDamiao(pos_deg=-90.0)
    app, window, panel = setup(tmp_path, teensy, motor)
    try:
        assert "NOT at zero" in panel._servo_label.text()
        panel.start_scan()
        app.processEvents()
        assert "not at the zero pose" in panel._status_label.text()
        assert "enable" not in motor.log and teensy.received == ["pos"]
    finally:
        window.close()


def test_estop_disables_j3_on_the_first_leg(tmp_path):
    teensy = FakeTeensy(wait_s=2.0, pulse_scale=10)
    motor = FakeDamiao(pos_deg=-123.0)
    app, window, panel = setup(tmp_path, teensy, motor)
    try:
        panel.start_scan()
        wait_until(app, lambda: motor.move_targets)  # J3 on its way to the limit
        time.sleep(0.3)
        panel._estop_button.click()
        wait_until(app, lambda: not motor.enabled)
        assert teensy.received[-1] == "stop" and panel.state == "stopped"
        assert -123.0 < math.degrees(motor.pos) < J3_POS_MAX_DEG
        assert motor.log.count("enable") == 1
    finally:
        window.close()


def test_a_j3_fault_stops_the_whole_scan(tmp_path):
    teensy = FakeTeensy(wait_s=2.0, pulse_scale=10)
    motor = FakeDamiao(pos_deg=-123.0, fault_at_deg=-80.0)
    app, window, panel = setup(tmp_path, teensy, motor)
    try:
        panel.start_scan()
        wait_until(app, lambda: panel.state == "stopped")
        assert "J3 problem" in panel._status_label.text()
        assert teensy.received[-1] == "stop" and not motor.enabled
        wait_until(app, lambda: not teensy.busy)
    finally:
        window.close()


def test_scan_without_j3_never_opens_the_can_board(tmp_path):
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    teensy = FakeTeensy()
    window = MainWindow(SimulatedCamera(fps=10, seed=0), tmp_path, robot_port="FAKE",
                        serial_opener=lambda port: teensy)
    panel = window._robot_panel
    try:
        assert not panel.servo_used  # never ticked unless asked for
        panel.connect_port("FAKE")
        wait_until(app, lambda: panel.state == "idle")
        assert panel._servo is None
    finally:
        window.close()
