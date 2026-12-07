"""The real-arm backend (Teensy J1/J2 + Damiao CAN chain J3..J6) against fake hardware."""

import math
import os
import time
from dataclasses import replace

import numpy as np
import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

pytest.importorskip("PySide6")

from PySide6 import QtWidgets  # noqa: E402

from fake_damiao import MODES, FakeDamiao, chain_opener_for  # noqa: E402
from fake_teensy import FakeTeensy  # noqa: E402
from scanner.arm import MoveRefused, ScanRunner, load_model  # noqa: E402
from scanner.robot.hardware import load_hardware  # noqa: E402
from scanner.robot.real_arm import RealArm  # noqa: E402

# Made-up calibration for the tests (the real values are not measured yet).
ZEROS = {"J3": (-123.0, 1), "J4": (10.0, 1), "J5": (60.0, -1), "J6": (-20.0, 1)}


def app():
    return QtWidgets.QApplication.instance() or QtWidgets.QApplication([])


def wait_until(condition, timeout_s=10.0):
    a = app()
    deadline = time.monotonic() + timeout_s
    while not condition():
        assert time.monotonic() < deadline, "timed out"
        a.processEvents()
        time.sleep(0.005)


def calibrated(hw=None):
    hw = hw or load_hardware()
    joints = {n: replace(j, zero_motor_deg=ZEROS[n][0], direction=ZEROS[n][1])
              for n, j in hw.joints.items()}
    return replace(hw, joints=joints)


def uncalibrated(hw=None):
    hw = hw or load_hardware()
    joints = {n: replace(j, zero_motor_deg=None, direction=0) for n, j in hw.joints.items()}
    return replace(hw, joints=joints)


def make_arm(hw=None, motors=None, teensy=None):
    app()
    m = load_model()
    hw = hw or calibrated()
    motors = motors or {n: FakeDamiao(pos_deg=z) for n, (z, _) in ZEROS.items()}
    teensy = teensy or FakeTeensy(move_s=0.2)
    arm = RealArm(m, hw)
    msgs, fails = [], []
    arm.status.connect(msgs.append)
    arm.failed.connect(fails.append)
    arm.connect_ports("FAKE", "FAKECAN", teensy_opener=lambda p: teensy,
                      chain_opener=chain_opener_for(motors), chain_modes=lambda: MODES)
    wait_until(lambda: arm.connected and arm.teensy_version == "v20")
    return arm, motors, teensy, msgs, fails


def test_hardware_conversion_round_trips():
    hw = calibrated()
    j3 = hw.joints["J3"]
    assert j3.to_motor_rad(0.0) == pytest.approx(math.radians(-123.0))
    assert j3.to_motor_rad(math.radians(24)) == pytest.approx(math.radians(-123.0 + 19))  # belt 24/19
    for j in hw.joints.values():
        for q in (-1.0, 0.3, 1.2):
            assert j.to_joint_rad(j.to_motor_rad(q)) == pytest.approx(q)


def test_teensy_timing_and_slower_speed_for_a_longer_move():
    hw = load_hardware()
    t = hw.teensy_move_s([30.0, 62.0])
    assert 6.2 < t < 12                        # 62 deg at 10 deg/s plus the ramp
    speed = hw.teensy_speed_for([30.0, 62.0], 2 * t)
    assert speed < hw.teensy_max_speed_deg_s
    assert hw.teensy_move_s([30.0, 62.0], speed) == pytest.approx(2 * t, rel=0.02)


def test_uncalibrated_joints_are_never_enabled():
    arm, motors, teensy, msgs, fails = make_arm(hw=uncalibrated())
    try:
        assert arm.readings_changed  # connected: encoders are read while disabled
        wait_until(lambda: arm.chain.readings and len(arm.chain.readings) == 4)
        assert arm.chain.readings["J3"].joint_deg is None          # raw motor angle only
        assert arm.chain.readings["J3"].motor_deg == pytest.approx(-123.0)
        arm.prepare()
        assert fails and "zero_motor_deg and direction not set" in fails[-1]
        assert not any(m.enabled for m in motors.values())
        with pytest.raises(MoveRefused):
            arm.move_to(np.zeros(6))
    finally:
        arm.disconnect_ports()


def test_enable_needs_the_zero_pose():
    motors = {n: FakeDamiao(pos_deg=z) for n, (z, _) in ZEROS.items()}
    motors["J4"] = FakeDamiao(pos_deg=ZEROS["J4"][0] + 30)          # J4 turned 30 deg
    arm, motors, teensy, msgs, fails = make_arm(motors=motors)
    try:
        arm.prepare()
        wait_until(lambda: fails)
        assert "J4" in fails[-1] and "zero pose" in fails[-1]
        assert not any(m.enabled for m in motors.values()) and not arm.ready
    finally:
        arm.disconnect_ports()


def test_a_move_runs_all_six_joints_and_ends_together():
    arm, motors, teensy, msgs, fails = make_arm()
    try:
        arm.prepare()
        wait_until(lambda: arm.ready, 15)
        assert all(m.enabled for m in motors.values())
        assert all(m.log[:3] == ["mode1", "mode2", "enable"] for m in motors.values())  # safe enable
        target = np.radians([5.0, 8.0, 6.0, -5.0, 4.0, 7.0])
        done = []
        arm.move_finished.connect(done.append)
        move = arm.move_to(target)
        T = arm.move_time(np.zeros(6), target, move.duration)
        wait_until(lambda: done, T + 10)
        assert done == [True] and not fails
        assert teensy.gotos[-1][:2] == pytest.approx((5.0, 8.0), abs=1e-3)
        assert np.allclose(np.degrees(arm.joints()), np.degrees(target), atol=0.6)
        # each motor got the converted target
        for n, j in arm.hw.joints.items():
            assert motors[n].target == pytest.approx(j.to_motor_rad(target[j.index]))
    finally:
        arm.disconnect_ports()


def test_teensy_refusal_stops_the_move_and_the_motors_hold():
    arm, motors, teensy, msgs, fails = make_arm()
    try:
        arm.prepare()
        wait_until(lambda: arm.ready, 15)
        arm.model = replace(arm.model, q_max=arm.model.q_max.copy(),
                            box_min=np.array([3000.0, -100.0, 0.0]))   # object out of the way
        arm.model.q_max[1] = math.radians(90)            # app allows J2 90, sketch only 85
        done = []
        arm.move_finished.connect(done.append)
        arm.move_to(np.radians([0, 87.0, 0, 0, 0, 0]))
        wait_until(lambda: done)
        assert done == [False] and any("refused" in t for t in msgs)
        assert all(m.enabled for m in motors.values())     # holding, not dropped
    finally:
        arm.disconnect_ports()


def test_emergency_stop_disables_the_can_motors():
    arm, motors, teensy, msgs, fails = make_arm()
    try:
        arm.prepare()
        wait_until(lambda: arm.ready, 15)
        arm.move_to(np.radians([10.0, 20.0, 15.0, 0, 0, 0]))
        assert arm.is_moving
        arm.emergency_stop()
        wait_until(lambda: not any(m.enabled for m in motors.values()))
        assert not arm.is_moving and not arm.ready
        assert "stop" in teensy.received
    finally:
        arm.disconnect_ports()


def test_scan_runner_drives_the_real_arm_through_views_and_home():
    arm, motors, teensy, msgs, fails = make_arm()
    try:
        arm.prepare()
        wait_until(lambda: arm.ready, 15)
        views = [("view 1", np.radians([4.0, 6.0, 5.0, 3.0, -3.0, 5.0])),
                 ("view 2", np.radians([-4.0, 8.0, 3.0, -3.0, 3.0, -5.0])),
                 ("home", np.zeros(6))]
        runner = ScanRunner(arm, views, dwell_s=0.1)
        ends = []
        runner.finished.connect(ends.append)
        runner.start()
        wait_until(lambda: ends, 60)
        assert ends == [True] and not fails
        assert [g[:2] for g in teensy.gotos] == [pytest.approx((4, 6)), pytest.approx((-4, 8)),
                                                pytest.approx((0, 0))]
        assert np.allclose(arm.joints(), 0, atol=math.radians(0.6))
    finally:
        arm.disconnect_ports()


def test_motor_stops_narrow_the_joint_limits_used_for_planning():
    hw = calibrated()
    m = load_model()
    lm = hw.limit_model(m)
    for j in hw.joints.values():
        lim = j.motor_limits_rad()
        if lim is None:
            assert lm.q_min[j.index] == m.q_min[j.index] and lm.q_max[j.index] == m.q_max[j.index]
            continue
        lo, hi = sorted(j.to_joint_rad(x) for x in lim)
        assert lm.q_min[j.index] == pytest.approx(max(m.q_min[j.index], lo))
        assert lm.q_max[j.index] == pytest.approx(min(m.q_max[j.index], hi))
        # every angle the planner allows is one the motor accepts
        for q in (lm.q_min[j.index], lm.q_max[j.index]):
            assert lim[0] - 1e-9 <= j.to_motor_rad(q) <= lim[1] + 1e-9


def test_closing_the_chain_shuts_the_board_down_then_closes_it():
    motors = {n: FakeDamiao(pos_deg=z) for n, (z, _) in ZEROS.items()}
    calls = []

    class Board:
        def poll_feedback_once(self):
            for m in motors.values():
                m.poll_feedback_once()

        def shutdown(self):
            calls.append("shutdown")

        def close(self):
            calls.append("close")

    arm, motors, teensy, msgs, fails = make_arm(motors=motors)
    arm.disconnect_ports()
    arm2 = RealArm(load_model(), calibrated())
    arm2.connect_ports("FAKE", "FAKECAN", teensy_opener=lambda p: FakeTeensy(),
                       chain_opener=lambda port, joints: (Board(), motors), chain_modes=lambda: MODES)
    wait_until(lambda: arm2.connected)
    arm2.disconnect_ports()
    assert calls == ["shutdown", "close"]


def test_a_joint_parked_just_past_a_limit_can_still_move_away():
    """View 6 of 4.5 in puts J3 at exactly +95 (the limit); the motor arrives within 0.5 motor
    deg, so J3 may read 95.2. The next move (or Home) must not be refused for that."""
    arm, motors, teensy, msgs, fails = make_arm()
    try:
        arm.prepare()
        wait_until(lambda: arm.ready, 15)
        j3 = arm.hw.joints["J3"]
        motors["J3"].pos = j3.to_motor_rad(arm.model.q_max[2] + math.radians(0.3))   # 0.3 past
        motors["J3"].target = motors["J3"].pos
        arm.chain.hold()
        wait_until(lambda: arm.joints()[2] > arm.model.q_max[2])
        arm.move_to(np.zeros(6))                       # Home: not refused
        wait_until(lambda: not arm.is_moving, 30)
        motors["J3"].pos = j3.to_motor_rad(arm.model.q_max[2] + math.radians(3))     # 3 past: real
        motors["J3"].target = motors["J3"].pos
        arm.chain.hold()
        wait_until(lambda: arm.joints()[2] > arm.model.q_max[2] + math.radians(2))
        with pytest.raises(MoveRefused):
            arm.move_to(np.zeros(6))
    finally:
        arm.disconnect_ports()



def test_can_moves_are_streamed_on_a_smooth_profile():
    """The motors get a stream of small targets that start and end slowly, not one jump."""
    from scanner.robot.damiao_chain import smooth_s
    arm, motors, teensy, msgs, fails = make_arm()
    try:
        arm.prepare()
        wait_until(lambda: arm.ready, 15)
        j4 = arm.hw.joints["J4"]
        motors["J4"].move_targets.clear()
        target = np.radians([0, 0, 0, 20.0, 0, 0])
        done = []
        arm.move_finished.connect(done.append)
        arm.move_to(target)
        wait_until(lambda: done, 30)
        assert done == [True] and not fails
        tg = [math.degrees(j4.to_joint_rad(x)) for x in motors["J4"].move_targets]
        assert len(tg) > 20 and tg[-1] == pytest.approx(20.0)
        steps = np.diff(tg)
        assert np.all(steps >= -1e-9)                            # one way, no overshoot
        mid = steps[len(steps) // 3: 2 * len(steps) // 3].mean()
        assert steps[0] < 0.5 * mid and steps[-1] < 0.5 * mid    # slow start and slow end
    finally:
        arm.disconnect_ports()


def test_smooth_profile_shape():
    from scanner.robot.damiao_chain import accel_time, peak_share_speed, smooth_s
    for T in (0.4, 1.5, 6.0, 20.0):
        ts = np.linspace(0, T, 4001)
        s = np.array([smooth_s(t, T) for t in ts])
        v = np.gradient(s, ts)
        assert s[0] == 0 and s[-1] == 1 and np.all(np.diff(s) >= -1e-12)
        assert abs(v[0]) < 1e-3 * v.max() + 1e-9 and abs(v[-1]) < 1e-2 * v.max() + 1e-9
        assert v.max() == pytest.approx(peak_share_speed(T), rel=1e-3)
        assert 0 < accel_time(T) <= T / 2


def test_both_sketch_banners_give_the_version():
    """stepper_bench_test.ino (up to v20) and stepper_control.ino (v21+, renamed 2026-12-06)."""
    from scanner.robot.teensy import parse_line
    for line, version in (("Stepper bench test (v20). Waypoints, J1 + J2 together: ...", "v20"),
                          ("Stepper control (v21). Waypoints, J1 + J2 together: ...", "v21")):
        event = parse_line(line)
        assert event.kind == "hello" and event.version == version
