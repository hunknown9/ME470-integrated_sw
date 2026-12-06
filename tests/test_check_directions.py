"""tools/check_directions.py against fake CAN motors (no hardware)."""

import importlib.util
import math
import os
from pathlib import Path

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytest.importorskip("PySide6")

from fake_damiao import MODES, FakeDamiao, chain_opener_for  # noqa: E402
from scanner.robot.hardware import load_hardware  # noqa: E402

TOOL = Path(__file__).resolve().parents[1] / "tools" / "check_directions.py"


def load_tool():
    spec = importlib.util.spec_from_file_location("check_directions", TOOL)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_each_joint_goes_plus_then_back_and_all_end_disabled():
    hw = load_hardware()
    if hw.uncalibrated():
        pytest.skip("config not calibrated")
    motors = {n: FakeDamiao(pos_deg=j.zero_motor_deg) for n, j in hw.joints.items()}
    tool = load_tool()
    code = tool.main(["--port", "FAKE", "--deg", "5", "--speed", "10", "--hold", "0.1"],
                     opener=chain_opener_for(motors), modes=lambda: MODES, read_keys=False)
    assert code == 0
    for n, j in hw.joints.items():
        m = motors[n]
        assert m.log[:3] == ["mode1", "mode2", "enable"]          # safe enable first
        assert m.log[-1] == "disable"                            # disabled at the end
        plus, zero = j.to_motor_rad(math.radians(5)), j.to_motor_rad(0.0)
        tg = m.move_targets                                     # streamed: many small steps
        k = max(range(len(tg)), key=lambda i: abs(tg[i] - zero))
        assert tg[k] == pytest.approx(plus) and tg[-1] == pytest.approx(zero)   # +5 deg, then back
        up, down = tg[:k + 1], tg[k:]
        sign = 1 if plus > zero else -1
        assert all(sign * (b - a) >= -1e-9 for a, b in zip(up, up[1:]))        # out: one way only
        assert all(sign * (b - a) <= 1e-9 for a, b in zip(down, down[1:]))      # back: one way only
        assert len(up) > 5
        assert m.pos == pytest.approx(zero, abs=math.radians(0.6))


def test_refuses_when_not_at_the_zero_pose():
    hw = load_hardware()
    if hw.uncalibrated():
        pytest.skip("config not calibrated")
    motors = {n: FakeDamiao(pos_deg=j.zero_motor_deg) for n, j in hw.joints.items()}
    motors["J4"] = FakeDamiao(pos_deg=hw.joints["J4"].zero_motor_deg + 25)
    tool = load_tool()
    code = tool.main(["--port", "FAKE", "--hold", "0.1"], opener=chain_opener_for(motors),
                     modes=lambda: MODES, read_keys=False)
    assert code == 1
    assert not any(m.enabled for m in motors.values())
    assert all("enable" not in m.log for m in motors.values())


def test_each_hold_waits_for_enter():
    """Without --hold the joint stays at +deg until proceed() (Enter), then returns."""
    pytest.importorskip("PySide6")
    from PySide6 import QtCore
    import time
    from scanner.robot.damiao_chain import DamiaoChain
    hw = load_hardware()
    if hw.uncalibrated():
        pytest.skip("config not calibrated")
    tool = load_tool()
    app = QtCore.QCoreApplication.instance() or QtCore.QCoreApplication([])
    motors = {n: FakeDamiao(pos_deg=j.zero_motor_deg) for n, j in hw.joints.items()}
    limits = {n: (-math.pi, math.pi) for n in hw.joints}
    chain = DamiaoChain("FAKE", hw.joints, limits, chain_opener_for(motors), lambda: MODES)
    check = tool.DirectionCheck(chain, ["J4"], 5.0, 10.0, hold_s=None, log=lambda *_: None)
    ends = []
    check.done.connect(ends.append)
    chain.connection_changed.connect(lambda up: check.start() if up else None)
    chain.start()

    def pump(cond, t=10):
        deadline = time.monotonic() + t
        while not cond():
            assert time.monotonic() < deadline
            app.processEvents()
            time.sleep(0.01)
    try:
        pump(lambda: check.waiting)                              # at +5, holding
        plus = hw.joints["J4"].to_motor_rad(math.radians(5))
        t0 = time.monotonic()
        while time.monotonic() - t0 < 0.5:                      # nothing happens without Enter
            app.processEvents()
            time.sleep(0.01)
        assert check.waiting and motors["J4"].target == pytest.approx(plus)
        check.proceed()                                          # Enter: back to 0
        pump(lambda: check.waiting)                              # final hold at 0
        assert motors["J4"].target == pytest.approx(hw.joints["J4"].to_motor_rad(0.0))
        assert not ends and all(m.enabled for m in motors.values())
        check.proceed()                                          # Enter: done
        pump(lambda: ends)
        assert ends == [True]
    finally:
        chain.shutdown()
        chain.wait(3000)
    assert all(not m.enabled for m in motors.values())
