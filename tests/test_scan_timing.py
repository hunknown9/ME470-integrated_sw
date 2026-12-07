"""When a scan view is captured: [scan] capture_at_s after arrival, the move after dwell_s."""

import os
import time
from dataclasses import replace

import numpy as np
import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytest.importorskip("PySide6")

from PySide6 import QtCore, QtWidgets  # noqa: E402

from scanner.arm import ScanRunner, SimArm, load_model  # noqa: E402
from scanner.ui.scan_recorder import ScanRecorder  # noqa: E402


class FakeAcquisition(QtCore.QObject):
    tagged_capture_saved = QtCore.Signal(object, object)
    tagged_capture_failed = QtCore.Signal(object, str)

    def __init__(self):
        super().__init__()
        self.asked = []

    def request_capture(self, **kw):
        self.asked.append(time.monotonic())
        paths = type("P", (), {"npz": kw["directory"] / f"{kw['name']}.npz"})()
        QtCore.QTimer.singleShot(0, lambda: self.tagged_capture_saved.emit(paths, kw["tag"]))


def test_config_dwell_and_capture_time():
    m = load_model()
    assert m.dwell_s == 7.5 and m.capture_at_s == 6.0


def test_capture_time_must_be_inside_the_dwell(tmp_path):
    from scanner.arm.model import DEFAULT_CONFIG
    cfg = tmp_path / "robot.toml"
    cfg.write_text(DEFAULT_CONFIG.read_text().replace("capture_at_s = 6.0", "capture_at_s = 8.0"))
    with pytest.raises(ValueError, match="capture_at_s"):
        load_model(cfg)


def test_the_capture_is_asked_for_at_capture_at_s_and_the_move_waits_for_the_dwell(tmp_path):
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    m = load_model()
    arm = SimArm(replace(m, v_max=m.v_max * 20, a_max=m.a_max * 20))
    arm.speed_factor = 1.0
    q = np.radians([10, 20, 10, 0, 0, 0])
    dwell, at = 0.75, 0.6                            # 7.5 s / 6 s, ten times faster
    runner = ScanRunner(arm, [("view 1", q), ("home", np.zeros(6))], dwell, capture_at_s=at)
    acq = FakeAcquisition()
    rec = ScanRecorder(acq, tmp_path)
    arrived, moved = [], []
    runner.arrived_at.connect(lambda *_: arrived.append(time.monotonic()))
    arm.move_started.connect(lambda *_: moved.append(time.monotonic()))
    done = []
    runner.finished.connect(done.append)
    rec.start(runner)
    runner.start()
    end = time.monotonic() + 20
    while not done and time.monotonic() < end:
        app.processEvents()
        time.sleep(0.002)
    assert done == [True] and len(acq.asked) == 1 and rec.saved == ["view_000"]
    assert acq.asked[0] - arrived[0] == pytest.approx(at, abs=0.08)        # 6 s after arrival
    assert moved[1] - arrived[0] == pytest.approx(dwell, abs=0.08)         # move at 7.5 s
    assert acq.asked[0] < moved[1]
