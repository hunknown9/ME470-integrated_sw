"""Direction check of J3..J6 on the real arm: each joint in turn goes +DEG (its + direction in
the kinematics), holds there until you press Enter, and comes back to 0. Watch which way each
joint turns.

    .venv/bin/python tools/check_directions.py --port /dev/cu.usbmodem00000000050C1
    options: --deg 10 (how far), --speed 5 (deg/s at the joint), --joints J3 J5 (only these)

Before running:
  * the arm at the zero pose (all joints within 10 deg of 0; camera facing away from the object),
  * 24 V on, hand on the power switch, ready to support the arm,
  * the operator app closed (only one program can use the CAN board).

Uses the operator app's CAN chain (scanner/robot/damiao_chain.py): safe enable of every motor
(zero-pose check, MIT -> POS_VEL, hold, 1 s jump watch), joint and motor limit checks, runaway
check. J3..J6 are all enabled and hold while one moves. At the end they hold at 0 until you
press Enter once more, then they are DISABLED (they go limp: support the arm).
Ctrl+C disables every motor at once. J1/J2 (Teensy) are not used.

What + should look like (zero pose):
  J3  forearm tilts towards the object       J4  counter-clockwise seen from above
  J5  wrist bends towards the object         J6  counter-clockwise seen from above
"""

from __future__ import annotations

import argparse
import math
import signal
import sys
import threading
from pathlib import Path

from PySide6 import QtCore

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from scanner.arm import load_model  # noqa: E402
from scanner.robot.damiao_chain import DamiaoChain, _modes, open_damiao_chain  # noqa: E402
from scanner.robot.hardware import load_hardware  # noqa: E402

EXPECTED = {"J3": "forearm tilts TOWARDS the object", "J4": "COUNTER-CLOCKWISE seen from above",
            "J5": "wrist bends TOWARDS the object", "J6": "COUNTER-CLOCKWISE seen from above"}


class KeyReader(QtCore.QObject):
    """Reads Enter presses on a background thread and hands them to the Qt thread."""

    enter = QtCore.Signal()

    def start(self) -> None:
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self) -> None:
        while sys.stdin.readline():
            self.enter.emit()


class DirectionCheck(QtCore.QObject):
    """Enable, then for each joint: +deg, hold until ``proceed()``, back to 0. At the end it
    holds at 0 until ``proceed()`` once more, then reports ``done(True)``.

    ``hold_s`` set: proceed by itself after that many seconds (tests)."""

    done = QtCore.Signal(bool)          # True = every step finished

    def __init__(self, chain: DamiaoChain, joints: list[str], deg: float, speed: float,
                 hold_s: float | None = None, log=print, parent=None):
        super().__init__(parent)
        self.chain, self.joints, self.log = chain, joints, log
        self.step_rad = math.radians(deg)
        self.move_s = max(1.0, deg / speed)
        self.hold_s = hold_s
        self.steps: list[tuple[str, float]] = []
        for name in joints:
            self.steps += [(name, self.step_rad), (name, 0.0)]
        self.index = -1
        self.waiting = False            # holding, waiting for Enter
        self.finished = False
        chain.ready.connect(self._next)
        chain.arrived.connect(self._arrived)
        chain.failed.connect(self._failed)
        chain.disabled.connect(self._disabled)

    def start(self) -> None:
        self.log("Enabling J3..J6 (hold still) ...")
        self.chain.prepare()

    def proceed(self) -> None:
        """Enter: leave the current hold."""
        if not self.waiting:
            return
        self.waiting = False
        if self.index >= len(self.steps):
            self.finished = True
            self.done.emit(True)
        else:
            self._next()

    def _wait(self, prompt: str) -> None:
        self.waiting = True
        self.log(prompt)
        if self.hold_s is not None:
            QtCore.QTimer.singleShot(int(self.hold_s * 1000), self.proceed)

    def _targets(self, name: str, value: float) -> dict[str, float]:
        targets = {n: 0.0 for n in self.chain.joints}
        targets[name] = value
        return targets

    def _next(self) -> None:
        self.index += 1
        if self.index >= len(self.steps):
            self._wait("\nAll joints back at 0, holding. Support the arm, then press Enter to "
                       "DISABLE J3..J6 ...")
            return
        name, value = self.steps[self.index]
        if value != 0.0:
            self.log(f"\n>>> {name} to {math.degrees(value):+.0f} deg. Expected: {EXPECTED[name]}")
        else:
            self.log(f"    {name} back to 0 ...")
        self.chain.move_to(self._targets(name, value), self.move_s)

    def _arrived(self) -> None:
        name, value = self.steps[self.index]
        if value != 0.0:
            r = self.chain.readings.get(name)
            where = f" at {r.joint_deg:+.1f} deg (motor {r.motor_deg:.1f})" if r is not None else ""
            self._wait(f"    {name}{where}, holding. Which way did it turn? Press Enter to go back to 0.")
        else:
            self._next()

    def _failed(self, message: str) -> None:
        self.log(f"\n!!! {message}")
        self.done.emit(False)

    def _disabled(self, why: str) -> None:
        if not self.finished:
            self.log(f"\n!!! motors disabled ({why}). Support the arm.")
            self.done.emit(False)


def main(argv=None, opener=open_damiao_chain, modes=_modes, read_keys=True) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", required=True, help="serial port of the Damiao USB-to-CAN board")
    p.add_argument("--deg", type=float, default=10.0, help="joint angle of each test move (deg)")
    p.add_argument("--speed", type=float, default=5.0, help="joint speed (deg/s)")
    p.add_argument("--hold", type=float, default=None,
                   help="go on by itself after this many seconds instead of waiting for Enter")
    p.add_argument("--joints", nargs="+", default=["J3", "J4", "J5", "J6"])
    p.add_argument("--config", type=Path, help="robot config (default: config/robot.toml)")
    a = p.parse_args(argv)
    if not 0 < a.deg <= 20:
        p.error("--deg must be between 0 and 20")
    if not 0 < a.speed <= 10:
        p.error("--speed must be between 0 and 10 deg/s")

    hw = load_hardware(a.config)
    model = hw.limit_model(load_model(a.config))
    missing = hw.uncalibrated()
    if missing:
        print("Not calibrated: " + "; ".join(missing))
        return 1
    unknown = [n for n in a.joints if n not in hw.joints]
    if unknown:
        p.error(f"unknown joints {unknown}; choose from {list(hw.joints)}")
    limits = {n: (model.q_min[j.index], model.q_max[j.index]) for n, j in hw.joints.items()}
    for n in a.joints:
        if not limits[n][0] <= math.radians(a.deg) <= limits[n][1]:
            p.error(f"{n}: +{a.deg:g} deg is outside its limits")

    app = QtCore.QCoreApplication.instance() or QtCore.QCoreApplication([])
    chain = DamiaoChain(a.port, hw.joints, limits, opener, modes)
    check = DirectionCheck(chain, a.joints, a.deg, a.speed, a.hold)
    result = {"ok": False}

    def finished(ok: bool) -> None:
        result["ok"] = ok
        app.quit()

    check.done.connect(finished)
    chain.connection_changed.connect(lambda up: None if up else app.quit())
    chain.connection_changed.connect(lambda up: check.start() if up else None)
    if read_keys and a.hold is None:
        keys = KeyReader()
        keys.enter.connect(check.proceed)
        keys.start()

    def interrupt(*_):                  # Ctrl+C while the Qt loop runs
        print("\nCtrl+C: disabling every motor.")
        chain.disable("Ctrl+C")
        result["ok"] = False
        app.quit()

    previous = signal.signal(signal.SIGINT, interrupt)
    wake = QtCore.QTimer()                # lets Python see Ctrl+C while Qt waits
    wake.timeout.connect(lambda: None)
    wake.start(100)
    chain.start()
    hold = f"hold {a.hold:g} s" if a.hold is not None else "hold until Enter"
    print(f"Joints {', '.join(a.joints)}: +{a.deg:g} deg at {a.speed:g} deg/s, {hold}, back to 0.")
    print("Ctrl+C = disable every motor at once.\n")
    try:
        app.exec()
    finally:
        wake.stop()
        signal.signal(signal.SIGINT, previous)
        chain.shutdown()            # disables every motor, closes the board
        chain.wait(3000)
    print("Motors disabled." if result["ok"] else "Stopped; motors disabled.")
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
