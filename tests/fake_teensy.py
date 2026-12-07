"""A stand-in for the Teensy's serial port that answers like stepper_bench_test.ino v18/v19/v20 and stepper_control.ino v21.

No hardware: it only prints the lines the sketch would print, on a faster clock.
"""

from __future__ import annotations

import queue
import threading
import time

PULSES_PER_DEG = {"J1": 1000 * 10 * 28 / 22 / 360, "J2": 1000 * 50 / 360}
SPEED_DEG_S = 10.0

GOTO_MIN = (-90.0, -65.0)   # kMinDeg / kMaxDeg of sketch v20
GOTO_MAX = (90.0, 85.0)

SCAN_ORDER = [("wp6", 30.0, 62.0), ("wp3", 0.0, 62.0), ("wp1", -30.0, 62.0), ("home", 0.0, 0.0)]


class FakeTeensy:
    def __init__(self, move_s: float = 0.15, wait_s: float = 0.3, version: str = "v20",
                 pulse_scale: float | None = None):
        """``pulse_scale`` set: print the move plan like the sketch (pulses scaled down by
        this factor so tests run fast) and take as long as the sketch would for those
        pulses. Otherwise every move takes ``move_s`` and no plan is printed."""
        self.move_s = move_s
        self.pulse_scale = pulse_scale
        self.leg_times: list[tuple[str, float, float]] = []  # (name, start, end) monotonic
        self.wait_s = wait_s
        self.version = version
        self.received: list[str] = []
        self.closed = False
        self._out: queue.Queue[bytes] = queue.Queue()
        self._in = threading.Event()
        self._lock = threading.Lock()
        self._pending = b""
        self._worker: threading.Thread | None = None
        self.j1 = self.j2 = 0.0
        self.gotos: list[tuple[float, float, float]] = []   # (J1, J2, speed) of each goto run

    # SerialPort interface -------------------------------------------------------------

    def readline(self) -> bytes:
        try:
            return self._out.get(timeout=0.05)
        except queue.Empty:
            return b""

    def write(self, data: bytes) -> int:
        with self._lock:
            self._pending += data
            while b"\n" in self._pending:
                line, self._pending = self._pending.split(b"\n", 1)
                self._command(line.decode().strip())
        return len(data)

    def flush(self) -> None:
        pass

    def close(self) -> None:
        self.closed = True

    # sketch behaviour ------------------------------------------------------------------

    def _print(self, text: str) -> None:
        self._out.put((text + "\n").encode())

    def _position(self) -> None:
        self._print(f"position: J1 {self.j1:+.2f} deg, J2 {self.j2:+.2f} deg")

    @property
    def busy(self) -> bool:
        return self._worker is not None and self._worker.is_alive()

    def _command(self, cmd: str) -> None:
        self.received.append(cmd)
        if self.busy:  # anything sent during a move or wait stops it
            self._in.set()
            return
        if cmd == "start_scan" and self.version >= "v18":
            self._in.clear()
            self._worker = threading.Thread(target=self._scan, daemon=True)
            self._worker.start()
        elif cmd == "home":
            self._in.clear()
            self._worker = threading.Thread(target=self._home, daemon=True)
            self._worker.start()
        elif cmd.startswith("goto") and self.version >= "v19":
            self._goto(cmd)
        elif cmd == "pos":
            self._position()
        else:
            name = "Stepper control" if int(self.version[1:]) >= 21 else "Stepper bench test"
            self._print(f"{name} ({self.version}). Waypoints, J1 + J2 together: ...")

    def _stopped(self, seconds: float) -> bool:
        if self._in.wait(seconds):
            self._print("STOPPED by user")
            self._position()
            return True
        return False

    def _home(self) -> None:
        self._print(f"--- home: J1 +0.00 deg, J2 +0.00 deg ---")
        if self.j1 == 0.0 and self.j2 == 0.0:
            self._print("already there")
            return
        self._print("J1: ... pulses")
        if self._stopped(self.move_s):
            self.j1, self.j2 = self.j1 / 2, self.j2 / 2
            return
        self.j1 = self.j2 = 0.0
        self._print("done")
        self._position()

    def _goto(self, cmd: str) -> None:
        try:
            j1, j2, speed = (float(x) for x in cmd.split()[1:4])
        except ValueError:
            self._print("goto rejected: expected 'goto <J1 deg> <J2 deg> [deg/s]'")
            return
        for name, v, lo, hi in (("J1", j1, GOTO_MIN[0], GOTO_MAX[0]), ("J2", j2, GOTO_MIN[1], GOTO_MAX[1])):
            if not lo <= v <= hi:
                self._print(f"goto rejected: {name} {v:+.2f} deg outside {lo:+.1f}..{hi:+.1f}")
                return
        self._print(f"--- goto: J1 {j1:+.2f} deg, J2 {j2:+.2f} deg at {speed:.2f} deg/s ---")
        self.gotos.append((j1, j2, speed))
        self._in.clear()
        self._worker = threading.Thread(target=self._run_goto, args=(j1, j2), daemon=True)
        self._worker.start()

    def _run_goto(self, j1: float, j2: float) -> None:
        if j1 == self.j1 and j2 == self.j2:
            self._print("already there")
            return
        start = (self.j1, self.j2)
        if self._stopped(self.move_s):
            self.j1, self.j2 = (start[0] + j1) / 2, (start[1] + j2) / 2
            return
        self.j1, self.j2 = j1, j2
        self._print("done")
        self._position()

    def _plan(self, j1: float, j2: float) -> float:
        """Print the sketch's plan lines for a move; return how long it takes."""
        if not self.pulse_scale:
            return self.move_s
        from scanner.robot.teensy import move_duration_s

        delta = {"J1": round((j1 - self.j1) * PULSES_PER_DEG["J1"] / self.pulse_scale),
                 "J2": round((j2 - self.j2) * PULSES_PER_DEG["J2"] / self.pulse_scale)}
        lead = max(delta, key=lambda k: abs(delta[k]))
        if delta[lead] == 0:
            self._print("already there")
            return 0.0
        for name, now, target in (("J1", self.j1, j1), ("J2", self.j2, j2)):
            self._print(f"{name}: {now:+.2f} -> {target:+.2f} deg, {delta[name]} pulses")
        rate = SPEED_DEG_S * PULSES_PER_DEG[lead]  # the real top rate; the ramp dominates short moves
        self._print(f"lead axis {lead}, up to {rate:.0f} pulses/s (v18)")
        return move_duration_s(delta[lead], round(rate))

    def _scan(self) -> None:
        n = len(SCAN_ORDER)
        self._print(f"=== scan: {n} stops, {self.wait_s:.1f} s wait between moves. "
                    "Send anything to stop. ===")
        for i, (name, j1, j2) in enumerate(SCAN_ORDER, start=1):
            self._print(f"--- scan {i}/{n} {name}: J1 {j1:+.2f} deg, J2 {j2:+.2f} deg ---")
            move_s = self._plan(j1, j2)
            t0 = time.monotonic() + (0.05 if self.pulse_scale else 0.0)
            if self._stopped(move_s + (0.05 if self.pulse_scale else 0.0)):
                self.j1, self.j2 = j1 / 2, j2 / 2  # somewhere on the way
                return
            self.j1, self.j2 = j1, j2
            self.leg_times.append((name, t0, time.monotonic()))
            self._print("done")
            self._position()
            if i < n:
                self._print(f"waiting {self.wait_s:.1f} s at {name}")
                if self._stopped(self.wait_s):
                    return
        self._print("=== scan done ===")


def wait_for(condition, timeout_s: float = 5.0) -> None:
    deadline = time.monotonic() + timeout_s
    while not condition():
        assert time.monotonic() < deadline, "timed out"
        time.sleep(0.01)
