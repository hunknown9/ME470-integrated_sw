"""A stand-in for the Teensy's serial port that answers like stepper_bench_test.ino v18.

No hardware: it only prints the lines the sketch would print, on a faster clock.
"""

from __future__ import annotations

import queue
import threading
import time

SCAN_ORDER = [("wp6", 30.0, 62.0), ("wp3", 0.0, 62.0), ("wp1", -30.0, 62.0), ("home", 0.0, 0.0)]


class FakeTeensy:
    def __init__(self, move_s: float = 0.15, wait_s: float = 0.3, version: str = "v18"):
        self.move_s = move_s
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
        elif cmd == "pos":
            self._position()
        else:
            self._print(f"Stepper bench test ({self.version}). Waypoints, J1 + J2 together: ...")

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

    def _scan(self) -> None:
        n = len(SCAN_ORDER)
        self._print(f"=== scan: {n} stops, {self.wait_s:.1f} s wait between moves. "
                    "Send anything to stop. ===")
        for i, (name, j1, j2) in enumerate(SCAN_ORDER, start=1):
            self._print(f"--- scan {i}/{n} {name}: J1 {j1:+.2f} deg, J2 {j2:+.2f} deg ---")
            if self._stopped(self.move_s):
                self.j1, self.j2 = j1 / 2, j2 / 2  # somewhere on the way
                return
            self.j1, self.j2 = j1, j2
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
