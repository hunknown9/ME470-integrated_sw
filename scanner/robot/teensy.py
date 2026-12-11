"""Serial link to the Teensy 4.1 that drives the J1 and J2 steppers.

The Teensy runs ``firmware/stepper_control/stepper_control.ino`` (in this repository; called stepper_bench_test up to v20)
(v20 or later: ``goto`` with J1 -90..90, J2 -65..85). It reads one command per line and prints plain-text lines back;
this module sends the commands and turns the lines it gets into events.

Commands used here:

* ``start_scan``: visit the scan waypoints in order (wp6, wp3, wp1, home in v18),
  waiting a fixed time at each one. The order and wait are set in the sketch.
* ``stop``: anything sent while the arm moves or waits stops it at once; the
  sketch keeps counting where it is. Sent while idle, it only prints the help.
* ``pos``: print the current joint angles.
* ``home``: J1 and J2 back to 0 deg, 0 deg (the pose at Teensy start-up).
* ``goto A B S`` (v19): J1 to A deg and J2 to B deg together, at most S deg/s. The
  sketch refuses targets outside its own limits ("goto rejected: ...").

The Teensy's USB serial port does not reset the board when it is opened, so
connecting keeps the position the Teensy counted since it started.
"""

from __future__ import annotations

import logging
import math
import re
import threading
from dataclasses import dataclass
from typing import Callable, Protocol

from PySide6 import QtCore

log = logging.getLogger(__name__)

BAUD = 115200          # ignored by the Teensy's USB serial, needed by pyserial
READ_TIMEOUT_S = 0.1   # how often the reader checks whether it should stop
TEENSY_USB_VID = 0x16C0
DAMIAO_CAN_USB_VID = 0x2E88   # Damiao USB-to-CAN board (J3 servo), listed so it can be told apart

CMD_START_SCAN = "start_scan"
CMD_STOP = "stop"
CMD_POSITION = "pos"
CMD_HOME = "home"


def goto_command(j1_deg: float, j2_deg: float, speed_deg_s: float) -> str:
    return f"goto {j1_deg:.3f} {j2_deg:.3f} {speed_deg_s:.3f}"


class SerialPort(Protocol):
    """What the link needs from a port; ``serial.Serial`` provides it."""

    def readline(self) -> bytes: ...
    def write(self, data: bytes) -> int | None: ...
    def flush(self) -> None: ...
    def close(self) -> None: ...


Opener = Callable[[str], SerialPort]


def open_serial(port: str) -> SerialPort:
    import serial

    return serial.Serial(port, BAUD, timeout=READ_TIMEOUT_S, write_timeout=1.0)


@dataclass(frozen=True)
class PortInfo:
    device: str
    description: str
    is_teensy: bool
    is_can: bool = False

    @property
    def label(self) -> str:
        if self.is_teensy:
            return f"{self.device}  (Teensy)"
        return f"{self.device}  (CAN board)" if self.is_can else self.device


def list_ports() -> list[PortInfo]:
    """Serial ports on this computer, Teensy boards first."""
    try:
        from serial.tools import list_ports as tools
    except ImportError:
        return []
    found = [PortInfo(p.device, p.description or "", p.vid == TEENSY_USB_VID,
                      p.vid == DAMIAO_CAN_USB_VID) for p in tools.comports()]
    return sorted(found, key=lambda p: (not p.is_teensy, p.device))


# Lines the sketch prints (stepper_control.ino; v18..v20 as stepper_bench_test.ino) -----------------------------

@dataclass(frozen=True)
class TeensyEvent:
    """One line from the Teensy, as far as the scan is concerned.

    kind: ``scan_started`` (stops, wait_s), ``moving`` (index, stops, name),
    ``waiting`` (wait_s, name), ``scan_done``, ``stopped``, ``position`` (j1, j2),
    ``scan_error`` (text), ``home_started``, ``goto_started``, ``goto_rejected`` (v19),
    ``move_done`` (end of any single
    move: "done" or "already there"), ``axis_plan`` (name, pulses: printed before a
    move), ``lead_axis`` (name, rate), ``hello`` (version) or ``other``.
    """

    kind: str
    line: str
    index: int = 0
    stops: int = 0
    name: str = ""
    wait_s: float = 0.0
    j1: float = 0.0
    j2: float = 0.0
    version: str = ""
    pulses: int = 0      # axis_plan: signed pulses of this axis for the coming move
    rate: float = 0.0    # lead_axis: top pulse rate of the lead axis


_NUMBER = r"([+-]?\d+(?:\.\d+)?)"
_PATTERNS = [
    ("scan_started", re.compile(rf"^=== scan: (\d+) stops, {_NUMBER} s wait")),
    ("moving", re.compile(r"^--- scan (\d+)/(\d+) (\S+):")),
    ("waiting", re.compile(rf"^waiting {_NUMBER} s at (\S+)")),
    ("scan_done", re.compile(r"^=== scan done ===")),
    ("stopped", re.compile(r"^STOPPED by user")),
    ("position", re.compile(rf"^position: J1 {_NUMBER} deg, J2 {_NUMBER} deg")),
    ("scan_error", re.compile(r"^scan order has unknown waypoint")),
    ("home_started", re.compile(r"^--- home: ")),
    ("goto_started", re.compile(r"^--- goto: ")),
    ("goto_rejected", re.compile(r"^goto rejected: ")),
    ("move_done", re.compile(r"^(done|already there)$")),
    ("hello", re.compile(r"^Stepper (?:bench test|control) \((v\d+)\)")),   # v21+: "Stepper control"
    ("axis_plan", re.compile(rf"^(J\d): {_NUMBER} -> {_NUMBER} deg, (-?\d+) pulses")),
    ("lead_axis", re.compile(rf"^lead axis (J\d), up to {_NUMBER} pulses/s")),
]


def parse_line(line: str) -> TeensyEvent:
    line = line.strip()
    for kind, pattern in _PATTERNS:
        match = pattern.match(line)
        if not match:
            continue
        g = match.groups()
        if kind == "scan_started":
            return TeensyEvent(kind, line, stops=int(g[0]), wait_s=float(g[1]))
        if kind == "moving":
            return TeensyEvent(kind, line, index=int(g[0]), stops=int(g[1]), name=g[2])
        if kind == "waiting":
            return TeensyEvent(kind, line, wait_s=float(g[0]), name=g[1])
        if kind == "position":
            return TeensyEvent(kind, line, j1=float(g[0]), j2=float(g[1]))
        if kind == "hello":
            return TeensyEvent(kind, line, version=g[0])
        if kind == "axis_plan":
            return TeensyEvent(kind, line, name=g[0], pulses=int(g[3]))
        if kind == "lead_axis":
            return TeensyEvent(kind, line, name=g[0], rate=float(g[1]))
        return TeensyEvent(kind, line)
    return TeensyEvent("other", line)


# Move timing (mirrors moveTo() / rampRate() in the sketch) -------------------------------

RAMP_START_PULSES_PER_S = 100.0   # kRampStartPulsesPerSec
RAMP_PULSES_PER_S2 = 500.0        # kRampPulsesPerSec2
DIR_SETUP_S = 0.050               # kDirSetupMs: pause between printing the plan and the first pulse


def move_duration_s(lead_pulses: int, top_rate: float) -> float:
    """How long the sketch takes to send ``lead_pulses`` pulses with its ramp (excluding
    the direction-setup pause). Each pulse lasts two half periods rounded down to
    whole microseconds, as delayMicroseconds() does."""
    n = abs(int(lead_pulses))
    if n == 0 or top_rate <= 0:
        return 0.0
    start = min(top_rate, RAMP_START_PULSES_PER_S)
    total_us = 0
    for i in range(n):
        from_end = min(i, n - 1 - i)
        rate = min(top_rate, math.sqrt(start * start + 2.0 * RAMP_PULSES_PER_S2 * from_end))
        total_us += 2 * int(0.5e6 / rate)
    return total_us / 1e6


# The link ----------------------------------------------------------------------------

class TeensyLink(QtCore.QThread):
    """Owns one serial port: a background thread reads lines, ``send`` writes.

    Signals arrive in the UI thread. ``connection_changed(False)`` is emitted
    when the port closes for any reason, after ``failed`` if it was an error.
    """

    connection_changed = QtCore.Signal(bool)
    event_received = QtCore.Signal(object)  # TeensyEvent
    failed = QtCore.Signal(str)

    def __init__(self, port: str, opener: Opener = open_serial, parent=None):
        super().__init__(parent)
        self.port = port
        self._opener = opener
        self._serial: SerialPort | None = None
        self._write_lock = threading.Lock()
        self._stop = threading.Event()

    def send(self, command: str) -> bool:
        """Write one command line. False if the port is not open or the write failed."""
        with self._write_lock:
            if self._serial is None:
                return False
            try:
                self._serial.write((command + "\n").encode("ascii"))
                self._serial.flush()
            except Exception as exc:  # pyserial raises SerialException / OSError
                log.warning("Write to %s failed: %s", self.port, exc)
                self.failed.emit(f"Could not send '{command}': {exc}")
                return False
        log.info("-> Teensy: %s", command)
        return True

    def shutdown(self) -> None:
        self._stop.set()

    def run(self) -> None:
        try:
            port = self._opener(self.port)
        except Exception as exc:
            self.failed.emit(f"Could not open {self.port}: {exc}")
            self.connection_changed.emit(False)
            return
        with self._write_lock:
            self._serial = port
        self.connection_changed.emit(True)
        buffer = b""
        try:
            while not self._stop.is_set():
                chunk = port.readline()
                if not chunk:
                    continue
                buffer += chunk
                if not buffer.endswith(b"\n"):
                    continue  # partial line: the rest comes with the next read
                text = buffer.decode("ascii", errors="replace").strip()
                buffer = b""
                if text:
                    self.event_received.emit(parse_line(text))
        except Exception as exc:
            if not self._stop.is_set():
                self.failed.emit(f"Connection to {self.port} lost: {exc}")
        finally:
            with self._write_lock:
                self._serial = None
            try:
                port.close()
            except Exception:
                log.exception("Closing %s failed", self.port)
            self.connection_changed.emit(False)
