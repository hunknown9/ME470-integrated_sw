"""Serial link to the Teensy 4.1 that drives the J1 and J2 steppers.

The Teensy runs ``firmware/stepper_bench_test`` from the ME470-control repository
(v18 or later). It reads one command per line and prints plain-text lines back;
this module sends the commands and turns the lines it gets into events.

Commands used here:

* ``start_scan``: visit the scan waypoints in order (wp6, wp3, wp1, home in v18),
  waiting a fixed time at each one. The order and wait are set in the sketch.
* ``stop``: anything sent while the arm moves or waits stops it at once; the
  sketch keeps counting where it is. Sent while idle, it only prints the help.
* ``pos``: print the current joint angles.
* ``home``: J1 and J2 back to 0 deg, 0 deg (the pose at Teensy start-up).

The Teensy's USB serial port does not reset the board when it is opened, so
connecting keeps the position the Teensy counted since it started.
"""

from __future__ import annotations

import logging
import re
import threading
from dataclasses import dataclass
from typing import Callable, Protocol

from PySide6 import QtCore

log = logging.getLogger(__name__)

BAUD = 115200          # ignored by the Teensy's USB serial, needed by pyserial
READ_TIMEOUT_S = 0.1   # how often the reader checks whether it should stop
TEENSY_USB_VID = 0x16C0

CMD_START_SCAN = "start_scan"
CMD_STOP = "stop"
CMD_POSITION = "pos"
CMD_HOME = "home"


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

    @property
    def label(self) -> str:
        return f"{self.device}  (Teensy)" if self.is_teensy else self.device


def list_ports() -> list[PortInfo]:
    """Serial ports on this computer, Teensy boards first."""
    try:
        from serial.tools import list_ports as tools
    except ImportError:
        return []
    found = [PortInfo(p.device, p.description or "", p.vid == TEENSY_USB_VID)
             for p in tools.comports()]
    return sorted(found, key=lambda p: (not p.is_teensy, p.device))


# Lines the sketch prints (stepper_bench_test.ino v18) -----------------------------

@dataclass(frozen=True)
class TeensyEvent:
    """One line from the Teensy, as far as the scan is concerned.

    kind: ``scan_started`` (stops, wait_s), ``moving`` (index, stops, name),
    ``waiting`` (wait_s, name), ``scan_done``, ``stopped``, ``position`` (j1, j2),
    ``scan_error`` (text), ``home_started``, ``move_done`` (end of any single
    move: "done" or "already there"), ``hello`` (version) or ``other``.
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
    ("move_done", re.compile(r"^(done|already there)$")),
    ("hello", re.compile(r"^Stepper bench test \((v\d+)\)")),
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
        return TeensyEvent(kind, line)
    return TeensyEvent("other", line)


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
