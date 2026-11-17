"""J3 Damiao servo (DM-J4340P) through the Damiao USB-to-CAN board, for the scan sequence.

Ported from ME470-control ``motor_tests/damiao/common.py`` (``safe_enable`` and the
position limits). Rules carried over from the J3 incident of 2026-11-14:

* Every enable first switches the control mode MIT -> POS_VEL, which resets the
  motor's internal command values, then reads the position, holds it, enables
  and watches 1 s for a jump (disables at once if it jumps).
* Every target must lie inside the J3 position limits; the motor is disabled if
  it ever gets more than 1 deg past one.

All angles here are MOTOR encoder angles (the joint turns 24/19 as far).
"""

from __future__ import annotations

import logging
import math
import queue
import threading
import time
from dataclasses import dataclass
from typing import Any, Callable

from PySide6 import QtCore

log = logging.getLogger(__name__)

BAUD = 921600
MOTOR_ID = 0x01
FEEDBACK_ID = 0x11
MODEL = "4340P"
DAMIAO_USB_VID = 0x2E88   # the USB-to-CAN board as seen on macOS ("CDC Device")

# J3 motor encoder degrees (user, 2026-11-14 late; ME470-control CLAUDE.md).
J3_POS_MIN_DEG = -199.0
# High limit moved 5 deg further out on 2026-11-17 (user): -38.1, 5 deg inside the stop at -33.06
# (was -43.1, 10 deg inside). The motor is disabled 1 deg past it (-37.1).
J3_POS_MAX_DEG = -38.1          # the "high-angle limit" the scan goes to
POS_LIMIT_OVERSHOOT_DEG = 1.0
J3_ZERO_DEG = -123.0            # forearm straight up = robot zero pose (+-2 deg belt backlash)
ZERO_TOLERANCE_DEG = 10.0

COMMAND_PERIOD_S = 0.02
IDLE_FEEDBACK_PERIOD_S = 0.2
ARRIVED_TOLERANCE_DEG = 0.5
ARRIVED_VEL_RAD_S = 0.02
RUNAWAY_MARGIN_DEG = 10.0
VLIM_MIN_RAD_S = 0.02
VLIM_MAX_RAD_S = 1.0
HOLD_VLIM_RAD_S = 0.2

RID_CTRL_MODE = 10
MODE_MIT = 1
MODE_POS_VEL = 2
STILL_VEL_RAD_S = 0.05
JUMP_WATCH_S = 1.0
JUMP_MAX_DEG = 3.0
JUMP_MAX_VEL_RAD_S = 0.6

STATUS_NAMES = {0x0: "disabled", 0x1: "enabled", 0x8: "FAULT over-voltage", 0x9: "FAULT under-voltage",
                0xA: "FAULT over-current", 0xB: "FAULT MOS over-temperature",
                0xC: "FAULT rotor over-temperature", 0xD: "FAULT communication lost",
                0xE: "FAULT overload"}


class ServoError(RuntimeError):
    pass


def open_damiao(port: str):
    """(controller, motor) on the real hardware. Imported late: motorbridge is optional."""
    from motorbridge import Controller

    ctrl = Controller.from_dm_serial(port, BAUD)
    motor = ctrl.add_damiao_motor(MOTOR_ID, FEEDBACK_ID, MODEL)
    return ctrl, motor


def _modes():
    from motorbridge import Mode

    return Mode.MIT, Mode.POS_VEL


@dataclass(frozen=True)
class ServoState:
    pos_deg: float
    vel: float
    torque: float
    status: str
    enabled: bool
    fault: bool

    @property
    def near_zero(self) -> bool:
        return abs(self.pos_deg - J3_ZERO_DEG) <= ZERO_TOLERANCE_DEG


def _state(raw) -> ServoState:
    return ServoState(math.degrees(raw.pos), raw.vel, raw.torq,
                      STATUS_NAMES.get(raw.status_code, f"status 0x{raw.status_code:X}"),
                      raw.status_code == 0x1, raw.status_code >= 0x8)


def clamp_vlim(vlim: float) -> float:
    return max(VLIM_MIN_RAD_S, min(VLIM_MAX_RAD_S, vlim))


class ServoLink(QtCore.QThread):
    """Owns the CAN board and the J3 motor. Commands are queued from the UI thread;
    signals arrive in the UI thread."""

    connection_changed = QtCore.Signal(bool)
    state_changed = QtCore.Signal(object)   # ServoState
    ready = QtCore.Signal(float)            # enabled and holding; start position, rad
    arrived = QtCore.Signal(float)          # target reached, rad
    disabled = QtCore.Signal(str)           # why
    failed = QtCore.Signal(str)

    def __init__(self, port: str, opener: Callable[[str], Any] = open_damiao,
                 modes: Callable[[], tuple] = _modes, parent=None):
        super().__init__(parent)
        self.port = port
        self._opener = opener
        self._modes = modes
        self._commands: queue.SimpleQueue = queue.SimpleQueue()
        self._stop = threading.Event()
        self._ctrl = self._motor = None
        self.enabled = False
        self._target = 0.0
        self._vlim = HOLD_VLIM_RAD_S
        self._move_from = 0.0
        self._moving = False
        self.last_state: ServoState | None = None

    # UI thread ----------------------------------------------------------------------------

    def prepare(self) -> None:
        """Safe-enable holding the current position (must be near the zero pose)."""
        self._commands.put(("prepare", None))

    def move_to(self, target_rad: float, vlim: float) -> None:
        self._commands.put(("move", (target_rad, clamp_vlim(vlim))))

    def disable(self, why: str = "disabled") -> None:
        self._commands.put(("disable", why))

    def shutdown(self) -> None:
        self._commands.put(("disable", "closing"))
        self._stop.set()

    # servo thread ---------------------------------------------------------------------------

    def run(self) -> None:
        try:
            self._ctrl, self._motor = self._opener(self.port)
        except Exception as exc:
            self.failed.emit(f"Could not open the CAN board on {self.port}: {exc}")
            self.connection_changed.emit(False)
            return
        self.connection_changed.emit(True)
        last_idle = 0.0
        try:
            while True:
                stopping = self._stop.is_set()
                self._run_commands()
                if stopping:
                    break
                try:
                    if self.enabled:
                        self._control_step()
                    elif time.monotonic() - last_idle > IDLE_FEEDBACK_PERIOD_S:
                        last_idle = time.monotonic()
                        self._motor.request_feedback()
                        self._poll_and_report()
                    else:
                        time.sleep(0.01)
                except ServoError as exc:
                    self._disable_now(str(exc))
                    self.failed.emit(str(exc))
        except Exception as exc:
            log.exception("Servo thread crashed")
            self._disable_now("error")
            self.failed.emit(f"Servo error: {exc}")
        finally:
            self._disable_now("closing")
            try:
                close = getattr(self._ctrl, "close", None)
                if close:
                    close()
            except Exception:
                log.exception("Closing the CAN board failed")
            self.connection_changed.emit(False)

    def _run_commands(self) -> None:
        while True:
            try:
                command, arg = self._commands.get_nowait()
            except queue.Empty:
                return
            if command == "disable":
                self._disable_now(arg)
            elif command == "prepare":
                try:
                    self.ready.emit(self._safe_enable())
                except ServoError as exc:
                    self._disable_now("enable failed")
                    self.failed.emit(str(exc))
            elif command == "move":
                target, vlim = arg
                if not self.enabled:
                    continue
                if not math.radians(J3_POS_MIN_DEG) <= target <= math.radians(J3_POS_MAX_DEG):
                    self._disable_now("target outside the limits")
                    self.failed.emit(f"J3 target {math.degrees(target):.1f} deg is outside the limits")
                    continue
                self._move_from = (math.radians(self.last_state.pos_deg) if self.last_state is not None
                                   else self._target)
                self._target, self._vlim, self._moving = target, vlim, True
                log.info("J3 -> %.2f deg at %.3f rad/s", math.degrees(target), vlim)

    def _poll_and_report(self):
        self._ctrl.poll_feedback_once()
        raw = self._motor.get_state()
        if raw is None:
            return None
        state = _state(raw)
        self.last_state = state
        self.state_changed.emit(state)
        return raw

    def _read(self, timeout_s: float = 1.0):
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self._motor.request_feedback()
            time.sleep(0.02)
            raw = self._poll_and_report()
            if raw is not None:
                return raw
        return None

    def _set_mode(self, mode, code: int, name: str) -> None:
        last = None
        for _ in range(3):
            try:
                self._motor.ensure_mode(mode, 1000)
                if self._motor.get_register_u32(RID_CTRL_MODE, 300) == code:
                    return
                last = "read back a different mode"
            except Exception as exc:
                last = exc
            time.sleep(0.2)
        raise ServoError(f"Could not switch J3 to {name} mode ({last}). Not enabled.")

    def _safe_enable(self) -> float:
        if self.enabled:
            raise ServoError("J3 is already enabled")
        raw = self._read()
        if raw is None:
            raise ServoError("No feedback from J3. Not enabled.")
        state = _state(raw)
        if state.fault:
            raise ServoError(f"J3 reports {state.status}. Not enabled.")
        if raw.status_code != 0x0:
            raise ServoError(f"J3 is not disabled ({state.status}); not touching it.")
        if abs(raw.vel) > STILL_VEL_RAD_S:
            raise ServoError("J3 shaft is moving. Hold the forearm still. Not enabled.")
        if not state.near_zero:
            raise ServoError(f"J3 reads {state.pos_deg:.1f} deg, not the zero pose (about {J3_ZERO_DEG:g} "
                             f"+- {ZERO_TOLERANCE_DEG:g}). Put the forearm straight up. Not enabled.")
        mit, pos_vel = self._modes()
        self._set_mode(mit, MODE_MIT, "MIT")
        self._set_mode(pos_vel, MODE_POS_VEL, "position-velocity")
        time.sleep(0.1)
        raw = self._read()
        if raw is None or raw.status_code != 0x0 or abs(raw.vel) > STILL_VEL_RAD_S:
            raise ServoError("Unexpected J3 state after the mode switch. Not enabled.")
        if not math.radians(J3_POS_MIN_DEG) <= raw.pos <= math.radians(J3_POS_MAX_DEG):
            raise ServoError("J3 is outside its position limits. Not enabled.")
        start = raw.pos

        self._motor.send_pos_vel(start, HOLD_VLIM_RAD_S)
        self._motor.enable()
        self.enabled = True
        self._target, self._vlim, self._moving = start, HOLD_VLIM_RAD_S, False
        t0 = time.monotonic()
        while time.monotonic() - t0 < JUMP_WATCH_S:
            self._motor.send_pos_vel(start, HOLD_VLIM_RAD_S)
            time.sleep(0.005)
            raw = self._poll_and_report()
            if raw is None:
                continue
            if (abs(raw.pos - start) > math.radians(JUMP_MAX_DEG) or abs(raw.vel) > JUMP_MAX_VEL_RAD_S
                    or raw.status_code >= 0x8):
                self._disable_now("jump on enable")
                raise ServoError("J3 JUMPED on enable and was disabled at once. Switch the 24 V adaptor "
                                 "off and on before trying again.")
        return start

    def _control_step(self) -> None:
        self._motor.send_pos_vel(self._target, self._vlim)
        time.sleep(COMMAND_PERIOD_S)
        raw = self._poll_and_report()
        if raw is None:
            return
        if raw.status_code >= 0x8:
            raise ServoError(f"J3 reports {_state(raw).status}; disabled.")
        margin = math.radians(POS_LIMIT_OVERSHOOT_DEG)
        if not math.radians(J3_POS_MIN_DEG) - margin <= raw.pos <= math.radians(J3_POS_MAX_DEG) + margin:
            raise ServoError(f"J3 at {math.degrees(raw.pos):.1f} deg is past a position limit; disabled.")
        if self._moving:
            lo = min(self._move_from, self._target) - math.radians(RUNAWAY_MARGIN_DEG)
            hi = max(self._move_from, self._target) + math.radians(RUNAWAY_MARGIN_DEG)
            if not lo <= raw.pos <= hi:
                raise ServoError(f"J3 left its planned range ({math.degrees(raw.pos):.1f} deg); disabled.")
            if (abs(raw.pos - self._target) < math.radians(ARRIVED_TOLERANCE_DEG)
                    and abs(raw.vel) < ARRIVED_VEL_RAD_S):
                self._moving = False
                self.arrived.emit(self._target)

    def _disable_now(self, why: str) -> None:
        if self._motor is None or not self.enabled:
            return
        try:
            self._motor.disable()
        except Exception:
            log.exception("J3 disable failed")
        self.enabled = False
        self._moving = False
        log.info("J3 disabled (%s)", why)
        self.disabled.emit(why)
