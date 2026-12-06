"""J3..J6 Damiao actuators on one CAN chain, through the Damiao USB-to-CAN board.

Generalises the J3 servo link (rules from the J3 incident of 2026-11-14, ME470-control
``motor_tests/damiao/common.py``) to every motor on the chain:

* Enabling needs the arm at the zero pose (every joint within ``ZERO_TOLERANCE_DEG``).
  Each motor in turn: control mode MIT -> POS_VEL (resets the motor's internal command
  values), read the position, hold it, enable, then 1 s watching for a jump. Any problem
  disables every motor.
* Every target must lie inside the joint limits (config ``[joints]``) and the motor's own
  limits (``[hardware.Jn]``, where measured). A motor more than 1 deg past one, leaving
  its planned range by 10 deg, or reporting a fault disables every motor.
* A move is streamed: every 20 ms each motor gets the position it should have reached on
  a smooth profile (``smooth_s``: cosine-shaped acceleration and deceleration, so the
  acceleration never jumps), with a speed limit a little above the profile's speed. The
  motors' own POS_VEL ramp then only follows small steps, instead of shaping the whole
  move (which made the end of each move judder, 2026-12-04).
* While disabled the link only reads the encoders (for the Robot box readout, and for
  measuring each joint's zero and direction).

Joint angles are in rad, as in the kinematics; ``DamiaoJoint`` converts to motor angles.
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

from .hardware import DamiaoJoint

log = logging.getLogger(__name__)

BAUD = 921600
COMMAND_PERIOD_S = 0.02
IDLE_FEEDBACK_PERIOD_S = 0.2
ARRIVED_TOLERANCE_DEG = 0.5       # motor degrees
ARRIVED_VEL_RAD_S = 0.02
RUNAWAY_MARGIN_DEG = 10.0         # motor degrees outside [start, target]
LIMIT_OVERSHOOT_DEG = 1.0
ZERO_TOLERANCE_DEG = 10.0         # joint degrees from 0 to count as the zero pose
VLIM_MIN_RAD_S = 0.02
VLIM_MAX_RAD_S = 1.0
HOLD_VLIM_RAD_S = 0.2

# Streaming profile: acceleration and deceleration each take this share of the move, kept
# between the two times below (the Teensy's own J1/J2 ramp is about 0.5..1 s).
ACCEL_SHARE = 0.2
ACCEL_MIN_S = 0.3
ACCEL_MAX_S = 1.0
STREAM_VLIM_FACTOR = 1.5          # speed limit sent = profile peak speed x this + the extra below
STREAM_VLIM_EXTRA_RAD_S = 0.05
TRACKING_MAX_DEG = 15.0           # motor degrees behind / ahead of the profile: stop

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


class ChainError(RuntimeError):
    pass


def accel_time(duration_s: float) -> float:
    """Acceleration (and deceleration) time of a streamed move of ``duration_s``."""
    return min(duration_s / 2.0, max(ACCEL_MIN_S, min(ACCEL_MAX_S, ACCEL_SHARE * duration_s)))


def smooth_s(t: float, duration_s: float) -> float:
    """Share 0..1 of a move done at time ``t``: speed rises along half a cosine over the
    acceleration time, stays constant, and falls the same way. Position, speed and
    acceleration are continuous; the speed is 0 at both ends."""
    T = duration_s
    if T <= 0 or t >= T:
        return 1.0
    if t <= 0:
        return 0.0
    ta = accel_time(T)
    v = 1.0 / (T - ta)                       # cruise speed (share per second)

    def ramp(x: float) -> float:             # distance covered x seconds into the ramp
        return v * (x / 2.0 - ta / (2.0 * math.pi) * math.sin(math.pi * x / ta))
    if t < ta:
        return ramp(t)
    if t <= T - ta:
        return v * ta / 2.0 + v * (t - ta)
    return 1.0 - ramp(T - t)


def peak_share_speed(duration_s: float) -> float:
    """Highest speed of ``smooth_s`` (share per second)."""
    return 1.0 / (duration_s - accel_time(duration_s)) if duration_s > 0 else math.inf


def open_damiao_chain(port: str, joints: list[DamiaoJoint]):
    """(controller, {name: motor}) on the real hardware. motorbridge is imported late."""
    from motorbridge import Controller

    ctrl = Controller.from_dm_serial(port, BAUD)
    motors = {j.name: ctrl.add_damiao_motor(j.motor_id, j.feedback_id, j.model) for j in joints}
    return ctrl, motors


def _modes():
    from motorbridge import Mode

    return Mode.MIT, Mode.POS_VEL


@dataclass(frozen=True)
class MotorReading:
    name: str
    motor_deg: float
    joint_deg: float | None      # None while the joint is not calibrated
    vel: float                   # motor rad/s
    status: str
    enabled: bool
    fault: bool


class DamiaoChain(QtCore.QThread):
    """Owns the CAN board and the J3..J6 motors. Commands are queued from the UI thread;
    signals arrive in the UI thread."""

    connection_changed = QtCore.Signal(bool)
    readings_changed = QtCore.Signal(object)   # dict name -> MotorReading
    ready = QtCore.Signal()                    # all enabled and holding
    arrived = QtCore.Signal()                  # every motor at its target
    disabled = QtCore.Signal(str)              # why
    failed = QtCore.Signal(str)

    def __init__(self, port: str, joints: dict[str, DamiaoJoint],
                 joint_limits: dict[str, tuple[float, float]],
                 opener: Callable[[str, list], Any] = open_damiao_chain,
                 modes: Callable[[], tuple] = _modes, parent=None):
        super().__init__(parent)
        self.port = port
        self.joints = joints
        self.joint_limits = joint_limits    # rad, from [joints]
        self._opener = opener
        self._modes = modes
        self._commands: queue.SimpleQueue = queue.SimpleQueue()
        self._stop = threading.Event()
        self._ctrl = None
        self._motors: dict[str, Any] = {}
        self.enabled = False
        self._target: dict[str, float] = {}      # motor rad
        self._vlim: dict[str, float] = {}
        self._from: dict[str, float] = {}
        self._goal: dict[str, float] = {}         # final motor target of the move
        self._t0 = 0.0
        self._T = 0.0
        self._moving = False
        self.readings: dict[str, MotorReading] = {}
        self._raw: dict[str, Any] = {}

    # UI thread -----------------------------------------------------------------------

    def prepare(self) -> None:
        """Enable every motor holding where it is (the arm must be at the zero pose)."""
        self._commands.put(("prepare", None))

    def move_to(self, targets_rad: dict[str, float], duration_s: float) -> None:
        """Joint targets (rad); each motor's speed is set so it takes ``duration_s``."""
        self._commands.put(("move", (dict(targets_rad), float(duration_s))))

    def hold(self) -> None:
        """Stop where they are and keep holding (stays enabled)."""
        self._commands.put(("hold", None))

    def disable(self, why: str = "disabled") -> None:
        self._commands.put(("disable", why))

    def shutdown(self) -> None:
        self._commands.put(("disable", "closing"))
        self._stop.set()

    def joint_rad(self) -> dict[str, float]:
        """Latest joint angles of the calibrated joints (rad)."""
        return {n: math.radians(r.joint_deg) for n, r in self.readings.items()
                if r.joint_deg is not None}

    # chain thread --------------------------------------------------------------------

    def run(self) -> None:
        try:
            self._ctrl, self._motors = self._opener(self.port, list(self.joints.values()))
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
                        self._read_all(request=True)
                    else:
                        time.sleep(0.01)
                except ChainError as exc:
                    self._disable_all(str(exc))
                    self.failed.emit(str(exc))
        except Exception as exc:
            log.exception("CAN chain thread crashed")
            self._disable_all("error")
            self.failed.emit(f"CAN chain error: {exc}")
        finally:
            self._disable_all("closing")
            self._close_board()
            self.connection_changed.emit(False)

    def _close_board(self) -> None:
        """Release the serial port as motorbridge's own ``with`` block does: shutdown, then close
        (close alone left the port busy for the next connection)."""
        for step in ("shutdown", "close"):
            try:
                fn = getattr(self._ctrl, step, None)
                if fn:
                    fn()
            except Exception:
                log.exception("CAN board %s failed", step)

    def _run_commands(self) -> None:
        while True:
            try:
                command, arg = self._commands.get_nowait()
            except queue.Empty:
                return
            try:
                if command == "disable":
                    self._disable_all(arg)
                elif command == "prepare":
                    self._safe_enable_all()
                    self.ready.emit()
                elif command == "move":
                    self._start_move(*arg)
                elif command == "hold":
                    self._hold_here()
            except ChainError as exc:
                self._disable_all(f"{command} failed")
                self.failed.emit(str(exc))

    # feedback --------------------------------------------------------------------------

    def _reading(self, name: str, raw) -> MotorReading:
        j = self.joints[name]
        joint = math.degrees(j.to_joint_rad(raw.pos)) if j.calibrated else None
        return MotorReading(name, math.degrees(raw.pos), joint, raw.vel,
                            STATUS_NAMES.get(raw.status_code, f"status 0x{raw.status_code:X}"),
                            raw.status_code == 0x1, raw.status_code >= 0x8)

    def _read_all(self, request: bool) -> dict[str, Any]:
        if request:
            for m in self._motors.values():
                m.request_feedback()
            time.sleep(0.005)
        self._ctrl.poll_feedback_once()
        got = {}
        for name, m in self._motors.items():
            raw = m.get_state()
            if raw is not None:
                got[name] = raw
                self._raw[name] = raw
                self.readings[name] = self._reading(name, raw)
        if got:
            self.readings_changed.emit(dict(self.readings))
        return got

    def _read_every(self, timeout_s: float = 1.0) -> dict[str, Any]:
        """A fresh reading from every motor, or ChainError naming the silent ones."""
        deadline = time.monotonic() + timeout_s
        got: dict[str, Any] = {}
        while time.monotonic() < deadline and len(got) < len(self._motors):
            got.update(self._read_all(request=True))
            time.sleep(0.02)
        silent = [n for n in self._motors if n not in got]
        if silent:
            raise ChainError(f"No feedback from {', '.join(silent)} (CAN ID, wiring, power?). "
                             "Nothing enabled.")
        return got

    # enabling ---------------------------------------------------------------------------

    def _set_mode(self, name: str, mode, code: int, label: str) -> None:
        m = self._motors[name]
        last = None
        for _ in range(3):
            try:
                m.ensure_mode(mode, 1000)
                if m.get_register_u32(RID_CTRL_MODE, 300) == code:
                    return
                last = "read back a different mode"
            except Exception as exc:
                last = exc
            time.sleep(0.2)
        raise ChainError(f"Could not switch {name} to {label} mode ({last}). Nothing enabled.")

    def _check_motor_limits(self, name: str, motor_rad: float, margin_deg: float = 0.0) -> None:
        lim = self.joints[name].motor_limits_rad()
        if lim is None:
            return
        m = math.radians(margin_deg)
        if not lim[0] - m <= motor_rad <= lim[1] + m:
            raise ChainError(f"{name} motor at {math.degrees(motor_rad):.1f} deg is outside its limits "
                             f"{math.degrees(lim[0]):.1f}..{math.degrees(lim[1]):.1f}")

    def _check_joint_limits(self, name: str, joint_rad: float, margin_deg: float = 0.0) -> None:
        lo, hi = self.joint_limits[name]
        m = math.radians(margin_deg)
        if not lo - m <= joint_rad <= hi + m:
            raise ChainError(f"{name} joint at {math.degrees(joint_rad):+.1f} deg is outside its limits "
                             f"{math.degrees(lo):+.0f}..{math.degrees(hi):+.0f}")

    def _safe_enable_all(self) -> None:
        if self.enabled:
            raise ChainError("The CAN motors are already enabled")
        missing = [j.missing() for j in self.joints.values() if not j.calibrated]
        if missing:
            raise ChainError("Not calibrated: " + "; ".join(missing) + ". Nothing enabled.")
        raws = self._read_every()
        for name, raw in raws.items():
            r = self._reading(name, raw)
            if r.fault:
                raise ChainError(f"{name} reports {r.status}. Nothing enabled.")
            if raw.status_code != 0x0:
                raise ChainError(f"{name} is not disabled ({r.status}); not touching it.")
            if abs(raw.vel) > STILL_VEL_RAD_S:
                raise ChainError(f"{name} is moving. Hold the arm still. Nothing enabled.")
            self._check_motor_limits(name, raw.pos)
            if abs(r.joint_deg) > ZERO_TOLERANCE_DEG:
                raise ChainError(f"{name} reads {r.joint_deg:+.1f} deg (motor {r.motor_deg:.1f}), not the "
                                 f"zero pose (0 +- {ZERO_TOLERANCE_DEG:g}). Put the arm straight up. "
                                 "Nothing enabled.")
        mit, pos_vel = self._modes()
        try:
            for name in self._motors:          # J3, J4, J5, J6 in turn
                self._enable_one(name, mit, pos_vel)
        except ChainError:
            self._disable_all("enable failed")
            raise

    def _enable_one(self, name: str, mit, pos_vel) -> None:
        m = self._motors[name]
        self._set_mode(name, mit, MODE_MIT, "MIT")
        self._set_mode(name, pos_vel, MODE_POS_VEL, "position-velocity")
        time.sleep(0.1)
        raw = self._read_every().get(name)
        if raw is None or raw.status_code != 0x0 or abs(raw.vel) > STILL_VEL_RAD_S:
            raise ChainError(f"Unexpected {name} state after the mode switch. Nothing enabled.")
        start = raw.pos
        m.send_pos_vel(start, HOLD_VLIM_RAD_S)
        m.enable()
        self.enabled = True
        self._target[name], self._vlim[name], self._from[name] = start, HOLD_VLIM_RAD_S, start
        t0 = time.monotonic()
        while time.monotonic() - t0 < JUMP_WATCH_S:
            for n in self._target:             # keep every enabled motor holding
                self._motors[n].send_pos_vel(self._target[n], self._vlim[n])
            time.sleep(0.005)
            raw = self._read_all(request=False).get(name)
            if raw is None:
                continue
            if (abs(raw.pos - start) > math.radians(JUMP_MAX_DEG) or abs(raw.vel) > JUMP_MAX_VEL_RAD_S
                    or raw.status_code >= 0x8):
                raise ChainError(f"{name} JUMPED on enable; every motor was disabled. Switch the 24 V "
                                 "supply off and on before trying again.")

    # moving ----------------------------------------------------------------------------

    def _start_move(self, targets: dict[str, float], duration_s: float) -> None:
        if not self.enabled:
            raise ChainError("Move refused: the CAN motors are not enabled")
        plan = {}
        for name, joint in targets.items():
            j = self.joints[name]
            self._check_joint_limits(name, joint)
            motor = j.to_motor_rad(joint)
            self._check_motor_limits(name, motor)
            plan[name] = motor
        peak = peak_share_speed(duration_s)
        for name, motor in plan.items():
            now = self._raw[name].pos if name in self._raw else self._target[name]
            vlim = abs(motor - now) * peak * STREAM_VLIM_FACTOR + STREAM_VLIM_EXTRA_RAD_S
            self._from[name] = now
            self._goal[name] = motor
            self._target[name] = now                  # streamed from here (see _control_step)
            self._vlim[name] = max(VLIM_MIN_RAD_S, min(VLIM_MAX_RAD_S, vlim))
        self._t0 = time.monotonic()
        self._T = max(0.0, duration_s)
        self._moving = True
        log.info("CAN move %.2f s: %s", duration_s,
                 ", ".join(f"{n} {math.degrees(t):+.1f}" for n, t in targets.items()))

    def _hold_here(self) -> None:
        if not self.enabled:
            return
        for name in self._target:
            now = self._raw[name].pos if name in self._raw else self._target[name]
            self._target[name], self._from[name], self._vlim[name] = now, now, HOLD_VLIM_RAD_S
            self._goal[name] = now
        self._moving = False

    def _control_step(self) -> None:
        if self._moving:                              # next point of the streamed profile
            share = smooth_s(time.monotonic() - self._t0, self._T)
            for name in self._goal:
                self._target[name] = self._from[name] + (self._goal[name] - self._from[name]) * share
        streaming = self._moving and time.monotonic() - self._t0 < self._T
        for name, m in self._motors.items():
            if name in self._target:
                m.send_pos_vel(self._target[name], self._vlim[name])
        time.sleep(COMMAND_PERIOD_S)
        raws = self._read_all(request=False)
        done = True
        for name, raw in raws.items():
            if raw.status_code >= 0x8:
                raise ChainError(f"{name} reports {STATUS_NAMES.get(raw.status_code, 'a fault')}; "
                                 "every motor disabled.")
            self._check_motor_limits(name, raw.pos, LIMIT_OVERSHOOT_DEG)
            self._check_joint_limits(name, self.joints[name].to_joint_rad(raw.pos), LIMIT_OVERSHOOT_DEG)
            if self._moving:
                goal = self._goal.get(name, self._target[name])
                margin = math.radians(RUNAWAY_MARGIN_DEG)
                lo = min(self._from[name], goal) - margin
                hi = max(self._from[name], goal) + margin
                if not lo <= raw.pos <= hi:
                    raise ChainError(f"{name} left its planned range ({math.degrees(raw.pos):.1f} motor "
                                     "deg); every motor disabled.")
                if abs(raw.pos - self._target[name]) > math.radians(TRACKING_MAX_DEG):
                    raise ChainError(f"{name} is {math.degrees(abs(raw.pos - self._target[name])):.1f} motor "
                                     "deg off its planned path; every motor disabled.")
                if (streaming or abs(raw.pos - goal) >= math.radians(ARRIVED_TOLERANCE_DEG)
                        or abs(raw.vel) >= ARRIVED_VEL_RAD_S):
                    done = False
        if self._moving and done and len(raws) == len(self._motors):
            self._moving = False
            self.arrived.emit()

    def _disable_all(self, why: str) -> None:
        if not self.enabled:
            return
        for name, m in self._motors.items():
            try:
                m.disable()
            except Exception:
                log.exception("%s disable failed", name)
        self.enabled = False
        self._moving = False
        self._target.clear()
        self._vlim.clear()
        self._goal.clear()
        log.info("CAN motors disabled (%s)", why)
        self.disabled.emit(why)
