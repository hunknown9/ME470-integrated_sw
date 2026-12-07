"""The real arm behind the ``ArmBackend`` interface: J1/J2 on the Teensy, J3..J6 on the
Damiao CAN chain. ``ScanRunner`` drives it exactly like the simulated arm.

One move (``move_to``, checked first along its whole path by ``ArmBackend``):

1. Its time T is the longest of: the Teensy's J1/J2 move at full speed (predicted from
   the sketch's ramp), each CAN joint's change at its ``[joints]`` speed limit, and the
   planned synchronised move.
2. The Teensy gets ``goto J1 J2 speed`` with the speed that makes its move last about T;
   each CAN motor follows a smooth profile lasting T, streamed every 20 ms (damiao_chain). So all six
   joints start together and arrive about together.
3. The move ends when the Teensy prints ``done`` and every CAN motor has arrived. A
   Teensy refusal, a CAN fault, or no arrival within T + ``MOVE_TIMEOUT_MARGIN_S``
   stops everything.

``stop()`` (scan stop / pause logic): J1/J2 stop where they are, the CAN motors hold.
``emergency_stop()``: J1/J2 stop, the CAN motors are DISABLED (they go limp).
"""

from __future__ import annotations

import math
import time

import numpy as np
from PySide6 import QtCore

from ..arm.backend import ArmBackend, MoveRefused
from ..arm.model import ArmModel
from ..arm.trajectory import JointMove, plan_move
from .damiao_chain import ACCEL_MAX_S, DamiaoChain, _modes, open_damiao_chain
from .hardware import Hardware
from .teensy import CMD_POSITION, CMD_STOP, TeensyEvent, TeensyLink, goto_command, open_serial

MOVE_TIMEOUT_MARGIN_S = 5.0
# A joint parked at a limit (a view at exactly +95, say) reads a little past it: the motors count
# as arrived within 0.5 motor deg. A move starting from there is checked from the limit itself
# when the joint is past it by at most this much (the CAN chain itself tolerates 1 deg).
START_SLACK_DEG = 1.0
NEEDED_SKETCH = 20     # stepper_control.ino v20+ (stepper_bench_test.ino up to v20): goto, J1 -90..90, J2 -65..85 (v19 had J1 +-45, J2 max 80)
HELP = "help"          # any unknown command: the sketch prints its help, first line has the version
UPDATE_MS = 50


def _version(text: str) -> int:
    """'v19' -> 19; 0 when unknown."""
    try:
        return int(text.lstrip("v"))
    except ValueError:
        return 0


class RealArm(ArmBackend):
    connection_changed = QtCore.Signal(bool)    # both links open (True) / any closed (False)
    ready_changed = QtCore.Signal(bool)         # CAN motors enabled and J1/J2 position known
    status = QtCore.Signal(str)                 # one-line messages for the log
    failed = QtCore.Signal(str)
    readings_changed = QtCore.Signal(object)    # dict name -> MotorReading (raw CAN feedback)

    def __init__(self, model: ArmModel, hardware: Hardware, parent=None):
        super().__init__(model, parent)
        self.hw = hardware
        self.teensy: TeensyLink | None = None
        self.chain: DamiaoChain | None = None
        self._teensy_up = self._chain_up = False
        self._j12 = np.zeros(2)                 # rad, last J1/J2 the Teensy reported
        self._j12_known = False
        self.teensy_version = ""
        self._closing: list = []                # links that did not finish closing in time
        self.ready = False
        self._move: JointMove | None = None
        self._t0 = 0.0
        self._T = 0.0
        self._teensy_done = self._chain_done = False
        self._timer = QtCore.QTimer(self)
        self._timer.setInterval(UPDATE_MS)
        self._timer.timeout.connect(self._tick)

    # connection ---------------------------------------------------------------------

    @property
    def connected(self) -> bool:
        return self._teensy_up and self._chain_up

    def connect_ports(self, teensy_port: str, can_port: str, teensy_opener=open_serial,
                      chain_opener=open_damiao_chain, chain_modes=_modes) -> None:
        self.disconnect_ports()
        self._closing = [link for link in self._closing if link.isRunning()]
        if self._closing:
            self.failed.emit("The previous connection is still closing its ports. Wait a few "
                             "seconds and press Connect again (or restart the app).")
            self.connection_changed.emit(False)
            return
        limits = {n: (self.model.q_min[j.index], self.model.q_max[j.index])
                  for n, j in self.hw.joints.items()}
        self.teensy = TeensyLink(teensy_port, teensy_opener, self)
        self.teensy.connection_changed.connect(self._on_teensy_connection)
        self.teensy.event_received.connect(self._on_teensy_event)
        self.teensy.failed.connect(self._on_failed)
        self.chain = DamiaoChain(can_port, self.hw.joints, limits, chain_opener, chain_modes, self)
        self.chain.connection_changed.connect(self._on_chain_connection)
        self.chain.readings_changed.connect(self._on_readings)
        self.chain.ready.connect(self._on_chain_ready)
        self.chain.arrived.connect(self._on_chain_arrived)
        self.chain.disabled.connect(self._on_chain_disabled)
        self.chain.failed.connect(self._on_failed)
        self.teensy.start()
        self.chain.start()

    def disconnect_ports(self, timeout_ms: int = 5000) -> None:
        if self.is_moving:
            self.emergency_stop()
        for link in (self.chain, self.teensy):
            if link is not None:
                link.shutdown()
                if not link.wait(timeout_ms):
                    self._closing.append(link)      # still closing its port: keep track of it
        self.teensy = self.chain = None
        self._teensy_up = self._chain_up = False
        self._set_ready(False)

    def prepare(self) -> None:
        """Ask the Teensy where J1/J2 are and enable the CAN motors (arm at the zero pose)."""
        if not self.connected:
            self.failed.emit("Not connected")
            return
        missing = self.hw.uncalibrated()
        if missing:
            self.failed.emit("Cannot enable: " + "; ".join(missing))
            return
        if _version(self.teensy_version) < NEEDED_SKETCH:
            self.failed.emit(f"The Teensy sketch is {self.teensy_version or 'unknown'}; the app needs "
                             "v20 (goto, J1 +-90, J2 up to 85). Upload firmware/stepper_control/stepper_control.ino.")
            self.teensy.send(HELP)     # ask again, in case the answer was missed
            return
        self.teensy.send(CMD_POSITION)
        self.status.emit("Enabling J3..J6 (hold still) ...")
        self.chain.prepare()

    def release(self) -> None:
        """Disable the CAN motors (they go limp: support the arm)."""
        if self.chain is not None:
            self.chain.disable("released")

    def _set_ready(self, ready: bool) -> None:
        if ready != self.ready:
            self.ready = ready
            self.ready_changed.emit(ready)

    def _on_teensy_connection(self, up: bool) -> None:
        self._teensy_up = up
        if up:
            self.teensy.send(HELP)          # the sketch answers with its version
            self.teensy.send(CMD_POSITION)
        else:
            self._lost("Teensy disconnected")
        self.connection_changed.emit(self.connected)

    def _on_chain_connection(self, up: bool) -> None:
        self._chain_up = up
        if not up:
            self._lost("CAN board disconnected")
        self.connection_changed.emit(self.connected)

    def _lost(self, why: str) -> None:
        if self.is_moving:
            self.emergency_stop()
        self._set_ready(False)
        self.status.emit(why)

    def _on_failed(self, message: str) -> None:
        if self.is_moving:
            self._abort(message)
        self.failed.emit(message)

    # state ------------------------------------------------------------------------------

    def joints(self) -> np.ndarray:
        q = np.zeros(6)
        q[:2] = self._j12
        if self._move is not None:   # J1/J2 report only at the end: follow the plan meanwhile
            s = min(1.0, (time.monotonic() - self._t0) / self._T) if self._T > 0 else 1.0
            q[:2] = self._move.q0[:2] + (self._move.q1[:2] - self._move.q0[:2]) * s
        if self.chain is not None:
            for name, value in self.chain.joint_rad().items():
                q[self.hw.joints[name].index] = value
        return q

    @property
    def is_moving(self) -> bool:
        return self._move is not None

    def _on_readings(self, readings) -> None:
        self.readings_changed.emit(readings)
        if self._move is None:
            self.joints_changed.emit(self.joints())

    def _on_chain_ready(self) -> None:
        self.status.emit("J3..J6 enabled and holding")
        self._set_ready(True)

    def _on_chain_disabled(self, why: str) -> None:
        self.status.emit(f"J3..J6 disabled ({why})")
        if self.is_moving:
            self._abort(f"CAN motors disabled ({why})")
        self._set_ready(False)

    # moves -----------------------------------------------------------------------------

    def plan(self, q_target) -> JointMove:
        """As ``ArmBackend.plan``, from the measured joints, but a joint up to START_SLACK_DEG
        past a limit (parked at a view on the limit) starts from the limit, so the path check
        does not refuse the way out."""
        q0 = self.joints()
        slack = math.radians(START_SLACK_DEG)
        lo, hi = self.model.q_min, self.model.q_max
        q0 = np.where((q0 > hi) & (q0 <= hi + slack), hi, q0)
        q0 = np.where((q0 < lo) & (q0 >= lo - slack), lo, q0)
        return plan_move(q0, np.asarray(q_target, float), self.model.v_max, self.model.a_max)

    def move_to(self, q_target) -> JointMove:
        if not self.connected:
            raise MoveRefused(["the robot is not connected"])
        if not self.ready:
            raise MoveRefused(["the motors are not enabled"])
        return super().move_to(q_target)

    def move_time(self, q0, q1, planned_s: float = 0.0) -> float:
        d = np.degrees(np.asarray(q1, float) - np.asarray(q0, float))
        t = [planned_s, self.hw.teensy_move_s(d[:2])]
        for j in self.hw.joints.values():
            if abs(d[j.index]) > 1e-6:          # streamed profile: its PEAK speed within the limit
                t.append(abs(d[j.index]) / math.degrees(self.model.v_max[j.index]) + ACCEL_MAX_S)
        return max(t)

    def _execute(self, move: JointMove) -> None:
        q0, q1 = self.joints(), move.q1
        T = self.move_time(q0, q1, move.duration)
        d12 = np.degrees(q1[:2] - q0[:2])
        speed = self.hw.teensy_speed_for(d12, T)
        self._move = JointMove(q0, q1, T, 0.0)
        self._T = T
        self._t0 = time.monotonic()
        self._teensy_done = self._chain_done = False
        targets = {n: float(q1[j.index]) for n, j in self.hw.joints.items()}
        j1, j2 = np.degrees(q1[:2])
        if not self.teensy.send(goto_command(j1, j2, speed)):
            self._move = None
            raise MoveRefused(["could not send the move to the Teensy"])
        self.chain.move_to(targets, T)
        self.status.emit(f"move {T:.1f} s: " + " ".join(f"{v:+.1f}" for v in np.degrees(q1)))
        self.move_started.emit(self._move)
        self._timer.start()

    def _tick(self) -> None:
        if self._move is None:
            self._timer.stop()
            return
        self.joints_changed.emit(self.joints())
        if time.monotonic() - self._t0 > self._T + MOVE_TIMEOUT_MARGIN_S:
            self._abort(f"the move did not finish within {self._T + MOVE_TIMEOUT_MARGIN_S:.0f} s")

    def _on_teensy_event(self, event: TeensyEvent) -> None:
        if event.kind == "position":
            self._j12 = np.radians([event.j1, event.j2])
            self._j12_known = True
            if self._move is None:
                self.joints_changed.emit(self.joints())
        elif event.kind == "goto_rejected":
            self.status.emit(f"Teensy: {event.line}")
            if self.is_moving:
                self._abort(f"Teensy refused the move: {event.line}")
        elif event.kind == "stopped" and self.is_moving:
            self._abort("the Teensy stopped")
        elif event.kind == "move_done" and self.is_moving:
            self._j12 = self._move.q1[:2].copy()
            self._teensy_done = True
            self._maybe_finished()
        elif event.kind == "hello":
            if event.version != self.teensy_version:
                self.status.emit(f"Teensy sketch {event.version}")
            self.teensy_version = event.version
            if _version(event.version) < NEEDED_SKETCH:
                self.failed.emit(f"The Teensy runs sketch {event.version}; the app needs v20.")

    def _on_chain_arrived(self) -> None:
        if self.is_moving:
            self._chain_done = True
            self._maybe_finished()

    def _maybe_finished(self) -> None:
        if self._teensy_done and self._chain_done:
            self._finish(True)

    def _finish(self, arrived: bool) -> None:
        self._timer.stop()
        self._move = None
        self.joints_changed.emit(self.joints())
        self.move_finished.emit(arrived)

    def _abort(self, why: str) -> None:
        if self.teensy is not None:
            self.teensy.send(CMD_STOP)
        if self.chain is not None:
            self.chain.hold()
        self.status.emit(f"move stopped: {why}")
        if self.is_moving:
            self._finish(False)

    def stop(self) -> None:
        """Stop where it is: J1/J2 stop, J3..J6 hold (stay enabled)."""
        if self.is_moving:
            self._abort("stop")

    def emergency_stop(self) -> None:
        """J1/J2 stop, J3..J6 disabled (limp)."""
        if self.teensy is not None:
            self.teensy.send(CMD_STOP)
        if self.chain is not None:
            self.chain.disable("E-STOP")
        if self.is_moving:
            self._finish(False)
        self._set_ready(False)
