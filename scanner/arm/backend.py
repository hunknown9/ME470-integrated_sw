"""The interface every arm implementation offers, the simulated arm, and the scan runner.

Control code (the scan sequence, the simulator window, later the operator GUI) talks
only to ``ArmBackend``. ``SimArm`` moves a model of the arm in real time; a real-arm
backend (Teensy for J1/J2 + CAN for J3..J6) implements the same methods, so code
checked in the simulator runs unchanged on the robot.

Contract of ``move_to``: plan one synchronised joint move (``trajectory.plan_move``)
from where the arm is, refuse it (``MoveRefused``, nothing moves) if any point on it
breaks a joint limit or a clearance, otherwise start it and return the plan.
``move_finished(True)`` when it arrives, ``move_finished(False)`` if ``stop()`` ended it.
"""

from __future__ import annotations

import time

import numpy as np
from PySide6 import QtCore

from .model import ArmModel
from .safety import move_problems
from .trajectory import JointMove, plan_move


class MoveRefused(RuntimeError):
    def __init__(self, problems: list[str]):
        super().__init__("; ".join(problems))
        self.problems = problems


class ArmBackend(QtCore.QObject):
    joints_changed = QtCore.Signal(object)   # np.ndarray, rad
    move_started = QtCore.Signal(object)     # JointMove
    move_finished = QtCore.Signal(bool)      # True = arrived, False = stopped

    def __init__(self, model: ArmModel, parent=None):
        super().__init__(parent)
        self.model = model

    # to implement ------------------------------------------------------------------
    def joints(self) -> np.ndarray:
        raise NotImplementedError

    @property
    def is_moving(self) -> bool:
        raise NotImplementedError

    def _execute(self, move: JointMove) -> None:
        raise NotImplementedError

    def stop(self) -> None:
        raise NotImplementedError

    # shared --------------------------------------------------------------------------
    def plan(self, q_target) -> JointMove:
        return plan_move(self.joints(), np.asarray(q_target, float), self.model.v_max,
                         self.model.a_max)

    def move_to(self, q_target) -> JointMove:
        if self.is_moving:
            raise MoveRefused(["the arm is still moving"])
        move = self.plan(q_target)
        problems = move_problems(self.model, move)
        if problems:
            raise MoveRefused(problems)
        self._execute(move)
        return move


class SimArm(ArmBackend):
    """The arm as a model, moving in real time (times ``speed_factor``)."""

    def __init__(self, model: ArmModel, q0=None, parent=None):
        super().__init__(model, parent)
        self._q = np.zeros(6) if q0 is None else np.asarray(q0, float).copy()
        self.speed_factor = model.speed_factor
        self._move: JointMove | None = None
        self._t0 = 0.0
        self._timer = QtCore.QTimer(self)
        self._timer.setTimerType(QtCore.Qt.TimerType.PreciseTimer)   # coarse timers stutter
        self._timer.setInterval(max(1, int(1000 / model.update_hz)))
        self._timer.timeout.connect(self._tick)

    def joints(self) -> np.ndarray:
        return self._q.copy()

    @property
    def is_moving(self) -> bool:
        return self._move is not None

    def set_joints(self, q) -> None:
        """Teleport (simulator only, e.g. to start from a given pose)."""
        self.stop()
        self._q = np.asarray(q, float).copy()
        self.joints_changed.emit(self.joints())

    def _execute(self, move: JointMove) -> None:
        self._move = move
        self._t0 = time.monotonic()
        self.move_started.emit(move)
        if move.duration <= 0:
            self._finish(True)
            return
        self._timer.start()

    def _tick(self) -> None:
        if self._move is None:
            self._timer.stop()
            return
        t = (time.monotonic() - self._t0) * self.speed_factor
        self._q = self._move.q(t)
        self.joints_changed.emit(self.joints())
        if t >= self._move.duration:
            self._finish(True)

    def _finish(self, arrived: bool) -> None:
        if arrived and self._move is not None:
            self._q = self._move.q1.copy()
            self.joints_changed.emit(self.joints())
        self._timer.stop()
        self._move = None
        self.move_finished.emit(arrived)

    def stop(self) -> None:
        if self._move is not None:
            self._finish(False)   # stays where it is: the sim has no coasting


class ScanRunner(QtCore.QObject):
    """Visits named poses in order, waits ``dwell_s`` at each, then returns to the last
    pose of the list (normally zero). The same code drives the simulated or the real arm.

    ``pause()`` takes effect at the next pose: the current move and capture finish, then
    the runner waits until ``resume()``.

    ``arrived_at`` is emitted at each pose except the last (home): a listener that needs the
    arm to stay there longer than ``dwell_s`` (a capture being saved) calls ``hold()`` and
    later ``release()``; the next move starts when the dwell is over and nothing holds."""

    progress = QtCore.Signal(str)
    finished = QtCore.Signal(bool)   # True = whole sequence done
    arrived_at = QtCore.Signal(int, str, object)   # pose index, name, joints at the move's start

    def __init__(self, arm: ArmBackend, poses: list[tuple[str, np.ndarray]], dwell_s: float,
                 parent=None, capture_at_s: float = 1.0):
        super().__init__(parent)
        self.arm, self.poses, self.dwell_s = arm, poses, dwell_s
        self.capture_at_s = capture_at_s    # when a capture listener asks for the frame (after arrival)
        self.index = -1
        self.running = False
        self.paused = False
        self._held = False          # paused and waiting before the next move
        self._holds = 0             # hold() calls not yet released
        self._dwell_over = False
        self._q_from = None
        self._dwell = QtCore.QTimer(self)
        self._dwell.setSingleShot(True)
        self._dwell.timeout.connect(self._on_dwell_over)
        arm.move_finished.connect(self._on_move_finished)

    def start(self) -> None:
        self.index = -1
        self.running = True
        self.paused = self._held = False
        self._next()

    def pause(self) -> None:
        if self.running and not self.paused:
            self.paused = True
            self.progress.emit("pausing at the next pose")

    def resume(self) -> None:
        if not self.paused:
            return
        self.paused = False
        if self._held:
            self._held = False
            self._next()

    def hold(self) -> None:
        """Keep the arm at the current pose after the dwell until ``release()``."""
        self._holds += 1

    def release(self) -> None:
        if self._holds == 0:
            return
        self._holds -= 1
        if self._holds == 0 and self._dwell_over:
            self._dwell_over = False
            self._next()

    def _on_dwell_over(self) -> None:
        if self._holds > 0:
            self._dwell_over = True
            self.progress.emit("waiting for the capture to be saved")
            return
        self._next()

    def stop(self) -> None:
        if not self.running:
            return
        self._dwell.stop()
        self._holds, self._dwell_over = 0, False
        self.running = False
        self.paused = self._held = False
        self.arm.stop()
        self.progress.emit("scan stopped")
        self.finished.emit(False)

    def _next(self) -> None:
        if not self.running:
            return
        if self.paused:
            self._held = True
            here = self.poses[self.index][0] if self.index >= 0 else "the start"
            self.progress.emit(f"paused at {here}")
            return
        self.index += 1
        if self.index >= len(self.poses):
            self.running = False
            self.progress.emit("scan done")
            self.finished.emit(True)
            return
        name, q = self.poses[self.index]
        self._q_from = self.arm.joints()
        try:
            move = self.arm.move_to(q)
        except MoveRefused as exc:
            self.running = False
            self.progress.emit(f"refused move to {name}: {exc}")
            self.finished.emit(False)
            return
        self.progress.emit(f"{self.index + 1}/{len(self.poses)} moving to {name} "
                           f"({move.duration:.1f} s)")

    def _on_move_finished(self, arrived: bool) -> None:
        if not self.running:
            return
        if not arrived:
            self.stop()
            return
        last = self.index == len(self.poses) - 1
        name = self.poses[self.index][0]
        if last:
            self._next()
        else:
            self.progress.emit(f"at {name}: capture ({self.dwell_s:.1f} s)")
            speed = getattr(self.arm, "speed_factor", 1.0)
            self._dwell_over = False
            self._dwell.start(int(1000 * self.dwell_s / speed))
            self.arrived_at.emit(self.index, name, self._q_from)
