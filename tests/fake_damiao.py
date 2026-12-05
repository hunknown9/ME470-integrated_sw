"""A stand-in for motorbridge's controller + Damiao motor (J3). No hardware.

Position follows the commanded target at the commanded speed limit, in real time,
while enabled. ``stale_ref`` reproduces the 2026-11-14 incident: a leftover internal
reference the motor snaps to on enable unless a mode switch cleared it.
"""

from __future__ import annotations

import math
import threading
import time
import types

MODES = (1, 2)  # what ServoLink gets instead of motorbridge's Mode.MIT / Mode.POS_VEL


class FakeDamiao:
    def __init__(self, pos_deg: float = -123.0, stale_ref_deg: float | None = None,
                 fault_at_deg: float | None = None):
        self.pos = math.radians(pos_deg)
        self.vel = 0.0
        self.enabled = False
        self.mode = 1
        self.target = self.pos
        self.vlim = 0.2
        self.stale = None if stale_ref_deg is None else math.radians(stale_ref_deg)
        self.fault_at = None if fault_at_deg is None else math.radians(fault_at_deg)
        self.fault = False
        self.log: list[str] = []
        self.closed = False
        self._t = time.monotonic()
        self._lock = threading.Lock()
        self.max_vlim = 0.0
        self.move_targets: list[float] = []

    # controller -------------------------------------------------------------------------
    def poll_feedback_once(self) -> None:
        with self._lock:
            now = time.monotonic()
            dt, self._t = now - self._t, now
            if not self.enabled:
                self.vel = 0.0
                return
            if self.stale is not None:
                self.pos, self.vel, self.stale = self.stale, 5.0, None
                return
            err = self.target - self.pos
            step = max(-self.vlim * dt, min(self.vlim * dt, err))
            self.pos += step
            self.vel = step / dt if dt > 0 else 0.0
            if self.fault_at is not None and self.pos >= self.fault_at:
                self.fault = True

    def close(self) -> None:
        self.closed = True

    # motor ----------------------------------------------------------------------------
    def request_feedback(self) -> None:
        pass

    def get_state(self):
        code = 0xE if self.fault else (0x1 if self.enabled else 0x0)
        return types.SimpleNamespace(pos=self.pos, vel=self.vel, torq=0.5, t_mos=25.0, t_rotor=25.0,
                                     status_code=code)

    def ensure_mode(self, mode, timeout_ms) -> None:
        if int(mode) != self.mode:
            self.stale = None  # the manual: a mode switch resets the command values
        self.mode = int(mode)
        self.log.append(f"mode{int(mode)}")

    def get_register_u32(self, rid, timeout_ms) -> int:
        return self.mode

    def send_pos_vel(self, pos, vlim) -> None:
        with self._lock:
            if self.enabled and abs(pos - self.target) > 1e-9:
                self.move_targets.append(pos)
                self.max_vlim = max(self.max_vlim, vlim)
            self.target, self.vlim = pos, vlim

    def enable(self) -> None:
        self._t = time.monotonic()
        self.enabled = True
        self.log.append("enable")

    def disable(self) -> None:
        self.enabled = False
        self.log.append("disable")


def opener_for(fake: FakeDamiao):
    return lambda port: (fake, fake)


class FakeChain:
    """The CAN board with several FakeDamiao motors on it (J3..J6)."""

    def __init__(self, motors: dict[str, FakeDamiao]):
        self.motors = motors
        self.closed = False

    def poll_feedback_once(self) -> None:
        for m in self.motors.values():
            m.poll_feedback_once()

    def close(self) -> None:
        self.closed = True


def chain_opener_for(motors: dict[str, FakeDamiao]):
    return lambda port, joints: (FakeChain(motors), motors)
