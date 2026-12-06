"""The real arm's drive hardware, read from ``config/robot.toml`` ``[hardware]``.

* J1, J2: steppers on the Teensy (sketch v19). The app asks for both joint angles with
  ``goto``; ``teensy_move_s`` predicts how long the sketch takes, so J3..J6 can be timed
  to arrive with them.
* J3..J6: Damiao actuators on one CAN chain. ``DamiaoJoint`` converts between the motor
  encoder angle and the joint angle of the kinematics:
  ``motor = zero_motor_deg + direction * motor_per_joint * joint``.
"""

from __future__ import annotations

import math
import tomllib
from dataclasses import dataclass, field, replace
from pathlib import Path

from ..arm.model import DEFAULT_CONFIG, ArmModel
from .teensy import DIR_SETUP_S, move_duration_s

DAMIAO_JOINTS = ("J3", "J4", "J5", "J6")


@dataclass(frozen=True)
class DamiaoJoint:
    name: str
    index: int                     # 0-based joint index (J3 = 2)
    motor_id: int
    feedback_id: int
    model: str
    motor_per_joint: float
    zero_motor_deg: float | None   # None = not measured
    direction: int                 # +1 / -1, 0 = not measured
    motor_min_deg: float | None
    motor_max_deg: float | None

    @property
    def calibrated(self) -> bool:
        return self.zero_motor_deg is not None and self.direction in (1, -1)

    def missing(self) -> str:
        parts = [p for p, ok in (("zero_motor_deg", self.zero_motor_deg is not None),
                                 ("direction", self.direction in (1, -1))) if not ok]
        return f"{self.name}: {' and '.join(parts)} not set in [hardware.{self.name}]" if parts else ""

    def to_motor_rad(self, joint_rad: float) -> float:
        assert self.calibrated
        return math.radians(self.zero_motor_deg) + self.direction * self.motor_per_joint * joint_rad

    def to_joint_rad(self, motor_rad: float) -> float:
        assert self.calibrated
        return (motor_rad - math.radians(self.zero_motor_deg)) / (self.direction * self.motor_per_joint)

    def motor_speed(self, joint_speed: float) -> float:
        return abs(joint_speed) * self.motor_per_joint

    def motor_limits_rad(self) -> tuple[float, float] | None:
        if self.motor_min_deg is None or self.motor_max_deg is None:
            return None
        return math.radians(self.motor_min_deg), math.radians(self.motor_max_deg)


@dataclass(frozen=True)
class Hardware:
    teensy_pulses_per_deg: tuple[float, float]
    teensy_max_speed_deg_s: float
    joints: dict[str, DamiaoJoint] = field(default_factory=dict)

    def uncalibrated(self) -> list[str]:
        return [j.missing() for j in self.joints.values() if not j.calibrated]

    def limit_model(self, model: ArmModel) -> ArmModel:
        """``model`` with each calibrated CAN joint's limits narrowed to what its motor's own
        limits allow, so planning (locked views, path checks) never asks for an angle the
        motor would refuse in the middle of a scan."""
        q_min, q_max = model.q_min.copy(), model.q_max.copy()
        for j in self.joints.values():
            lim = j.motor_limits_rad()
            if lim is None or not j.calibrated:
                continue
            lo, hi = sorted(j.to_joint_rad(x) for x in lim)
            q_min[j.index] = max(q_min[j.index], lo)
            q_max[j.index] = min(q_max[j.index], hi)
        return replace(model, q_min=q_min, q_max=q_max)

    # Teensy timing (mirrors moveTo() in the sketch) -----------------------------------

    def teensy_move_s(self, delta_deg, speed_deg_s: float | None = None) -> float:
        """How long ``goto`` takes for joint changes ``delta_deg`` (J1, J2) at ``speed_deg_s``
        (default: the sketch's top speed), including the direction-setup pause."""
        speed = min(self.teensy_max_speed_deg_s, speed_deg_s or self.teensy_max_speed_deg_s)
        count = [abs(round(d * p)) for d, p in zip(delta_deg, self.teensy_pulses_per_deg)]
        lead = 0 if count[0] >= count[1] else 1
        other = 1 - lead
        if count[lead] == 0:
            return 0.0
        top = speed * self.teensy_pulses_per_deg[lead]
        if count[other] > 0:
            top = min(top, speed * self.teensy_pulses_per_deg[other] * count[lead] / count[other])
        return DIR_SETUP_S + move_duration_s(count[lead], top)

    def teensy_speed_for(self, delta_deg, duration_s: float) -> float:
        """The speed (deg/s) at which ``goto`` takes about ``duration_s`` (never faster than
        the sketch's top speed). Longer moves get a lower speed."""
        if self.teensy_move_s(delta_deg) >= duration_s:
            return self.teensy_max_speed_deg_s
        lo, hi = 0.01, self.teensy_max_speed_deg_s
        for _ in range(40):
            mid = 0.5 * (lo + hi)
            if self.teensy_move_s(delta_deg, mid) > duration_s:
                lo = mid
            else:
                hi = mid
        return hi


def load_hardware(path: Path | str | None = None) -> Hardware:
    path = Path(path) if path else DEFAULT_CONFIG
    with open(path, "rb") as f:
        hw = tomllib.load(f).get("hardware", {})
    gear = hw.get("teensy_gear_ratio", [10.0, 50.0])
    belt = hw.get("teensy_belt_ratio", [28.0 / 22.0, 1.0])
    ppr = hw.get("teensy_pulses_per_motor_rev", [1000.0, 1000.0])
    ppd = tuple(p * g * b / 360.0 for p, g, b in zip(ppr, gear, belt))
    joints = {}
    for k, name in enumerate(DAMIAO_JOINTS):
        j = hw.get(name)
        if j is None:
            continue
        joints[name] = DamiaoJoint(
            name=name, index=2 + k, motor_id=int(j["motor_id"]), feedback_id=int(j["feedback_id"]),
            model=str(j["model"]), motor_per_joint=float(j.get("motor_per_joint", 1.0)),
            zero_motor_deg=float(j["zero_motor_deg"]) if "zero_motor_deg" in j else None,
            direction=int(j.get("direction", 0)),
            motor_min_deg=float(j["motor_min_deg"]) if "motor_min_deg" in j else None,
            motor_max_deg=float(j["motor_max_deg"]) if "motor_max_deg" in j else None)
    return Hardware(ppd, float(hw.get("teensy_max_speed_deg_s", 10.0)), joints)
