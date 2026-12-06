"""The robot state saved with each scan capture (``view_XXX.json``).

Keys follow the robot <-> pipeline contract (ME470-point-cloud-processing
docs/system_and_interface.md) and the hand-eye tool (tools/hand_eye_checkerboard.py there):

* ``T_base_ee``: 4x4, mm, row-major: FK of the measured joints (DH frame 6 of config/robot.toml).
* ``q_deg``: measured J1..J6 (J3..J6 encoders, J1/J2 Teensy step counts), so the pose can be
  recomputed if the link lengths change.
* ``j3_gravity_proxy`` (mm): z2 . (r x (0, 0, -1)), r = J3 axis (frame 2 origin) -> EE origin;
  + = gravity pushes J3 towards + (which side of the J3 belt backlash it rests on).
* ``j3_approach``: +1 / -1 = J3 last moved in + / -, 0 = J3 did not move.
"""

from __future__ import annotations

import math

import numpy as np

from .kinematics import fk, fk_frames
from .model import ArmModel

J3_MOVED_DEG = 0.5


def j3_gravity_proxy(m: ArmModel, q) -> float:
    f = fk_frames(m, q)
    return float(f[2][:3, 2] @ np.cross(f[6][:3, 3] - f[2][:3, 3], [0.0, 0.0, -1.0]))


def j3_approach(q_from, q) -> int:
    d = float(q[2] - q_from[2])
    return 0 if abs(d) < math.radians(J3_MOVED_DEG) else (1 if d > 0 else -1)


def view_record(m: ArmModel, q, q_from=None) -> dict:
    q = np.asarray(q, float)
    rec = {"T_base_ee": fk(m, q).round(4).tolist(),
           "q_deg": np.degrees(q).round(4).tolist(),
           "j3_gravity_proxy": round(j3_gravity_proxy(m, q), 2),
           "fk": "config/robot.toml [dh]: T_base_ee = DH frame 6 of q_deg (mm)"}
    if q_from is not None:
        rec["j3_approach"] = j3_approach(np.asarray(q_from, float), q)
    return rec
