"""Hand-eye run script (tools/hand_eye_run.py): J3 approach, JSON record, the plan file. No hardware."""

import json
import math
import os
import sys
from pathlib import Path

import numpy as np

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import hand_eye_run as he  # noqa: E402
from scanner.arm import pose_problems  # noqa: E402
from scanner.arm.kinematics import fk  # noqa: E402


def test_j3_arrives_from_below():
    q_t = np.radians([10, 30, 40, 0, 0, 0])
    # J3 coming up by more than the overshoot: straight there
    assert len(he.approach_steps(np.radians([0, 0, 20, 0, 0, 0]), q_t)) == 1
    # J3 coming down, or up by too little: first below the target, then up
    for j3 in (60.0, 37.0):
        steps = he.approach_steps(np.radians([0, 0, j3, 0, 0, 0]), q_t)
        assert len(steps) == 2
        assert math.isclose(math.degrees(steps[1][2] - steps[0][2]), he.J3_OVERSHOOT_DEG)
        assert np.allclose(np.delete(steps[0], 2), np.delete(q_t, 2))
        assert np.allclose(steps[1], q_t)


def test_record_has_the_agreed_fields():
    plan = json.loads((ROOT / "config/hand_eye_poses.json").read_text())
    m = he.run_model(None, plan)
    pose = plan["poses"][0]
    q = np.radians(pose["q_deg"])
    rec = he.view_record(m, q, pose, 1)
    assert set(rec) >= {"q_deg", "T_base_ee", "j3_gravity_proxy", "j3_approach", "role"}
    assert np.allclose(np.array(rec["T_base_ee"]), fk(m, q), atol=1e-3)
    assert rec["j3_approach"] == 1
    json.dumps(rec)


def test_gravity_proxy_sign():
    m = he.run_model(None, json.loads((ROOT / "config/hand_eye_poses.json").read_text()))
    # forearm leaning towards the object (J3 > 0 bends it down in front): gravity pushes J3 further +
    assert he.j3_gravity_proxy(m, np.radians([0, 0, 30, 0, 0, 0])) > 0
    assert he.j3_gravity_proxy(m, np.radians([0, 0, -30, 0, 0, 0])) < 0


def test_plan_poses_and_j3_approach_poses_are_clear():
    plan = json.loads((ROOT / "config/hand_eye_poses.json").read_text())
    m = he.run_model(None, plan)
    assert len(plan["poses"]) >= 10
    q_prev = np.zeros(6)
    for pose in plan["poses"]:
        q = np.radians(pose["q_deg"])
        assert np.allclose(np.array(pose["T_base_ee"]), fk(m, q), atol=1e-2), pose["name"]
        for step in he.approach_steps(q_prev, q):
            assert not pose_problems(m, step), pose["name"]
        q_prev = q
