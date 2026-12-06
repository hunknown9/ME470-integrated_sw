"""Recompute the teammate's scan poses for the arm's measured link lengths.

The teammate's file (Poses.csv, from MultiPose_CSV.m) holds joint angles computed with the
lengths in their FK.m. On the real arm (other lengths) the same angles put the camera
somewhere else. This tool keeps the views the teammate designed and only changes the angles:

1. FK with the FK.m geometry gives each view's intended camera pose (position, view
   direction and roll).
2. IK with the config's geometry ([dh], [camera]) gives the joint angles that put the camera
   at exactly that pose; of the solutions that pass the app's checks (joint and motor limits,
   table and object clearance) the one closest to the teammate's angles is kept.
3. If none passes, the roll about the view axis is freed (camera at the same place, looking
   at the cube centre, image turned); still none: the closest solution is written anyway and
   the app shows the view as locked.

    .venv/bin/python tools/regen_waypoints.py
    options: --source config/scan_waypoints.csv   (the teammate's file, unchanged)
             --out config/scan_waypoints_measured.csv

Run it again whenever the teammate's file or the measured lengths change.
"""

from __future__ import annotations

import argparse
import math
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from scanner.arm import camera_pose, load_model, pose_problems  # noqa: E402
from scanner.arm.kinematics import ik, ik_look_at, wrap  # noqa: E402
from scanner.arm.model import camera_mount  # noqa: E402
from scanner.arm.waypoints import load_waypoints, scene_for_range  # noqa: E402
from scanner.robot.hardware import load_hardware  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]

# Geometry the teammate's poses were computed with: FK.m / Sphere_MultiPose.m of
# github.com/alannaping/ME470 commit 5bf19cf (metres there, mm here).
FKM_A = [74.048, 616.0, 0.0, 0.0, 0.0, 0.0]
FKM_D = [154.375, 0.0, 0.0, 184.0, 0.0, 138.0]
FKM_CAM_OFFSET = [40.25, 0.0, 0.0]

WEIGHTS = np.array([1.0, 1.0, 1.0, 0.5, 0.5, 0.25])   # as ik_look_at: prefer moving the wrist


def fkm_model(m):
    return replace(m, a=np.array(FKM_A), d=np.array(FKM_D),
                   T_flange_cam=camera_mount([1, 0, 0], [0, 0, 1], FKM_CAM_OFFSET))


def distance(q, ref) -> float:
    return float(np.sum(WEIGHTS * np.abs(wrap(np.asarray(q) - ref))))


def solve(scene, T_cam, q_ref):
    """(q, how, problems) for the camera pose ``T_cam``; how = 'exact', 'roll' or 'locked'."""
    T_flange = T_cam @ np.linalg.inv(scene.T_flange_cam)
    exact = sorted(ik(scene, T_flange), key=lambda q: distance(q, q_ref))
    ok = [q for q in exact if not pose_problems(scene, q)]
    if ok:
        return ok[0], "exact", []
    free = ik_look_at(scene, T_cam[:3, 3], scene.scan_center, q_ref, roll_step_deg=2.0,
                      only_within_limits=False)
    free.sort(key=lambda q: distance(q, q_ref))
    ok = [q for q in free if not pose_problems(scene, q)]
    if ok:
        return ok[0], "roll", []
    pool = exact + free
    if not pool:
        return np.array(q_ref), "locked", ["out of reach"]
    q = min(pool, key=lambda q: (len(pose_problems(scene, q)), distance(q, q_ref)))
    return q, "locked", pose_problems(scene, q)


def write_joint_rows(path: Path, poses: dict[float, list[np.ndarray]], note: str) -> None:
    """Same layout as the teammate's file: per size six rows ``size, joint, q(pose 1..N)``."""
    with open(path, "w") as f:
        for size in sorted(poses):
            q = np.degrees(np.array(poses[size]))          # N poses x 6
            for j in range(6):
                f.write(",".join([f"{size:g}", str(j + 1)] + [f"{v:.6f}" for v in q[:, j]]) + "\n")
    print(f"Wrote {path.relative_to(ROOT) if path.is_relative_to(ROOT) else path} ({note})")


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--source", type=Path, default=ROOT / "config/scan_waypoints.csv")
    p.add_argument("--out", type=Path, default=ROOT / "config/scan_waypoints_measured.csv")
    p.add_argument("--config", type=Path, help="robot config (default: config/robot.toml)")
    a = p.parse_args(argv)

    m = load_hardware(a.config).limit_model(load_model(a.config))
    old = fkm_model(m)
    table = load_waypoints(a.source)
    out: dict[float, list[np.ndarray]] = {}
    counts = {"exact": 0, "roll": 0, "locked": 0}
    for r in table.ranges:
        scene = scene_for_range(m, r)
        out[r.size_in] = []
        for k, q_old in enumerate(table.poses[r.size_in], 1):
            T_cam = camera_pose(old, q_old)
            q, how, probs = solve(scene, T_cam, q_old)
            out[r.size_in].append(q)
            counts[how] += 1
            change = np.degrees(np.abs(wrap(q - q_old)))
            line = (f"{r.size_in:4g} in view {k}: {how:6s} max joint change {change.max():5.1f} deg  "
                    f"q = {np.round(np.degrees(q), 1).tolist()}")
            if probs:
                line += "  LOCKED: " + "; ".join(probs)
            print(line)
    write_joint_rows(a.out, out, f"{counts['exact']} exact, {counts['roll']} with the roll changed, "
                                 f"{counts['locked']} locked")
    return 0


if __name__ == "__main__":
    sys.exit(main())
