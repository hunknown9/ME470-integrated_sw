"""Where to put the object: for each object distance from the robot (and each scan
radius), which faces of the object box the reachable camera views can see clearly.

    .venv/bin/python tools/placement_study.py
    .venv/bin/python tools/placement_study.py --x 600 1300 50 --camera-to-surface 450 500 550

Distances are mm. ``--camera-to-surface`` is the camera-to-face distance when looking
straight at a face (scan radius = that + half the box size). Other numbers come from
config/robot.toml ([coverage] good_incidence_deg for the incidence limit and patch size). No hardware.
"""

from __future__ import annotations

import argparse
import sys
import tomllib
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from scanner.arm import load_model  # noqa: E402
from scanner.arm.coverage import FACES, face_coverage, object_at, reachable_views  # noqa: E402


def settings(model):
    with open(model.source, "rb") as f:
        return tomllib.load(f).get("coverage", {})


def study(job):
    config, x, cam_to_surface = job
    m0 = load_model(config)
    s = settings(m0)
    radius = cam_to_surface + m0.box_size[0] / 2
    m = object_at(m0, x, radius)
    views = reachable_views(m, s.get("elevation_step_deg", 5.0), s.get("azimuth_step_deg", 10.0))
    cov = face_coverage(m, views, s.get("patch_mm", 20.0), s.get("good_incidence_deg", 60.0))
    return x, cam_to_surface, radius, len(views), cov


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--config", default=None)
    p.add_argument("--x", nargs=3, type=float, default=[500, 1300, 100], metavar=("FROM", "TO", "STEP"),
                   help="object centre distance from the J1 axis, mm")
    p.add_argument("--camera-to-surface", nargs="+", type=float, default=[500.0])
    p.add_argument("--good", type=float, default=0.9, help="a face counts as covered from this fraction")
    a = p.parse_args()
    xs = np.arange(a.x[0], a.x[1] + 1e-9, a.x[2])
    jobs = [(a.config, float(x), d) for d in a.camera_to_surface for x in xs]
    with ProcessPoolExecutor() as ex:
        rows = list(ex.map(study, jobs))
    s = settings(load_model(a.config))
    print(f"Faces seen clearly (incidence <= {s.get('good_incidence_deg', 60.0):g} deg, inside the FOV) "
          f"from all reachable views. Covered = >= {100 * a.good:.0f} %.")
    short = [n.split(" ")[0] for n, _ in FACES]
    print(f"{'cam-surf':>8} {'radius':>6} {'x':>6} {'views':>5}  " + " ".join(f"{n:>6}" for n in short)
          + "  covered  mean")
    for x, d, r, nv, cov in rows:
        vals = list(cov.values())
        print(f"{d:8.0f} {r:6.0f} {x:6.0f} {nv:5d}  " + " ".join(f"{100 * v:5.0f}%" for v in vals)
              + f"  {sum(v >= a.good for v in vals):4d}/5  {100 * np.mean(vals):4.0f}%")


if __name__ == "__main__":
    main()
