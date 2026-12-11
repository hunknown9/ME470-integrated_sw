"""Check a MATLAB pose set against the app's safety checks, fix it, and write it to config/.

Poses come from the teammate's MATLAB (pose_generation/matlab/, see pose_generation/README.md):

  matlab -batch "obj_dist = 0.7; filename = 'Poses_p7m.csv'; MultiPose_CSV"   (in pose_generation/matlab)
  python tools/check_poses.py pose_generation/matlab/Poses_p7m.csv --distance 700 --name p7m --j2-offset -2.5

The checks are the app's ([safety] in config/robot.toml: 30 mm from the table and the object,
on every link from J2 to the camera, on every view and along every move zero -> view 1 -> ...
-> zero). A view that fails is raised 1 deg at a time on the sphere; a size with a refused
move gets the safe visit order with the least joint travel. What changed is printed.
--j2-offset also writes a copy with J2 shifted (the J2 sag sets, e.g. p7m_j2m2p5) and checks
the poses with that shift too.

Then add the printed block to config/robot.toml and set `use` to the new name.
"""

from __future__ import annotations

import argparse
import sys
from dataclasses import replace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from scanner.arm import load_model  # noqa: E402
from scanner.arm.pose_check import make_safe, write_csv  # noqa: E402
from scanner.arm.waypoints import load_waypoints, scene_for_range  # noqa: E402


def offset_suffix(off: float) -> str:
    return ("_j2m" if off < 0 else "_j2p") + f"{abs(off):g}".replace(".", "p")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", type=Path, help="MultiPose_CSV.m output")
    ap.add_argument("--distance", type=float, required=True, metavar="MM",
                    help="object centre distance from the J1 axis (mm) the MATLAB used: obj_dist x 1000")
    ap.add_argument("--name", required=True, help="set name, e.g. p7m -> config/scan_waypoints_p7m.csv")
    ap.add_argument("--j2-offset", type=float, default=None, metavar="DEG",
                    help="also write a copy with J2 shifted by this (e.g. -2.5)")
    ap.add_argument("--out-dir", type=Path, default=ROOT / "config")
    args = ap.parse_args()

    m = replace(load_model(), wp_object_xy=(args.distance, 0.0))
    offs = () if args.j2_offset is None else (args.j2_offset,)
    table = load_waypoints(args.csv)
    poses = {}
    for r in table.ranges:
        qs, notes = make_safe(scene_for_range(m, r), table.poses[r.size_in], offs)
        poses[r.size_in] = qs
        print(f"{r.size_in:g} in: {len(qs)} poses, " + ("; ".join(notes) if notes else "passes as it is"))

    args.out_dir.mkdir(parents=True, exist_ok=True)
    names = [(args.name, 0.0)] + ([(args.name + offset_suffix(args.j2_offset), args.j2_offset)] if offs else [])
    print("\nWritten:")
    for name, off in names:
        path = args.out_dir / f"scan_waypoints_{name}.csv"
        write_csv(path, poses, j2_offset_deg=off)
        print(f"  {path}")
    print("\nAdd to config/robot.toml (and set `use` to one of the names):")
    for name, off in names:
        extra = f", J2 {off:+g} deg" if off else ""
        print(f'\n[waypoints.sets.{name}]\nfile = "config/scan_waypoints_{name}.csv"    '
              f"# {args.csv.name} (MATLAB), tools/check_poses.py{extra}\n"
              f"object_x_mm = {args.distance:g}\nobject_y_mm = 0.0")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
