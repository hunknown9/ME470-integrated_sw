# Pose generation: making a new scan pose set

The app scans with predefined poses: for each object size (1 to 11 in, step 0.5) eight joint
configurations, one CSV per object distance (`config/scan_waypoints_<name>.csv`, chosen with
`use` in `config/robot.toml`). New sets are made in two steps:

1. **MATLAB** (`matlab/`, the team's kinematics; needs MATLAB + Optimization Toolbox) computes
   the poses: camera on a sphere around the object (radius = object size + 500 mm), looking at
   its centre; candidates over azimuth -60..60 deg and elevation 0..60 deg, solved with IK, and
   the 8 that are spread the widest are kept (the order they are picked in is the visit order).
2. **Python** (`tools/check_poses.py`) runs the app's safety checks on them and fixes what
   fails, then writes the set into `config/`.

## Steps

```bash
cd pose_generation/matlab
matlab -batch "obj_dist = 0.7; filename = 'Poses_p7m.csv'; MultiPose_CSV"
cd ../..
python tools/check_poses.py pose_generation/matlab/Poses_p7m.csv --distance 700 --name p7m --j2-offset -2.5
```

- `obj_dist` (m) is the object centre's distance from the J1 axis; `--distance` is the same in mm.
- `--j2-offset -2.5` also writes `p7m_j2m2p5` with J2 2.5 deg lower (J2 sags about 2.5 deg
  further than commanded) and checks the poses with that shift too.
- The tool prints what it changed and a block to paste into `config/robot.toml`; then set
  `use = "<name>"` and restart the app. Put the object at that distance.
- The Python step takes about 10 s.

## What the Python step checks and fixes

The MATLAB's only table check is the camera position: candidates below 20 mm are dropped
(`z_min` in `Sphere_MultiPose.m`). The app checks more, with 30 mm clearance
(`[safety]` in `config/robot.toml`): every link from J2 to the camera, the object box, and every
move zero -> view 1 -> ... -> zero, not only the views. What fails:

- a view too close is raised 1 deg at a time on its sphere (same azimuth);
- a size with a refused move gets the safe visit order with the least joint travel.

Without this step the app would leave those views unticked or refuse those moves.

## Keep the MATLAB and the app in step

The MATLAB has its own copy of the robot numbers. If the arm changes, change both:

| What | MATLAB (`matlab/`) | App (`config/robot.toml`) |
|---|---|---|
| Link lengths, table height | `Sphere_MultiPose.m`: `a`, `d`, `b_height` | `[dh]` |
| Joint limits | `IK.m`: `q_min`, `q_max` | `[joints]` |
| Camera view axis and offset | `FK.m`: `cam_axis`, `cam_offset` | `[camera]` |

## Caution: poses close to the table

The checks use the arm model. The real arm is not as exact: J2 sags and the J3 belt has
backlash (about 5 deg at the joint), and every joint has some play. A pose that clears
the table by 30 mm in the model can come much closer on the real arm, and with the camera
mounted that means hitting the table with the camera. **Avoid views low to the table**:
before scanning, look at the lowest views in the app's Scan Path, and run a new set slowly
with a hand on the E-STOP. To keep the MATLAB from picking low views at all, raise `z_min` in
`matlab/Sphere_MultiPose.m` (0.02 m now).

## Files

`matlab/` is copied from github.com/alannaping/ME470 (`ME470 Control Math/`, commit 3fb1118,
2026-12-10). Only change: `MultiPose_CSV.m` started with `clear;`, which wiped `obj_dist` and
`filename` set before running, so its defaults were always used; it now keeps them.

- `MultiPose_CSV.m`: writes the CSV for all sizes.
- `Sphere_MultiPose.m`: the poses for one size.
- `IK.m`, `FK.m`, `DH_HTM.m`: kinematics.
- `MAIN_Sphere_MultiPose.m`, `Plot_FK.m`: plots one size / one pose.
