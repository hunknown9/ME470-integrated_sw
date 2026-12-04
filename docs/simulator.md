# Arm simulator

```
python -m scanner.app sim                   # config/robot.toml
python -m scanner.app sim --config other.toml
```

Shows the 6-DOF arm in 3D (base frame: x towards the object, z up), the object box,
the scan sphere and the camera's view cone. Everything moves through `ArmBackend`
(`scanner/arm/backend.py`), the same interface a real-arm backend will implement, so
code checked here runs unchanged on the robot.

## What you can do

| Panel | Does |
|---|---|
| Poses | the `[poses]` of the config; double-click or **Go to pose** moves there |
| Scan sequence | **Run scan**: `[scan] order` with `dwell_s` at each pose, then back to zero (`ScanRunner`) |
| Simulation speed | 1x = real time with the configured joint speeds; 2x / 5x / 10x faster |
| IK | elevation / azimuth on the scan sphere (azimuth 180 = side facing the robot) -> all solutions within the joint limits, closest to the current pose first. **Add to poses** copies a `robot.toml` line to the clipboard |
| Joints | type angles, **Move** |
| E-STOP / Esc | stops the arm where it is and ends a scan |
| Reload config | re-reads `robot.toml` (limits, speeds, poses, scene) without restarting |
| Object coverage | colours the object box. **Current camera view** (default): cyan = what the camera scans now. **Scan poses**: per patch, how many scan poses scan it (grey 0, yellow 1, light green 2, green 3+). Scanned = inside the FOV and facing the camera (`[coverage] max_incidence_deg`, 90 = any facing patch); patches seen only more than `good_incidence_deg` (60) off the face normal are drawn darker. Per-face table below it |
| Object | **Cube edge**: a cube that covers the object with some margin (default `[scene]`, 279.4 mm = 11 in). Changing it only resizes the drawn cube. **Plan views for this cube** fits the scan sphere to it (centre = cube centre, radius = `[planning] camera_to_surface_mm` + edge / 2), recomputes the candidates against that cube and chooses the scan poses (`plan_1..`, `scanner/arm/planning.py`); Run scan then runs them, and the coverage shows them. Reload config goes back to `robot.toml` |
| Candidate views | dots on the scan sphere (`[candidates]` grid: elevations, azimuth step). Green = reachable within the joint limits and clearances of the `[scene]` box (the largest object, so safe for smaller ones), grey = not. **Click** a dot to select it (click it again to deselect): a yellow cone shows its view and the coverage switches to "Selected candidate view" (what it would scan, without moving). **Double-click** or **Go to candidate** moves there (solution closest to the current pose). **Add to poses** copies a `robot.toml` line. Code: `scanner/arm/candidates.py` |

View controls (all 3D views, `scanner/ui/cloud_view.py`), as in Fusion 360: trackpad
two-finger swipe = pan, Shift + swipe = orbit about the screen centre, pinch = zoom towards
the fingers. Mouse: drag = orbit, wheel = zoom, Ctrl+drag = pan. Speeds: the
`TRACKPAD_*` / `PINCH_ZOOM_GAIN` constants at the top of that file.

The readout shows the camera position, its distance to the scan centre and how far
the view is off the centre, and any problem with the current pose.

## How a move works (`scanner/arm/trajectory.py`)

Predefined waypoints need no path planning: each move is a straight line in joint
space. All six joints start and stop together on one trapezoidal speed profile, timed
so that no joint exceeds its `max_speed_deg_s` or `max_accel_deg_s2`. Before a move
starts, the whole path is checked (`scanner/arm/safety.py`): joint limits, table
clearance, object clearance. A move that fails is refused and nothing moves.

Self-collision is not checked. The arm is modelled as lines through the joint centres
(no link thickness); clearances in `[safety]` stand in for the link radius.

## Parameters

All in `config/robot.toml` (mm, degrees): DH, joint limits, speeds, accelerations,
camera mount and field of view, table / object / scan sphere, safety clearances, scan
order and dwell, named poses. See the comments there for where each number came from.

## Findings (2026-11-23, current config)

- Camera looking forward at the zero pose = `view_axis_in_flange = [-1, 0, 0]` (-x6).
  With J4..J6 free, -x6 and +x6 reach the same poses (J6 turns 180 deg).
- Scan sphere (centre (1000, 0, 140), radius 579): with J1 within +-45, the camera
  reaches 28 of 40 test positions (elevation 0..70, azimuth 120..180); needed J1 about
  -14..+44, J4 down to about -161, J6 down to about -127. Low positions straight in front
  (elevation < 30) are out of reach (J2 / J3 / J5 limits).
- Object distance: 900-1000 mm reaches the most positions; turned-around solutions
  (J1 about 180) never become unnecessary by moving the object.
- Within the joint limits the arm cannot reach the table (lowest flange about 109 mm
  above it). With the object at x = 925 (config since 2026-11-23) it can reach the object
  box, so the object clearance check now matters (e.g. folding J2 / J3 fully is refused).

## Next: the real arm

A `RealArm(ArmBackend)` needs:
1. J1/J2: a Teensy command that moves both to given angles over a given time (sketch
   v19), instead of the waypoints stored in v18.
2. J3..J6: the Damiao motors on one CAN chain with distinct IDs (e.g. 0x01..0x04),
   each driven with the safe-enable rules of `scanner/robot/servo.py`.
3. Each joint's zero and positive direction measured on the arm and matched to this model.
4. `move_to` sends one synchronised move (same `plan_move` timing) to both sides.

## Where to put the object (`tools/placement_study.py`)

```
.venv/bin/python tools/placement_study.py --x 500 1300 50 --camera-to-surface 500
```

For each object distance (box centre from the J1 axis) it finds every reachable view on
the scan sphere and reports how much of each box face (front = robot side, back, left,
right, top) is seen clearly from at least one view: inside the field of view, facing the
camera, within `[coverage] good_incidence_deg` of the face normal. A placement is better
when more faces are covered, not when more of the sphere is reachable (a large reachable
area can all look at the same face). Arm occlusion is not checked. Code:
`scanner/arm/coverage.py`.

Result 2026-11-23 (camera 500 mm from the face it looks at, scan radius 639.7 mm, 60 deg):

| object centre x | front | back | left / right | top |
|---|---|---|---|---|
| 800 mm | 74 % | 0 % | 93 % | 97 % |
| 900 mm | 95 % | 0 % | 95 % | 96 % |
| 950 mm | 92 % | 0 % | 95 % | 96 % |
| 1000 mm | 95 % | 0 % | 90 % | 95 % |
| 1100 mm | 98 % | 0 % | 81 % | 97 % |

900-950 mm covers four faces at 90 % or more. The far face is never seen: the object is
not turned during a scan. With the old radius (579.4 mm, camera about 440 mm from the face)
no distance covered more than one face at 90 %.

### Scan plan 2026-11-23 (object at x = 925, camera 500 mm from the face)

`[scan] order`: front_top (elevation 45, front) -> front_left (cube diagonal, elevation 35.3,
azimuth 135) -> front_right, then zero (about 37 s of moves). Poses in between
(azimuth 157.5 / 202.5, elevation 40, "*_mid" below) were tried and removed.
Seen / seen by 2+ views:

| poses | limit | front | left / right | top |
|---|---|---|---|---|
| plan (3, current) | 60 deg | 64 / 7 % | 7 / 0 % | 64 / 7 % |
| plan (3, current) | 70 deg | 90 / 70 % | 49 / 0 % | 82 / 64 % |
| plan with *_mid (5) | 60 deg | 69 / 64 % | 7 / 0 % | 69 / 45 % |
| plan with *_mid (5) | 70 deg | 90 / 83 % | 49 / 0 % | 87 / 79 % |
| 5 + side_left / side_right (7) | 60 deg | 69 / 64 % | 65 / 7 % | 69 / 45 % |
| 5 + side_left / side_right (7) | 70 deg | 90 / 83 % | 71 / 43 % | 87 / 79 % |

From a diagonal view a side face is seen at about 55 deg near the corner and more steeply
further back, so the side faces need views from the side (side_*, elevation 25, azimuth
112.5 / 247.5). Each view covers only part of a face: at 500 mm the 31 x 24 deg field of
view is about 277 x 213 mm, the box 279 mm.

Without any angle limit (field of view only) one diagonal view (front_left) sees front 74 %,
left 49 %, top 57 %: from 640 mm the box spans about +-20 deg, the field of view +-15.5 x
+-12 deg, so the field of view, not the angle limit, is what cuts the side faces.

## Scan planning (`scanner/arm/planning.py`, `[planning]`)

Greedy choice from the reachable candidates: each step takes the view that most improves
the best viewing angle per cube patch (a patch first seen head-on adds 1, a better angle on
a seen patch adds the difference); after the first, a view must share `min_overlap` of what
it scans with the views already chosen; stop at `max_views` or below `min_gain`. Views are
ordered nearest-neighbour in joint space from zero and every move is checked. The overlap
rule is per view, so a face can still end up scanned by one view only (shown yellow).
The far face is always out of reach, so 80 % of the cube surface is the maximum.

Results 2026-11-24 (defaults): 279.4 mm cube 5 views 68 %; 150 mm 5 views 80 %; 60 mm 5 views 80 %.

The mouse wheel / trackpad over the side panel always scrolls it; dropdowns and number
boxes change only by clicking or typing.
