# Robot control (operator app)

How the app drives the real arm, what has to be set up before the first run, and what each
button does. Written 2026-12-04. Code: `scanner/robot/` (`hardware.py`, `damiao_chain.py`,
`real_arm.py`, `teensy.py`) and `scanner/ui/robot_panel.py`.

## Hardware path

| Joints | Link | Command |
|---|---|---|
| J1, J2 | Teensy 4.1, sketch `stepper_control.ino` **v20+** (v20 was named `stepper_bench_test.ino`) (ME470-control) | `goto <J1 deg> <J2 deg> <deg/s>` |
| J3..J6 | Damiao USB-to-CAN board, one CAN chain (IDs 0x01..0x04 / feedback 0x11..0x14) | position-velocity mode, one target + speed per move |

The Teensy counts J1/J2 from where the arm was at its start-up: power it up (or upload)
with J1/J2 at the zero pose. Sketch v20 refuses `goto` targets outside J1 -90..90,
J2 -65..85 (`kMinDeg` / `kMaxDeg`), a second check behind the app's `[joints]` limits.

## One move

Every move goes through the same checks as the simulator (`ArmBackend.move_to`): joint
limits and table / object clearance along the whole path, against the object of the
selected size range. Then (`RealArm._execute`):

1. Time T = the longest of: the Teensy's J1/J2 move at full speed (predicted from the
   sketch's ramp, `Hardware.teensy_move_s`), each CAN joint's change at its `[joints]`
   speed limit, and the planned synchronised move.
2. The Teensy gets `goto` with the speed that makes its move last about T. The CAN motors are
   **streamed** (since 2026-12-04, to stop the judder at the end of moves): every 20 ms each
   gets the position it should have on a smooth profile lasting T (speed rising and falling
   along half a cosine over 0.3..1 s, so acceleration never jumps), with a speed limit a
   little above the profile's. The motors' own POS_VEL ramp (ACC/DEC 2 rad/s^2) only follows
   these small steps. A motor more than 15 motor deg off the profile stops everything. All six start together and
   arrive about together (the Teensy ramps, the Damiao motors run at constant speed, so
   the path is close to, not exactly, the straight joint-space line that was checked).
3. The move ends when the Teensy prints `done` and every CAN motor has arrived. A Teensy
   refusal, a CAN fault or no arrival within T + 5 s stops everything.

## Buttons (Robot Control page)

| Button | What it does |
|---|---|
| Connect | Opens both ports. While connected the CAN encoders are read continuously (motors stay off). |
| Run scan | Enables J3..J6 if they are off (safe enable, below), then visits the views ticked in Scan views, in order, waiting `[scan] dwell_s` at each, then home. At each view the app saves one capture, asked for `[scan] capture_at_s` after arrival (6 s of 7.5 s: just before the move), with the robot state (see Scan folder below). Views with a problem are locked off and never sent. |
| Pause / Resume | Stops at the next view (after its wait) until Resume. |
| Home | All joints to 0 in one move (enables first if needed). |
| Release motors | Disables J3..J6: they go limp. Support the arm. |
| E-STOP / Esc | J1/J2 stop where they are; J3..J6 are **disabled** (limp). |
| Finish | Shows the fused cloud. |

After a scan the arm is home and J3..J6 keep holding (enabled) until Release, E-STOP,
Disconnect or closing the app. Camera capture at each view is not wired yet: the wait at
each view is where it will go.

## Safe enable (J3..J6)

From the J3 incident of 2026-11-14 (ME470-control `docs/progress.md`), for every motor:

- every joint within 10 deg of 0 (arm at the zero pose), not moving, no fault, inside its limits;
- one motor at a time: control mode MIT -> POS_VEL (clears stale command values), read the
  position, hold it, enable, then watch 1 s for a jump;
- any problem disables every motor.

While enabled, a motor more than 1 deg past its joint or motor limit, 10 deg outside its
planned range, or reporting a fault disables every motor.

## Calibration (done 2026-12-04)

Measured with the motors disabled (`damiao_info.py`), arm at the zero pose with the camera
facing **away** from the object (the teammate's poses assume that, see below):

| Joint | zero_motor_deg | direction | how + was checked (on the first zero readings) |
|---|---|---|---|
| J3 | -124.62 | +1 | forearm tilted towards the object: -122.69 -> -104.68 |
| J4 | +136.62 | +1 | counter-clockwise from above: +138.12 -> +160.81 |
| J5 | +64.20 | +1 | wrist bent towards the object: +64.29 -> +100.20 |
| J6 | +20.43 | +1 | counter-clockwise from above: +20.43 -> +49.39 |

Zeros re-read after the user set the zero pose precisely (table values). Confirmed by motion the same day: `tools/check_directions.py` moved each joint +10 deg and
back; all four turned the expected way (user).

The motors' own limits are folded into the joint limits used for planning
(`Hardware.limit_model`): J5 can only reach +94.15 deg (its stop), so views needing J5 = 95
(4.5 / 5 in views 7 and 8) are locked off. Camera direction: the model (teammate's FK.m)
has the camera on +x6, which at the zero pose looks away from the object; J6's zero was
taken that way so the teammate's poses apply unchanged.

To redo it, or for a new joint:

Each CAN joint needs in `config/robot.toml`:

```toml
[hardware.J4]
zero_motor_deg = ...   # encoder reading with the arm at the zero pose (straight up)
direction = 1          # +1: encoder grows when the joint turns +; -1: it shrinks
```

Until both are set, the joint is shown as `Jn motor <angle> (not calibrated)` and Run /
Home refuse to enable anything. To measure (motors stay off, nothing moves by itself):

1. Connect. The Robot Control page shows each CAN joint's raw encoder angle.
2. Put the arm at the zero pose (all joints 0: arm straight up, as in the Scan plan view at
   zero). Write down each reading: that is `zero_motor_deg`.
3. Turn each joint a little by hand in its + direction (as the kinematics define it; see
   the Scan plan arm) and see whether the reading grows (`direction = 1`) or shrinks (`-1`).
   For J3 the encoder moves 19/24 as far as the joint (belt).
4. Enter the values, restart the app, Connect: the joints now show joint angles near 0.

J4 and J6 have no measured motor limits yet (`motor_min_deg` / `motor_max_deg`); only the
`[joints]` limits apply to them.

## First test (suggested)

- Speeds: `[joints] max_speed_deg_s` (J3..J6 at 20 deg/s) and the sketch's 10 deg/s.
  Lower them for the first runs if wanted.
- Link lengths measured on the real arm (`[dh]`, d values corrected by the user 2026-12-05):
  d1 154.375 (table to J2 axis: 141.675 + 12.7 pegboard), a1 -57.7875 (J2 axis 57.8 mm behind J1,
  away from the object), d4 181.4, d6 138 (J5 axis to the lens centre height: 96 + 42), camera lens
  39.25 mm from the J6 axis, camera facing away from the object at the zero pose (+x6).
  The scan poses were regenerated with exactly these (2026-12-05, MATLAB `MultiPose_CSV.m`), so
  every view aims at the cube centre in the app's model. Two sets: `config/scan_waypoints_1m.csv`
  (object centre 1 m from the J1 axis) and `config/scan_waypoints_p8m.csv` (0.8 m); choose with
  `[waypoints] use = "1m"` / `"p8m"` in `config/robot.toml` and restart the app. The object must
  then stand at that distance (x 1000 or 800 mm, y 0). (The 2026-12-04
  values d1 184.375, d4 242.6, d6 166.5 were wrong.)
  The poses use J2 up to 85 and J5 up to 95 (J5 needs the temporary motor max 159.5).
- Tick one view first, Run scan, hand on the power switch; then more views.

## Scan folder (Run scan, 2026-12-05)

Each Run scan writes `data/scan_YYYYmmdd_HHMMSS/` (the capture folder, `--out`), in the layout of
the robot <-> pipeline contract (ME470-point-cloud-processing `docs/system_and_interface.md`):

- `job.json`: object X/Y/Z from the Scan Path page (length/width/height, mm), size range.
- Per view: `view_XXX.ply` (camera frame, metres), `view_XXX.npz` (raw payload), `view_XXX.json`
  (camera metadata plus `T_base_ee` = FK of the measured joints, 4x4 mm row-major, `q_deg`,
  `j3_gravity_proxy`, `j3_approach`, `id`, `view`, `size_in`), `view_XXX_screenshot.png`.
  XXX = plan view number - 1 (view 3 -> `view_002`), so a file always maps to the same waypoint.
- At each view the arm holds: 1 s settle, then the next camera frame is saved; the next move waits
  for it (at most 15 s, then the scan goes on without that view and the log says so). The camera
  stream must be running (Camera page).
- `system.json` (hand-eye `T_ee_cam`, table plane) is not written: copy it in from the pipeline
  side before processing.


## Hand-eye calibration run (2026-12-05)

Checkerboard (10 x 7 squares, 236 x 166.5 mm, on 2 mm box board) flat on the table (top 2.1 mm), centre at
x 700, y 0, long side along base y (user 2026-12-05: on the table, as the objects are scanned).

- `tools/hand_eye_plan.py` (math only) writes `config/hand_eye_poses.json`: 18 poses (12 "calib",
  4 "check", all with gravity pushing J3 towards +; 2 "backlash" with it pushing towards -), camera 660-700 mm from the board, tilted up to 30 deg, turned about the view axis;
  each checked for joint limits (J3/J5 within +-93, J4/J6 within +-170), table and board clearance,
  the whole board in 90 % of the view (for any camera roll), and the joint path from the previous pose.
- `tools/hand_eye_run.py` MOVES THE ARM (the user runs it; app closed). It uses the app's `RealArm`
  (safe enable, path checks with the board box as the obstacle, v20 sketch). Per pose: Enter moves,
  J3 always arrives moving in + (overshoot 6 deg below first when needed), after 1.5 s the joints are
  read and the arm holds; capture into the session folder and press Enter: the new `.npz` becomes
  `view_XXX.npz` and `view_XXX.json` is written (`q_deg` measured, `T_base_ee` = FK of `q_deg`,
  `j3_gravity_proxy`, `j3_approach`, `role`). `--dry-run` runs it on the simulated arm.
- Then `ME470-point-cloud-processing/tools/hand_eye_checkerboard.py --captures <session folder>`
  fits `T_ee_cam` and a J3 offset. The scan must use the same `[dh]` as the calibration.
