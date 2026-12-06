# Robot control (operator app)

How the app drives the real arm, what has to be set up before the first run, and what each
button does. Written 2026-12-04. Code: `scanner/robot/` (`hardware.py`, `damiao_chain.py`,
`real_arm.py`, `teensy.py`) and `scanner/ui/robot_panel.py`.

## Hardware path

| Joints | Link | Command |
|---|---|---|
| J1, J2 | Teensy 4.1, sketch `stepper_bench_test.ino` **v19** (ME470-control) | `goto <J1 deg> <J2 deg> <deg/s>` |
| J3..J6 | Damiao USB-to-CAN board, one CAN chain (IDs 0x01..0x04 / feedback 0x11..0x14) | position-velocity mode, one target + speed per move |

The Teensy counts J1/J2 from where the arm was at its start-up: power it up (or upload)
with J1/J2 at the zero pose. Sketch v19 refuses `goto` targets outside J1 -45..45,
J2 -65..80 (`kMinDeg` / `kMaxDeg`), a second check behind the app's `[joints]` limits.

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

## Buttons (Control tab, Robot box)

| Button | What it does |
|---|---|
| Connect | Opens both ports. While connected the CAN encoders are read continuously (motors stay off). |
| Run scan | Enables J3..J6 if they are off (safe enable, below), then visits the views ticked in Scan views, in order, waiting `[scan] dwell_s` at each, then home. Views with a problem are locked off and never sent. |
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

1. Connect. The Robot box shows each CAN joint's raw encoder angle.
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
- Link lengths measured on the real arm (2026-12-04, `[dh]`): d1 184.375 (table to J2 axis),
  a1 57.7875, d4 242.6, d6 166.5 (J5 axis to the lens centre height), camera lens 39.25 mm from
  the J6 axis. The teammate's poses were computed with FK.m's lengths (camera up to ~7 deg off
  and 3-10 cm away on the real arm), so the app now reads `config/scan_waypoints_measured.csv`
  from `tools/regen_waypoints.py`: same camera pose per view (or, where that fails the checks,
  same camera position with the image turned), joint angles for the measured lengths. All 8
  views of 4.5 and 5 in pass; J5 stays below 92 deg there.
- Tick one view first, Run scan, hand on the power switch; then more views.
