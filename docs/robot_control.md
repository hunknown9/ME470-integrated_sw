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
2. The Teensy gets `goto` with the speed that makes its move last about T; each CAN motor
   gets its target with the speed that makes it last T. All six start together and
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

## Calibration needed before the first run (not done yet)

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
- Size range 4.5 or 5 in: all 8 views pass the checks with the current limits.
- Tick one view first, Run scan, hand on the power switch; then more views.
