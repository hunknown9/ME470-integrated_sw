# CLAUDE.md — ME470 integrated software

Operator app for the ME 470 robotic 3D scanner: live Helios2+ camera preview
(from the team's `helios2-camera_integration`), scan planning (object size ->
predefined views), a **Robot** box that drives the arm (Teensy J1/J2 + Damiao CAN
J3..J6: Run scan / Pause / Home / E-STOP), and a viewer for the fused point cloud. See README.md for use, SETUP.md for install.

## Setting up on a new computer
Follow SETUP.md in order: Python 3.12 venv in `.venv`, `pip install -r
requirements.txt`, then `python -m pytest -q` (must pass, no hardware needed).
The Arena SDK and `arena_api` wheel need a LUCID login: ask the user for the
downloaded files; they exist for Windows and Linux only (use `--simulate` on macOS).
Explain steps to the user in plain words; they are not a software person.

## Safety (always)
- **Never run anything that moves the arm.** Do not click Run scan or Home,
  do not send `goto`, `start_scan`, `home`, `1`, `q`, `2`, `w`, `a`, `z`, `s`, `x`, `wp*`
  or any other motion command to the Teensy, and do not script the GUI to do so.
  Only the user moves the robot. Read-only checks (listing ports, `pos`, tests
  with the fake Teensy in `tests/fake_teensy.py` and fake motors in
  `tests/fake_damiao.py`) are fine. Never enable a CAN motor (`DamiaoChain.prepare`,
  `RealArm.prepare`, motorbridge `enable`) against real hardware.
- CAN enable rule, every motor: mode switch MIT -> POS_VEL first, then hold the
  read position, then enable and watch 1 s for a jump (`scanner/robot/damiao_chain.py`).
- E-STOP is a software stop over USB; the drivers' power switch is the real one.

## Code map
- `scanner/robot/teensy.py`: serial link (`TeensyLink`), port listing, parser for
  the lines the sketch prints. Must match `stepper_control.ino` output (v20 = `stepper_bench_test.ino`; v21 renamed only) (`goto`, J1 -90..90, J2 -65..85).
- Real arm (2026-12-04, `docs/robot_control.md`): `scanner/robot/hardware.py` ([hardware]:
  Teensy timing, CAN joint zero/direction/limits), `damiao_chain.py` (J3..J6 on one CAN
  chain, safe enable for every motor), `real_arm.py` (`RealArm(ArmBackend)`: J1/J2 `goto`
  + CAN targets timed to arrive together; `ScanRunner` drives it like `SimArm`).
  `scanner/ui/scan_recorder.py` + `scanner/arm/view_record.py`: Run scan saves `view_XXX.ply/.npz/.json`
  (T_base_ee of the measured joints) + `job.json` per view into `data/scan_<time>/`.
  `scanner/ui/robot_panel.py`: Robot Control page (Connect, Run scan of the ticked views, Pause,
  Home, Release, Finish, E-STOP). CAN joint zero/direction NOT measured yet: the app
  refuses to enable until `[hardware.Jn] zero_motor_deg` and `direction` are set.
- `config/robot.toml`: every arm parameter (DH, limits, speeds, camera, scene, poses).
- `scanner/arm/`: model loading, FK/IK (closed form, checked against MATLAB CRS_FK via
  `tools/gen_fk_reference.m`), synchronised trajectories, safety checks, `ArmBackend`
  (interface) + `SimArm` + `ScanRunner`. `scanner/ui/sim_window.py`: simulator
  (`python -m scanner.app sim`). Docs: `docs/simulator.md`.
- `tools/hand_eye_plan.py` (poses, math only) + `tools/hand_eye_run.py` (MOVES THE ARM, the user runs it):
  checkerboard hand-eye calibration, see `docs/robot_control.md`.
- `scanner/arm/coverage.py` + `tools/placement_study.py`: which object faces the reachable
  views see, per object distance (used to choose the object placement).
- `scanner/arm/candidates.py`: grid of candidate views on the scan sphere ([candidates]),
  shown as clickable dots in the simulator. `scanner/arm/planning.py`: covering-cube edge ->
  fitted scan sphere -> chosen scan poses ("Plan views for this cube"). Developer tool
  only: the team chose predefined poses per size instead (2026-12-03).
- Operator window (`scanner/ui/main_window.py`, layout of 2026-12-05): black backdrop, the
 Windows title bar coloured to match (`match_title_bar`, Windows 11; title "3D Reconstruction
 Software", icon `assets/icons/app.png`), then two rounded "islands", each under
 folder tabs (`TabStrip` + `tabbed_island`), nothing boxed inside an island. Left island:
 Live Feed / Scan Path (Ctrl+1/2), beside its tabs the latest message and the camera / robot
 status (the status bar is hidden and its messages go there), the 3D view with readouts and legend over its bottom edge.
 Right island: pages Scan Path (Object, Scan views, Preview), Robot Control (Connection, Scan run with
 E-STOP under the run buttons, always enabled; Messages), Camera (stream, captures,
 settings) and Display (hide points, colour scale, 3D view). While the robot is in
 a `MOVING_STATES` state the pages are locked to Robot Control (`_lock_pages`) so E-STOP
 stays in sight; Esc is E-STOP from anywhere. Button icons: `theme.set_icon` (SVGs with
 `currentColor` in `assets/icons`). Pages are flat `Section`s (fold with a click);
 explanations sit behind `InfoButton` ("i") popups, warnings stay in the page; dropdowns are
 `ComboBox` (compact list under the button). The live cloud is not redrawn while Scan Path
 is shown. Look: `scanner/ui/theme.py` (black-and-grey
 palette, style sheet, `role` / `variant` properties, bundled Inter + JetBrains Mono in
 `scanner/ui/assets/fonts`); keep the side pages' minimum width under the sidebar's
 (set from the width of its four tabs). `scanner/ui/scan_plan.py`: object size
  (X/Y/Z, in or mm; the longest side counts) -> size range -> the range's views from the waypoint
  file, tick on/off (views with a problem are locked off), click to show, simulated
  Preview / Pause / Home / Stop; the Robot Control page runs the ticked views on the real arm.
- `scanner/arm/waypoints.py` + `config/scan_waypoints_<set>.csv`: teammate's predefined poses, one set per object
  distance (`1m`: object centre x 1000, `p8m`: x 800); `[waypoints] use` picks one. The files were regenerated 2026-12-05 by Claude in MATLAB with the measured lengths (ME470 772f9b8 + local fixes), so it matches `[dh]` / `[camera]` exactly
  (copies of ME470 `Poses_1m.csv` / `Poses_p8m.csv`, 1-11 in by 0.5, 8 views each). That file (commit 5bf19cf)
  has one row per JOINT (columns = poses) despite its header; the loader reads both.
  Range "5.5" = longest side over 5 and up to 5.5 in. Object placement for the file:
  centre x 1000, sphere radius edge + 500 ([waypoints]).
- Config follows the teammate's FK.m since 2026-12-04: d6 138, camera +x6, lens 40.25 mm
  along x6. Simulator tests use the frozen old config `tests/data/robot_sim_test.toml`.
- `scanner/ui/fused_view.py`: Finish viewer (Open3D reads the PLY).
- `demo/fused_cloud.ply`: cloud shown by Finish (from ME470-point-cloud-processing,
  `results/arm_demo_2026-11-16/merged_squared.ply`, mm).
- Firmware lives in github.com/hunknown9/ME470-control
  (`firmware/stepper_control`), not here.

## Conventions
Code, comments and docs in English; talk to the user in Korean with technical
terms in English. Units mm at interfaces. Commit/push only when asked.
