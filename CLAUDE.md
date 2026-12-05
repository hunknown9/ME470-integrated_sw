# CLAUDE.md — ME470 integrated software

Operator app for the ME 470 robotic 3D scanner: live Helios2+ camera preview
(from the team's `helios2-camera_integration`), a **Robot scan** box that drives
the arm's Teensy over USB serial (Start Scan / Home / Finish / E-STOP), and a
viewer for the fused point cloud. See README.md for use, SETUP.md for install.

## Setting up on a new computer
Follow SETUP.md in order: Python 3.12 venv in `.venv`, `pip install -r
requirements.txt`, then `python -m pytest -q` (must pass, no hardware needed).
The Arena SDK and `arena_api` wheel need a LUCID login: ask the user for the
downloaded files; they exist for Windows and Linux only (use `--simulate` on macOS).
Explain steps to the user in plain words; they are not a software person.

## Safety (always)
- **Never run anything that moves the arm.** Do not click Start Scan or Home,
  do not send `start_scan`, `home`, `1`, `q`, `2`, `w`, `a`, `z`, `s`, `x`, `wp*`
  or any other motion command to the Teensy, and do not script the GUI to do so.
  Only the user moves the robot. Read-only checks (listing ports, `pos`, tests
  with the fake Teensy in `tests/fake_teensy.py` and fake motor in
  `tests/fake_damiao.py`) are fine. Never enable the J3 servo (`ServoLink.prepare`,
  motorbridge `enable`) and never tick J3 against real hardware in tests.
- J3 enable rule: always the mode switch MIT -> POS_VEL first, then hold the
  read position, then enable and watch 1 s for a jump (`scanner/robot/servo.py`).
- E-STOP is a software stop over USB; the drivers' power switch is the real one.

## Code map
- `scanner/robot/teensy.py`: serial link (`TeensyLink`), port listing, parser for
  the lines the sketch prints. Must match `stepper_bench_test.ino` v18 output.
- `scanner/robot/servo.py`: J3 Damiao servo link (safe enable, limits -199 / -38.1
  motor deg, zero about -123). Same rules as ME470-control `motor_tests/damiao/common.py`.
- `scanner/ui/robot_panel.py`: the Robot scan box and its state machine; times
  J3's first and last leg from the Teensy's printed move plan.
- `docs/j3_behaviour.md`: when J3 moves and when it is disabled (user's decisions,
  2026-11-17, may change). Update it with any change to that behaviour.
- `config/robot.toml`: every arm parameter (DH, limits, speeds, camera, scene, poses).
- `scanner/arm/`: model loading, FK/IK (closed form, checked against MATLAB CRS_FK via
  `tools/gen_fk_reference.m`), synchronised trajectories, safety checks, `ArmBackend`
  (interface) + `SimArm` + `ScanRunner`. `scanner/ui/sim_window.py`: simulator
  (`python -m scanner.app sim`). Docs: `docs/simulator.md`.
- `scanner/arm/coverage.py` + `tools/placement_study.py`: which object faces the reachable
  views see, per object distance (used to choose the object placement).
- `scanner/arm/candidates.py`: grid of candidate views on the scan sphere ([candidates]),
  shown as clickable dots in the simulator. `scanner/arm/planning.py`: covering-cube edge ->
  fitted scan sphere -> chosen scan poses ("Plan views for this cube"). Developer tool
  only: the team chose predefined poses per size instead (2026-12-03).
- Operator window (`scanner/ui/main_window.py`, 2026-12-04): top nav bar (Camera / Scan
 plan switch, Ctrl+1/2, latest message, camera and robot chips; the status bar is hidden
 and its messages go there). Main views Camera (live 3D cloud, readouts and legend float
 over it) and Scan plan; right side: E-STOP (always visible) above the pages Control
 (Object, Scan views, Robot box) and Camera settings (Display section collapsed at the
 bottom). Look: `scanner/ui/theme.py` (palette, style sheet, `role` / `variant`
 properties, bundled Inter + JetBrains Mono in `scanner/ui/assets/fonts`); keep the side
 pages' minimum width under the sidebar's (380 px). `scanner/ui/scan_plan.py`: object size
  (cube edge or X/Y/Z, in or mm) -> size range -> the range's views from the waypoint
  file, tick on/off, click to show, simulated Preview / Pause / Stop. Simulation only:
  the Robot box still runs the sequence stored on the Teensy.
- `scanner/arm/waypoints.py` + `config/scan_waypoints.csv`: teammate's predefined poses
  (copy of ME470 `Poses.csv`, 1-11 in by 0.5, 8 views each). That file (commit 5bf19cf)
  has one row per JOINT (columns = poses) despite its header; the loader reads both.
  Range "5.5" = longest side over 5 and up to 5.5 in. Object placement for the file:
  centre x 1000, sphere radius edge + 500 ([waypoints]).
- Config follows the teammate's FK.m since 2026-12-04: d6 138, camera +x6, lens 40.25 mm
  along x6. Simulator tests use the frozen old config `tests/data/robot_sim_test.toml`.
- `scanner/ui/fused_view.py`: Finish viewer (Open3D reads the PLY).
- `demo/fused_cloud.ply`: cloud shown by Finish (from ME470-point-cloud-processing,
  `results/arm_demo_2026-11-16/merged_squared.ply`, mm).
- Firmware lives in github.com/hunknown9/ME470-control
  (`firmware/stepper_bench_test`), not here.

## Conventions
Code, comments and docs in English; talk to the user in Korean with technical
terms in English. Units mm at interfaces. Commit/push only when asked.
