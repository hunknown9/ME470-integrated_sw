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
- `scanner/robot/servo.py`: J3 Damiao servo link (safe enable, limits -199 / -43.1
  motor deg, zero about -123). Same rules as ME470-control `motor_tests/damiao/common.py`.
- `scanner/ui/robot_panel.py`: the Robot scan box and its state machine; times
  J3's first and last leg from the Teensy's printed move plan.
- `docs/j3_behaviour.md`: when J3 moves and when it is disabled (user's decisions,
  2026-11-17, may change). Update it with any change to that behaviour.
- `scanner/ui/fused_view.py`: Finish viewer (Open3D reads the PLY).
- `demo/fused_cloud.ply`: cloud shown by Finish (from ME470-point-cloud-processing,
  `results/arm_demo_2026-11-16/merged_squared.ply`, mm).
- Firmware lives in github.com/hunknown9/ME470-control
  (`firmware/stepper_bench_test`), not here.

## Conventions
Code, comments and docs in English; talk to the user in Korean with technical
terms in English. Units mm at interfaces. Commit/push only when asked.
