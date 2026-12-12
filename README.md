# ME 470 robotic 3D scanner: operator software

A 6-DOF arm carries a LUCID Helios2+ Narrow time-of-flight camera. For an object on the
table, the arm visits a set of predefined poses around it; at each pose it stops, the camera
captures one point cloud, and the arm's pose is saved with it. The views are then merged
into one point cloud of the object.

The software is in two repositories:

| Repository | What it holds |
|---|---|
| **this one** | Operator app (Python): camera, scan planning, arm control, scan recording; Teensy firmware for the J1/J2 steppers (`firmware/`); pose set generation; robot CAD assembly (`CAD/`) |
| [ME470-point-cloud-processing](https://github.com/hunknown9/ME470-point-cloud-processing) | Merging a scan's views into one point cloud |

## System overview

```
Laptop: this app (Python, PySide6)
├─ scanner/arm/     arm model (DH, FK/IK), pose sets, safety checks, scan sequence
├─ scanner/robot/   hardware links
│    ├─ teensy.py ──────── USB serial, text commands ──▶ Teensy 4.1 (firmware/stepper_control.ino, C++)
│    │                     goto <J1> <J2> <speed>, stop, pos     └─ step/dir ─▶ 2x CL57T ─▶ J1, J2 steppers
│    └─ damiao_chain.py ── motorbridge, USB serial ───▶ Damiao USB-to-CAN ─ CAN ─▶ J3..J6 Damiao actuators
├─ scanner/camera/  arena_api (LUCID SDK) ── Ethernet (PoE) ──▶ Helios2+
└─ scanner/ui/      operator window, scan recording
        │
        ▼  one folder per scan: view_XXX.ply + view_XXX.json (pose) + job.json
ME470-point-cloud-processing (merge)
```

- The scan poses are computed **beforehand** (MATLAB inverse kinematics, see
  [pose_generation/](pose_generation/README.md)) and stored as joint angles. During a scan the
  app sends those joint angles; it uses forward kinematics to draw the arm and to save the
  pose of each view.
- Every move is checked first in the arm model: joint limits, and 30 mm clearance from the
  table and the object for every link from J2 to the camera, along the whole path. A move
  that fails is not sent.
- J1/J2 and J3..J6 start and arrive together: the app times each move from the sketch's
  speed and ramp (mirrored in `config/robot.toml`).
- J1/J2 angles are the Teensy's step counts (counted from its start-up pose); J3..J6 angles
  are the actuators' encoder readings.

## Setup

Step by step for a new laptop (Python packages, camera SDK, Teensy): **[SETUP.md](SETUP.md)**.
In short: Python 3.12, `pip install -r requirements.txt`, the LUCID Arena SDK and `arena_api`
wheel for the camera (Windows or Linux; there is no macOS build), and the Teensy running
`firmware/stepper_control/stepper_control.ino` (upload with the Arduino IDE).

```powershell
.venv\Scripts\python -m scanner.app              # real camera
.venv\Scripts\python -m scanner.app --simulate   # no camera: synthetic image, the robot still works
```

## Running a scan

1. **Arm at the zero pose** (all joints 0: arm straight up). Power the Teensy (or upload the
   sketch) only in this pose: it counts J1/J2 from where they are at start-up. J3..J6 are
   only enabled when every joint is within 10 deg of zero.
2. **Start the app.** Close ArenaView and the Arduino Serial Monitor first: the camera and
   each port can be used by one program at a time.
3. **Scan Path page**: enter the object's X / Y / Z size. The app picks the pose set for that
   size range and shows the arm, the object and the views in the Scan Path view. Untick views
   you do not want; views that fail the safety checks are locked off. **Preview scan**
   simulates the scan without moving anything.
4. **Place the object** where the pose set expects it: on the line straight in front of the
   robot (J1 = 0), its centre at the set's distance from the J1 axis (now 700 mm, see Pose sets).
5. **Camera page**: the stream must be running; captures are taken from it.
6. **Robot Control page**: choose the Teensy and CAN ports, **Connect**, then **Run scan**.
   At each view the arm stops for 7.5 s and the capture is taken at 6 s, just before the next
   move. After the last view the arm goes home and J3..J6 keep holding.
7. The log names the scan folder: hand it to the point-cloud pipeline.

### Buttons (Robot Control page)

| Button | What it does |
|---|---|
| Connect / Disconnect | Opens / closes both ports. While connected the joint angles are read continuously; nothing is enabled. |
| Run scan | Enables J3..J6 if needed, visits the ticked views in order, then home. |
| Pause / Resume | Stops at the next view, after its capture, until Resume. |
| Home | All joints to 0 in one move. |
| Release motors | Disables J3..J6: they go limp. **Support the arm first.** J1/J2 keep holding. |
| **E-STOP** / Esc | J1/J2 stop at once and hold; J3..J6 are **disabled** (limp: the arm can drop). Works from any page. |

More (move timing, safe enable, calibration of J3..J6): [docs/robot_control.md](docs/robot_control.md).
Camera pages and manual captures: [docs/camera.md](docs/camera.md).

## Safety

- **E-STOP is a software stop over USB.** If the laptop or the app hangs, or a cable comes
  out, it does nothing. Keep a hand on the power switch during a scan.
- E-STOP and Release motors make J3..J6 limp: hold the arm.
- **Views close to the table.** The clearance checks use the arm model. The real arm sags
  (J2 about 2.5 deg) and has play (J3 belt backlash about 5 deg at the joint), so a view that
  clears the table by 30 mm in the model can come much closer, and the camera can hit the
  table. Avoid low views: check the lowest views in Scan Path before scanning, untick doubtful
  ones, and run a new pose set slowly with a hand on the E-STOP.

## Scan output

Each Run scan writes one folder, `data/scan_YYYYmmdd_HHMMSS/` (`--out` changes `data/`):

| File | Contents |
|---|---|
| `job.json` | object size (mm), size range, pose set, object centre |
| `view_XXX.ply` | the capture: points in the camera frame, metres, with intensity |
| `view_XXX.npz` | the raw camera payload (480 x 640) |
| `view_XXX.json` | camera metadata and the robot state: `T_base_ee` (4x4, mm, FK of the measured joints), `q_deg` (measured joints), J3 backlash side |
| `view_XXX_screenshot.png` | the app window at the capture |

`XXX` = view number in the Scan Path list - 1, so a file always belongs to the same pose.
The format is the robot <-> pipeline contract of ME470-point-cloud-processing
(`docs/system_and_interface.md`). The app does not merge the views.

## Pose sets

Each set is a CSV of joint angles (8 views per object size, sizes 1 to 11 in, step 0.5),
computed for one object distance. They are listed in `config/robot.toml` under `[waypoints]`;
`use` picks the one the app scans with (restart the app after changing it):

| Set | Object centre from the J1 axis |
|---|---|
| `p7m`, `p7m_j2m2p5` (in use) | 700 mm |
| `p8m`, `p8m_j2m2p5` | 800 mm |
| `1m`, `1m_j2m2p5` | 1000 mm |

The `_j2m2p5` sets are the same poses with J2 2.5 deg lower, because J2 sags about that much
further than commanded. To make a set for another distance: [pose_generation/README.md](pose_generation/README.md)
(MATLAB, then `tools/check_poses.py`).

## Configuration

Every number the app uses for the arm is in `config/robot.toml`, with where it came from:
`[dh]` link lengths, `[joints]` limits and speeds, `[camera]` mount and field of view,
`[safety]` clearances, `[scan]` dwell and capture time, `[waypoints]` pose sets, `[hardware]`
the Teensy and CAN motor settings (IDs, encoder zeros, directions, gear ratios).

## Layout

```
scanner/
  app.py         command-line entry point (python -m scanner.app)
  arm/           arm model, FK/IK, safety checks, trajectories, scan runner, pose set check
  robot/         Teensy and Damiao CAN links, the real arm
  camera/        arena_api wrapper: open, configure, trigger, decode, save
  ui/            operator window, scan recording
config/          robot.toml + pose sets (scan_waypoints_*.csv)
firmware/        stepper_control/stepper_control.ino: Teensy 4.1 sketch for J1/J2 (Arduino IDE)
pose_generation/ making a new pose set: team MATLAB + tools/check_poses.py
tools/           check_poses.py; check_directions.py (J3..J6 direction check, moves the arm);
                 gen_fk_reference.m (MATLAB FK reference for the tests)
docs/            robot_control.md, camera.md
CAD/             3D_Scanning_Robot_Main Assembly.f3z: robot CAD assembly (Fusion 360 archive)
tests/           pytest; simulated camera, fake Teensy and fake CAN motors
data/            scan output, not committed
```

## Tests

```powershell
.venv\Scripts\python -m pytest -q
```

No hardware needed: a simulated camera, a fake Teensy and fake Damiao motors stand in.
