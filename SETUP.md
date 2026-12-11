# Setup on a new computer

Everything needed to run the ME470 scanner app on another laptop, step by step.

## What runs where

| Part | Needed for | Platforms |
|---|---|---|
| Python 3.12 + packages in `requirements.txt` | the app itself | Windows, macOS, Linux |
| LUCID **Arena SDK** + `arena_api` wheel | the real Helios2+ camera | **Windows or Linux only** (no macOS build exists) |
| Teensy 4.1 with `stepper_control.ino` **v20+** | J1/J2 (Run scan, Home, E-STOP) | any; the board is reached over USB serial |
| Arduino IDE 2 + Teensy board package | only to upload the sketch | any |
| Damiao USB-to-CAN board, `motorbridge` 0.5.6 (in requirements) | J3..J6 actuators | macOS, Windows, Linux wheels |

Without the camera SDK the app still runs with `--simulate` (synthetic camera
image); the robot buttons work the same.

## 1. Python and packages

Tested with Python 3.12.10 and:

| Package | Tested version |
|---|---|
| numpy | 2.5.5 |
| PySide6 | 6.12.0 |
| pyqtgraph | 0.14.0 |
| PyOpenGL | 3.1.10 |
| pyserial | 3.5 |
| motorbridge | 0.5.6 |
| pytest | 9.2.0 |

Install Python 3.12 from python.org (Windows: tick "Add python.exe to PATH"),
then in this folder:

Windows (PowerShell):
```powershell
py -3.12 -m venv .venv
.venv\Scripts\python -m pip install --upgrade pip
.venv\Scripts\python -m pip install -r requirements.txt
```

macOS / Linux:
```bash
python3.12 -m venv .venv
.venv/bin/python -m pip install --upgrade pip
.venv/bin/python -m pip install -r requirements.txt
```

Check (no hardware needed, about 15 s):
```powershell
.venv\Scripts\python -m pytest -q        # Windows
.venv/bin/python -m pytest -q             # macOS / Linux
```
All tests should pass. They use a simulated camera and a fake Teensy.

## 2. Camera SDK (Windows / Linux, only for the real camera)

1. Download the **Arena SDK** for the OS from LUCID's downloads page
   (thinklucid.com, free account needed) and install it.
2. From the same page download the **`arena_api` Python wheel** (licensed,
   not in this repo) and install it into the venv:
   ```powershell
   .venv\Scripts\python -m pip install path\to\arena_api-<version>-py3-none-any.whl
   ```
3. Connect the camera (gigabit Ethernet + PoE+ injector). Close ArenaView if
   it is open: only one program can use the camera.
4. `.venv\Scripts\python -m scanner.app list` should show the camera.

These downloads need a LUCID login, so a person has to fetch them; Claude can
install them once the files are on disk.

## 3. Teensy (robot)

- The Teensy must run `firmware/stepper_control/stepper_control.ino`
  **v20 or later** from github.com/hunknown9/ME470-control (the app checks the version
  when it connects). The app sends each move (`goto`); the scan order and the wait at
  each view are set in the app (`config/robot.toml`, `[scan]`).
- Uploading needs Arduino IDE 2 with the Teensy board package (Boards Manager
  URL `https://www.pjrc.com/teensy/package_teensy_index.json`, board
  "Teensy 4.1"). Upload with the arm at its home pose: the Teensy counts the
  pose at start-up as 0, 0.
- No driver is needed on Windows 10/11 or macOS. The port appears as `COMx`
  (Windows) or `/dev/cu.usbmodem…` (macOS) and is marked "(Teensy)" in the app.
- Close the Arduino Serial Monitor before connecting from the app.

## 4. Run

```powershell
.venv\Scripts\python -m scanner.app                 # real camera
.venv\Scripts\python -m scanner.app --simulate      # no camera
```
(macOS / Linux: `.venv/bin/python -m scanner.app --simulate`)

Options: `--robot-port PORT` (preselect the Teensy port).

Scan order: README.md, "Running a scan".

## Troubleshooting

| Symptom | Cause / fix |
|---|---|
| "arena_api could not be loaded" | Camera SDK not installed, or macOS. Use `--simulate`. |
| Teensy port not listed | Check the USB cable (must carry data) and any hub in between; press ⟳. |
| Connect refuses the Teensy (sketch version) | Upload `stepper_control.ino` v20 or later. |
| Connect fails / port busy | Arduino Serial Monitor (or another app) has the port open. |
| Second 3D window blank or GL errors | Fixed in `scanner/ui/__init__.py` (shared OpenGL contexts); start the app through `scanner.app`. |
