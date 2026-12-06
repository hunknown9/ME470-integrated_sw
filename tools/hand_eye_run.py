"""Hand-eye calibration run: move the REAL arm through config/hand_eye_poses.json, hold each pose
for a capture, and write view_XXX.json with the measured robot state. MOVES THE ROBOT.

Made by Claude on 2026-12-05 and never run by Claude (Claude does not run code that moves motors).
The user runs it. Uses the app's RealArm, so every move gets the app's checks: the CAN motors are
enabled through the app's safe enable (DamiaoChain), every move is checked along its path against the
joint limits, the table and the board box (the box from the plan JSON, not the [scene] object), the
Teensy sketch must be v20, and a fault stops the move.

Before running:
  * arm at the zero pose (all joints 0, straight up), Teensy powered up there (J1/J2 count from it),
    app NOT connected to the robot (one program per port);
  * board flat on the box, centred where the plan says (config/hand_eye_poses.json "board_centre_mm");
  * a hand on the power switch / E-stop for the first poses.

    .venv/bin/python tools/hand_eye_run.py --teensy-port /dev/cu.usbmodemXXXX --can-port /dev/cu.usbmodemYYYY
            [--poses config/hand_eye_poses.json] [--out data/hand_eye_20261205] [--start 0]
            [--dry-run]

Per pose: Enter moves there (s = skip, q = quit). J3 always arrives moving in + (from below): when the
move would end with J3 going down or up by less than J3_OVERSHOOT_DEG, the arm first goes to the pose
with J3 lowered by J3_OVERSHOOT_DEG, then J3 alone comes up. After SETTLE_S the joints are read
(J3..J6 encoders averaged over MEASURE_S, J1/J2 from the Teensy) and the arm holds. Capture now with the
capture tool, saving into the --out folder, then press Enter: the newest new .npz in --out (any
sub-folder) becomes --out/view_XXX.npz and view_XXX.json is written next to it. Without a new .npz the
script asks again (c = write the JSON anyway, r = re-measure).

view_XXX.json (read by ME470-point-cloud-processing tools/hand_eye_checkerboard.py):
  "q_deg"            measured J1..J6 (deg)
  "T_base_ee"        4x4, mm, row-major: FK of q_deg with this config's [dh] (DH frame 6)
  "j3_gravity_proxy" mm, z2 . (r x (0, 0, -1)), r = J3 axis (frame 2 origin) -> EE origin;
                     + = gravity pushes J3 towards + (same formula as hand_eye_checkerboard.py)
  "j3_approach"      +1: J3 arrived moving in + (always, unless the overshoot pose was not possible: 0)
  "role", "q_planned_deg", "name", "time"

--dry-run: no ports opened; runs the same sequence on the simulated arm (SimArm) and writes the JSON
files with the planned joints, so the order, the J3 approach moves and the file format can be checked.
At the end (or on q / Ctrl+C) the arm stops and holds; the script asks before disabling J3..J6 (they go
limp: support the forearm first).
"""

from __future__ import annotations

import argparse
import json
import math
import queue
import shutil
import sys
import threading
import time
from dataclasses import replace
from datetime import datetime
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from PySide6 import QtCore  # noqa: E402

from scanner.arm import load_model  # noqa: E402
from scanner.arm.backend import MoveRefused, SimArm  # noqa: E402
from scanner.arm.kinematics import fk, fk_frames  # noqa: E402
from scanner.robot.hardware import load_hardware  # noqa: E402
from scanner.robot.teensy import CMD_POSITION  # noqa: E402

J3_OVERSHOOT_DEG = 6.0     # > the ~5 deg (joint) J3 belt backlash measured 2026-11-14
SETTLE_S = 1.5             # wait after arrival before reading the joints
MEASURE_S = 0.5            # J3..J6 readings averaged over this long
CONNECT_TIMEOUT_S = 10.0
ENABLE_TIMEOUT_S = 15.0


# ---------------------------------------------------------------- math (no hardware)

def j3_gravity_proxy(m, q_rad) -> float:
    """z2 . (r x (0, 0, -1)), r = J3 axis -> EE origin (mm). + = gravity pushes J3 towards +."""
    f = fk_frames(m, q_rad)
    return float(f[2][:3, 2] @ np.cross(f[6][:3, 3] - f[2][:3, 3], [0.0, 0.0, -1.0]))


def approach_steps(q_now, q_target, overshoot_deg=J3_OVERSHOOT_DEG):
    """Joint targets (rad) to reach q_target with J3 arriving from below: [q_target] when the move
    already raises J3 by at least the overshoot, else [q_target with J3 - overshoot, q_target]."""
    q_now, q_target = np.asarray(q_now, float), np.asarray(q_target, float)
    if q_target[2] - q_now[2] >= math.radians(overshoot_deg) - 1e-9:
        return [q_target]
    below = q_target.copy()
    below[2] -= math.radians(overshoot_deg)
    return [below, q_target]


def view_record(m, q_meas_rad, pose, approach: int) -> dict:
    T = fk(m, q_meas_rad)
    return {"name": pose["name"], "role": pose.get("role", "calib"),
            "q_deg": np.degrees(q_meas_rad).round(4).tolist(),
            "T_base_ee": T.round(4).tolist(),
            "j3_gravity_proxy": round(j3_gravity_proxy(m, q_meas_rad), 2),
            "j3_approach": approach,
            "q_planned_deg": pose["q_deg"],
            "time": datetime.now().isoformat(timespec="seconds"),
            "fk": "config/robot.toml [dh], T_base_ee = DH frame 6 of q_deg"}


def run_model(config, plan: dict):
    """App model with the hardware motor limits, the board box from the plan as the obstacle."""
    m = load_hardware(config).limit_model(load_model(config))
    c = np.asarray(plan["board_centre_mm"], float)
    box = plan.get("box", {})
    along_y, along_x = box.get("size_mm", [297.0, 210.0])
    half = np.maximum([along_x / 2, along_y / 2], [105.0, 148.5])   # box or A4 sheet, as in the plan
    return replace(m, box_min=np.array([c[0] - half[0], c[1] - half[1], 0.0]),
                   box_size=np.array([2 * half[0], 2 * half[1], max(c[2], 5.0)]))


# ---------------------------------------------------------------- running

class Console:
    """Reads lines from stdin in a thread, so the Qt event loop keeps running while waiting."""

    def __init__(self):
        self.lines: queue.SimpleQueue = queue.SimpleQueue()
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for line in sys.stdin:
            self.lines.put(line.strip().lower())
        self.lines.put("q")


class Runner:
    def __init__(self, app, arm, m, console):
        self.app, self.arm, self.m, self.console = app, arm, m, console
        self._done: bool | None = None
        arm.move_finished.connect(self._on_finished)
        if hasattr(arm, "status"):
            arm.status.connect(lambda s: print(f"  [arm] {s}"))
            arm.failed.connect(lambda s: print(f"  [arm] FAILED: {s}"))

    def _on_finished(self, arrived: bool):
        self._done = arrived

    def spin(self, seconds: float):
        t_end = time.monotonic() + seconds
        while time.monotonic() < t_end:
            self.app.processEvents(QtCore.QEventLoop.AllEvents, 20)
            time.sleep(0.01)

    def wait_for(self, cond, timeout_s: float) -> bool:
        t_end = time.monotonic() + timeout_s
        while time.monotonic() < t_end:
            self.app.processEvents(QtCore.QEventLoop.AllEvents, 20)
            if cond():
                return True
            time.sleep(0.01)
        return cond()

    def ask(self, prompt: str) -> str:
        print(prompt, end="", flush=True)
        while True:
            self.app.processEvents(QtCore.QEventLoop.AllEvents, 20)
            try:
                return self.console.lines.get(timeout=0.02)
            except queue.Empty:
                pass

    def move(self, q_target) -> str:
        """One checked move: "arrived", "refused" (checks failed, nothing moved) or "stopped"."""
        self._done = None
        try:
            move = self.arm.move_to(q_target)
        except MoveRefused as exc:
            print(f"  move refused (nothing moved): {exc}")
            return "refused"
        timeout = max(getattr(self.arm, "_T", 0.0), move.duration) + 10.0
        if not self.wait_for(lambda: self._done is not None, timeout):
            print("  no end of move reported: stopping")
            self.arm.stop()
            return "stopped"
        return "arrived" if self._done else "stopped"

    def measure(self, real: bool) -> np.ndarray:
        if real:
            self.arm.teensy.send(CMD_POSITION)     # fresh J1/J2 from the sketch
        self.spin(SETTLE_S)
        samples, t_end = [], time.monotonic() + MEASURE_S
        while time.monotonic() < t_end:
            self.app.processEvents(QtCore.QEventLoop.AllEvents, 20)
            samples.append(self.arm.joints())
            time.sleep(0.05)
        return np.mean(samples, axis=0)


def newest_new_npz(folder: Path, known: set, since: float) -> Path | None:
    new = [p for p in folder.rglob("*.npz") if p.resolve() not in known and p.stat().st_mtime >= since - 1.0]
    return max(new, key=lambda p: p.stat().st_mtime) if new else None


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--teensy-port")
    ap.add_argument("--can-port")
    ap.add_argument("--poses", type=Path, default=ROOT / "config/hand_eye_poses.json")
    ap.add_argument("--config", type=Path, help="robot config (default: config/robot.toml)")
    ap.add_argument("--out", type=Path, default=None, help="session folder (default: data/hand_eye_<time>)")
    ap.add_argument("--start", type=int, default=0, help="first pose index (to continue a run)")
    ap.add_argument("--dry-run", action="store_true", help="simulated arm, no ports, no captures needed")
    a = ap.parse_args(argv)
    if not a.dry_run and not (a.teensy_port and a.can_port):
        ap.error("--teensy-port and --can-port are needed (or --dry-run)")

    plan = json.loads(a.poses.read_text())
    m = run_model(a.config, plan)
    poses = plan["poses"][a.start:]
    out = a.out or ROOT / "data" / f"hand_eye_{datetime.now():%Y%m%d_%H%M%S}"
    out.mkdir(parents=True, exist_ok=True)
    print(f"{len(poses)} poses from {a.poses}, board centre {plan['board_centre_mm']} mm; session folder {out}")

    app = QtCore.QCoreApplication.instance() or QtCore.QCoreApplication(sys.argv)
    console = Console()
    if a.dry_run:
        arm = SimArm(m)
        arm.speed_factor = 10.0           # dry run: 10x faster than the real arm
    else:
        from scanner.robot.real_arm import RealArm
        arm = RealArm(m, load_hardware(a.config))
    r = Runner(app, arm, m, console)

    if not a.dry_run:
        print("Connecting ...")
        arm.connect_ports(a.teensy_port, a.can_port)
        if not r.wait_for(lambda: arm.connected and arm.teensy_version, CONNECT_TIMEOUT_S):
            print("Not connected (or no sketch version): check the ports and power.")
            arm.disconnect_ports()
            return 1
        if r.ask("Arm at the zero pose (straight up)? Enter = enable J3..J6, q = quit: ") == "q":
            arm.disconnect_ports()
            return 0
        arm.prepare()
        if not r.wait_for(lambda: arm.ready and arm._j12_known, ENABLE_TIMEOUT_S):
            print("J3..J6 not enabled / J1-J2 position unknown: stopping.")
            arm.disconnect_ports()
            return 1
        q0 = np.degrees(arm.joints())
        print("enabled, joints now (deg): " + " ".join(f"{v:+.1f}" for v in q0))

    known = {p.resolve() for p in out.rglob("*.npz")}
    written = []
    try:
        for k, pose in enumerate(poses):
            q_t = np.radians(pose["q_deg"])
            ans = r.ask(f"\n[{k + 1}/{len(poses)}] {pose['name']} ({pose.get('role', 'calib')}) "
                        f"q = {np.round(pose['q_deg'], 1).tolist()}\n  Enter = move, s = skip, q = quit: ")
            if ans == "q":
                break
            if ans == "s":
                continue
            steps = approach_steps(arm.joints(), q_t)
            approach = 1
            ok = True
            for i, q in enumerate(steps):
                if len(steps) == 2 and i == 0:
                    print(f"  J3 approach: first to J3 {math.degrees(q[2]):+.1f}, then up to {pose['q_deg'][2]:+.1f}")
                result = r.move(q)
                if result == "refused" and len(steps) == 2 and i == 0:
                    print("  the J3-below pose is not possible: going straight (j3_approach = 0)")
                    approach = 0
                    continue
                if result != "arrived":
                    ok = False
                    break
            if not ok:
                print("  move failed: the arm holds where it stopped.")
                if r.ask("  Enter = next pose, q = quit: ") == "q":
                    break
                continue
            arrived_at = time.time()
            while True:
                q_meas = r.measure(real=not a.dry_run)
                err = np.degrees(q_meas - q_t)
                print("  measured (deg): " + " ".join(f"{v:+.2f}" for v in np.degrees(q_meas))
                      + "   off plan: " + " ".join(f"{v:+.2f}" for v in err))
                rec = view_record(m, q_meas, pose, approach)
                npz_target = out / f"{pose['name']}.npz"
                if a.dry_run:
                    break
                ans = r.ask(f"  Holding. Capture now (save into {out}), then Enter (r = re-measure, s = skip): ")
                if ans == "r":
                    continue
                if ans == "s":
                    rec = None
                    break
                npz = newest_new_npz(out, known, arrived_at)
                while npz is None:
                    ans = r.ask("  No new .npz in the session folder. Enter = look again, c = write the JSON anyway: ")
                    if ans == "c":
                        break
                    npz = newest_new_npz(out, known, arrived_at)
                if npz is not None and npz.resolve() != npz_target.resolve():
                    shutil.move(str(npz), npz_target)
                    print(f"  {npz.relative_to(out)} -> {npz_target.name}")
                known.add(npz_target.resolve())
                break
            if rec is not None:
                (out / f"{pose['name']}.json").write_text(json.dumps(rec, indent=1))
                written.append(pose["name"])
                print(f"  wrote {pose['name']}.json (j3_gravity_proxy {rec['j3_gravity_proxy']:+.0f} mm, "
                      f"j3_approach {rec['j3_approach']:+d})")
    except KeyboardInterrupt:
        print("\nCtrl+C: stopping (motors hold)")
    finally:
        arm.stop()
        print(f"\n{len(written)} views written to {out}: {', '.join(written)}")
        if not a.dry_run:
            r.ask("J3..J6 still hold the arm. SUPPORT THE FOREARM, then Enter to disable them and disconnect: ")
            arm.release()
            r.spin(0.5)
            arm.disconnect_ports()
    return 0


if __name__ == "__main__":
    sys.exit(main())
