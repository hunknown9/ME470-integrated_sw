"""Plan the robot poses for the checkerboard hand-eye calibration (math only, moves nothing).

Board: OpenCV 10 x 7 squares (9 x 6 inner corners), ~23.6 mm squares (236 x 166.5 mm, user 2026-12-05), flat on the table, long side
along the base y axis, centre at --board-x / --board-y, lying on a box (--box-height, --box-size,
centred under the board) on the table: board top = box height + --board-thickness (table = 0).
The box and the A4 sheet are one obstacle in the clearance checks.
Camera 0.6-0.7 m from the board centre (ME470-point-cloud-processing docs/hand_eye_calibration.md),
looking at it, tilted 0-30 deg from the board normal towards different sides and turned about its
viewing axis. Every pose is checked with the app's model (config/robot.toml): joint limits (J3/J5
kept 2 deg inside +-95 so the plan holds with the J5 motor limit back at 158.44; J4/J6 inside
+-170), table and board
clearance, the whole checker area inside 90 % of the 31 x 24 deg view, and the joint-space path
from the previous pose.

    .venv/bin/python tools/hand_eye_plan.py [--board-x 700] [--box-height 0] [--box-size 297 210]
             [--board-thickness 2.1] [--out config/hand_eye_poses.json]

Output: the table below and a JSON file (poses in visiting order; "role": "calib" or "check")
that tools/hand_eye_run.py reads. "backlash": extra poses with gravity pushing J3 towards - (the main
poses all push it towards +), so the calibration can show the J3 belt backlash.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from scanner.arm import camera_pose, load_model, pose_problems  # noqa: E402
from scanner.arm.kinematics import fk, fk_frames, ik, wrap  # noqa: E402
from scanner.robot.hardware import load_hardware  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
CHECKER_MM = (236.0, 166.5)          # 10 x 7 squares, measured by the user 2026-12-05: the area that must be in view
VIEW_MARGIN = 0.9                    # corners within 90 % of the half field of view
JOINT_MARGIN_DEG = 2.0               # J3 / J5 kept this far inside their limits
WRIST_TURN_MAX_DEG = 170.0           # J4 / J6 kept inside +-170 (cables; no 360 deg swings at +-180)
WEIGHTS = np.array([1.0, 1.0, 1.0, 0.5, 0.5, 0.25])   # J1/J2 slow steppers count more


def board_corners(c):
    hx, hy = CHECKER_MM[1] / 2, CHECKER_MM[0] / 2      # short side along x, long side along y
    return [c + np.array([sx * hx, sy * hy, 0.0]) for sx in (-1, 1) for sy in (-1, 1)]


def in_view(T_cam, corners, tan_x, tan_y) -> bool:
    """Every corner inside the view, with the image either way round: the camera is mounted
    turned 90 deg about its viewing axis (user, 2026-12-05; which way not known yet), so the
    plan must not depend on the image orientation."""
    R, p = T_cam[:3, :3], T_cam[:3, 3]
    for k in corners:
        v = R.T @ (k - p)
        half = VIEW_MARGIN * min(tan_x, tan_y) * v[2]
        if v[2] <= 0 or abs(v[0]) > half or abs(v[1]) > half:
            return False
    return True


def look_at(p, c, roll_rad):
    z = (c - p) / np.linalg.norm(c - p)
    ref = np.array([1.0, 0, 0]) if abs(z[2]) > 0.99 else np.array([0, 0, 1.0])
    up = ref - (ref @ z) * z
    up /= np.linalg.norm(up)
    y0 = -up
    x0 = np.cross(y0, z)
    cr, sr = math.cos(roll_rad), math.sin(roll_rad)
    T = np.eye(4)
    T[:3, :3] = np.column_stack([cr * x0 + sr * y0, -sr * x0 + cr * y0, z])
    T[:3, 3] = p
    return T


def rot_deg(Ra, Rb) -> float:
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(Ra.T @ Rb) - 1) / 2))))


def j3_gravity_proxy(m, q) -> float:
    """z2 . (r x (0, 0, -1)), r = J3 axis -> EE origin (mm): + = gravity pushes J3 towards +
    (same as tools/hand_eye_run.py and ME470-point-cloud-processing hand_eye_checkerboard.py)."""
    f = fk_frames(m, q)
    return float(f[2][:3, 2] @ np.cross(f[6][:3, 3] - f[2][:3, 3], [0.0, 0.0, -1.0]))


def axis_spread(Rs) -> np.ndarray:
    """Eigenvalues of the scatter of the relative rotation axes: all three clearly above 0 =
    rotations about non-parallel axes (what hand-eye needs)."""
    axes = []
    for i in range(len(Rs)):
        for j in range(i + 1, len(Rs)):
            Rr = Rs[i].T @ Rs[j]
            if rot_deg(Rs[i], Rs[j]) > 5:
                w = np.array([Rr[2, 1] - Rr[1, 2], Rr[0, 2] - Rr[2, 0], Rr[1, 0] - Rr[0, 1]])
                axes.append(w / np.linalg.norm(w))
    A = np.array(axes)
    return np.linalg.eigvalsh(A.T @ A / len(A))


def path_problems(scene, qa, qb, step_deg=1.0) -> list[str]:
    n = max(2, int(np.max(np.degrees(np.abs(qb - qa))) / step_deg) + 1)
    seen: list[str] = []
    for s in np.linspace(0, 1, n):
        for p in pose_problems(scene, qa + s * (qb - qa)):
            if p not in seen:
                seen.append(p)
    return seen


def plan(board, obstacle_xy=(297.0, 210.0), config=None, n_calib=12, n_check=4, n_backlash=2, min_proxy_mm=50.0,
         dists=(660, 680, 700), tilts=(0, 10, 15, 20, 25, 30)):
    m = load_hardware(config).limit_model(load_model(config))
    q_min, q_max = m.q_min.copy(), m.q_max.copy()
    for j in (2, 4):
        q_min[j] = max(q_min[j], math.radians(-95 + JOINT_MARGIN_DEG))
        q_max[j] = min(q_max[j], math.radians(95 - JOINT_MARGIN_DEG))
    for j in (3, 5):
        q_min[j] = max(q_min[j], math.radians(-WRIST_TURN_MAX_DEG))
        q_max[j] = min(q_max[j], math.radians(WRIST_TURN_MAX_DEG))
    m = replace(m, q_min=q_min, q_max=q_max)
    corners = board_corners(board)
    # obstacle: box + A4 sheet (long side along y), whichever is larger, from the table to the board top
    half = np.maximum(np.array(obstacle_xy[::-1]) / 2, [105.0, 148.5])   # (x, y) half sizes
    scene = replace(m, box_min=np.array([board[0] - half[0], board[1] - half[1], 0.0]),
                    box_size=np.array([2 * half[0], 2 * half[1], max(board[2], 5.0)]))
    tan_x, tan_y = (math.tan(math.radians(f / 2)) for f in m.fov_deg)
    T_cf = np.linalg.inv(m.T_flange_cam)

    cands = []
    for dist in dists:
        for tilt in tilts:
            for az in (range(0, 360, 15) if tilt else [0]):
                t, a = math.radians(tilt), math.radians(az)
                p = board + dist * np.array([math.sin(t) * math.cos(a), math.sin(t) * math.sin(a), math.cos(t)])
                for roll in range(-180, 180, 15):
                    T_cam = look_at(p, board, math.radians(roll))
                    if not in_view(T_cam, corners, tan_x, tan_y):
                        continue
                    sols = [q for q in ik(m, T_cam @ T_cf)
                            if np.all(q >= m.q_min - 1e-9) and np.all(q <= m.q_max + 1e-9)
                            and not pose_problems(scene, q)]
                    if sols:
                        q = min(sols, key=lambda q: float(np.sum(WEIGHTS * np.abs(q))))
                        cands.append(dict(q=q, T_cam=T_cam, dist=dist, tilt=tilt, az=az, roll=roll,
                                          proxy=j3_gravity_proxy(m, q)))
    if not cands:
        raise SystemExit("no reachable pose for this board position")
    # J3 belt backlash: the main poses all have gravity pushing J3 clearly towards + (one backlash
    # side, fitted with one J3 offset); n_backlash extra poses on the - side show the backlash
    neg = ([d for d in cands if d["proxy"] <= -2 * min_proxy_mm]          # clearly on the - side if possible
           or [d for d in cands if d["proxy"] <= -min_proxy_mm])
    cands = [d for d in cands if d["proxy"] >= min_proxy_mm]

    # most diverse set: start from the straight-down view, add the pose farthest (in rotation)
    # from all chosen ones
    cands.sort(key=lambda d: (d["tilt"], abs(d["roll"])))
    chosen = [cands[0]]
    while len(chosen) < n_calib + n_check:
        best = max(cands, key=lambda d: min(rot_deg(d["T_cam"][:3, :3], k["T_cam"][:3, :3]) for k in chosen))
        if min(rot_deg(best["T_cam"][:3, :3], k["T_cam"][:3, :3]) for k in chosen) < 5:
            break
        chosen.append(best)
    for k, d in enumerate(chosen):
        d["role"] = "calib" if k < n_calib else "check"
    for _ in range(n_backlash):
        if not neg:
            break
        best = max(neg, key=lambda d: min(rot_deg(d["T_cam"][:3, :3], k["T_cam"][:3, :3]) for k in chosen))
        best["role"] = "backlash"
        chosen.append(best)
        neg.remove(best)

    # visiting order: nearest next pose in weighted joint space, from home; skip a pose whose
    # straight joint path is not clear from the previous one (tried again later)
    order, q_prev, left = [], np.zeros(6), list(chosen)
    while left:
        left.sort(key=lambda d: float(np.sum(WEIGHTS * np.abs(d["q"] - q_prev))))   # joints move unwrapped
        nxt = next((d for d in left if not path_problems(scene, q_prev, d["q"])), None)
        if nxt is None:
            raise SystemExit("no clear joint path to the remaining poses: " + str([d["az"] for d in left]))
        nxt["path_ok"] = True
        order.append(nxt)
        left.remove(nxt)
        q_prev = nxt["q"]
    home_ok = not path_problems(scene, q_prev, np.zeros(6))
    return m, scene, order, home_ok


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--board-x", type=float, default=700.0)
    ap.add_argument("--board-y", type=float, default=0.0)
    ap.add_argument("--box-height", type=float, default=0.0,
                    help="box under the board (mm); 0 = board on the table (user 2026-12-05: objects are scanned on the table too)")
    ap.add_argument("--box-size", type=float, nargs=2, default=[297.0, 210.0], metavar=("ALONG_Y", "ALONG_X"),
                    help="box (or, without a box, board) footprint (mm): side along the board's long side, then the other; at least A4 is used. The user's box (not used): 312.5 x 270, not quite rectangular -> 342.5 342.5")
    ap.add_argument("--board-thickness", type=float, default=2.1, help="board + backing (mm): 2 mm box board + paper (user 2026-12-05)")
    ap.add_argument("--config", type=Path, help="robot config (default: config/robot.toml)")
    ap.add_argument("--out", type=Path, default=ROOT / "config/hand_eye_poses.json")
    a = ap.parse_args(argv)
    board = np.array([a.board_x, a.board_y, a.box_height + a.board_thickness])
    m, scene, order, home_ok = plan(board, tuple(a.box_size), a.config)

    print(f"Board centre (base frame, mm): {board.tolist()}, flat, long side along y; obstacle "
          f"{np.round(scene.box_size).astype(int).tolist()} mm (x, y, z) from the table")
    print(" #  role   q_deg (J1..J6)                               dist  tilt  az  roll  T_base_ee position (mm)")
    poses = []
    for k, d in enumerate(order):
        T_ee = fk(m, d["q"])
        T_cam = camera_pose(m, d["q"])
        dist = float(np.linalg.norm(board - T_cam[:3, 3]))
        tilt = math.degrees(math.acos(-T_cam[2, 2]))
        q = np.degrees(d["q"])
        print(f"{k + 1:2d}  {d['role']:8s}  {np.array2string(q, precision=1, floatmode='fixed', suppress_small=True):44s} "
              f"{dist:4.0f}  {tilt:4.1f} {d['az']:4d} {d['roll']:5d}  {np.round(T_ee[:3, 3]).astype(int).tolist()}  proxy {d['proxy']:+.0f}")
        poses.append({"name": f"view_{k:03d}", "role": d["role"], "q_deg": q.round(4).tolist(),
                      "T_base_ee": T_ee.round(4).tolist(), "camera_board_mm": round(dist, 1),
                      "tilt_deg": round(tilt, 1), "roll_deg": d["roll"],
                      "j3_gravity_proxy_mm": round(d["proxy"], 1)})
    Rs = [camera_pose(m, d["q"])[:3, :3] for d in order if d["role"] == "calib"]
    ev = axis_spread(Rs)
    pair = min(rot_deg(Rs[i], Rs[j]) for i in range(len(Rs)) for j in range(i + 1, len(Rs)))
    qa = np.degrees(np.array([d["q"] for d in order]))
    print(f"\ncalib poses: rotation axis spread {np.round(ev, 2).tolist()} (all three > 0 = several axes), "
          f"closest pair {pair:.0f} deg apart")
    print("joint ranges used: " + ", ".join(f"J{i + 1} {qa[:, i].min():.0f}..{qa[:, i].max():.0f}" for i in range(6)))
    print(f"every move checked (limits, table, board); back home clear: {home_ok}")
    a.out.write_text(json.dumps({"board_centre_mm": board.tolist(), "board": "10x7 squares, flat, long side along base y",
                                 "box": {"height_mm": a.box_height, "size_mm": a.box_size, "board_thickness_mm": a.board_thickness},
                                 "fk": "config/robot.toml [dh] + [camera] (T_base_ee = DH frame 6)",
                                 "poses": poses}, indent=1))
    print(f"wrote {a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
