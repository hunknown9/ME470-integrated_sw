"""Make a MATLAB pose set safe for this app: the app's checks, which the MATLAB does not know.

The poses come from the teammate's MATLAB (``pose_generation/matlab/MultiPose_CSV.m``, copied
from github.com/alannaping/ME470). Its only table check is the camera position >= 20 mm
(``z_min`` in Sphere_MultiPose.m). The app also checks every link from J2 to the camera, the
object box, and every move (zero -> view 1 -> ... -> zero), with 30 mm clearance
(``[safety]`` in config/robot.toml). ``make_safe`` fixes what fails:

* a view that fails is raised 1 deg at a time on its scan sphere (same azimuth), solved with
  the app's closed-form IK (camera on the sphere looking at its centre, roll free, upper arm,
  closest to the MATLAB pose);
* a size whose visit order has a refused move gets the safe order with the least joint
  travel (start and end at the zero pose).

``tools/check_poses.py`` runs it on a MATLAB CSV and writes the set into config/.
"""

from __future__ import annotations

import itertools
import math

import numpy as np

from .kinematics import camera_pose, fk_frames, ik, look_at_camera
from .model import ArmModel
from .safety import move_problems, pose_problems
from .trajectory import plan_move


def _upper_arm(m: ArmModel, q) -> bool:
    f = fk_frames(m, q)
    return f[2][2, 3] - f[1][2, 3] >= 0.0          # IK.m: elbow height >= 0


def _solutions(m: ArmModel, cam_pos, target, roll: float) -> list[np.ndarray]:
    T_flange = look_at_camera(m, cam_pos, target, roll) @ np.linalg.inv(m.T_flange_cam)
    return [q for q in ik(m, T_flange)
            if np.all(q >= m.q_min - 1e-9) and np.all(q <= m.q_max + 1e-9) and _upper_arm(m, q)]


def look_at_ik(m: ArmModel, cam_pos, target, q_ref, roll_step_deg: float = 4.0) -> np.ndarray | None:
    """Joints with the camera at ``cam_pos`` looking at ``target`` (roll free), upper arm,
    within the limits, closest to ``q_ref`` (sum of squares). None if unreachable."""
    q_ref = np.asarray(q_ref, float)

    def cost(q):
        return float(np.sum((q - q_ref) ** 2))

    best = None                                     # (cost, roll, q)
    for roll in np.radians(np.arange(0.0, 360.0, roll_step_deg)):
        for q in _solutions(m, cam_pos, target, roll):
            if best is None or cost(q) < best[0]:
                best = (cost(q), roll, q)
    if best is None:
        return None
    near, step = best[2], math.radians(roll_step_deg)

    def f(roll):                                    # cost along the branch of the grid best
        sols = _solutions(m, cam_pos, target, roll)
        if not sols:
            return math.inf, None
        q = min(sols, key=lambda s: float(np.max(np.abs(s - near))))
        if np.max(np.abs(q - near)) > 2 * step + math.radians(5):
            return math.inf, None
        return cost(q), q

    # Golden-section search on the roll within one grid step of the best grid point.
    lo, hi, g = best[1] - step, best[1] + step, (math.sqrt(5) - 1) / 2
    x1, x2 = hi - g * (hi - lo), lo + g * (hi - lo)
    f1, f2 = f(x1), f(x2)
    for _ in range(30):
        if f1[0] <= f2[0]:
            hi, x2, f2 = x2, x1, f1
            x1 = hi - g * (hi - lo)
            f1 = f(x1)
        else:
            lo, x1, f1 = x1, x2, f2
            x2 = lo + g * (hi - lo)
            f2 = f(x2)
    c, q = min((f1, f2), key=lambda t: t[0])
    return q if q is not None and c < best[0] else best[2]


def sphere_direction(el_deg: float, az_deg: float) -> np.ndarray:
    """As Sphere_MultiPose.m: unit direction from the sphere centre; az 0 = towards the robot (-x)."""
    el, az = math.radians(el_deg), math.radians(az_deg)
    return np.array([-math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])


# ---- app checks ---------------------------------------------------------------------------

def _offsets(j2_offsets_deg) -> list[np.ndarray]:
    return [np.radians([0.0, o, 0.0, 0.0, 0.0, 0.0]) for o in (0.0, *j2_offsets_deg)]


def make_safe(scene: ArmModel, poses: list[np.ndarray], j2_offsets_deg=(),
              max_raise_deg: int = 10) -> tuple[list[np.ndarray], list[str]]:
    """Poses that pass the app's pose and move checks, also with J2 shifted by each of
    ``j2_offsets_deg`` (the *_j2m2p5 sets). Returns (poses, notes on what changed)."""
    offs = _offsets(j2_offsets_deg)
    c, r = scene.scan_center, scene.scan_radius
    poses = [q.copy() for q in poses]
    notes: list[str] = []

    def pose_ok(q):
        return all(not pose_problems(scene, q + o) for o in offs)

    for i, q in enumerate(poses):
        if pose_ok(q):
            continue
        d = (camera_pose(scene, q)[:3, 3] - c) / r
        el = math.degrees(math.asin(np.clip(d[2], -1, 1)))
        az = math.degrees(math.atan2(d[1], -d[0]))
        for k in range(1, max_raise_deg + 1):
            q2 = look_at_ik(scene, c + r * sphere_direction(el + k, az), c, q)
            if q2 is not None and pose_ok(q2):
                poses[i] = q2
                notes.append(f"view {i + 1} raised {k} deg (elevation {el:.1f} -> {el + k:.1f})")
                break
        else:
            raise ValueError(f"view {i + 1}: no safe pose within {max_raise_deg} deg above it")

    zero = np.zeros(6)

    def move_ok(a, b):
        return all(not move_problems(scene, plan_move(a + o, b + o, scene.v_max, scene.a_max))
                   for o in offs)

    seq = [zero, *poses, zero]
    if all(move_ok(a, b) for a, b in zip(seq, seq[1:])):
        return poses, notes
    cache: dict[tuple[int, int], bool] = {}

    def ok(i, j):                      # -1 = zero pose
        key = (min(i, j), max(i, j))
        if key not in cache:
            cache[key] = move_ok(zero if i < 0 else poses[i], zero if j < 0 else poses[j])
        return cache[key]

    def travel(i, j):
        return float(np.max(np.abs((zero if i < 0 else poses[i]) - (zero if j < 0 else poses[j]))))

    best = None
    for perm in itertools.permutations(range(len(poses))):
        idx = [-1, *perm, -1]
        if all(ok(a, b) for a, b in zip(idx, idx[1:])):
            cost = sum(travel(a, b) for a, b in zip(idx, idx[1:]))
            if best is None or cost < best[0]:
                best = (cost, perm)
    if best is None:
        raise ValueError("no visit order without a refused move")
    notes.append("reordered (old view numbers): " + ", ".join(str(i + 1) for i in best[1]))
    return [poses[i] for i in best[1]], notes


def write_csv(path, poses: dict[float, list[np.ndarray]], j2_offset_deg: float = 0.0) -> None:
    """Poses (rad) per size, J2 shifted by ``j2_offset_deg``, in the MultiPose_CSV.m layout: per size six rows ``size, joint, q (deg) per view``."""
    lines = ["size_in,pose,q1_deg,q2_deg,q3_deg,q4_deg,q5_deg,q6_deg"]
    for size in sorted(poses):
        Q = np.degrees(np.array(poses[size]))                    # views x 6
        Q[:, 1] += j2_offset_deg
        for j in range(6):
            lines.append(",".join([f"{size:g}", str(j + 1)] + [repr(float(v)) for v in Q[:, j]]))
    with open(path, "w", newline="") as f:
        f.write("\n".join(lines) + "\n")
