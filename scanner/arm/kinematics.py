"""Forward and inverse kinematics of the 6-DOF arm (standard DH, spherical wrist).

FK matches the teammate's CRS_FK.m (checked in tests/test_arm_kinematics.py against
MATLAB output). IK is closed form: wrist centre -> J1 (two branches), J2/J3 (elbow up
and down), then J4..J6 from the remaining rotation (two wrist branches): up to 8 solutions.
"""

from __future__ import annotations

import itertools
import math

import numpy as np

from .model import ArmModel

TOL_MM = 1e-6


def wrap(q):
    return (np.asarray(q) + np.pi) % (2 * np.pi) - np.pi


def dh_matrix(a: float, alpha: float, d: float, theta: float) -> np.ndarray:
    ct, st, ca, sa = math.cos(theta), math.sin(theta), math.cos(alpha), math.sin(alpha)
    return np.array([[ct, -st * ca, st * sa, a * ct],
                     [st, ct * ca, -ct * sa, a * st],
                     [0.0, sa, ca, d],
                     [0.0, 0.0, 0.0, 1.0]])


def fk_frames(m: ArmModel, q) -> list[np.ndarray]:
    """Base frame and frames 1..6 in the base frame: 7 matrices (mm)."""
    frames = [np.eye(4)]
    H = np.eye(4)
    for i in range(6):
        H = H @ dh_matrix(m.a[i], m.alpha[i], m.d[i], q[i] + m.theta_offset[i])
        frames.append(H)
    return frames


def fk(m: ArmModel, q) -> np.ndarray:
    """T_base_flange (frame 6), 4x4, mm."""
    return fk_frames(m, q)[-1]


def camera_pose(m: ArmModel, q) -> np.ndarray:
    """T_base_cam = T_base_flange @ T_flange_cam."""
    return fk(m, q) @ m.T_flange_cam


def within_limits(m: ArmModel, q, margin: float = 1e-9) -> bool:
    q = np.asarray(q)
    return bool(np.all(q >= m.q_min - margin) and np.all(q <= m.q_max + margin))


def limit_violations(m: ArmModel, q) -> list[str]:
    out = []
    for i, name in enumerate(m.names):
        if q[i] < m.q_min[i] - 1e-9 or q[i] > m.q_max[i] + 1e-9:
            out.append(f"{name} {math.degrees(q[i]):+.1f} deg outside "
                       f"[{math.degrees(m.q_min[i]):.0f}, {math.degrees(m.q_max[i]):.0f}]")
    return out


def ik(m: ArmModel, T_flange) -> list[np.ndarray]:
    """All joint solutions (rad, wrapped to +-pi) reaching flange pose ``T_flange``.

    Not filtered by joint limits. Assumes the model's structure (a3 = d2 = d3 = d5 = 0,
    spherical wrist), which the config's DH has.
    """
    p, R = T_flange[:3, 3], T_flange[:3, :3]
    a1, a2, d1, d4, d6 = m.a[0], m.a[1], m.d[0], m.d[3], m.d[5]
    pw = p - d6 * R[:, 2]                    # wrist centre
    sols: list[np.ndarray] = []
    for branch in (1, -1):
        q1 = math.atan2(pw[1], pw[0]) + (0.0 if branch > 0 else math.pi)
        r = branch * math.hypot(pw[0], pw[1]) - a1
        z = pw[2] - d1
        c = (r * r + z * z - a2 * a2 - d4 * d4) / (2 * a2 * d4)
        if abs(c) > 1 + 1e-12:
            continue
        c = max(-1.0, min(1.0, c))
        for bend in {math.acos(c), -math.acos(c)}:
            th = math.atan2(z, r) - math.atan2(d4 * math.sin(bend), a2 + d4 * math.cos(bend))
            for q2, q3 in itertools.product((math.pi / 2 - th, th - math.pi / 2), (bend, -bend)):
                q = np.array([q1, q2, q3, 0.0, 0.0, 0.0])
                if np.linalg.norm(fk_frames(m, q)[4][:3, 3] - pw) > 1e-6 * max(1.0, a2):
                    continue
                R36 = fk_frames(m, q)[3][:3, :3].T @ R
                c5 = max(-1.0, min(1.0, R36[2, 2]))
                for q5 in {math.acos(c5), -math.acos(c5)}:
                    for s4, s6 in itertools.product((1, -1), (1, -1)):
                        q4 = math.atan2(s4 * R36[1, 2], s4 * R36[0, 2])
                        q6 = math.atan2(s6 * R36[2, 1], -s6 * R36[2, 0])
                        cand = wrap([q1, q2, q3, q4, q5, q6])
                        if not np.allclose(fk(m, cand), T_flange, atol=1e-6):
                            continue
                        if not any(np.allclose(wrap(cand - s), 0, atol=1e-7) for s in sols):
                            sols.append(cand)
    return sols


def look_at_camera(m: ArmModel, cam_pos, target, roll: float) -> np.ndarray:
    """T_base_cam with the camera at ``cam_pos`` looking at ``target``; ``roll`` (rad)
    turns it about its view axis (0 = image "up" as close to world +z as possible)."""
    z = np.asarray(target, float) - np.asarray(cam_pos, float)
    z /= np.linalg.norm(z)
    ref = np.array([0.0, 0.0, 1.0]) if abs(z[2]) < 0.99 else np.array([1.0, 0.0, 0.0])
    up = ref - np.dot(ref, z) * z
    up /= np.linalg.norm(up)
    y0 = -up
    x0 = np.cross(y0, z)
    c, s = math.cos(roll), math.sin(roll)
    x, y = c * x0 + s * y0, -s * x0 + c * y0
    T = np.eye(4)
    T[:3, :3] = np.column_stack([x, y, z])
    T[:3, 3] = cam_pos
    return T


def ik_look_at(m: ArmModel, cam_pos, target, q_ref=None, roll_step_deg: float = 5.0,
               only_within_limits: bool = True) -> list[np.ndarray]:
    """Solutions putting the camera at ``cam_pos`` looking at ``target``, with the roll
    about the view axis free (scanned in ``roll_step_deg`` steps). Sorted by joint
    distance from ``q_ref`` (default: zero pose); near-duplicates removed."""
    q_ref = np.zeros(6) if q_ref is None else np.asarray(q_ref, float)
    T_cam_flange = np.linalg.inv(m.T_flange_cam)
    found: list[np.ndarray] = []
    for roll in np.radians(np.arange(0.0, 360.0, roll_step_deg)):
        T_flange = look_at_camera(m, cam_pos, target, roll) @ T_cam_flange
        for q in ik(m, T_flange):
            if only_within_limits and not within_limits(m, q):
                continue
            found.append(q)
    weights = np.array([1.0, 1.0, 1.0, 0.5, 0.5, 0.25])   # prefer moving the wrist over the arm
    found.sort(key=lambda q: float(np.sum(weights * np.abs(wrap(q - q_ref)))))
    unique: list[np.ndarray] = []
    for q in found:
        if not any(np.max(np.abs(wrap(q - u))) < math.radians(10) for u in unique):
            unique.append(q)
    return unique


def sphere_point(m: ArmModel, elevation_deg: float, azimuth_deg: float) -> np.ndarray:
    """Point on the scan sphere. Azimuth 180 = the side facing the robot (towards -x)."""
    e, a = math.radians(elevation_deg), math.radians(azimuth_deg)
    return m.scan_center + m.scan_radius * np.array([math.cos(e) * math.cos(a),
                                                     math.cos(e) * math.sin(a), math.sin(e)])
