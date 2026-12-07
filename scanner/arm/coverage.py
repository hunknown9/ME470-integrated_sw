"""Which faces of the object box the camera can see from the reachable scan-sphere views.

Used by Scan Path to colour the object by how many views see each patch. The object is
the ``[scene]`` box; its five outer faces (not the bottom, which sits on the table) are
cut into square patches. A patch counts as seen from a view when it is inside the
camera's field of view, faces the camera, and the angle between its normal and the line
to the camera is at most ``max_incidence_deg`` (90 = facing the camera at all). The box is convex, so a patch that faces
the camera is not hidden by another part of the box. Occlusion by the arm is not checked.
"""

from __future__ import annotations

import math

import numpy as np

from .model import ArmModel

# Faces of the box: name, outward normal. "front" faces the robot (-x), "back" is the far side.
FACES = [("front (robot side)", (-1, 0, 0)), ("back (far side)", (1, 0, 0)),
         ("left (+y)", (0, 1, 0)), ("right (-y)", (0, -1, 0)), ("top", (0, 0, 1))]

def face_patches(m: ArmModel, patch_mm: float = 20.0):
    """Patch centres and normals for each face: list of (name, points (n, 3), normal)."""
    lo, size = m.box_min, m.box_size
    hi = lo + size
    out = []
    for name, nrm in FACES:
        n = np.array(nrm, float)
        k = int(np.argmax(np.abs(n)))                 # axis the face is perpendicular to
        u, v = [i for i in range(3) if i != k]
        nu, nv = max(1, round(size[u] / patch_mm)), max(1, round(size[v] / patch_mm))
        gu = lo[u] + (np.arange(nu) + 0.5) * size[u] / nu
        gv = lo[v] + (np.arange(nv) + 0.5) * size[v] / nv
        U, V = np.meshgrid(gu, gv, indexing="ij")
        pts = np.zeros((U.size, 3))
        pts[:, u], pts[:, v] = U.ravel(), V.ravel()
        pts[:, k] = hi[k] if n[k] > 0 else lo[k]
        out.append((name, pts, n))
    return out

def patch_quads(m: ArmModel, patch_mm: float = 20.0, shrink: float = 0.9, lift_mm: float = 0.5):
    """Corner points (n, 4, 3) of every patch, in the order of ``face_patches`` (faces
    concatenated), shrunk a little and lifted off the face for drawing."""
    quads = []
    for _, pts, n in face_patches(m, patch_mm):
        k = int(np.argmax(np.abs(n)))
        u, v = [i for i in range(3) if i != k]
        nu, nv = max(1, round(m.box_size[u] / patch_mm)), max(1, round(m.box_size[v] / patch_mm))
        du, dv = np.zeros(3), np.zeros(3)
        du[u], dv[v] = shrink * m.box_size[u] / nu / 2, shrink * m.box_size[v] / nv / 2
        c = pts + lift_mm * n
        quads.append(np.stack([c - du - dv, c + du - dv, c + du + dv, c - du + dv], axis=1))
    return np.concatenate(quads)

def seen_counts(m: ArmModel, camera_poses, patch_mm: float | None = None,
                max_incidence_deg: float | None = None) -> dict[str, np.ndarray]:
    """For each face, how many of ``camera_poses`` (4x4 T_base_cam) see each patch clearly."""
    patch_mm = m.patch_mm if patch_mm is None else patch_mm
    max_inc = m.max_incidence_deg if max_incidence_deg is None else max_incidence_deg
    out = {}
    for name, pts, n in face_patches(m, patch_mm):
        cnt = np.zeros(len(pts), int)
        for T in camera_poses:
            cnt += seen_from(m, T, pts, n, max_inc)
        out[name] = cnt
    return out

def best_view_cos(m: ArmModel, camera_poses, patch_mm: float | None = None,
                  max_incidence_deg: float | None = None) -> dict[str, np.ndarray]:
    """For each face, per patch the cosine of the steepest view among ``camera_poses``
    that scans it (1 = head-on), 0 where no view scans it."""
    patch_mm = m.patch_mm if patch_mm is None else patch_mm
    max_inc = m.max_incidence_deg if max_incidence_deg is None else max_incidence_deg
    out = {}
    for name, pts, n in face_patches(m, patch_mm):
        best = np.zeros(len(pts))
        for T in camera_poses:
            c = view_cos(m, T, pts, n)
            ok = seen_from(m, T, pts, n, max_inc)
            best = np.where(ok, np.maximum(best, c), best)
        out[name] = best
    return out

def view_cos(m: ArmModel, T_base_cam: np.ndarray, pts: np.ndarray, normal: np.ndarray) -> np.ndarray:
    """Cosine of the angle between each patch normal and the line to the camera."""
    to_cam = T_base_cam[:3, 3] - pts
    return (to_cam @ normal) / np.linalg.norm(to_cam, axis=1)

def seen_from(m: ArmModel, T_base_cam: np.ndarray, pts: np.ndarray, normal: np.ndarray,
              max_incidence_deg: float) -> np.ndarray:
    """Boolean per patch: seen clearly from this camera pose."""
    R, t = T_base_cam[:3, :3], T_base_cam[:3, 3]
    pc = (pts - t) @ R                                # into the camera frame
    z = pc[:, 2]
    hx, hy = (math.tan(math.radians(f / 2)) for f in m.fov_deg)
    with np.errstate(divide="ignore", invalid="ignore"):
        in_fov = (z > 0) & (np.abs(pc[:, 0] / z) <= hx) & (np.abs(pc[:, 1] / z) <= hy)
    cos_inc = view_cos(m, T_base_cam, pts, normal)
    limit = max(math.cos(math.radians(max_incidence_deg)), 1e-6)    # 90 deg: must face the camera
    return in_fov & (cos_inc >= limit)
