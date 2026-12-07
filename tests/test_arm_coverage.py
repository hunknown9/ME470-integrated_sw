"""Face-coverage math used by the Scan Path colouring (no hardware)."""

import numpy as np

from scanner.arm import load_model
from scanner.arm.coverage import face_patches, seen_from
from scanner.arm.kinematics import look_at_camera

from pathlib import Path as _Path  # noqa: E402

SIM_CONFIG = _Path(__file__).parent / "data" / "robot_sim_test.toml"


def test_patches_lie_on_the_box_faces():
    m = load_model(SIM_CONFIG)
    faces = face_patches(m, 20.0)
    assert len(faces) == 5
    for _, pts, n in faces:
        k = int(np.argmax(np.abs(n)))
        side = (m.box_min + m.box_size)[k] if n[k] > 0 else m.box_min[k]
        assert np.allclose(pts[:, k], side)


def test_a_camera_facing_the_front_sees_only_the_front_face():
    m = load_model(SIM_CONFIG)
    c = m.scan_center
    T = look_at_camera(m, c - np.array([2000.0, 0, 0]), c, 0.0)   # far enough for the whole face
    cov = {name: seen_from(m, T, pts, n, 60.0).mean() for name, pts, n in face_patches(m, 20.0)}
    assert cov["front (robot side)"] == 1.0
    assert all(v == 0.0 for k, v in cov.items() if k != "front (robot side)")


def test_grazing_views_and_views_outside_the_fov_do_not_count():
    m = load_model(SIM_CONFIG)
    _, pts, n = face_patches(m, 20.0)[4]                             # top
    c = m.scan_center
    low = look_at_camera(m, c + np.array([-600.0, 0, 50]), c, 0.0)   # about 85 deg from the normal
    assert not seen_from(m, low, pts, n, 60.0).any()
    away = look_at_camera(m, c + np.array([0, 0, 500.0]), c + np.array([0, 0, 1000.0]), 0.0)
    assert not seen_from(m, away, pts, n, 60.0).any()
