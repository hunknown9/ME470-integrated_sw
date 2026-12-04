"""Face-coverage math for the object-placement study (no hardware)."""

import numpy as np

from scanner.arm import load_model
from scanner.arm.coverage import View, face_coverage, face_patches, object_at, seen_from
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
    cov = face_coverage(m, [View(0, 180, np.zeros(6), T)], 20.0, 60.0)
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


def test_object_at_moves_box_and_sphere_together():
    m = load_model(SIM_CONFIG)
    m2 = object_at(m, 700.0, 640.0)
    assert m2.scan_center[0] == 700.0 and m2.scan_radius == 640.0
    assert np.allclose(m2.box_min + m2.box_size / 2 - m2.scan_center, m.box_min + m.box_size / 2 - m.scan_center)
