"""Fusion 360 style trackpad navigation of the 3D views (synthetic events, offscreen)."""

import os

import numpy as np
import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytest.importorskip("PySide6")

from PySide6 import QtCore, QtGui, QtWidgets  # noqa: E402

Qt = QtCore.Qt


@pytest.fixture
def view():
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    from scanner.ui.cloud_view import CursorGLViewWidget
    v = CursorGLViewWidget()
    v.resize(800, 600)
    v.setCameraPosition(pos=QtGui.QVector3D(500, 0, 400), distance=2800, elevation=22, azimuth=-120)
    yield v
    v.close()
    app.processEvents()


def wheel(v, pixel, angle, phase, mods=Qt.KeyboardModifier.NoModifier):
    p = QtCore.QPointF(400, 300)
    ev = QtGui.QWheelEvent(p, v.mapToGlobal(p), QtCore.QPoint(*pixel), QtCore.QPoint(*angle),
                           Qt.MouseButton.NoButton, mods, phase, False)
    v.wheelEvent(ev)


def state(v):
    return (np.array(v.opts["center"].toTuple()), v.opts["distance"], v.opts["azimuth"], v.opts["elevation"])


def test_two_finger_swipe_pans_without_turning(view):
    c0, d0, az0, el0 = state(view)
    wheel(view, (30, -20), (90, -60), Qt.ScrollPhase.ScrollUpdate)
    c1, d1, az1, el1 = state(view)
    assert not np.allclose(c0, c1)
    assert (d1, az1, el1) == (d0, az0, el0)


def test_shift_swipe_orbits_about_the_screen_centre(view):
    c0, d0, az0, el0 = state(view)
    wheel(view, (50, 10), (150, 30), Qt.ScrollPhase.ScrollUpdate, Qt.KeyboardModifier.ShiftModifier)
    c1, d1, az1, el1 = state(view)
    assert np.allclose(c0, c1) and d1 == d0
    assert az1 != az0 and el1 != el0


def test_glide_after_lift_is_ignored_and_a_mouse_wheel_still_zooms(view):
    s0 = state(view)
    wheel(view, (30, 30), (90, 90), Qt.ScrollPhase.ScrollMomentum)
    assert all(np.allclose(a, b) for a, b in zip(s0, state(view)))
    wheel(view, (0, 0), (0, 120), Qt.ScrollPhase.NoScrollPhase)        # mouse wheel
    assert state(view)[1] < s0[1]


def test_pinch_apart_zooms_in(view):
    d0 = view.opts["distance"]
    p = QtCore.QPointF(400, 300)
    ev = QtGui.QNativeGestureEvent(Qt.NativeGestureType.ZoomNativeGesture, QtGui.QPointingDevice.primaryPointingDevice(),
                                   2, p, p, view.mapToGlobal(p), 0.1, QtCore.QPointF(), 0)
    assert view.event(ev)
    assert view.opts["distance"] < d0
