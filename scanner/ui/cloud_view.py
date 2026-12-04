"""3D view whose mouse controls act about the point under the cursor, with
trackpad gestures as in Fusion 360 (two-finger swipe pans, Shift + swipe orbits
about the screen centre, pinch zooms)."""

from __future__ import annotations

from math import radians, tan

import numpy as np
import pyqtgraph.opengl as gl
from PySide6 import QtCore, QtGui

PICK_RADIUS_PX = 8  # how far from the cursor a cloud point still counts as under it
WHEEL_ZOOM = 0.999  # distance factor per 1/8 degree of wheel turn, as in pyqtgraph

LEFT = QtCore.Qt.MouseButton.LeftButton
MIDDLE = QtCore.Qt.MouseButton.MiddleButton
CTRL = QtCore.Qt.KeyboardModifier.ControlModifier
SHIFT = QtCore.Qt.KeyboardModifier.ShiftModifier
# Trackpad (Fusion 360 style). Change these to taste.
TRACKPAD_ORBIT_DEG_PER_PX = 0.4  # Shift + two-finger swipe: degrees of turn per pixel
TRACKPAD_PAN_GAIN = 1.0          # two-finger swipe: screen pixels of pan per pixel of swipe
PINCH_ZOOM_GAIN = 1.0            # pinch: zoom per unit of the gesture's scale change


class CursorGLViewWidget(gl.GLViewWidget):
    """A GLViewWidget that orbits, zooms and pans about the point under the cursor.

    pyqtgraph turns and zooms about the view's centre, which stays wherever it
    was last put. Here a drag orbits about the cloud point under the cursor when
    the drag began, the wheel zooms towards the point under the cursor, and a
    pan keeps the grabbed point under the cursor. Over empty space the point is
    taken on the cursor's ray at the centre's depth.
    """

    clicked = QtCore.Signal(QtCore.QPointF)         # left click without dragging
    double_clicked = QtCore.Signal(QtCore.QPointF)

    def __init__(self, *args, **kwargs) -> None:
        super().__init__(*args, **kwargs)
        self.pick_item: gl.GLScatterPlotItem | None = None  # the cloud to pick from
        self._pivot: np.ndarray | None = None
        self._press_pos: QtCore.QPointF | None = None

    # geometry ------------------------------------------------------------------

    def _view_transform(self) -> np.ndarray:
        """World to eye coordinates, 4x4. The eye looks down its -Z axis."""
        return np.array(self.viewMatrix().copyDataTo(), dtype=np.float64).reshape(4, 4)

    def _focal_px(self) -> float:
        return self.width() / (2.0 * tan(0.5 * radians(self.opts["fov"])))

    def _centre(self) -> np.ndarray:
        return np.array(self.opts["center"].toTuple(), dtype=np.float64)

    def _set_centre(self, centre: np.ndarray) -> None:
        self.opts["center"] = QtGui.QVector3D(*(float(c) for c in centre))

    def project(self, points) -> tuple[np.ndarray, np.ndarray]:
        """Widget positions (n, 2) of world points (n, 3) and their depth in front of the
        eye (<= 0: behind it)."""
        view = self._view_transform()
        eye = np.asarray(points, float) @ view[:3, :3].T + view[:3, 3]
        depth = -eye[:, 2]
        safe = np.where(depth > 1e-6, depth, 1.0)
        focal = self._focal_px()
        xy = np.column_stack([0.5 * self.width() + focal * eye[:, 0] / safe,
                              0.5 * self.height() - focal * eye[:, 1] / safe])
        return xy, depth

    def pick(self, pos: QtCore.QPointF) -> np.ndarray:
        """World point under widget position ``pos``.

        The front-most cloud point within ``PICK_RADIUS_PX`` of it, or else the
        point on its ray at the depth of the view's centre.
        """
        view = self._view_transform()
        focal = self._focal_px()
        x = pos.x() - 0.5 * self.width()
        y = 0.5 * self.height() - pos.y()

        points = None if self.pick_item is None else self.pick_item.pos
        if points is not None and len(points):
            eye = points @ view[:3, :3].T + view[:3, 3]
            ahead = np.flatnonzero(eye[:, 2] < -1e-6)
            eye = eye[ahead]
            depth = -eye[:, 2]
            dx = focal * eye[:, 0] / depth - x
            dy = focal * eye[:, 1] / depth - y
            near = np.flatnonzero(dx * dx + dy * dy <= PICK_RADIUS_PX ** 2)
            if near.size:
                return points[ahead[near[np.argmin(depth[near])]]].astype(np.float64)

        depth = self.opts["distance"]
        eye_point = np.array([x * depth / focal, y * depth / focal, -depth, 1.0])
        return (np.linalg.inv(view) @ eye_point)[:3]

    # moves -----------------------------------------------------------------------

    def orbit_about(self, pivot: np.ndarray, azim: float, elev: float) -> None:
        """Orbit as ``orbit`` does, but about ``pivot``, which stays put on screen."""
        before = self._view_transform()[:3, :3]
        self.orbit(azim, elev)
        after = self._view_transform()[:3, :3]
        turn = after.T @ before  # the same turn, as a rotation of the world
        self._set_centre(pivot + turn @ (self._centre() - pivot))
        self.update()

    def zoom_about(self, pivot: np.ndarray, factor: float) -> None:
        """Scale the eye's distance from ``pivot``, which stays put on screen."""
        self._set_centre(pivot + factor * (self._centre() - pivot))
        self.opts["distance"] *= factor
        self.update()

    def pan_with(self, pivot: np.ndarray, dx: float, dy: float) -> None:
        """Shift the view so ``pivot`` moves by (dx, dy) pixels on screen."""
        view = self._view_transform()
        depth = -(view[2, :3] @ pivot + view[2, 3])
        if depth <= 0:
            depth = self.opts["distance"]
        scale = depth / self._focal_px()
        right, up = view[0, :3], view[1, :3]
        self._set_centre(self._centre() - scale * (dx * right - dy * up))
        self.update()

    # events ----------------------------------------------------------------------

    def mousePressEvent(self, ev) -> None:
        super().mousePressEvent(ev)
        self._pivot = self.pick(ev.position())
        self._press_pos = ev.position() if ev.button() == LEFT else None

    def mouseMoveEvent(self, ev) -> None:
        if self._pivot is None:
            super().mouseMoveEvent(ev)
            return
        pos = ev.position()
        diff = pos - self.mousePos
        self.mousePos = pos
        buttons, ctrl = ev.buttons(), bool(ev.modifiers() & CTRL)
        if buttons == LEFT and not ctrl:
            self.orbit_about(self._pivot, -diff.x(), diff.y())
        elif buttons in (LEFT, MIDDLE):
            self.pan_with(self._pivot, diff.x(), diff.y())

    def mouseReleaseEvent(self, ev) -> None:
        if not ev.buttons():
            self._pivot = None
        if self._press_pos is not None and ev.button() == LEFT:
            d = ev.position() - self._press_pos
            if abs(d.x()) + abs(d.y()) < 5:
                self.clicked.emit(ev.position())
        self._press_pos = None

    def mouseDoubleClickEvent(self, ev) -> None:
        if ev.button() == LEFT:
            self.double_clicked.emit(ev.position())

    @staticmethod
    def _from_trackpad(ev) -> bool:
        """A two-finger swipe on a trackpad (mouse wheels have no scroll phase)."""
        dev = ev.pointingDevice()
        if dev is not None and dev.type() == QtGui.QInputDevice.DeviceType.TouchPad:
            return True
        return ev.phase() != QtCore.Qt.ScrollPhase.NoScrollPhase and not ev.pixelDelta().isNull()

    def trackpad_swipe(self, dx: float, dy: float, shift: bool) -> None:
        """Two-finger swipe of (dx, dy) px: pan (the scene follows the fingers, as macOS
        scrolls content), or with Shift orbit about the screen centre."""
        if shift:
            self.orbit(-dx * TRACKPAD_ORBIT_DEG_PER_PX, dy * TRACKPAD_ORBIT_DEG_PER_PX)
            self.update()
        else:
            self.pan_with(self._centre(), dx * TRACKPAD_PAN_GAIN, dy * TRACKPAD_PAN_GAIN)

    def event(self, ev) -> bool:
        if ev.type() == QtCore.QEvent.Type.NativeGesture:
            if ev.gestureType() == QtCore.Qt.NativeGestureType.ZoomNativeGesture:
                factor = 1.0 / max(0.2, 1.0 + PINCH_ZOOM_GAIN * ev.value())  # fingers apart = closer
                self.zoom_about(self.pick(ev.position()), factor)
                return True
        return super().event(ev)

    def wheelEvent(self, ev) -> None:
        if self._from_trackpad(ev):
            if ev.phase() == QtCore.Qt.ScrollPhase.ScrollMomentum:
                return                     # ignore the glide after the fingers lift
            d = ev.pixelDelta()
            if d.isNull():
                d = ev.angleDelta() / 8
            shift = bool(ev.modifiers() & SHIFT)
            dx, dy = float(d.x()), float(d.y())
            self.trackpad_swipe(dx, dy, shift)
            return
        if ev.modifiers() & CTRL:  # pyqtgraph's field-of-view zoom
            super().wheelEvent(ev)
            return
        delta = ev.angleDelta().x() or ev.angleDelta().y()
        self.zoom_about(self.pick(ev.position()), WHEEL_ZOOM ** delta)
