"""Window that shows the fused point cloud from the processing pipeline."""

from __future__ import annotations

import logging
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import pyqtgraph as pg
from PySide6 import QtCore, QtGui, QtWidgets

log = logging.getLogger(__name__)

HEIGHT_COLOURMAP = pg.colormap.get("viridis")
LIGHT_DIRECTION = np.array([0.3, -0.4, 0.87])  # for shading by normals, roughly from above
AMBIENT = 0.6


@dataclass
class FusedCloud:
    path: Path
    points: np.ndarray        # (N, 3) float32, the file's units (mm in the pipeline's output)
    colours: np.ndarray       # (N, 4) float32 RGBA in 0..1
    has_file_colours: bool

    @property
    def extent(self) -> np.ndarray:
        return self.points.max(axis=0) - self.points.min(axis=0)

    @property
    def centre(self) -> np.ndarray:
        return 0.5 * (self.points.max(axis=0) + self.points.min(axis=0))


def load_fused_cloud(path: Path) -> FusedCloud:
    """Read a PLY (or any format Open3D reads). Without colours in the file, points
    are coloured by height (Z) and, if the file has normals, shaded by them."""
    import open3d as o3d

    path = Path(path)
    if not path.is_file():
        raise FileNotFoundError(f"No file at {path}")
    cloud = o3d.io.read_point_cloud(str(path))
    points = np.asarray(cloud.points, dtype=np.float32)
    if not len(points):
        raise ValueError(f"{path.name} holds no points")
    colours = np.ones((len(points), 4), dtype=np.float32)
    if cloud.has_colors():
        colours[:, :3] = np.asarray(cloud.colors, dtype=np.float32)
        return FusedCloud(path, points, colours, True)

    z = points[:, 2]
    low, high = np.percentile(z, (1, 99))
    t = np.clip((z - low) / max(high - low, 1e-6), 0.0, 1.0)
    colours[:, :3] = HEIGHT_COLOURMAP.map(t, mode="float")[:, :3]
    if cloud.has_normals():
        normals = np.asarray(cloud.normals, dtype=np.float32)
        light = LIGHT_DIRECTION / np.linalg.norm(LIGHT_DIRECTION)
        shade = AMBIENT + (1.0 - AMBIENT) * np.abs(normals @ light)
        colours[:, :3] *= shade[:, None]
    return FusedCloud(path, points, colours, False)


class FusedCloudWindow(QtWidgets.QMainWindow):
    def __init__(self, cloud: FusedCloud, parent=None):
        super().__init__(parent)
        self.cloud = cloud
        self.setWindowTitle(f"Fused point cloud - {cloud.path.name}")
        self.resize(1100, 800)

        import pyqtgraph.opengl as gl

        from .cloud_view import CursorGLViewWidget

        from .theme import VIEWER_BG, set_role

        self._view = CursorGLViewWidget()
        self._view.setBackgroundColor(VIEWER_BG)
        self._item = gl.GLScatterPlotItem(pos=cloud.points, color=cloud.colours, size=3.0,
                                          pxMode=True)
        self._item.setGLOptions("opaque")
        self._view.addItem(self._item)
        self._view.pick_item = self._item

        size = cloud.extent
        info = set_role(QtWidgets.QLabel(
            f"{cloud.path.name}  ·  {len(cloud.points):,} points  ·  "
            f"{size[0]:.0f} x {size[1]:.0f} x {size[2]:.0f} (file units, mm from the pipeline)"
            + ("" if cloud.has_file_colours else "  ·  coloured by height")), "hint")
        info.setToolTip("Trackpad: swipe = pan, Shift+swipe = orbit, pinch = zoom.\n"
                        "Mouse: drag = orbit, wheel = zoom, Ctrl+drag = pan.")
        info.setWordWrap(True)
        self._size_spin = QtWidgets.QDoubleSpinBox()
        self._size_spin.setRange(1.0, 10.0)
        self._size_spin.setSingleStep(0.5)
        self._size_spin.setValue(3.0)
        self._size_spin.valueChanged.connect(lambda value: self._item.setData(size=value))
        reset = QtWidgets.QPushButton("Reset view")
        reset.clicked.connect(self.reset_view)

        bar_frame = QtWidgets.QFrame()
        bar_frame.setObjectName("bottomBar")
        bar = QtWidgets.QHBoxLayout(bar_frame)
        bar.setContentsMargins(14, 8, 14, 8)
        bar.setSpacing(10)
        bar.addWidget(info, 1)
        bar.addWidget(set_role(QtWidgets.QLabel("Point size"), "hint"))
        bar.addWidget(self._size_spin)
        bar.addWidget(reset)
        central = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(central)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)
        layout.addWidget(self._view, 1)
        layout.addWidget(bar_frame)
        self.setCentralWidget(central)
        self.reset_view()

    def reset_view(self) -> None:
        centre = self.cloud.centre
        span = float(np.linalg.norm(self.cloud.extent))
        self._view.setCameraPosition(pos=QtGui.QVector3D(*(float(c) for c in centre)),
                                     distance=1.3 * max(span, 1e-3), elevation=25, azimuth=-60)

    def save_screenshot(self, path: Path) -> bool:
        return self.grab().save(str(path))


def show_fused_cloud(parent: QtWidgets.QWidget, path: Path | None) -> FusedCloudWindow | None:
    """Open the viewer on ``path``; asks for a file if there is none. None if cancelled
    or the file cannot be read (the error is shown to the user)."""
    if path is None or not Path(path).is_file():
        start = str(Path(path).parent) if path is not None else ""
        chosen, _ = QtWidgets.QFileDialog.getOpenFileName(
            parent, "Fused point cloud", start, "Point clouds (*.ply *.pcd *.xyz);;All files (*)")
        if not chosen:
            return None
        path = Path(chosen)
    QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.CursorShape.WaitCursor)
    try:
        cloud = load_fused_cloud(Path(path))
    except Exception as exc:
        log.exception("Could not load %s", path)
        QtWidgets.QMessageBox.warning(parent, "Fused point cloud",
                                      f"Could not open {path}:\n{exc}")
        return None
    finally:
        QtWidgets.QApplication.restoreOverrideCursor()
    window = FusedCloudWindow(cloud, parent)
    window.setAttribute(QtCore.Qt.WidgetAttribute.WA_DeleteOnClose)
    window.show()
    window.raise_()
    return window
