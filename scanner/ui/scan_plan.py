"""Scan planning in the operator app: the object size, the predefined views for its size
range, and a simulated preview of the scan.

``ScanPlan`` holds the state and builds two widgets that share it:

* ``view``: the "Scan Path" view, the arm in 3D with the object, the scan sphere, the
  views (numbered dots where the camera will be) and the object faces coloured by what
  the views scan;
* ``controls``: the Object, Scan views and Preview sections of the Scan Path page.

The arm here is a simulation (``SimArm``): nothing in this module talks to hardware.
"""

from __future__ import annotations

import math

import numpy as np
import pyqtgraph.opengl as gl
from PySide6 import QtCore, QtGui, QtWidgets

from ..arm import MoveRefused, ScanRunner, SimArm, camera_pose, pose_problems
from ..arm.coverage import FACES, best_view_cos, patch_quads, seen_counts
from ..arm.model import ArmModel
from ..arm.safety import arm_points
from ..arm.waypoints import INCH_MM, SizeRange, WaypointTable, load_waypoints, scene_for_range
from .cloud_view import CursorGLViewWidget
from .theme import (GREEN, PRIMARY_TEXT, RED, TEXT_FAINT, VIEWER_BG, set_icon, ComboBox, LegendOverlay, Section, mono_font, pin,
                    set_role, set_variant, swatch)

VIEW_OK_COLOUR = (0.3, 0.95, 0.45, 1.0)
VIEW_BAD_COLOUR = (1.0, 0.35, 0.35, 1.0)
VIEW_OFF_COLOUR = (0.55, 0.55, 0.6, 0.7)
VIEW_SEL_COLOUR = (1.0, 0.85, 0.1, 1.0)
OK_TEXT, BAD_TEXT, LOCKED_TEXT = GREEN, RED, TEXT_FAINT
LEGEND_HTML = (
    "<b>Views</b> (numbered dots, where the camera stops; click one to show it)<br>"
    f"{swatch('#4cf273', 'OK')} &nbsp; {swatch('#ff5959', 'a problem')} &nbsp; "
    f"{swatch('#8c8c99', 'off')} &nbsp; {swatch('#ffd91a', 'selected')}<br><br>"
    f"<b>Scene</b><br>{swatch('#e6734d', 'object (the size range cube)')}<br>"
    f"{swatch('#8c8c99', 'scan sphere')} &nbsp; {swatch('#4dd9ff', 'camera view')}<br>"
    "Camera axes at the lens (seen facing the lens):<br>"
    f"{swatch('#e64040', 'X out of the lens')} &nbsp; {swatch('#4dcc4d', 'Y right')} &nbsp; "
    f"{swatch('#598cff', 'Z up (camera top)')}<br>"
    f"{swatch('#73737a', 'camera body (Helios2+ Narrow, 60 x 60 x 83.2 mm)')}<br><br>"
    "<b>Object faces</b> (darker = grazing angle)<br>"
    f"{swatch('#38383f', 'not scanned')} &nbsp; {swatch('#f2bf26', '1 view')} &nbsp; "
    f"{swatch('#8cd94d', '2')} &nbsp; {swatch('#26a64d', '3+')}<br><br>"
    "<b>Controls</b><br>Trackpad: swipe = pan, Shift+swipe = orbit, pinch = zoom<br>"
    "Mouse: drag = orbit")
CAM_AXIS_MM = 120.0           # length of the camera x / y / z axes drawn at the lens
# Drawn camera axes (UI only, user 2026-12-06), seen looking at the camera from the front (at the
# lens): X = out of the lens (view direction), Y = to the viewer's right, Z = up (top of the camera).
# The camera DATA frame (Helios / OpenCV: x right, y down, z forward, used for the point clouds,
# T_ee_cam and the Live Feed axes) is not changed: X_ui = z, Y_ui = -x, Z_ui = -y.
CAM_AXIS_COLOURS = np.array([[0.9, 0.25, 0.25, 1.0], [0.3, 0.8, 0.3, 1.0], [0.35, 0.55, 1.0, 1.0]],
                            np.float32).repeat(2, axis=0)
# Camera body drawn as a box behind the lens (UI only, user 2026-12-06). Helios2+ Narrow drawing
# HTN_282-423-A: front face 60 x 60 mm with the lens at its centre, 83.2 mm deep (front of the
# housing to the back, connectors included). The lens point of the model is the front face.
CAM_BODY_MM = (83.2, 60.0, 60.0)     # depth (along -X), width (Y), height (Z)
CAM_BODY_COLOUR = (0.45, 0.45, 0.48, 1.0)
ARM_COLOUR = (0.85, 0.85, 0.9, 1.0)
JOINT_COLOUR = (1.0, 0.75, 0.2, 1.0)
CAMERA_COLOUR = (0.3, 0.85, 1.0, 1.0)
BOX_COLOUR = (0.9, 0.45, 0.3, 1.0)
SPHERE_COLOUR = (0.5, 0.5, 0.6, 0.35)
CURRENT_SEEN_COLOUR = (0.3, 0.85, 1.0, 1.0)
GRAZING_SHADE = 0.45      # brightness of patches scanned only at a grazing angle
# Object patches: colour by how many views see the patch clearly (index = count, last = more)
COUNT_COLOURS = np.array([(0.22, 0.22, 0.25, 1.0), (0.95, 0.75, 0.15, 1.0),
                          (0.55, 0.85, 0.30, 1.0), (0.15, 0.65, 0.30, 1.0)], np.float32)
PICK_PX = 16                  # a click this close to a view dot (screen pixels) selects it
PREVIEW_SPEEDS = (1.0, 5.0, 10.0, 25.0)
DEFAULT_PREVIEW_SPEED = 10.0
UNITS = {"in": INCH_MM, "mm": 1.0}
DEFAULT_SIZE_IN = 6.0
OBJECT_INFO = ("Enter the object's measured X, Y and Z size. The longest side picks the size "
               "range, and with it the set of predefined scan views.")
VIEWS_INFO = ("Tick the views to scan. Click a row (or a dot in Scan Path) to see it; click "
              "again to go back to all views. Red views break a joint limit or clearance: "
              "they stay off.")
PREVIEW_INFO = ("Runs the ticked views in the simulation, from the zero pose and back. "
                "Simulation only: nothing here moves the robot.")
MIN_PATCHES_PER_EDGE = 8      # small cubes get smaller patches so the colouring still shows


def _short_problem(text: str) -> str:
    """'J2 +74.2 deg outside [-65, 65]' -> 'J2 +74.2 outside [-65, 65]'."""
    return text.replace(" deg outside", " outside")


class ScanPlan(QtCore.QObject):
    status_changed = QtCore.Signal(str)

    def __init__(self, model: ArmModel, parent=None):
        super().__init__(parent)
        self.base_model = model
        self.scene = model
        self.arm = SimArm(model, parent=self)
        self.arm.speed_factor = DEFAULT_PREVIEW_SPEED
        self.runner: ScanRunner | None = None
        self.table: WaypointTable | None = None
        self.load_error = ""
        try:
            if model.waypoint_file is None:
                raise FileNotFoundError("no [waypoints] file in the robot config")
            self.table = load_waypoints(model.waypoint_file)
        except (OSError, ValueError) as exc:
            self.load_error = str(exc)
        self.range: SizeRange | None = None
        self.manual_range = False
        self.poses: list[np.ndarray] = []
        self.enabled: list[bool] = []
        self.problems: list[list[str]] = []
        self.selected: int | None = None
        self._labels: list[gl.GLTextItem] = []
        self.status = ""
        self.followed = None          # the real arm while it moves (Robot box), else None

        self.view = self._build_view()
        self.controls = self._build_controls()
        self.arm.joints_changed.connect(self._draw_arm)
        self.arm.move_finished.connect(self._on_move_finished)
        self._draw_arm(self.arm.joints())
        self.set_object_size_mm(DEFAULT_SIZE_IN * INCH_MM)

    # 3D view ---------------------------------------------------------------------------

    def _build_view(self) -> QtWidgets.QWidget:
        v = CursorGLViewWidget()
        v.setBackgroundColor(VIEWER_BG)
        grid = gl.GLGridItem()
        grid.setSize(2400, 2400)
        grid.setSpacing(100, 100)
        grid.translate(600, 0, self.base_model.table_z)
        v.addItem(grid)
        for axis, colour in ((0, (1, .3, .3, 1)), (1, (.3, 1, .3, 1)), (2, (.4, .6, 1, 1))):
            end = np.zeros((2, 3), np.float32)
            end[1, axis] = 150
            v.addItem(gl.GLLinePlotItem(pos=end, color=colour, width=3))
        self._box_item = gl.GLLinePlotItem(pos=np.zeros((2, 3)), color=BOX_COLOUR, width=2,
                                           mode="lines", antialias=True)
        self._patch_item = gl.GLMeshItem(smooth=False, drawEdges=False, glOptions="opaque")
        self._sphere_item = gl.GLLinePlotItem(pos=np.zeros((2, 3)), color=SPHERE_COLOUR, width=1,
                                              mode="lines", antialias=True)
        self._arm_item = gl.GLLinePlotItem(pos=np.zeros((2, 3)), color=ARM_COLOUR, width=9,
                                           antialias=True)
        self._joint_item = gl.GLScatterPlotItem(pos=np.zeros((1, 3)), color=JOINT_COLOUR, size=16)
        self._cam_item = gl.GLLinePlotItem(pos=np.zeros((2, 3)), color=CAMERA_COLOUR, width=2,
                                           mode="lines", antialias=True)
        self._cam_axes = gl.GLLinePlotItem(pos=np.zeros((6, 3)), color=CAM_AXIS_COLOURS, width=4,
                                           mode="lines", antialias=True)
        self._cam_body = gl.GLLinePlotItem(pos=np.zeros((2, 3)), color=CAM_BODY_COLOUR, width=2,
                                           mode="lines", antialias=True)
        self._dots = gl.GLScatterPlotItem(pos=np.zeros((0, 3)), size=14)
        self._sel_cam = gl.GLLinePlotItem(pos=np.zeros((2, 3)), color=VIEW_SEL_COLOUR, width=2,
                                          mode="lines", antialias=True)
        for item in (self._box_item, self._patch_item, self._sphere_item, self._arm_item,
                     self._joint_item, self._cam_item, self._cam_body, self._cam_axes, self._dots, self._sel_cam):
            v.addItem(item)
        v.clicked.connect(self._on_view_clicked)
        v.setCameraPosition(pos=QtGui.QVector3D(600, 0, 300), distance=3000, elevation=25,
                            azimuth=-125)
        self._gl = v
        badge = set_role(QtWidgets.QLabel("Simulation  ·  nothing here moves the robot"), "hint")
        badge.setObjectName("chip")
        badge.setAttribute(QtCore.Qt.WidgetAttribute.WA_TransparentForMouseEvents)
        pin(badge, v, "bottom-left")
        pin(LegendOverlay(LEGEND_HTML, align="right"), v, "bottom-right")
        return v

    def _draw_arm(self, q: np.ndarray) -> None:
        p = arm_points(self.scene, q)
        chain = np.array([p["base"], p["shoulder"], p["elbow"], p["wrist"], p["flange"],
                          p["camera"]], np.float32)
        self._arm_item.setData(pos=chain)
        self._joint_item.setData(pos=chain[:-1])
        T = camera_pose(self.scene, q)
        length = float(np.linalg.norm(self.scene.scan_center - T[:3, 3]))
        self._cam_item.setData(pos=_frustum(T, self.scene.fov_deg, max(length, 100.0)))
        self._cam_axes.setData(pos=camera_axes_lines(T, CAM_AXIS_MM))
        self._cam_body.setData(pos=camera_body_lines(T, CAM_BODY_MM))

    def _draw_scene(self) -> None:
        m = self.scene
        self._box_item.setData(pos=_box_edges(m.box_min, m.box_size))
        self._sphere_item.setData(pos=_sphere_lines(m.scan_center, m.scan_radius))
        self._patch_mm = min(m.patch_mm, float(m.box_size.min()) / MIN_PATCHES_PER_EDGE)
        quads = patch_quads(m, self._patch_mm)
        n = len(quads)
        self._patch_verts = quads.reshape(-1, 3).astype(np.float32)
        base = 4 * np.arange(n)[:, None]
        self._patch_faces = np.concatenate([base + [0, 1, 2], base + [0, 2, 3]]).astype(np.int32)

    def _camera_points(self) -> np.ndarray:
        if not self.poses:
            return np.zeros((0, 3))
        return np.array([camera_pose(self.scene, q)[:3, 3] for q in self.poses])

    def _draw_views(self) -> None:
        pts = self._camera_points()
        colours = []
        for k in range(len(self.poses)):
            if k == self.selected:
                colours.append(VIEW_SEL_COLOUR)
            elif not self.enabled[k]:
                colours.append(VIEW_OFF_COLOUR)
            else:
                colours.append(VIEW_BAD_COLOUR if self.problems[k] else VIEW_OK_COLOUR)
        self._dots.setData(pos=pts.astype(np.float32),
                           color=np.array(colours, np.float32).reshape(-1, 4),
                           size=np.array([20 if k == self.selected else 14
                                          for k in range(len(self.poses))], float))
        for item in self._labels:
            self._gl.removeItem(item)
        self._labels = []
        for k, p in enumerate(pts):
            label = gl.GLTextItem(pos=p + np.array([0, 0, 35.0]), text=str(k + 1),
                                  color=QtGui.QColor(255, 255, 255))
            self._gl.addItem(label)
            self._labels.append(label)
        if self.selected is not None:
            T = camera_pose(self.scene, self.poses[self.selected])
            length = float(np.linalg.norm(self.scene.scan_center - T[:3, 3]))
            self._sel_cam.setData(pos=_frustum(T, self.scene.fov_deg, length))
            self._sel_cam.setVisible(True)
        else:
            self._sel_cam.setVisible(False)

    def coverage_poses(self) -> list[np.ndarray]:
        """Camera poses whose coverage is shown: the selected view, else every view that is on."""
        if self.selected is not None:
            return [camera_pose(self.scene, self.poses[self.selected])]
        return [camera_pose(self.scene, q) for q, on in zip(self.poses, self.enabled) if on]

    def coverage(self) -> dict[str, float]:
        """Fraction of each face scanned by the views that are on."""
        poses = [camera_pose(self.scene, q) for q, on in zip(self.poses, self.enabled) if on]
        counts = seen_counts(self.scene, poses, self._patch_mm)
        return {name: float(np.mean(c > 0)) for name, c in counts.items()}

    def _draw_coverage(self) -> None:
        m = self.scene
        poses = self.coverage_poses()
        counts = seen_counts(m, poses, self._patch_mm)
        best = best_view_cos(m, poses, self._patch_mm)
        c = np.concatenate(list(counts.values()))
        clear = np.concatenate(list(best.values())) >= math.cos(math.radians(m.good_incidence_deg))
        if self.selected is not None:
            colours = np.where((c > 0)[:, None], CURRENT_SEEN_COLOUR,
                               COUNT_COLOURS[0]).astype(np.float32)
        else:
            colours = COUNT_COLOURS[np.minimum(c, len(COUNT_COLOURS) - 1)].copy()
        colours[(c > 0) & ~clear, :3] *= GRAZING_SHADE
        self._patch_item.setMeshData(vertexes=self._patch_verts, faces=self._patch_faces,
                                     faceColors=np.concatenate([colours, colours]))
        on = [camera_pose(m, q) for q, e in zip(self.poses, self.enabled) if e]
        cov = seen_counts(m, on, self._patch_mm)
        rows = [f"{name.split(' ')[0]:<6}{100 * np.mean(cnt > 0):4.0f}%"
                for name, cnt in cov.items()]
        self._coverage_label.setText(
            f"Scanned by the {len(on)} views that are on:\n" + "   ".join(rows[:3]) + "\n"
            + "   ".join(rows[3:]))

    def _on_view_clicked(self, pos: QtCore.QPointF) -> None:
        if not self.poses:
            return
        xy, depth = self._gl.project(self._camera_points())
        d = np.hypot(xy[:, 0] - pos.x(), xy[:, 1] - pos.y())
        d[depth <= 0] = np.inf
        k = int(np.argmin(d))
        if d[k] <= PICK_PX:
            self.select(None if k == self.selected else k)

    # side panel ------------------------------------------------------------------------

    def _build_controls(self) -> QtWidgets.QWidget:
        panel = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(panel)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(0)

        # object --------------------------------------------------------------
        obj = Section("Object", OBJECT_INFO)
        self._object_section = obj
        form = obj.form()
        self._unit = ComboBox()
        self._unit.addItems(list(UNITS))
        self._unit.setToolTip("Unit of the size boxes")
        self._xyz = [self._size_spin(DEFAULT_SIZE_IN) for _ in range(3)]
        size_row = QtWidgets.QHBoxLayout()
        size_row.setContentsMargins(0, 0, 0, 0)
        size_row.setSpacing(6)
        for name, spin in zip("XYZ", self._xyz):
            spin.setToolTip(f"Measured {name} size of the object")
            size_row.addWidget(set_role(QtWidgets.QLabel(name), "hint"))
            size_row.addWidget(spin, 1)
        self._unit.setFixedWidth(76)
        size_row.addWidget(self._unit)
        form.addRow(size_row)       # full width: three boxes and the unit share the row

        self._range_combo = ComboBox()
        self._range_combo.setToolTip("Pose set used: picked from the size; choose another to\n"
                                     "try it (it then stays until the size changes).")
        for r in (self.table.ranges if self.table else []):
            self._range_combo.addItem(f"{r.label}  ({len(self.table.poses[r.size_in])} views)", r)
        self._range_combo.activated.connect(self._on_range_chosen)
        form.addRow("Size range", self._range_combo)
        # only shown for something the operator must notice; the rest is behind the "i"
        self._object_label = QtWidgets.QLabel()
        self._object_label.setWordWrap(True)
        self._object_label.setStyleSheet(f"color: {BAD_TEXT};")
        self._object_label.hide()
        form.addRow(self._object_label)
        lay.addWidget(obj)

        self._unit.currentTextChanged.connect(self._on_unit)
        for spin in self._xyz:
            spin.valueChanged.connect(lambda _: self._on_size_edited())

        # views -----------------------------------------------------------------
        views = Section("Scan views", VIEWS_INFO)
        vl = views.vbox()
        self._list = QtWidgets.QTreeWidget()
        self._list.setColumnCount(2)
        self._list.setHeaderLabels(["View", "Check"])
        self._list.setRootIsDecorated(False)
        self._list.setUniformRowHeights(True)
        self._list.setTextElideMode(QtCore.Qt.TextElideMode.ElideRight)
        self._list.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        header = self._list.header()
        header.setStretchLastSection(True)
        header.setSectionResizeMode(0, QtWidgets.QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(1, QtWidgets.QHeaderView.ResizeMode.Stretch)
        self._list.setMinimumHeight(250)    # eight views without scrolling
        self._list.itemChanged.connect(self._on_item_changed)
        self._list.itemClicked.connect(self._on_item_clicked)
        vl.addWidget(self._list)
        self._coverage_label = set_role(QtWidgets.QLabel(), "mono")
        self._coverage_label.setFont(mono_font())
        vl.addWidget(self._coverage_label)
        lay.addWidget(views)

        # preview -----------------------------------------------------------------
        preview = Section("Preview", PREVIEW_INFO)
        pl = preview.vbox()
        self._preview_button = QtWidgets.QPushButton(" Preview scan")
        set_variant(self._preview_button, "primary")
        set_icon(self._preview_button, "play", PRIMARY_TEXT)
        self._preview_button.setToolTip("Runs the ticked views in the simulation, from the zero\n"
                                        "pose and back. Nothing moves on the robot.")
        self._preview_button.clicked.connect(self.preview)
        self._pause_button = QtWidgets.QPushButton(" Pause")
        set_icon(self._pause_button, "pause")
        self._pause_button.setToolTip("Stops at the next view (after its capture wait)")
        self._pause_button.clicked.connect(self.toggle_pause)
        self._home_button = QtWidgets.QPushButton(" Home")
        set_icon(self._home_button, "home")
        self._home_button.setToolTip("Moves the simulated arm back to the zero configuration\n"
                                     "(all joints 0) on a normal timed move.")
        self._home_button.clicked.connect(self.go_home)
        self._stop_button = QtWidgets.QPushButton(" Stop")
        set_icon(self._stop_button, "stop")
        self._stop_button.clicked.connect(self.stop)
        self._speed = ComboBox()
        for s in PREVIEW_SPEEDS:
            self._speed.addItem(f"{s:g}x", s)
        self._speed.setCurrentIndex(PREVIEW_SPEEDS.index(DEFAULT_PREVIEW_SPEED))
        self._speed.setToolTip("Preview speed (1x = the real arm's joint speeds and waits)")
        self._speed.currentIndexChanged.connect(
            lambda _: setattr(self.arm, "speed_factor", float(self._speed.currentData())))
        prev = QtWidgets.QGridLayout()
        prev.setHorizontalSpacing(6)
        prev.setVerticalSpacing(6)
        prev.addWidget(self._preview_button, 0, 0, 1, 2)
        prev.addWidget(self._speed, 0, 2)
        for column, button in enumerate((self._pause_button, self._home_button, self._stop_button)):
            button.setMinimumWidth(0)
            prev.addWidget(button, 1, column)
            prev.setColumnStretch(column, 1)
        pl.addLayout(prev)
        self._preview_label = set_role(QtWidgets.QLabel("Simulation only."), "hint")
        self._preview_label.setWordWrap(True)
        pl.addWidget(self._preview_label)
        lay.addWidget(preview)
        self._apply_buttons()

        if self.load_error:
            self._set_object_text("", f"Waypoint file not loaded: {self.load_error}")
        return panel

    def _set_object_text(self, details: str, warning: str = "") -> None:
        """``details`` go behind the Object section's "i"; a ``warning`` shows in the page."""
        self.object_details = details
        self._object_section.set_info("\n\n".join(filter(None, (OBJECT_INFO, details))))
        self._object_label.setText(warning)
        self._object_label.setVisible(bool(warning))

    @staticmethod
    def _size_spin(value: float) -> QtWidgets.QDoubleSpinBox:
        spin = QtWidgets.QDoubleSpinBox()
        spin.setRange(0.0, 1000.0)
        spin.setDecimals(2)
        spin.setSingleStep(0.5)
        spin.setValue(value)
        spin.setKeyboardTracking(False)
        spin.setFocusPolicy(QtCore.Qt.FocusPolicy.StrongFocus)
        spin.setMinimumWidth(56)   # three share a row with the unit
        return spin

    # object size -----------------------------------------------------------------------

    @property
    def unit_mm(self) -> float:
        return UNITS[self._unit.currentText()]

    def object_size_mm(self) -> tuple[float, float, float]:
        """X, Y, Z of the object as entered (mm)."""
        return tuple(s.value() * self.unit_mm for s in self._xyz)

    def longest_mm(self) -> float:
        return max(s.value() for s in self._xyz) * self.unit_mm

    def set_object_size_mm(self, edge_mm: float) -> None:
        """A cube with this edge: X, Y and Z all set to it (used at start and by tests)."""
        for spin in self._xyz:
            spin.blockSignals(True)
            spin.setValue(edge_mm / self.unit_mm)
            spin.blockSignals(False)
        self._on_size_edited()

    def _on_unit(self, unit: str) -> None:
        old = INCH_MM if unit == "mm" else 1.0       # the unit before the switch
        new = UNITS[unit]
        for spin in self._xyz:
            spin.blockSignals(True)
            spin.setDecimals(1 if unit == "mm" else 2)
            spin.setSingleStep(10.0 if unit == "mm" else 0.5)
            spin.setValue(spin.value() * old / new)
            spin.blockSignals(False)
        self._on_size_edited()

    def _on_size_edited(self) -> None:
        self.manual_range = False
        if self.table is None:
            return
        self.set_range(self.table.range_for(self.longest_mm()))

    def _on_range_chosen(self, index: int) -> None:
        self.manual_range = True
        self.set_range(self._range_combo.itemData(index))

    def set_range(self, r: SizeRange | None) -> None:
        self.stop()
        self.range = r
        self.selected = None
        longest = self.longest_mm()
        if r is None:
            self.poses, self.enabled, self.problems = [], [], []
            biggest = self.table.ranges[-1].size_in if self.table and self.table.ranges else 0
            self._set_object_text("", f"Longest side {longest / INCH_MM:.2f} in "
                                      f"({longest:.0f} mm): larger than {biggest:g} in, "
                                      "no views for it.")
            self._range_combo.setCurrentIndex(-1)
        else:
            self._range_combo.setCurrentIndex(self.table.ranges.index(r))
            self.scene = scene_for_range(self.base_model, r)
            self.arm.model = self.scene
            self.poses = list(self.table.poses[r.size_in])
            self.problems = [[_short_problem(p) for p in pose_problems(self.scene, q)]
                             for q in self.poses]
            self.enabled = [not p for p in self.problems]   # views with a problem start off
            fits = longest <= r.edge_mm + 1e-6
            text = (f"Longest side {longest / INCH_MM:.2f} in ({longest:.0f} mm). Views for a "
                    f"{r.size_in:g} in cube ({r.edge_mm:.1f} mm), camera {self.scene.scan_radius:.0f} "
                    "mm from its centre.")
            if self.manual_range:
                text += " Range chosen by hand."
            self._set_object_text(
                text, "" if fits else "The object is larger than this range's cube!")
            self._draw_scene()
            self.arm.set_joints(np.zeros(6))
        self._fill_list()
        self._refresh()

    # views ------------------------------------------------------------------------------

    def _fill_list(self) -> None:
        self._list.blockSignals(True)
        self._list.clear()
        for k, (q, probs) in enumerate(zip(self.poses, self.problems)):
            item = QtWidgets.QTreeWidgetItem([f"{k + 1}", "OK" if not probs else probs[0]
                                              + (f"  (+{len(probs) - 1})" if len(probs) > 1 else "")])
            if probs:   # outside a joint limit or too close: locked off, never visited
                item.setFlags(item.flags() & ~QtCore.Qt.ItemFlag.ItemIsUserCheckable)
                item.setForeground(0, QtGui.QColor(LOCKED_TEXT))
                item.setToolTip(0, "Locked: this view breaks a joint limit or a clearance, "
                                   "so it cannot be ticked")
            else:
                item.setFlags(item.flags() | QtCore.Qt.ItemFlag.ItemIsUserCheckable)
            item.setCheckState(0, QtCore.Qt.CheckState.Checked if self.enabled[k]
                               else QtCore.Qt.CheckState.Unchecked)
            item.setForeground(1, QtGui.QColor(OK_TEXT if not probs else BAD_TEXT))
            item.setToolTip(1, "joints " + "  ".join(f"{v:.1f}" for v in np.degrees(q)) + " deg"
                            + ("\n" + "\n".join(probs) if probs else ""))
            self._list.addTopLevelItem(item)
        self._list.resizeColumnToContents(0)
        self._list.blockSignals(False)

    def _on_item_changed(self, item: QtWidgets.QTreeWidgetItem, column: int) -> None:
        k = self._list.indexOfTopLevelItem(item)
        if 0 <= k < len(self.enabled):
            on = item.checkState(0) == QtCore.Qt.CheckState.Checked
            if on and self.problems[k]:          # locked view: undo the tick
                self._list.blockSignals(True)
                item.setCheckState(0, QtCore.Qt.CheckState.Unchecked)
                self._list.blockSignals(False)
                on = False
            self.enabled[k] = on
            self._refresh()

    def _on_item_clicked(self, item: QtWidgets.QTreeWidgetItem, column: int) -> None:
        k = self._list.indexOfTopLevelItem(item)
        self.select(None if k == self.selected else k)

    def set_enabled(self, k: int, on: bool) -> None:
        self._list.topLevelItem(k).setCheckState(
            0, QtCore.Qt.CheckState.Checked if on else QtCore.Qt.CheckState.Unchecked)

    def select(self, k: int | None) -> None:
        """Show view ``k`` (the arm jumps there in the simulation), or all views (None)."""
        if (self.runner is not None and self.runner.running) or self.followed is not None:
            return
        self.selected = k
        self._list.blockSignals(True)
        self._list.clearSelection()
        if k is not None:
            self._list.topLevelItem(k).setSelected(True)
            self.arm.set_joints(self.poses[k])
        self._list.blockSignals(False)
        self._refresh()

    def _refresh(self) -> None:
        if self.range is None:
            self._dots.setData(pos=np.zeros((0, 3)))
            for item in self._labels:
                self._gl.removeItem(item)
            self._labels = []
            self._sel_cam.setVisible(False)
            self._patch_item.setVisible(False)
            self._coverage_label.setText("")
        else:
            self._patch_item.setVisible(True)
            self._draw_views()
            self._draw_coverage()
        self._apply_buttons()

    # preview --------------------------------------------------------------------------

    @property
    def previewing(self) -> bool:
        return self.runner is not None and self.runner.running

    def preview(self) -> None:
        if self.previewing or self.range is None:
            return
        order = [(f"view {k + 1}", q) for k, (q, on) in enumerate(zip(self.poses, self.enabled))
                 if on]
        if not order:
            self._set_preview_text("No view is ticked.", warn=True)
            return
        self.selected = None
        self._list.clearSelection()
        self._refresh()
        self.arm.set_joints(np.zeros(6))
        self.runner = ScanRunner(self.arm, order + [("zero", np.zeros(6))],
                                 self.base_model.dwell_s, self)
        self.runner.progress.connect(self._on_progress)
        self.runner.finished.connect(self._on_preview_finished)
        self.runner.start()
        self._apply_buttons()

    def toggle_pause(self) -> None:
        if not self.previewing:
            return
        if self.runner.paused:
            self.runner.resume()
        else:
            self.runner.pause()
        self._apply_buttons()

    def go_home(self) -> None:
        """Move the simulated arm to the zero configuration (all joints 0)."""
        if self.previewing or self.arm.is_moving:
            return
        if np.allclose(self.arm.joints(), 0.0):
            self._set_preview_text("Already at home (all joints 0).")
            return
        if self.selected is not None:          # back to the all-views colouring
            self.selected = None
            self._list.clearSelection()
            self._refresh()
        try:
            move = self.arm.move_to(np.zeros(6))
        except MoveRefused as exc:
            self._set_preview_text("Home refused: " + "; ".join(exc.problems), warn=True)
            return
        self._set_preview_text(f"Going home ({move.duration:.1f} s at 1x)")
        self._apply_buttons()

    def _on_move_finished(self, arrived: bool) -> None:
        if not self.previewing:
            if self._preview_label.text().startswith("Going home"):
                self._set_preview_text("At home (all joints 0)." if arrived else "Home move stopped.",
                                       warn=not arrived)
            self._apply_buttons()

    def stop(self) -> None:
        if self.previewing:
            self.runner.stop()
        self.arm.stop()

    def _on_progress(self, text: str) -> None:
        warn = text.startswith("refused")
        self._set_preview_text(text[0].upper() + text[1:], warn=warn)
        self._apply_buttons()

    def _on_preview_finished(self, done: bool) -> None:
        if done:
            self._set_preview_text("Preview done: every move passed the limit and clearance checks.")
        self._apply_buttons()

    def _set_preview_text(self, text: str, warn: bool = False) -> None:
        self._preview_label.setText(text)
        self._preview_label.setStyleSheet(f"color: {BAD_TEXT};" if warn else "")
        self.status = text
        self.status_changed.emit(text)

    def _apply_buttons(self) -> None:
        if not hasattr(self, "_preview_button"):
            return
        locked = self.followed is not None          # the real arm is moving
        running = self.previewing or locked
        self._preview_button.setEnabled(not running and self.range is not None and any(self.enabled))
        self._pause_button.setEnabled(running)
        self._pause_button.setEnabled(self.previewing)
        resume = self.previewing and self.runner.paused
        self._pause_button.setText(" Resume" if resume else " Pause")
        set_icon(self._pause_button, "play" if resume else "pause")
        moving = self.previewing or self.arm.is_moving
        self._stop_button.setEnabled(moving and not locked)
        self._home_button.setEnabled(not moving and not locked)
        for w in (self._unit, *self._xyz, self._range_combo, self._list):
            w.setEnabled(not running)

    # the real arm --------------------------------------------------------------------

    def ticked_views(self) -> list[tuple[str, np.ndarray]]:
        """The views to scan, in order: ticked and without a problem."""
        return [(f"view {k + 1}", q.copy()) for k, (q, on, probs)
                in enumerate(zip(self.poses, self.enabled, self.problems)) if on and not probs]

    def follow(self, arm) -> None:
        """Draw ``arm`` (the real arm) instead of the preview arm and lock the controls;
        None goes back to the preview arm."""
        if arm is self.followed:
            return
        if self.followed is not None:
            self.followed.joints_changed.disconnect(self._draw_arm)
        self.followed = arm
        if arm is not None:
            self.stop()
            self.selected = None
            self._list.clearSelection()
            arm.joints_changed.connect(self._draw_arm)
            self._draw_arm(arm.joints())
            self._set_preview_text("The robot is moving: the view shows the real arm.")
        else:
            self._draw_arm(self.arm.joints())
            self._set_preview_text("Simulation only.")
        self._refresh()

    def shutdown(self) -> None:
        self.stop()


def _box_edges(lo, size) -> np.ndarray:
    hi = lo + size
    c = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
    pairs = [(0, 1), (2, 3), (4, 5), (6, 7), (0, 2), (1, 3), (4, 6), (5, 7), (0, 4), (1, 5), (2, 6), (3, 7)]
    return np.array([c[i] for p in pairs for i in p], dtype=np.float32)


def _sphere_lines(centre, radius, n_lat=7, n_lon=12, steps=48) -> np.ndarray:
    pts = []
    t = np.linspace(0, 2 * np.pi, steps + 1)
    for lat in np.linspace(-np.pi / 2, np.pi / 2, n_lat + 2)[1:-1]:
        ring = np.column_stack([np.cos(lat) * np.cos(t), np.cos(lat) * np.sin(t), np.full_like(t, np.sin(lat))])
        pts += [p for i in range(steps) for p in (ring[i], ring[i + 1])]
    for lon in np.linspace(0, np.pi, n_lon // 2, endpoint=False):
        u = np.linspace(-np.pi / 2, np.pi / 2, steps // 2 + 1)
        for sgn in (1, -1):
            arc = np.column_stack([sgn * np.cos(u) * np.cos(lon), sgn * np.cos(u) * np.sin(lon), np.sin(u)])
            pts += [p for i in range(len(u) - 1) for p in (arc[i], arc[i + 1])]
    return (np.array(pts) * radius + centre).astype(np.float32)


def _frustum(T_cam: np.ndarray, fov_deg, length: float) -> np.ndarray:
    hx, hy = (length * math.tan(math.radians(f / 2)) for f in fov_deg)
    corners = [np.array([sx * hx, sy * hy, length]) for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    o = np.zeros(3)
    local = []
    for i, c in enumerate(corners):
        local += [o, c, c, corners[(i + 1) % 4]]
    local += [o, np.array([0, -hy * 0.6, 0])]    # small tick = image "up"
    pts = np.array(local)
    return (pts @ T_cam[:3, :3].T + T_cam[:3, 3]).astype(np.float32)


def camera_body_lines(T_cam: np.ndarray, size_mm) -> np.ndarray:
    """Edges (24 x 3) of the camera body: a box whose front face is centred on the lens and which
    reaches size_mm[0] back from it (against the view direction); size_mm = depth, width, height."""
    depth, width, height = size_mm
    p = T_cam[:3, 3]
    R = T_cam[:3, :3]
    back, right, up = -R[:, 2], -R[:, 0], -R[:, 1]   # drawn -X, Y, Z (see camera_axes_lines)
    corners = {(i, j, k): p + i * depth * back + j * width / 2 * right + k * height / 2 * up
               for i in (0, 1) for j in (-1, 1) for k in (-1, 1)}
    edges = []
    for a, b in ((c, d) for c in corners for d in corners if c < d):
        if sum(x != y for x, y in zip(a, b)) == 1:      # corners differing in one coordinate
            edges += [corners[a], corners[b]]
    return np.array(edges, np.float32)


def camera_axes_lines(T_cam: np.ndarray, length: float) -> np.ndarray:
    """Segments (6 x 3) from the lens along the drawn camera axes X, Y, Z (see CAM_AXIS_MM):
    X = view direction, Y = right seen facing the lens, Z = camera top. [camera] up_axis_in_flange
    sets the camera's turn about its view axis."""
    p = T_cam[:3, 3]
    R = T_cam[:3, :3]
    axes = (R[:, 2], -R[:, 0], -R[:, 1])        # OpenCV z, -x, -y
    return np.array([[p, p + length * a] for a in axes], np.float32).reshape(6, 3)
