"""Arm simulator window: the arm in 3D, moved through the same ``ArmBackend`` interface
the real arm will use. Pick a pose (or solve IK for a point on the scan sphere) and
watch the arm move there on a synchronised joint trajectory."""

from __future__ import annotations

import math
from dataclasses import replace
from pathlib import Path

import numpy as np
import pyqtgraph.opengl as gl
from PySide6 import QtCore, QtGui, QtWidgets

from ..arm import (ArmBackend, MoveRefused, ScanRunner, SimArm, camera_pose, fk, ik_look_at,
                   load_model, pose_problems, sphere_point)
from ..arm.candidates import Candidate, grid_angles, solve_candidate
from ..arm.planning import model_for_cube, plan_views
from ..arm.coverage import FACES, best_view_cos, patch_quads, seen_counts
from ..arm.safety import arm_points
from .cloud_view import CursorGLViewWidget

ARM_COLOUR = (0.85, 0.85, 0.9, 1.0)
JOINT_COLOUR = (1.0, 0.75, 0.2, 1.0)
CAMERA_COLOUR = (0.3, 0.85, 1.0, 1.0)
BOX_COLOUR = (0.9, 0.45, 0.3, 1.0)
SPHERE_COLOUR = (0.5, 0.5, 0.6, 0.35)
TARGET_COLOUR = (0.4, 1.0, 0.4, 1.0)
WARN_STYLE = "color: #ff6e6e;"
OK_STYLE = "color: #81c784;"
SPEEDS = (1.0, 2.0, 5.0, 10.0)
# Object patches: colour by how many views see the patch clearly (index = count, last = more)
COUNT_COLOURS = np.array([(0.22, 0.22, 0.25, 1.0), (0.95, 0.75, 0.15, 1.0),
                          (0.55, 0.85, 0.30, 1.0), (0.15, 0.65, 0.30, 1.0)], np.float32)
CURRENT_SEEN_COLOUR = (0.3, 0.85, 1.0, 1.0)
GRAZING_SHADE = 0.45      # brightness of patches scanned only at a grazing angle
COV_CURRENT, COV_SELECTED, COV_SCAN, COV_OFF = ("Current camera view", "Selected candidate view",
                                                "Scan poses: views per patch", "Off")
COVERAGE_MODES = (COV_CURRENT, COV_SELECTED, COV_SCAN, COV_OFF)
CAND_OK_COLOUR = (0.3, 0.95, 0.45, 0.95)
CAND_NO_COLOUR = (0.5, 0.5, 0.55, 0.45)
CAND_SEL_COLOUR = (1.0, 0.85, 0.1, 1.0)
CAND_PICK_PX = 14          # a click this close to a dot (screen pixels) selects it
CAND_PER_TICK = 6          # candidates solved per UI tick while the grid is computed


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


class SimWindow(QtWidgets.QMainWindow):
    def __init__(self, config: Path | None = None, arm: ArmBackend | None = None):
        super().__init__()
        self.model = load_model(config)
        self.arm = arm or SimArm(self.model, parent=self)
        self.runner: ScanRunner | None = None
        self.ik_solutions: list[np.ndarray] = []
        self.last_message = ""
        self.setWindowTitle(f"ME470 arm simulator - {self.model.source.name}")
        self.resize(1500, 900)

        splitter = QtWidgets.QSplitter(QtCore.Qt.Orientation.Horizontal)
        splitter.addWidget(self._build_view())
        side = QtWidgets.QScrollArea()
        self._side_scroll = side
        side.setWidget(self._build_side())
        # The mouse wheel / trackpad scrolls the panel; it never changes a dropdown or number box
        for w in side.widget().findChildren(QtWidgets.QComboBox) + \
                side.widget().findChildren(QtWidgets.QAbstractSpinBox):
            w.setFocusPolicy(QtCore.Qt.FocusPolicy.StrongFocus)
            w.installEventFilter(self)
        side.setWidgetResizable(True)
        side.setMinimumWidth(400)
        splitter.addWidget(side)
        splitter.setSizes([1050, 450])
        splitter.setStretchFactor(0, 1)
        self.setCentralWidget(splitter)

        estop = QtGui.QShortcut(QtGui.QKeySequence(QtCore.Qt.Key.Key_Escape), self)
        estop.setContext(QtCore.Qt.ShortcutContext.ApplicationShortcut)
        estop.activated.connect(self.emergency_stop)

        self.arm.joints_changed.connect(self._on_joints)
        self.arm.move_started.connect(self._on_move_started)
        self.arm.move_finished.connect(self._on_move_finished)
        self._on_joints(self.arm.joints())
        self._view.setCameraPosition(pos=QtGui.QVector3D(500, 0, 400), distance=2800,
                                     elevation=22, azimuth=-120)

    def closeEvent(self, ev) -> None:
        # stop background work so a closed window uses no time (candidate grid, moves, scans)
        if hasattr(self, "_cand_timer"):
            self._cand_timer.stop()
            self._cand_todo = []
        if self.runner is not None and self.runner.running:
            self.runner.stop()
        self.arm.stop()
        super().closeEvent(ev)

    def eventFilter(self, obj, ev) -> bool:
        if ev.type() == QtCore.QEvent.Type.Wheel and isinstance(
                obj, (QtWidgets.QComboBox, QtWidgets.QAbstractSpinBox)):
            QtWidgets.QApplication.sendEvent(self._side_scroll.viewport(), ev)   # scroll the panel
            return True                                                           # value unchanged
        return super().eventFilter(obj, ev)

    # 3D view -------------------------------------------------------------------------

    def _build_view(self) -> QtWidgets.QWidget:
        v = CursorGLViewWidget()
        v.setBackgroundColor("#101015")
        m = self.model
        grid = gl.GLGridItem()
        grid.setSize(2400, 2400)
        grid.setSpacing(100, 100)
        grid.translate(600, 0, m.table_z)
        v.addItem(grid)
        self._box_item = gl.GLLinePlotItem(pos=_box_edges(m.box_min, m.box_size), color=BOX_COLOUR,
                                           width=2, mode="lines", antialias=True)
        v.addItem(self._box_item)
        self._patch_item = gl.GLMeshItem(smooth=False, drawEdges=False, glOptions="opaque")
        v.addItem(self._patch_item)
        self._sphere_item = gl.GLLinePlotItem(pos=_sphere_lines(m.scan_center, m.scan_radius),
                                              color=SPHERE_COLOUR, width=1, mode="lines", antialias=True)
        v.addItem(self._sphere_item)
        for axis, colour in ((0, (1, .3, .3, 1)), (1, (.3, 1, .3, 1)), (2, (.4, .6, 1, 1))):
            end = np.zeros((2, 3), np.float32)
            end[1, axis] = 150
            v.addItem(gl.GLLinePlotItem(pos=end, color=colour, width=3))
        self._arm_item = gl.GLLinePlotItem(pos=np.zeros((2, 3)), color=ARM_COLOUR, width=9, antialias=True)
        self._joint_item = gl.GLScatterPlotItem(pos=np.zeros((1, 3)), color=JOINT_COLOUR, size=16)
        self._cam_item = gl.GLLinePlotItem(pos=np.zeros((2, 3)), color=CAMERA_COLOUR, width=2,
                                           mode="lines", antialias=True)
        self._flange_axes = gl.GLLinePlotItem(pos=np.zeros((2, 3)), width=3, mode="lines")
        self._target_item = gl.GLScatterPlotItem(pos=np.zeros((0, 3)), color=TARGET_COLOUR, size=14)
        self._cand_item = gl.GLScatterPlotItem(pos=np.zeros((0, 3)), size=11)
        self._cand_sel_item = gl.GLScatterPlotItem(pos=np.zeros((0, 3)), color=CAND_SEL_COLOUR, size=20)
        self._cand_cam_item = gl.GLLinePlotItem(pos=np.zeros((2, 3)), color=CAND_SEL_COLOUR, width=2,
                                                mode="lines", antialias=True)
        for item in (self._arm_item, self._joint_item, self._cam_item, self._flange_axes,
                     self._target_item, self._cand_item, self._cand_sel_item, self._cand_cam_item):
            v.addItem(item)
        v.clicked.connect(self._on_view_clicked)
        v.double_clicked.connect(self._on_view_double_clicked)
        self._view = v
        box = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(box)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.addWidget(v, 1)
        legend = QtWidgets.QLabel(
            "Base frame at the origin (x red = towards the object, z blue = up). Orange box = object, "
            "grey = scan sphere, cyan = camera view, green dots = reachable candidate views (click = select, "
            "double-click = go). Object faces coloured by coverage (side panel). "
            "Trackpad: two-finger swipe = pan, Shift+swipe = orbit, pinch = zoom. Mouse: drag = orbit, wheel = zoom, Ctrl+drag = pan.")
        legend.setWordWrap(True)
        legend.setContentsMargins(8, 4, 8, 4)
        lay.addWidget(legend)
        return box

    def _draw(self, q: np.ndarray) -> None:
        p = arm_points(self.model, q)
        chain = np.array([p["base"], p["shoulder"], p["elbow"], p["wrist"], p["flange"]], np.float32)
        self._arm_item.setData(pos=chain)
        self._joint_item.setData(pos=chain)
        T_cam = camera_pose(self.model, q)
        self._cam_item.setData(pos=_frustum(T_cam, self.model.fov_deg, self.model.working_distance))
        T6 = fk(self.model, q)
        axes, colours = [], []
        for k, c in enumerate(((1, .3, .3, 1), (.3, 1, .3, 1), (.4, .6, 1, 1))):
            axes += [T6[:3, 3], T6[:3, 3] + 80 * T6[:3, k]]
            colours += [c, c]
        self._flange_axes.setData(pos=np.array(axes, np.float32), color=np.array(colours, np.float32))

    # side panel ----------------------------------------------------------------------

    def _build_side(self) -> QtWidgets.QWidget:
        panel = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(panel)

        self._status = QtWidgets.QLabel("Idle")
        self._status.setWordWrap(True)
        f = self._status.font()
        f.setBold(True)
        f.setPointSizeF(f.pointSizeF() * 1.1)
        self._status.setFont(f)
        lay.addWidget(self._status)
        self._readout = QtWidgets.QLabel()
        self._readout.setWordWrap(True)
        self._readout.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.SystemFont.FixedFont))
        lay.addWidget(self._readout)

        stop = QtWidgets.QPushButton("E-STOP  (Esc)")
        stop.setMinimumHeight(40)
        stop.setStyleSheet("QPushButton { background: #c62828; color: white; font-weight: bold; "
                           "font-size: 15px; }")
        stop.clicked.connect(self.emergency_stop)
        lay.addWidget(stop)

        # poses
        poses = QtWidgets.QGroupBox("Poses (config [poses]; double-click = go)")
        pl = QtWidgets.QVBoxLayout(poses)
        self._pose_list = QtWidgets.QListWidget()
        self._pose_list.setMinimumHeight(150)
        self._pose_list.itemDoubleClicked.connect(lambda _: self.go_selected_pose())
        pl.addWidget(self._pose_list)
        row = QtWidgets.QHBoxLayout()
        go = QtWidgets.QPushButton("Go to pose")
        go.clicked.connect(self.go_selected_pose)
        reload_ = QtWidgets.QPushButton("Reload config")
        reload_.setToolTip("Re-read config/robot.toml (poses, limits, speeds, scene)")
        reload_.clicked.connect(self.reload_config)
        row.addWidget(go)
        row.addWidget(reload_)
        pl.addLayout(row)
        lay.addWidget(poses)

        # scan
        scan = QtWidgets.QGroupBox("Scan sequence (config [scan])")
        sl = QtWidgets.QFormLayout(scan)
        self._scan_button = QtWidgets.QPushButton("Run scan")
        self._scan_button.setStyleSheet("QPushButton:enabled { background: #2e7d32; color: white; "
                                        "font-weight: bold; }")
        self._scan_button.clicked.connect(self.run_scan)
        self._speed = QtWidgets.QComboBox()
        for s in SPEEDS:
            self._speed.addItem(f"{s:g}x real time", s)
        self._speed.setCurrentIndex(max(0, SPEEDS.index(self.model.speed_factor))
                                    if self.model.speed_factor in SPEEDS else 0)
        self._speed.currentIndexChanged.connect(self._on_speed)
        self._on_speed()
        self._scan_label = QtWidgets.QLabel()
        self._scan_label.setWordWrap(True)
        sl.addRow(self._scan_button)
        sl.addRow("Simulation speed", self._speed)
        sl.addRow(self._scan_label)
        lay.addWidget(scan)

        # object coverage
        covbox = QtWidgets.QGroupBox("Object coverage (which parts of the box the camera scans)")
        cl = QtWidgets.QVBoxLayout(covbox)
        self._cov_mode = QtWidgets.QComboBox()
        self._cov_mode.addItems(COVERAGE_MODES)
        self._cov_mode.currentIndexChanged.connect(lambda _: self._update_coverage())
        cl.addWidget(self._cov_mode)
        self._cov_label = QtWidgets.QLabel()
        self._cov_label.setWordWrap(True)
        self._cov_label.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.SystemFont.FixedFont))
        cl.addWidget(self._cov_label)
        lay.addWidget(covbox)

        # object size
        objbox = QtWidgets.QGroupBox("Object: a cube that covers it with some margin")
        ol = QtWidgets.QFormLayout(objbox)
        self._obj_size = QtWidgets.QDoubleSpinBox()
        self._obj_size.setRange(20.0, 800.0)
        self._obj_size.setDecimals(1)
        self._obj_size.setSingleStep(10.0)
        self._obj_size.setSuffix(" mm")
        self._obj_size.setValue(float(self.model.box_size[0]))
        self._obj_size.setToolTip("Edge length. The cube stays on the table at the same x / y; the scan\n"
                                  "sphere and the poses do not change. To keep it, set\n"
                                  "[scene] object_box_size_mm (and object_box_min_mm) in robot.toml.")
        self._obj_size.valueChanged.connect(self.set_object_size)
        ol.addRow("Cube edge", self._obj_size)
        plan = QtWidgets.QPushButton("Plan views for this cube")
        plan.setToolTip("Fits the scan sphere to the cube (camera [planning] camera_to_surface_mm\n"
                        "from the face), recomputes the candidates and chooses the scan poses.\n"
                        "Run scan then runs them. Reload config goes back to robot.toml.")
        plan.clicked.connect(self.plan_for_cube)
        ol.addRow(plan)
        self._plan_label = QtWidgets.QLabel("No plan: Run scan uses [scan] order from robot.toml.")
        self._plan_label.setWordWrap(True)
        self._plan_label.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.SystemFont.FixedFont))
        ol.addRow(self._plan_label)
        lay.addWidget(objbox)

        # candidate views
        candbox = QtWidgets.QGroupBox("Candidate views (dots on the scan sphere)")
        cdl = QtWidgets.QVBoxLayout(candbox)
        self._cand_show = QtWidgets.QCheckBox("Show candidates (green = reachable, grey = not)")
        self._cand_show.setChecked(True)
        self._cand_show.toggled.connect(lambda _: self._draw_candidates())
        cdl.addWidget(self._cand_show)
        self._cand_label = QtWidgets.QLabel()
        self._cand_label.setWordWrap(True)
        self._cand_label.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.SystemFont.FixedFont))
        cdl.addWidget(self._cand_label)
        crow = QtWidgets.QHBoxLayout()
        cgo = QtWidgets.QPushButton("Go to candidate")
        cgo.clicked.connect(self.go_candidate)
        cadd = QtWidgets.QPushButton("Add to poses")
        cadd.setToolTip("Adds it to the list for this session; copy the printed line into\n"
                        "config/robot.toml [poses] to keep it.")
        cadd.clicked.connect(self.add_candidate)
        crow.addWidget(cgo)
        crow.addWidget(cadd)
        cdl.addLayout(crow)
        lay.addWidget(candbox)

        # IK
        ikbox = QtWidgets.QGroupBox("IK: camera on the scan sphere, looking at its centre")
        il = QtWidgets.QFormLayout(ikbox)
        self._elev = self._spin(-30, 90, 50)
        self._azim = self._spin(0, 360, 180)
        self._azim.setToolTip("180 = the side facing the robot; 150 / 210 = 30 deg to either side")
        solve = QtWidgets.QPushButton("Solve IK")
        solve.clicked.connect(self.solve_ik)
        self._ik_list = QtWidgets.QListWidget()
        self._ik_list.setMinimumHeight(110)
        self._ik_list.itemDoubleClicked.connect(lambda _: self.go_ik_solution())
        ik_row = QtWidgets.QHBoxLayout()
        ik_go = QtWidgets.QPushButton("Go to solution")
        ik_go.clicked.connect(self.go_ik_solution)
        ik_add = QtWidgets.QPushButton("Add to poses")
        ik_add.setToolTip("Adds it to the list for this session; copy the printed line into\n"
                          "config/robot.toml [poses] to keep it.")
        ik_add.clicked.connect(self.add_ik_solution)
        ik_row.addWidget(ik_go)
        ik_row.addWidget(ik_add)
        il.addRow("Elevation (deg)", self._elev)
        il.addRow("Azimuth (deg)", self._azim)
        il.addRow(solve)
        il.addRow(self._ik_list)
        il.addRow(ik_row)
        lay.addWidget(ikbox)

        # jog
        jog = QtWidgets.QGroupBox("Joints (deg): set a value, then Move")
        jl = QtWidgets.QGridLayout(jog)
        self._joint_spins: list[QtWidgets.QDoubleSpinBox] = []
        self._joint_now: list[QtWidgets.QLabel] = []
        for i, name in enumerate(self.model.names):
            spin = QtWidgets.QDoubleSpinBox()
            spin.setDecimals(1)
            spin.setSingleStep(5)
            spin.setRange(-180, 180)
            now = QtWidgets.QLabel()
            jl.addWidget(QtWidgets.QLabel(name), i, 0)
            jl.addWidget(spin, i, 1)
            jl.addWidget(now, i, 2)
            self._joint_spins.append(spin)
            self._joint_now.append(now)
        move = QtWidgets.QPushButton("Move")
        move.clicked.connect(self.move_to_spins)
        copy = QtWidgets.QPushButton("Copy current")
        copy.clicked.connect(self._copy_current)
        jl.addWidget(copy, 6, 1)
        jl.addWidget(move, 6, 2)
        lay.addWidget(jog)

        self._log = QtWidgets.QPlainTextEdit()
        self._log.setReadOnly(True)
        self._log.setMaximumBlockCount(300)
        self._log.setFixedHeight(130)
        self._log.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.SystemFont.FixedFont))
        lay.addWidget(self._log)
        lay.addStretch(1)
        self._fill_poses()
        self._update_limits_text()
        self._rebuild_patches()
        self.candidates: list[Candidate] = []
        self.selected_candidate: Candidate | None = None
        self._plan_pending = False
        self.plan = None
        self._cand_timer = QtCore.QTimer(self)
        self._cand_timer.timeout.connect(self._solve_some_candidates)
        self.start_candidates()
        return panel

    @staticmethod
    def _spin(lo, hi, value) -> QtWidgets.QDoubleSpinBox:
        s = QtWidgets.QDoubleSpinBox()
        s.setRange(lo, hi)
        s.setDecimals(1)
        s.setSingleStep(5)
        s.setValue(value)
        return s

    def _fill_poses(self) -> None:
        self._pose_list.clear()
        for name, q in self.model.poses.items():
            item = QtWidgets.QListWidgetItem(f"{name:8s} " + " ".join(f"{v:7.1f}" for v in np.degrees(q)))
            item.setData(QtCore.Qt.ItemDataRole.UserRole, name)
            item.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.SystemFont.FixedFont))
            self._pose_list.addItem(item)
        if self._pose_list.count():
            self._pose_list.setCurrentRow(0)
        order = " -> ".join(self.model.scan_order + ["zero"])
        self._scan_label.setText(f"Order: {order}\nWait {self.model.dwell_s:g} s at each pose.")

    def _update_limits_text(self) -> None:
        for i, spin in enumerate(self._joint_spins):
            lo, hi = np.degrees(self.model.q_min[i]), np.degrees(self.model.q_max[i])
            spin.setToolTip(f"limit {lo:.0f} .. {hi:.0f} deg, max {np.degrees(self.model.v_max[i]):.0f} deg/s")

    # actions -------------------------------------------------------------------------

    def log(self, text: str) -> None:
        self.last_message = text
        self._log.appendPlainText(text)

    def _set_status(self, text: str, warn: bool = False) -> None:
        self._status.setText(text)
        self._status.setStyleSheet(WARN_STYLE if warn else "")

    def move_to(self, q, label: str) -> bool:
        try:
            move = self.arm.move_to(q)
        except MoveRefused as exc:
            self._set_status(f"Refused: {label}", warn=True)
            for p in exc.problems:
                self.log(f"REFUSED {label}: {p}")
            return False
        self.log(f"-> {label}: {move.duration:.1f} s, peak "
                 + " ".join(f"{v:.0f}" for v in np.degrees(move.peak_speed())) + " deg/s")
        return True

    def go_selected_pose(self) -> None:
        item = self._pose_list.currentItem()
        if item is None:
            return
        name = item.data(QtCore.Qt.ItemDataRole.UserRole)
        self.move_to(self.model.poses[name], name)

    def move_to_spins(self) -> None:
        q = np.radians([s.value() for s in self._joint_spins])
        self.move_to(q, "joint values")

    def _copy_current(self) -> None:
        for s, v in zip(self._joint_spins, np.degrees(self.arm.joints())):
            s.setValue(v)

    def solve_ik(self) -> None:
        target = sphere_point(self.model, self._elev.value(), self._azim.value())
        self._target_item.setData(pos=target[None, :].astype(np.float32))
        sols = ik_look_at(self.model, target, self.model.scan_center, q_ref=self.arm.joints())
        self.ik_solutions = sols
        self._ik_list.clear()
        if not sols:
            self.log(f"IK: no solution within the joint limits at elevation {self._elev.value():g}, "
                     f"azimuth {self._azim.value():g}")
            return
        for q in sols:
            problems = pose_problems(self.model, q)
            text = " ".join(f"{v:7.1f}" for v in np.degrees(q)) + ("   ! " + problems[0] if problems else "")
            item = QtWidgets.QListWidgetItem(text)
            item.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.SystemFont.FixedFont))
            if problems:
                item.setForeground(QtGui.QColor("#ff8a80"))
            self._ik_list.addItem(item)
        self._ik_list.setCurrentRow(0)
        self.log(f"IK: {len(sols)} solution(s), closest to the current pose first")

    def _selected_ik(self):
        row = self._ik_list.currentRow()
        return self.ik_solutions[row] if 0 <= row < len(self.ik_solutions) else None

    def go_ik_solution(self) -> None:
        q = self._selected_ik()
        if q is not None:
            self.move_to(q, f"IK e{self._elev.value():g} a{self._azim.value():g}")

    def add_ik_solution(self) -> None:
        q = self._selected_ik()
        if q is None:
            return
        name = f"ik_e{self._elev.value():g}_a{self._azim.value():g}"
        self.model.poses[name] = q
        self._fill_poses()
        line = f'{name} = [{", ".join(f"{v:.2f}" for v in np.degrees(q))}]'
        QtWidgets.QApplication.clipboard().setText(line)
        self.log(f"added {name} (copied for robot.toml): {line}")

    def run_scan(self) -> None:
        if self.runner is not None and self.runner.running:
            return
        missing = [n for n in self.model.scan_order if n not in self.model.poses]
        if missing:
            self.log(f"scan order names unknown poses: {missing}")
            return
        poses = [(n, self.model.poses[n]) for n in self.model.scan_order]
        poses.append(("zero", np.zeros(6)))
        self.runner = ScanRunner(self.arm, poses, self.model.dwell_s, self)
        self.runner.progress.connect(lambda t: (self.log(t), self._set_status(t)))
        self.runner.finished.connect(self._on_scan_finished)
        self._scan_button.setEnabled(False)
        self.runner.start()

    def _on_scan_finished(self, done: bool) -> None:
        self._scan_button.setEnabled(True)
        self._set_status("Scan done" if done else "Scan stopped", warn=not done)

    def emergency_stop(self) -> None:
        if self.runner is not None and self.runner.running:
            self.runner.stop()
        self.arm.stop()
        self.log("E-STOP")
        self._set_status("E-STOP: arm stopped where it is", warn=True)

    def reload_config(self) -> None:
        if self.arm.is_moving:
            self.log("stop the arm before reloading")
            return
        try:
            model = load_model(self.model.source)
        except Exception as exc:
            self.log(f"config error: {exc}")
            return
        self.model = model
        self.arm.model = model
        self._sphere_item.setData(pos=_sphere_lines(model.scan_center, model.scan_radius))
        self._box_item.setData(pos=_box_edges(model.box_min, model.box_size))
        self._obj_size.blockSignals(True)
        self._obj_size.setValue(float(model.box_size[0]))
        self._obj_size.blockSignals(False)
        self._fill_poses()
        self._update_limits_text()
        self._rebuild_patches()
        self._on_joints(self.arm.joints())
        self.start_candidates()
        self.plan = None
        self._plan_pending = False
        self._plan_label.setText("No plan: Run scan uses [scan] order from robot.toml.")
        self._plan_label.setStyleSheet("")
        self.log(f"reloaded {model.source}")

    def _on_speed(self, *_) -> None:
        if isinstance(self.arm, SimArm):
            self.arm.speed_factor = float(self._speed.currentData())

    def set_object_size(self, edge_mm: float) -> None:
        """Resize the cube for this session, keeping its x / y centre, standing on the table."""
        m = self.model
        centre = m.box_min + m.box_size / 2
        m.box_size = np.full(3, float(edge_mm))
        m.box_min = np.array([centre[0] - edge_mm / 2, centre[1] - edge_mm / 2, m.table_z])
        self._box_item.setData(pos=_box_edges(m.box_min, m.box_size))
        self._rebuild_patches()
        self._on_joints(self.arm.joints())
        self.log(f"object: cube {edge_mm:g} mm (this session only)")

    # object coverage ---------------------------------------------------------------

    def _rebuild_patches(self) -> None:
        quads = patch_quads(self.model, self.model.patch_mm)
        n = len(quads)
        self._patch_verts = quads.reshape(-1, 3).astype(np.float32)
        base = 4 * np.arange(n)[:, None]
        self._patch_faces = np.concatenate([base + [0, 1, 2], base + [0, 2, 3]]).astype(np.int32)
        self._update_coverage()

    def _coverage_poses(self, mode: str) -> list[np.ndarray]:
        if mode == COV_CURRENT:
            return [camera_pose(self.model, self.arm.joints())]
        if mode == COV_SELECTED:
            c = self.selected_candidate
            return [camera_pose(self.model, c.closest_to(self.arm.joints()))] if c and c.reachable else []
        return [camera_pose(self.model, self.model.poses[n]) for n in self.model.scan_order
                if n in self.model.poses]

    def coverage_counts(self, current: bool = False, mode: str | None = None) -> dict[str, np.ndarray]:
        """Views scanning each patch: of the scan poses, the current camera or the selected candidate."""
        mode = mode or (COV_CURRENT if current else COV_SCAN)
        return seen_counts(self.model, self._coverage_poses(mode))

    def _update_coverage(self) -> None:
        if not hasattr(self, "_patch_verts"):
            return
        mode = self._cov_mode.currentText()
        if mode == COV_OFF:
            self._patch_item.setVisible(False)
            self._cov_label.setText("Off")
            return
        single = mode != COV_SCAN
        m = self.model
        poses = self._coverage_poses(mode)
        counts = seen_counts(m, poses)
        best = best_view_cos(m, poses)
        c = np.concatenate(list(counts.values()))
        clear = np.concatenate(list(best.values())) >= math.cos(math.radians(m.good_incidence_deg))
        if single:
            colours = np.where((c > 0)[:, None], CURRENT_SEEN_COLOUR, COUNT_COLOURS[0]).astype(np.float32)
        else:
            colours = COUNT_COLOURS[np.minimum(c, len(COUNT_COLOURS) - 1)].copy()
        dim = (c > 0) & ~clear                                    # scanned, but only at a grazing angle
        colours[dim, :3] *= GRAZING_SHADE
        face_colours = np.concatenate([colours, colours])        # two triangles per patch
        self._patch_item.setMeshData(vertexes=self._patch_verts, faces=self._patch_faces,
                                     faceColors=face_colours)
        self._patch_item.setVisible(True)
        lines = [f"scanned = inside the FOV, facing the camera (within {m.max_incidence_deg:g} deg)",
                 f"darker = only seen more than {m.good_incidence_deg:g} deg off the face normal"]
        if mode == COV_CURRENT:
            lines.append("cyan = scanned by the camera now, grey = not")
        elif mode == COV_SELECTED:
            lines.append("cyan = what the selected candidate would scan" if poses
                         else "no reachable candidate selected: click a green dot")
        else:
            lines.append(f"{len(m.scan_order)} scan poses. grey 0, yellow 1, light green 2, green 3+ views")
        lines.append(f"{'face':<20}{'scanned':>8}{'<=' + format(m.good_incidence_deg, 'g') + ' deg':>9}"
                     + ("" if single else f"{'2+ views':>9}"))
        for (name, _), cnt, bc in zip(FACES, counts.values(), best.values()):
            ok = bc >= math.cos(math.radians(m.good_incidence_deg))
            row = f"{name:<20}{100 * np.mean(cnt > 0):7.0f}%{100 * np.mean((cnt > 0) & ok):8.0f}%"
            if not single:
                row += f"{100 * np.mean(cnt > 1):8.0f}%"
            lines.append(row)
        self._cov_label.setText("\n".join(lines))

    # scan planning -------------------------------------------------------------------

    def plan_for_cube(self) -> None:
        if self.arm.is_moving or (self.runner is not None and self.runner.running):
            self.log("stop the arm before planning")
            return
        edge = float(self._obj_size.value())
        model = model_for_cube(self.model, edge)
        model.poses = {n: q for n, q in self.model.poses.items() if not n.startswith("plan_")}
        self.model = model
        self.arm.model = model
        self._sphere_item.setData(pos=_sphere_lines(model.scan_center, model.scan_radius))
        self._box_item.setData(pos=_box_edges(model.box_min, model.box_size))
        self._rebuild_patches()
        self._on_joints(self.arm.joints())
        self._plan_pending = True
        self._plan_label.setText(f"planning for a {edge:g} mm cube: computing candidates ...")
        self.start_candidates()

    def _finish_plan(self) -> None:
        self._plan_pending = False
        m = self.model
        plan = plan_views(m, self.candidates)
        self.plan = plan
        names = [f"plan_{k + 1}" for k in range(len(plan.views))]
        for n, v in zip(names, plan.views):
            m.poses[n] = v.q
        m.scan_order = names
        self._fill_poses()
        self._cov_mode.setCurrentText(COV_SCAN)
        self._update_coverage()
        lines = [f"cube {m.box_size[0]:g} mm, sphere radius {m.scan_radius:.1f} mm "
                 f"(camera {m.camera_to_surface:g} mm from the face)",
                 f"{len(names)} views, {100 * plan.covered:.0f}% of the cube surface scanned"
                 " (the far face is out of reach: at most 80%)"]
        for n, v in zip(names, plan.views):
            lines.append(f"{n}: elev {v.candidate.elevation_deg:g} azim {v.candidate.azimuth_deg:g}"
                         f"  adds {100 * v.gain:.0f}%  overlap {100 * v.overlap:.0f}%")
        if plan.move_problems:
            lines.append("! moves: " + "; ".join(plan.move_problems))
        lines.append("Run scan runs this plan. Reload config = back to robot.toml.")
        self._plan_label.setText("\n".join(lines))
        self._plan_label.setStyleSheet(WARN_STYLE if plan.move_problems else "")
        self.log(f"plan: {len(names)} views for a {m.box_size[0]:g} mm cube")

    # candidate views -----------------------------------------------------------------

    def start_candidates(self) -> None:
        """(Re)compute the candidate grid a few points per UI tick, so the window stays live.
        Checked against the config's [scene] box (the largest object), not a resized cube."""
        self._cand_model = replace(self.model)
        self._cand_todo = grid_angles(self._cand_model)
        self._cand_total = len(self._cand_todo)
        self.candidates = []
        self.selected_candidate = None
        self._cand_timer.start(0)
        self._show_selected()

    def _solve_some_candidates(self) -> None:
        for _ in range(CAND_PER_TICK):
            if not self._cand_todo:
                self._cand_timer.stop()
                break
            e, a = self._cand_todo.pop(0)
            self.candidates.append(solve_candidate(self._cand_model, e, a))
        self._draw_candidates()
        if not self._cand_todo:
            self._show_selected()
            if self._plan_pending:
                self._finish_plan()

    @property
    def candidates_ready(self) -> bool:
        return not self._cand_todo

    def _draw_candidates(self) -> None:
        if not self.candidates or not self._cand_show.isChecked():
            self._cand_item.setData(pos=np.zeros((0, 3)))
            self._cand_item.setVisible(False)
        else:
            pts = np.array([c.point for c in self.candidates], np.float32)
            col = np.array([CAND_OK_COLOUR if c.reachable else CAND_NO_COLOUR for c in self.candidates],
                           np.float32)
            size = np.array([11.0 if c.reachable else 7.0 for c in self.candidates], np.float32)
            self._cand_item.setData(pos=pts, color=col, size=size)
            self._cand_item.setVisible(True)
        if not self._cand_todo:
            return
        self._cand_label.setText(f"computing {len(self.candidates)} / {self._cand_total} ...")

    def candidate_at(self, pos: QtCore.QPointF) -> Candidate | None:
        """The candidate dot nearest a click, within CAND_PICK_PX; nearest to the eye wins ties."""
        if not self.candidates or not self._cand_show.isChecked():
            return None
        xy, depth = self._view.project(np.array([c.point for c in self.candidates]))
        d = np.hypot(xy[:, 0] - pos.x(), xy[:, 1] - pos.y())
        d[depth <= 0] = np.inf
        i = int(np.argmin(d))
        return self.candidates[i] if d[i] <= CAND_PICK_PX else None

    def select_candidate(self, cand: Candidate | None) -> None:
        self.selected_candidate = cand
        if cand is not None and cand.reachable and self._cov_mode.currentText() != COV_OFF:
            self._cov_mode.setCurrentText(COV_SELECTED)
        elif cand is None and self._cov_mode.currentText() == COV_SELECTED:
            self._cov_mode.setCurrentText(COV_CURRENT)
        self._show_selected()
        self._update_coverage()

    def _show_selected(self) -> None:
        c = self.selected_candidate
        n_ok = sum(x.reachable for x in self.candidates)
        head = (f"{len(self.candidates)} candidates, {n_ok} reachable"
                f" (elevations {', '.join(f'{e:g}' for e in self.model.cand_elevations)};"
                f" azimuth step {self.model.cand_azimuth_step:g}; 180 = robot side)")
        if c is None:
            self._cand_sel_item.setData(pos=np.zeros((0, 3)))
            self._cand_cam_item.setData(pos=np.zeros((2, 3)))
            self._cand_cam_item.setVisible(False)
            self._cand_label.setText(head + "\nClick a dot in the 3D view to select it.")
            return
        self._cand_sel_item.setData(pos=c.point[None, :].astype(np.float32))
        text = f"{head}\nselected: elevation {c.elevation_deg:g}, azimuth {c.azimuth_deg:g}"
        if c.reachable:
            q = c.closest_to(self.arm.joints())
            T = camera_pose(self.model, q)
            self._cand_cam_item.setData(pos=_frustum(T, self.model.fov_deg, self.model.working_distance))
            self._cand_cam_item.setVisible(True)
            text += (f" ({len(c.solutions)} solution(s))\njoints " +
                     " ".join(f"{v:.1f}" for v in np.degrees(q)))
        else:
            self._cand_cam_item.setVisible(False)
            text += "\nnot reachable (joint limits or clearance)"
        self._cand_label.setText(text)

    def _on_view_clicked(self, pos: QtCore.QPointF) -> None:
        cand = self.candidate_at(pos)
        if cand is None:
            return
        if cand is self.selected_candidate:                # second click: deselect
            self.select_candidate(None)
        else:
            self.select_candidate(cand)

    def _on_view_double_clicked(self, pos: QtCore.QPointF) -> None:
        cand = self.candidate_at(pos)
        if cand is not None:
            self.select_candidate(cand)
            self.go_candidate()

    def go_candidate(self) -> None:
        c = self.selected_candidate
        if c is None:
            self.log("no candidate selected")
            return
        if not c.reachable:
            self.log(f"{c.name}: not reachable")
            return
        self.move_to(c.closest_to(self.arm.joints()), c.name)

    def add_candidate(self) -> None:
        c = self.selected_candidate
        if c is None or not c.reachable:
            return
        q = c.closest_to(self.arm.joints())
        self.model.poses[c.name] = q
        self._fill_poses()
        line = f'{c.name} = [{", ".join(f"{v:.2f}" for v in np.degrees(q))}]'
        QtWidgets.QApplication.clipboard().setText(line)
        self.log(f"added {c.name} (copied for robot.toml): {line}")

    # arm events ----------------------------------------------------------------------

    def _on_joints(self, q: np.ndarray) -> None:
        self._draw(q)
        if hasattr(self, "_cov_mode") and self._cov_mode.currentText() == COV_CURRENT:
            self._update_coverage()
        if getattr(self, "selected_candidate", None) is not None and not self.arm.is_moving:
            self._show_selected()
        deg = np.degrees(q)
        for i, label in enumerate(self._joint_now):
            near = (q[i] - self.model.q_min[i] < math.radians(3)) or (self.model.q_max[i] - q[i] < math.radians(3))
            label.setText(f"now {deg[i]:+7.1f}")
            label.setStyleSheet(WARN_STYLE if near else "")
        T = camera_pose(self.model, q)
        cam = T[:3, 3]
        to_c = self.model.scan_center - cam
        dist = np.linalg.norm(to_c)
        point_err = math.degrees(math.acos(np.clip(np.dot(T[:3, 2], to_c / dist), -1, 1)))
        problems = pose_problems(self.model, q)
        self._readout.setText(
            f"camera  x {cam[0]:7.1f}  y {cam[1]:7.1f}  z {cam[2]:7.1f} mm\n"
            f"to scan centre {dist:6.1f} mm (sphere {self.model.scan_radius:.0f}), "
            f"off-axis {point_err:5.1f} deg\n"
            + ("! " + "; ".join(problems) if problems else "pose OK"))
        self._readout.setStyleSheet(WARN_STYLE if problems else OK_STYLE)

    def _on_move_started(self, move) -> None:
        self._set_status(f"Moving ({move.duration:.1f} s at 1x)")

    def _on_move_finished(self, arrived: bool) -> None:
        if self.runner is None or not self.runner.running:
            self._set_status("Arrived" if arrived else "Stopped", warn=not arrived)


def run_sim(config: Path | None = None, screenshot: Path | None = None,
            duration_s: float | None = None) -> int:
    import sys

    from . import _dark_palette

    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication(sys.argv[:1])
    app.setStyle("Fusion")
    app.setPalette(_dark_palette(QtGui))
    window = SimWindow(config)
    window.show()
    if duration_s is not None:
        def finish():
            if screenshot is not None:
                window.grab().save(str(screenshot))
            window.close()
        QtCore.QTimer.singleShot(int(duration_s * 1000), finish)
    return app.exec()
