"""Operator window.

Two rounded islands on a black backdrop, each under folder tabs. Left: the viewer ("Live
Feed" / "Scan Path"; beside the tabs the latest message and the camera / robot status): the
live point cloud, or the arm, the object and the scan views. Live readouts and the legend
sit over the view's bottom edge. Right: four pages, "Scan Path" (object size, scan views,
preview), "Robot Control" (the robot, E-STOP with the run buttons), "Camera" (stream,
captures, camera settings) and "Display" (what the live view shows). While the
robot moves the pages are locked to Robot Control, so E-STOP stays in sight. The pages are
made of flat sections that fold with a click.
"""

from __future__ import annotations

import logging
from pathlib import Path

import numpy as np
import pyqtgraph as pg
from PySide6 import QtCore, QtGui, QtWidgets

from ..camera import Camera, CameraInfo, CapturePaths, ControlSpec, Frame, add_capture_file
from ..camera.config import SETTING_GROUPS
from ..arm import load_model
from ..robot.hardware import load_hardware
from ..robot.teensy import Opener, open_serial
from .acquisition import AcquisitionThread
from .fused_view import show_fused_cloud
from .robot_panel import MOVING_STATES, RobotPanel
from .scan_recorder import ScanRecorder
from .theme import (AMBER, GREEN, RED, TEXT_FAINT, TEXT_MUTED, VIEWER_BG, ComboBox,
                    LegendOverlay, Section, TabStrip, GripSplitter, match_title_bar, mono_font, pin,
                    set_role, set_variant, swatch, tabbed_island)

log = logging.getLogger(__name__)

pg.setConfigOptions(imageAxisOrder="row-major")

# Depth is a magnitude, so it gets one perceptually uniform ramp (near = bright).
# The 3D view uses it. Entry 0 is reserved for "no depth".
DEPTH_COLORMAP = pg.colormap.get("viridis")
DEPTH_COLORMAP.reverse()
DEPTH_LUT = np.zeros((256, 3), dtype=np.uint8)
DEPTH_LUT[1:] = DEPTH_COLORMAP.getLookupTable(0.0, 1.0, 255)[:, :3]
POINT_COLOURS = np.ones((256, 4), dtype=np.float32)
POINT_COLOURS[:, :3] = DEPTH_LUT / 255.0

RAW_COUNTS = np.arange(65536, dtype=np.float32)

# How often the UI checks for a new frame. Kept short because an idle check is
# nearly free and drawing is already paced by the display's refresh.
REFRESH_INTERVAL_MS = 10
CENTRE_WINDOW_PX = 10  # half-size of the patch behind the centre-distance readout
POINT_STEPS = (1, 2, 3, 4, 6, 8)
AXIS_LENGTH_M = 0.1
CLIP_SLIDER_MAX_MM = 3000  # the spin boxes beside the sliders go further, up to 10 m
VALUE_WIDGETS = (QtWidgets.QComboBox, QtWidgets.QAbstractSpinBox,
                 QtWidgets.QAbstractSlider)   # the wheel never changes these
CHIP_COLOURS = {"ok": GREEN, "busy": AMBER, "off": TEXT_FAINT, "bad": RED}
WINDOW_TITLE = "3D Reconstruction Software"
MESSAGE_CHARS = 70    # the message over the viewer is cut to this length
SIDE_PAGES = ("Scan Path", "Robot Control", "Camera", "Display")
ROBOT_PAGE = 1
CAMERA_INFO = ("Capture frame saves the current frame (point cloud, metadata and a screenshot "
               "of this window) to the capture folder.\n\nHover over a camera setting below for "
               "what it does. Changing one briefly restarts the stream.")
CLIP_INFO = ("Hides points outside the range in the 3D view. Display only: captures still save "
             "every point. To drop points from the data, use the camera's distance limits.")
COLOUR_INFO = ("Depth range the colours span. Points outside it keep the end colours; nothing "
               "is hidden.")
CAMERA_LEGEND_HTML = (
    "<b>Axes</b> (camera frame at the origin)<br>"
    f"{swatch('#e64040', 'X')} &nbsp; {swatch('#4dcc4d', 'Y (down)')} &nbsp; "
    f"{swatch('#598cff', 'Z (forward)')}<br><br>"
    "<b>Colour</b>: depth, near = bright<br><br>"
    "<b>Controls</b> (about the point under the cursor)<br>"
    "Drag = orbit, scroll = zoom, Ctrl+drag or middle-drag = pan")

# Label and tooltip for each camera setting, paraphrasing LUCID's HPN003S
# technical reference. Settings not listed here are shown by their feature name.
SETTING_INFO = {
    "Scan3dOperatingMode": (
        "Operating mode",
        "Working distance and modulation frequency.\n"
        "Dual-frequency modes run at about half the frame rate."),
    "Scan3dHDRMode": (
        "HDR mode",
        "Fuses 62.5, 250 and 1000 µs exposures, for scenes with both bright and dark parts.\n"
        "Low-noise modes also average several 1000 µs exposures, at 5 down to 0.88 fps.\n"
        "While HDR is on, image accumulation is unavailable."),
    "ExposureTimeSelector": (
        "Exposure",
        "Longer for far or dark targets; shorter if bright parts saturate\n"
        "(holes in the point cloud)."),
    "ConversionGain": (
        "Gain",
        "High gain for far or dark targets. It amplifies noise as well."),
    "Scan3dImageAccumulation": (
        "Accumulation",
        "Averages this many frames: less noise, and a frame rate lower by the same factor."),
    "Scan3dSpatialFilterEnable": (
        "Spatial filter",
        "Smooths depth across neighbouring pixels. Lowers noise but can soften edges."),
    "Scan3dFlyingPixelsRemovalEnable": (
        "Flying pixel filter",
        "Removes pixels whose depth jumps away from their neighbours,\n"
        "such as the stray points along object edges."),
    "Scan3dFlyingPixelsDistanceThreshold": (
        "Flying pixel threshold (mm)",
        "Depth jump that marks a pixel as flying. LUCID's example uses 20 mm."),
    "Scan3dConfidenceThresholdEnable": (
        "Confidence filter",
        "Drops pixels whose return is too weak to trust.\n"
        "While it is on, saturated pixels are dropped too."),
    "Scan3dConfidenceThresholdMin": (
        "Confidence minimum",
        "Pixels below this confidence are dropped. Higher: fewer but more reliable points."),
    "Scan3dDistanceMin": (
        "Minimum distance (mm)",
        "Radial distance below which the camera drops points. A non-zero minimum\n"
        "also moves the distance at which the operating mode's range wraps around."),
    "Scan3dDistanceMax": (
        "Maximum distance (mm)",
        "Radial distance beyond which the camera drops points."),
}
# A threshold only matters while its filter is switched on.
SETTING_PARENTS = {
    "Scan3dFlyingPixelsDistanceThreshold": "Scan3dFlyingPixelsRemovalEnable",
    "Scan3dConfidenceThresholdMin": "Scan3dConfidenceThresholdEnable",
}
GROUP_NOTES = {
    "Distance limits (removes points)":
        "Applied in the camera: points outside the limits are not saved. "
        "To hide points without losing them, use Hide points on the Display page.",
}
# Settings shown as a slider beside a spin box, and the setting each must not
# cross: +1 for a minimum that must stay at or below its partner, -1 for a maximum.
SLIDER_LIMITS = {
    "Scan3dDistanceMin": ("Scan3dDistanceMax", +1),
    "Scan3dDistanceMax": ("Scan3dDistanceMin", -1),
}


def to_display(points_m: np.ndarray) -> np.ndarray:
    """Camera frame (X right, Y down, Z forward) to the 3D view's Z-up frame.

    Display only: nothing measured or saved goes through this.
    """
    display = np.empty(points_m.shape, dtype=np.float32)
    display[:, 0] = points_m[:, 0]
    display[:, 1] = points_m[:, 2]
    display[:, 2] = -points_m[:, 1]
    return display


def depth_colour_indices(frame: Frame, near_m: float, far_m: float,
                         shown: np.ndarray | None = None) -> np.ndarray:
    """Each pixel's row in ``DEPTH_LUT``: 0 for no depth, 1-255 from near to far.

    Colouring goes through a table over all 65536 raw Z counts, which is far
    cheaper per frame than arithmetic on every pixel. Pixels outside ``shown``
    (default: the valid ones) get 0, like pixels without depth.
    """
    z_m = (RAW_COUNTS * frame.transform.scale_mm[2] + frame.transform.offset_mm[2]) / 1000.0
    span = max(far_m - near_m, 1e-6)
    table = (1.0 + np.clip((z_m - near_m) * (254.0 / span), 0.0, 254.0)).astype(np.uint8)
    indices = table[frame.raw[..., 2]]
    indices[~(frame.valid if shown is None else shown)] = 0
    return indices


def clip_mask(frame: Frame, z_min_m: float, z_max_m: float) -> np.ndarray:
    """Valid pixels whose depth lies within ``[z_min_m, z_max_m]``.

    Display only: captures are saved from the frame itself, so they keep every point.
    """
    z_m = frame.xyz_m[..., 2]
    return frame.valid & (z_m >= z_min_m) & (z_m <= z_max_m)


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self, camera: Camera, capture_dir: Path, fused_cloud: Path | None = None,
                 robot_port: str | None = None, serial_opener: Opener = open_serial,
                 can_port: str | None = None, chain_opener=None, chain_modes=None,
                 arm_config: Path | None = None, hardware=None):
        super().__init__()
        self.setWindowTitle(WINDOW_TITLE)
        self.resize(1560, 900)
        self._arm_config = arm_config
        self._capture_dir = Path(capture_dir)
        self._hardware = hardware          # tests pass a calibrated one; default: from the config

        self._frame: Frame | None = None
        self._depth_range: tuple[float, float] | None = None
        self._view_initialised = False
        self._failed = False
        self._control_widgets: dict[str, QtWidgets.QWidget] = {}
        self._control_values: dict[str, object] = {}  # as last reported by the camera
        self.frames_shown = 0
        self.last_capture: CapturePaths | None = None
        self.fused_cloud_path = fused_cloud
        self.fused_window = None
        self._robot_port = robot_port
        self._serial_opener = serial_opener
        self._can_args = {"can_port": can_port}
        if chain_opener is not None:
            self._can_args["chain_opener"] = chain_opener
        if chain_modes is not None:
            self._can_args["chain_modes"] = chain_modes

        self._forwarding_wheel = False
        self._cloud_stale = False
        self._build_ui(camera)
        # The wheel / trackpad never changes a value (dropdown, number box, slider): values
        # change by clicking only. Camera settings are rebuilt later, so the filter sits on
        # the application, not on each widget.
        QtWidgets.QApplication.instance().installEventFilter(self)

        self._thread = AcquisitionThread(camera, capture_dir, self)
        self._thread.opened.connect(self._on_opened)
        self._thread.controls_changed.connect(self._set_controls)
        self._thread.streaming_changed.connect(self._on_streaming_changed)
        self._thread.capture_saved.connect(self._on_capture_saved)
        self._thread.warning.connect(lambda text: self.statusBar().showMessage(text, 5000))
        self._thread.failed.connect(self._on_failed)
        # Run scan: one capture + robot state per view, in its own scan folder
        self.scan_recorder = ScanRecorder(self._thread, self._capture_dir, self.scan_plan, self)
        self.scan_recorder.message.connect(self._robot_panel._append)
        self.scan_recorder.message.connect(lambda text: self.statusBar().showMessage(text, 5000))
        self._robot_panel.scan_started.connect(self.scan_recorder.start)
        self._thread.start()

        self._timer = QtCore.QTimer(self)
        self._timer.setTimerType(QtCore.Qt.TimerType.PreciseTimer)   # even frame pacing
        self._timer.timeout.connect(self._refresh)
        self._timer.start(REFRESH_INTERVAL_MS)

    # construction ------------------------------------------------------------

    def _build_ui(self, camera: Camera) -> None:
        self._banner = QtWidgets.QLabel()
        self._banner.setObjectName("banner")
        self._banner.setWordWrap(True)
        self._banner.hide()

        self._fps_label = QtWidgets.QLabel("-- fps")
        self._frame_label = QtWidgets.QLabel("frame --")
        self._valid_label = QtWidgets.QLabel("valid --")
        self._centre_label = QtWidgets.QLabel("centre --")

        self._main_tabs = QtWidgets.QTabWidget()
        self._main_tabs.setDocumentMode(True)
        self._main_tabs.addTab(self._build_cloud_view(), "Live Feed")
        self._main_tabs.addTab(self._build_scan_plan(), "Scan Path")
        self._main_tabs.currentChanged.connect(self._on_view_changed)

        side_panel = self._build_side_panel(camera)
        splitter = self._splitter = GripSplitter(QtCore.Qt.Orientation.Horizontal)
        splitter.setHandleWidth(10)      # the gap between the two islands; drag it to resize
        splitter.addWidget(self._build_viewer())
        splitter.addWidget(side_panel)
        splitter.setSizes([1560 - side_panel.minimumWidth(), side_panel.minimumWidth()])
        splitter.setStretchFactor(0, 1)
        splitter.setCollapsible(1, False)

        central = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(central)
        layout.setContentsMargins(8, 4, 8, 8)
        layout.setSpacing(6)
        layout.addWidget(self._banner)
        layout.addWidget(splitter, 1)
        self.setCentralWidget(central)
        self._set_chip(self._camera_chip, "Camera", "connecting", "busy")
        self._update_robot_chip()
        # Start with the focus on the view: a focused box in the side panel would scroll it.
        self._main_tabs.setFocus()

        # Messages go to the label beside the viewer's tabs; the status bar itself stays hidden so
        # the views reach the bottom of the window.
        self.statusBar().messageChanged.connect(self._show_message)
        self.statusBar().hide()
        self.statusBar().showMessage("Connecting to the camera...")

    def _build_status(self) -> QtWidgets.QWidget:
        """Beside the viewer's tabs: the latest message and the camera / robot status."""
        status = QtWidgets.QWidget()
        bar = QtWidgets.QHBoxLayout(status)
        bar.setContentsMargins(14, 0, 10, 0)
        bar.setSpacing(14)
        self._message_label = QtWidgets.QLabel()
        self._message_label.setObjectName("navMessage")
        self._message_label.setAlignment(QtCore.Qt.AlignmentFlag.AlignRight
                                         | QtCore.Qt.AlignmentFlag.AlignVCenter)
        self._message_label.setSizePolicy(QtWidgets.QSizePolicy.Policy.Ignored,
                                          QtWidgets.QSizePolicy.Policy.Preferred)
        bar.addWidget(self._message_label, 1)
        self._camera_chip = QtWidgets.QLabel()
        self._robot_chip = QtWidgets.QLabel()
        for chip in (self._camera_chip, self._robot_chip):
            chip.setObjectName("chip")
            bar.addWidget(chip)
        for key, tabs, index in (("Ctrl+1", self._main_tabs, 0), ("Ctrl+2", self._main_tabs, 1)):
            shortcut = QtGui.QShortcut(QtGui.QKeySequence(key), self)
            shortcut.activated.connect(lambda tabs=tabs, index=index: tabs.setCurrentIndex(index))
        return status

    def showEvent(self, event) -> None:
        super().showEvent(event)
        match_title_bar(self)      # the title bar takes the backdrop colour (Windows 11)

    def _build_viewer(self) -> QtWidgets.QWidget:
        """The viewer island: the 3D views under their folder tabs."""
        viewer = QtWidgets.QFrame()
        viewer.setObjectName("island")
        layout = QtWidgets.QVBoxLayout(viewer)
        # the 3D view is a plain rectangle: the margin keeps it out of the round corners
        layout.setContentsMargins(6, 6, 6, 6)
        layout.setSpacing(0)
        layout.addWidget(self._main_tabs, 1)

        self._nav = TabStrip(self._main_tabs)
        self._nav.setTabToolTip(0, "Live 3D point cloud from the camera  (Ctrl+1)")
        self._nav.setTabToolTip(1, "The arm, the object and the scan views in 3D,\n"
                                   "simulation only  (Ctrl+2)")
        box = tabbed_island(self._nav, viewer, self._build_status())
        box.setMinimumWidth(520)
        return box

    def _on_view_changed(self, index: int) -> None:
        if index == 0 and self._cloud_stale and self._frame is not None:
            self._show(self._frame)      # catch up at once, e.g. while the stream is stopped

    def _show_message(self, text: str) -> None:
        self.last_message = text
        self._message_label.setToolTip(text)
        if len(text) > MESSAGE_CHARS:
            text = text[:MESSAGE_CHARS - 1].rstrip() + "…"
        self._message_label.setText(text)

    def _get_hardware(self):
        if self._hardware is None:
            self._hardware = load_hardware(self._arm_config)
        return self._hardware

    def _limited_model(self):
        """The arm model with the CAN motors' own limits folded into the joint limits."""
        return self._get_hardware().limit_model(load_model(self._arm_config))

    def _build_scan_plan(self) -> QtWidgets.QWidget:
        self.scan_plan = None
        try:
            from .scan_plan import ScanPlan

            self.scan_plan = ScanPlan(self._limited_model(), self)
        except Exception as exc:
            log.warning("Scan plan unavailable: %s", exc)
            placeholder = QtWidgets.QLabel(f"Scan plan unavailable: {exc}")
            placeholder.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
            placeholder.setWordWrap(True)
            return placeholder
        return self.scan_plan.view

    def _build_cloud_view(self) -> QtWidgets.QWidget:
        self._cloud_view = None
        self._cloud_item = None
        try:
            import pyqtgraph.opengl as gl

            from .cloud_view import CursorGLViewWidget

            view = CursorGLViewWidget()
            view.setBackgroundColor(VIEWER_BG)
            item = gl.GLScatterPlotItem(pos=np.zeros((1, 3), dtype=np.float32),
                                        color=(1.0, 1.0, 1.0, 1.0), size=2.0, pxMode=True)
            item.setGLOptions("opaque")
            view.addItem(item)
            view.pick_item = item
            # Camera axes at the origin: X red, Y green (down), Z blue (forward).
            for axis, colour in ((0, (0.9, 0.25, 0.25, 1)), (1, (0.3, 0.8, 0.3, 1)),
                                 (2, (0.35, 0.55, 1.0, 1))):
                end = np.zeros((2, 3))
                end[1, axis] = AXIS_LENGTH_M
                view.addItem(gl.GLLinePlotItem(pos=to_display(end), color=colour,
                                               width=3, antialias=True))
        except Exception as exc:
            log.warning("3D view unavailable: %s", exc)
            placeholder = QtWidgets.QLabel(f"3D view unavailable (OpenGL): {exc}")
            placeholder.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
            placeholder.setWordWrap(True)
            return placeholder

        self._cloud_view, self._cloud_item = view, item
        hud = QtWidgets.QFrame()
        hud.setObjectName("hud")
        hud.setAttribute(QtCore.Qt.WidgetAttribute.WA_TransparentForMouseEvents)
        hud_layout = QtWidgets.QHBoxLayout(hud)
        hud_layout.setContentsMargins(4, 2, 4, 2)
        hud_layout.setSpacing(16)
        for label, tip in ((self._fps_label, "Frames per second shown"),
                           (self._frame_label, "Camera frame number"),
                           (self._valid_label, "Share of pixels with a depth"),
                           (self._centre_label, "Depth at the image centre")):
            label.setFont(mono_font())
            label.setToolTip(tip)
            hud_layout.addWidget(label)
        pin(hud, view, "bottom-left")
        pin(LegendOverlay(CAMERA_LEGEND_HTML, align="right"), view, "bottom-right")
        return view

    def _build_side_panel(self, camera: Camera) -> QtWidgets.QWidget:
        panel = QtWidgets.QFrame()
        panel.setObjectName("island")
        layout = QtWidgets.QVBoxLayout(panel)
        layout.setContentsMargins(12, 12, 4, 10)
        layout.setSpacing(10)

        self._robot_panel = RobotPanel(self._limited_model(), self._get_hardware(),
                                       self.scan_plan, teensy_port=self._robot_port,
                                       teensy_opener=self._serial_opener, **self._can_args)
        self._robot_panel.finish_requested.connect(self.show_fused_cloud)
        self._robot_panel.state_changed.connect(lambda _: self._update_robot_chip())
        self._robot_panel.state_changed.connect(self._lock_pages)
        estop = QtGui.QShortcut(QtGui.QKeySequence(QtCore.Qt.Key.Key_Escape), self)
        estop.setContext(QtCore.Qt.ShortcutContext.ApplicationShortcut)
        estop.activated.connect(self.emergency_stop)

        # E-STOP sits with the run buttons of the Robot Control page; the pages are locked to that one while the
        # robot moves (`_lock_pages`), so it is in sight whenever it matters. Like Esc, it
        # also stops the simulated preview.
        self._estop_button = self._robot_panel._estop_button
        if self.scan_plan is not None:
            self._estop_button.clicked.connect(self.scan_plan.stop)

        self._side_tabs = QtWidgets.QTabWidget()
        self._side_tabs.setDocumentMode(True)
        for name, page in zip(SIDE_PAGES, (self._build_scan_tab(), self._build_control_tab(),
                                           self._build_camera_tab(camera),
                                           self._build_display_tab())):
            area = self._scrolling(page)
            self._side_tabs.addTab(area, name)
            area.setAutoFillBackground(False)      # the tab widget switches it on
        layout.addWidget(self._side_tabs, 1)
        self._side_nav = TabStrip(self._side_tabs)
        self._side_nav.setTabToolTip(0, "Object size, scan views and the simulated preview")
        self._side_nav.setTabToolTip(1, "Connect to the robot and run the scan")
        self._side_nav.setTabToolTip(2, "Stream, captures and camera settings")
        self._side_nav.setTabToolTip(3, "What the live view shows: hidden points, colours, 3D view")
        box = tabbed_island(self._side_nav, panel, fill=True)
        box.setMinimumWidth(self._side_nav.sizeHint().width())    # as wide as its tabs
        return box

    def _lock_pages(self, state: str) -> None:
        """While the robot moves, only the Robot Control page (with E-STOP) can be shown."""
        moving = state in MOVING_STATES
        if moving:
            self._side_tabs.setCurrentIndex(ROBOT_PAGE)
        for index in range(self._side_nav.count()):
            if index != ROBOT_PAGE:
                self._side_nav.setTabEnabled(index, not moving)
        self._splitter.handle(1).setEnabled(not moving)       # no resizing either
        self._side_nav.update()

    def _build_display_tab(self) -> QtWidgets.QWidget:
        tab, layout = self._tab_page()
        for section in self._build_display_sections():
            layout.addWidget(section)
        layout.addStretch(1)
        return tab

    @staticmethod
    def _tab_page() -> tuple[QtWidgets.QWidget, QtWidgets.QVBoxLayout]:
        tab = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(tab)
        layout.setContentsMargins(0, 0, 8, 16)
        layout.setSpacing(0)
        return tab, layout

    def _build_scan_tab(self) -> QtWidgets.QWidget:
        tab, layout = self._tab_page()
        if self.scan_plan is not None:
            layout.addWidget(self.scan_plan.controls)
        else:
            missing = set_role(QtWidgets.QLabel("Scan planning is unavailable."), "hint")
            layout.addWidget(missing)
        layout.addStretch(1)
        return tab

    def _build_control_tab(self) -> QtWidgets.QWidget:
        tab, layout = self._tab_page()
        layout.addWidget(self._robot_panel)
        layout.addStretch(1)
        return tab

    def _build_camera_tab(self, camera: Camera) -> QtWidgets.QWidget:
        tab, layout = self._tab_page()
        camera_box = Section("Camera", CAMERA_INFO)
        camera_layout = camera_box.vbox()
        self._camera_label = QtWidgets.QLabel("Connecting...")
        self._camera_label.setWordWrap(True)
        self._stream_button = QtWidgets.QPushButton("Stop stream")
        self._stream_button.setEnabled(False)
        self._stream_button.clicked.connect(self._toggle_stream)
        self._capture_button = QtWidgets.QPushButton("Capture frame")
        set_variant(self._capture_button, "primary")
        self._capture_button.setToolTip("Saves the current frame (point cloud, metadata and a\n"
                                        "screenshot of this window) to the capture folder.")
        self._capture_button.setEnabled(False)
        self._capture_button.clicked.connect(self._capture)
        buttons = QtWidgets.QHBoxLayout()
        buttons.setSpacing(6)
        for button in (self._stream_button, self._capture_button):
            button.setMinimumHeight(32)
            button.setMinimumWidth(0)
            buttons.addWidget(button, 1)
        self._native_ply_box = QtWidgets.QCheckBox("Also save Arena-written PLY")
        self._native_ply_box.setToolTip(
            "Has LUCID's Save library write the same frame (in millimetres),\n"
            "to cross-check this application's own decoding.")
        self._native_ply_box.setVisible(camera.supports_native_ply)
        self._capture_label = set_role(QtWidgets.QLabel("No captures yet"), "hint")
        self._capture_label.setWordWrap(True)
        camera_layout.addWidget(self._camera_label)
        camera_layout.addLayout(buttons)
        camera_layout.addWidget(self._native_ply_box)
        camera_layout.addWidget(self._capture_label)
        self._settings_hint = set_role(QtWidgets.QLabel("Waiting for the camera..."), "hint")
        self._settings_hint.setWordWrap(True)
        camera_layout.addWidget(self._settings_hint)
        layout.addWidget(camera_box)
        # One section per group of camera settings; settings the camera lacks are left
        # out, and a section with none of its settings stays hidden.
        self._setting_forms: dict[str, tuple[Section, QtWidgets.QFormLayout]] = {}
        for title in (*(title for title, _ in SETTING_GROUPS), "Other"):
            box = Section(title)
            form = box.form()
            box.hide()
            layout.addWidget(box)
            self._setting_forms[title] = (box, form)
        layout.addStretch(1)
        return tab

    @staticmethod
    def _set_chip(label: QtWidgets.QLabel, name: str, text: str, kind: str) -> None:
        label.setText(f"<span style='color:{CHIP_COLOURS[kind]}'>●</span>&nbsp; {name} "
                      f"<span style='color:{TEXT_MUTED}'>{text}</span>")

    def _update_robot_chip(self) -> None:
        state = self._robot_panel.state
        kind = {"disconnected": "off", "connected": "ok", "ready": "ok",
                "stopped": "bad"}.get(state, "busy")
        self._set_chip(self._robot_chip, "Robot", state.replace("disconnected", "not connected"),
                       kind)

    def emergency_stop(self) -> None:
        """Esc / E-STOP: stops the robot and the scan preview."""
        self._robot_panel.emergency_stop()
        if self.scan_plan is not None:
            self.scan_plan.stop()

    @staticmethod
    def _scrolling(widget: QtWidgets.QWidget) -> QtWidgets.QScrollArea:
        area = QtWidgets.QScrollArea()
        area.setWidget(widget)
        area.setWidgetResizable(True)
        area.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        area.setFrameShape(QtWidgets.QFrame.Shape.NoFrame)
        # the page shows the island behind it instead of painting the window colour
        for part in (area, area.viewport(), widget):
            part.setAutoFillBackground(False)
        return area

    def _build_display_sections(self) -> list[Section]:
        """How the 3D view draws the cloud (nothing here changes the data); start folded."""
        colour_box = Section("Colour scale", COLOUR_INFO)
        colour_form = colour_box.form()
        view_box = Section("3D view")
        form = view_box.form()
        self._auto_range_box = QtWidgets.QCheckBox("Fit to the scene")
        self._auto_range_box.setChecked(True)
        self._auto_range_box.toggled.connect(self._on_auto_range_toggled)
        self._near_spin = self._metre_spin(0.30)
        self._far_spin = self._metre_spin(1.50)
        self._step_combo = ComboBox()
        for step in POINT_STEPS:
            self._step_combo.addItem("every pixel" if step == 1 else f"every {step} pixels", step)
        self._step_combo.setCurrentIndex(POINT_STEPS.index(2))
        self._size_spin = QtWidgets.QDoubleSpinBox()
        self._size_spin.setRange(1.0, 6.0)
        self._size_spin.setSingleStep(0.5)
        self._size_spin.setValue(2.0)
        reset_button = QtWidgets.QPushButton("Reset 3D view")
        reset_button.clicked.connect(self.reset_view)
        colour_form.addRow(self._auto_range_box)
        colour_form.addRow("Near (m)", self._near_spin)
        colour_form.addRow("Far (m)", self._far_spin)
        form.addRow("Points", self._step_combo)
        form.addRow("Point size", self._size_spin)
        form.addRow(reset_button)
        self._on_auto_range_toggled(True)
        return [self._build_clip_box(), colour_box, view_box]

    def _build_clip_box(self) -> Section:
        box = Section("Hide points", CLIP_INFO)
        form = box.form()
        self._clip_box = QtWidgets.QCheckBox("Show only points between")
        self._clip_min_slider, self._clip_min_spin = self._clip_slider(0.30)
        self._clip_max_slider, self._clip_max_spin = self._clip_slider(1.50)
        # Keep min <= max by pushing the other end along.
        self._clip_min_spin.valueChanged.connect(
            lambda value: self._clip_max_spin.setValue(max(value, self._clip_max_spin.value())))
        self._clip_max_spin.valueChanged.connect(
            lambda value: self._clip_min_spin.setValue(min(value, self._clip_min_spin.value())))
        self._clip_box.toggled.connect(self._on_clip_toggled)
        form.addRow(self._clip_box)
        form.addRow("Min (m)", self._clip_row(self._clip_min_slider, self._clip_min_spin))
        form.addRow("Max (m)", self._clip_row(self._clip_max_slider, self._clip_max_spin))
        self._on_clip_toggled(False)
        return box

    def _clip_slider(self, value: float) -> tuple[QtWidgets.QSlider, QtWidgets.QDoubleSpinBox]:
        """A millimetre slider tied to a metre spin box."""
        slider = QtWidgets.QSlider(QtCore.Qt.Orientation.Horizontal)
        slider.setRange(0, CLIP_SLIDER_MAX_MM)
        slider.setSingleStep(5)
        slider.setPageStep(50)
        spin = self._metre_spin(value)
        spin.setDecimals(3)
        spin.setSingleStep(0.005)
        slider.setValue(round(value * 1000))
        slider.valueChanged.connect(lambda mm: spin.setValue(mm / 1000.0))

        def follow(metres: float) -> None:
            slider.blockSignals(True)
            slider.setValue(min(round(metres * 1000), CLIP_SLIDER_MAX_MM))
            slider.blockSignals(False)
        spin.valueChanged.connect(follow)
        return slider, spin

    @staticmethod
    def _clip_row(slider: QtWidgets.QSlider, spin: QtWidgets.QDoubleSpinBox) -> QtWidgets.QWidget:
        row = QtWidgets.QWidget()
        layout = QtWidgets.QHBoxLayout(row)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(10)
        layout.addWidget(slider, 1)
        layout.addWidget(spin)
        return row

    def _on_clip_toggled(self, clip: bool) -> None:
        for widget in (self._clip_min_slider, self._clip_min_spin,
                       self._clip_max_slider, self._clip_max_spin):
            widget.setEnabled(clip)

    def _shown(self, frame: Frame) -> np.ndarray:
        if not self._clip_box.isChecked():
            return frame.valid
        return clip_mask(frame, self._clip_min_spin.value(), self._clip_max_spin.value())

    @staticmethod
    def _metre_spin(value: float) -> QtWidgets.QDoubleSpinBox:
        spin = QtWidgets.QDoubleSpinBox()
        spin.setRange(0.0, 10.0)
        spin.setDecimals(2)
        spin.setSingleStep(0.05)
        spin.setValue(value)
        return spin

    # acquisition-thread events -----------------------------------------------

    def _on_opened(self, info: CameraInfo, controls: list[ControlSpec]) -> None:
        self._camera_chip.setToolTip(f"{info.model}, serial {info.serial}")
        details = [f"{info.model}", f"Serial {info.serial}"]
        if info.ip:
            details.append(f"IP {info.ip}")
        if info.simulated:
            details.append("Synthetic data, no camera attached")
        self._camera_label.setText("\n".join(details))
        self._set_chip(self._camera_chip, "Camera", "simulated" if info.simulated else info.model,
                       "ok")
        self._set_controls(controls)
        self.statusBar().showMessage("Camera connected", 3000)

    def _on_streaming_changed(self, streaming: bool) -> None:
        self._stream_button.setEnabled(not self._failed)
        self._stream_button.setText("Stop stream" if streaming else "Start stream")
        self._capture_button.setEnabled(streaming and not self._failed)

    def _on_capture_saved(self, paths: CapturePaths, frame: Frame) -> None:
        # Show the saved frame rather than a newer one, so the screenshot matches
        # the data beside it. The next refresh goes back to the live stream.
        self._show(frame)
        screenshot = paths.folder / f"{paths.npz.stem}_screenshot.png"
        saved = f"Saved {paths.folder.name}"
        if self.save_screenshot(screenshot):
            paths = add_capture_file(paths, "screenshot", screenshot)
        else:
            saved += " (screenshot failed)"
        self.last_capture = paths
        self._capture_label.setText(f"{saved}\nin {paths.folder.parent}")
        self.statusBar().showMessage(saved, 5000)

    def _on_failed(self, message: str) -> None:
        self._failed = True
        self._banner.setText(f"Camera error: {message}")
        self._banner.show()
        self._camera_label.setText("Not connected")
        self._set_chip(self._camera_chip, "Camera", "error", "bad")
        self._stream_button.setEnabled(False)
        self._capture_button.setEnabled(False)
        self.statusBar().showMessage("Camera error")

    # user actions --------------------------------------------------------------

    def _toggle_stream(self) -> None:
        self._thread.set_streaming(self._stream_button.text().startswith("Start"))

    def _capture(self) -> None:
        self._thread.request_capture(native_ply=self._native_ply_box.isChecked())

    def show_fused_cloud(self) -> None:
        """Finish: show the fused point cloud in its own window."""
        window = show_fused_cloud(self, self.fused_cloud_path)
        if window is not None:
            self.fused_cloud_path = window.cloud.path
            self.fused_window = window

    def _on_auto_range_toggled(self, auto: bool) -> None:
        self._near_spin.setEnabled(not auto)
        self._far_spin.setEnabled(not auto)

    def reset_view(self) -> None:
        """Look at the scene from just above and behind the camera."""
        if self._cloud_view is None or self._frame is None or not self._frame.valid.any():
            return
        depth = float(np.median(self._frame.xyz_m[..., 2][self._frame.valid]))
        self._cloud_view.setCameraPosition(pos=QtGui.QVector3D(0.0, depth, 0.0),
                                           distance=1.15 * depth, elevation=20, azimuth=-75)

    def _set_controls(self, controls: list[ControlSpec]) -> None:
        """Rebuild the camera-setting sections from what the camera reports."""
        for _, form in self._setting_forms.values():
            while form.rowCount():
                form.removeRow(0)
        self._control_widgets.clear()

        specs = {spec.name: spec for spec in controls}
        self._control_values = {spec.name: spec.value for spec in controls}
        grouped = [(title, [specs[name] for name in names if name in specs])
                   for title, names in SETTING_GROUPS]
        known = {name for _, names in SETTING_GROUPS for name in names}
        grouped.append(("Other", [spec for spec in controls if spec.name not in known]))
        for title, group in grouped:
            box, form = self._setting_forms[title]
            box.set_info(GROUP_NOTES.get(title, "") if group else "")
            for spec in group:
                label, help_text = SETTING_INFO.get(spec.name, (spec.name, ""))
                parent = specs.get(SETTING_PARENTS.get(spec.name, ""))
                enabled = spec.writable and (parent is None or bool(parent.value))
                tooltip = "\n\n".join(filter(None, (
                    help_text, f"Camera feature: {spec.name}",
                    None if spec.writable else "Locked in the current mode.")))
                label_widget = QtWidgets.QLabel(label)
                widget = self._control_widget(spec)
                widget.setEnabled(enabled)
                label_widget.setEnabled(enabled)
                for item in (label_widget, widget):
                    item.setToolTip(tooltip)
                if spec.name in SLIDER_LIMITS:  # a slider needs the full width
                    form.addRow(label_widget)
                    form.addRow(widget)
                else:
                    form.addRow(label_widget, widget)
                self._control_widgets[spec.name] = widget
            box.setVisible(bool(group))
        self._settings_hint.setText("" if controls
                                    else "This camera reports no adjustable settings.")
        self._settings_hint.setVisible(not controls)

    def _control_widget(self, spec: ControlSpec) -> QtWidgets.QWidget:
        send = self._thread.set_control
        if (spec.name in SLIDER_LIMITS and spec.kind == "int"
                and spec.minimum is not None and spec.maximum is not None):
            return self._slider_control(spec)
        if spec.kind == "enum":
            widget = ComboBox()
            widget.addItems(spec.options)
            widget.setCurrentText(str(spec.value))
            widget.textActivated.connect(lambda text, name=spec.name: send(name, text))
        elif spec.kind == "bool":
            widget = QtWidgets.QCheckBox()
            widget.setChecked(bool(spec.value))
            widget.clicked.connect(lambda checked, name=spec.name: send(name, checked))
        else:
            is_int = spec.kind == "int"
            widget = QtWidgets.QSpinBox() if is_int else QtWidgets.QDoubleSpinBox()
            cast = int if is_int else float
            if spec.minimum is not None and spec.maximum is not None:
                limit = 2 ** 31 - 1  # QSpinBox holds 32-bit values
                widget.setRange(cast(max(spec.minimum, -limit)), cast(min(spec.maximum, limit)))
            widget.setValue(cast(spec.value))
            widget.setKeyboardTracking(False)
            widget.editingFinished.connect(
                lambda name=spec.name, widget=widget: send(name, widget.value()))
        return widget

    def _slider_control(self, spec: ControlSpec) -> QtWidgets.QWidget:
        """A slider beside a spin box. The camera gets the value when the slider is
        released or the spin box is confirmed, since every change restarts the stream."""
        limit = 2 ** 31 - 1  # QSlider and QSpinBox hold 32-bit values
        low, high = int(max(spec.minimum, -limit)), int(min(spec.maximum, limit))
        slider = QtWidgets.QSlider(QtCore.Qt.Orientation.Horizontal)
        slider.setRange(low, high)
        slider.setSingleStep(5)
        slider.setPageStep(50)
        spin = QtWidgets.QSpinBox()
        spin.setRange(low, high)
        spin.setKeyboardTracking(False)
        for widget in (slider, spin):
            widget.setValue(int(spec.value))

        def changed(value: int) -> None:
            spin.blockSignals(True)
            spin.setValue(value)
            spin.blockSignals(False)
            if not slider.isSliderDown():  # a click on the track or a key press
                self._send_limit(spec.name, value)
        slider.valueChanged.connect(changed)
        slider.sliderReleased.connect(lambda: self._send_limit(spec.name, slider.value()))
        spin.editingFinished.connect(lambda: slider.setValue(spin.value()))
        return self._clip_row(slider, spin)

    def _send_limit(self, name: str, value: int) -> None:
        """Send a limit, first moving its partner if the two would cross."""
        if value == self._control_values.get(name):
            return
        partner, direction = SLIDER_LIMITS[name]
        partner_value = self._control_values.get(partner)
        if partner_value is not None and (value - partner_value) * direction > 0:
            self._thread.set_control(partner, value)
            self._control_values[partner] = value
        self._thread.set_control(name, value)
        self._control_values[name] = value

    # rendering -----------------------------------------------------------------

    def _refresh(self) -> None:
        frame = self._thread.take_latest()
        if frame is None:
            if not self._thread.fps:
                self._fps_label.setText("-- fps")
            return
        self.frames_shown += 1
        self._show(frame)

    def _show(self, frame: Frame) -> None:
        self._frame = frame
        shown = self._shown(frame)
        near, far = self._update_depth_range(frame, shown)
        colour_indices = depth_colour_indices(frame, near, far, shown)
        self._draw_cloud(frame, colour_indices, shown)
        self._update_readouts(frame)
        if not self._view_initialised:
            self._view_initialised = True
            self.reset_view()

    def _update_depth_range(self, frame: Frame, shown: np.ndarray) -> tuple[float, float]:
        if not self._auto_range_box.isChecked():
            near, far = self._near_spin.value(), self._far_spin.value()
            return (near, far) if far > near else (near, near + 0.01)
        sample = frame.xyz_m[::4, ::4, 2][shown[::4, ::4]]
        if sample.size:
            near, far = np.percentile(sample, (1, 99))
            if self._depth_range is not None:  # ease towards the new range to avoid flicker
                near = 0.8 * self._depth_range[0] + 0.2 * near
                far = 0.8 * self._depth_range[1] + 0.2 * far
            self._depth_range = (float(near), float(far))
            self._near_spin.setValue(near)
            self._far_spin.setValue(far)
        return self._depth_range or (0.0, 1.0)

    def _draw_cloud(self, frame: Frame, colour_indices: np.ndarray, shown: np.ndarray) -> None:
        if self._cloud_item is None:
            return
        if self._main_tabs.currentIndex() != 0:
            # Live Feed is hidden: leave the cloud alone so the Scan Path view stays smooth
            self._cloud_stale = True
            return
        self._cloud_stale = False
        step = self._step_combo.currentData()
        keep = shown[::step, ::step]
        points = frame.xyz_m[::step, ::step][keep]
        if not len(points):
            self._cloud_item.setData(pos=np.zeros((0, 3), dtype=np.float32))
            return
        self._cloud_item.setData(pos=to_display(points),
                                 color=POINT_COLOURS[colour_indices[::step, ::step][keep]],
                                 size=self._size_spin.value())

    def _update_readouts(self, frame: Frame) -> None:
        self._fps_label.setText(f"{self._thread.fps:.1f} fps")
        self._frame_label.setText(f"frame {frame.frame_id}")
        self._valid_label.setText(f"valid {100 * frame.valid_fraction:.1f}%")

        row, col, half = frame.height // 2, frame.width // 2, CENTRE_WINDOW_PX
        window = (slice(row - half, row + half + 1), slice(col - half, col + half + 1))
        depths = frame.xyz_m[..., 2][window][frame.valid[window]]
        self._centre_label.setText(
            f"centre {1000 * np.median(depths):.1f} mm" if depths.size else "centre no data")

    # lifecycle ---------------------------------------------------------------

    def eventFilter(self, obj, event) -> bool:
        if (event.type() == QtCore.QEvent.Type.Wheel and not self._forwarding_wheel
                and isinstance(obj, VALUE_WIDGETS)
                and not isinstance(obj, QtWidgets.QScrollBar)   # scroll bars scroll as usual
                and not (isinstance(obj, QtWidgets.QComboBox) and obj.view().isVisible())
                and self.isAncestorOf(obj)):
            # scroll the panel the box sits in instead of changing its value
            parent = obj.parentWidget()
            while parent is not None and not isinstance(parent, QtWidgets.QAbstractScrollArea):
                parent = parent.parentWidget()
            if parent is not None:
                self._forwarding_wheel = True     # never filter the event we pass on
                try:
                    QtWidgets.QApplication.sendEvent(parent.verticalScrollBar(), event)
                finally:
                    self._forwarding_wheel = False
            return True
        return super().eventFilter(obj, event)

    def save_screenshot(self, path: Path) -> bool:
        """Save the whole window (the visible tab, side panel) as an image."""
        return self.grab().save(str(path))

    def closeEvent(self, event) -> None:
        QtWidgets.QApplication.instance().removeEventFilter(self)
        self._robot_panel.shutdown()  # stops a running scan before the port closes
        if self.scan_plan is not None:
            self.scan_plan.shutdown()
        self._timer.stop()
        self._thread.shutdown()
        self._thread.wait(5000)
        super().closeEvent(event)
