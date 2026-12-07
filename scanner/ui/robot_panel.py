"""The Robot Control page: connects to the real arm and runs the ticked scan views.

J1/J2 go through the Teensy (sketch v20), J3..J6 through the Damiao CAN chain
(``scanner.robot.real_arm.RealArm``). Run scan visits the views ticked in Scan views,
in order, waiting ``[scan] dwell_s`` at each, then goes home (all joints 0). Before the
first move the J3..J6 motors are enabled with the safe-enable rules, which need the arm
at the zero pose.

States: ``disconnected``, ``connecting``, ``connected`` (motors not enabled),
``enabling``, ``ready`` (enabled, holding), ``scanning``, ``paused``, ``homing`` and
``stopped`` (after E-STOP or an error; motors disabled or holding).
"""

from __future__ import annotations

import numpy as np
from PySide6 import QtCore, QtGui, QtWidgets

from ..arm import ScanRunner
from ..arm.backend import MoveRefused
from ..arm.model import ArmModel
from ..robot.damiao_chain import _modes, open_damiao_chain
from ..robot.hardware import Hardware
from ..robot.real_arm import RealArm
from ..robot.teensy import Opener, list_ports, open_serial
from .theme import (AMBER, GREEN, RED, TEXT, ComboBox, Section, mono_font, set_icon, set_role,
                    set_variant)

LOG_LINES = 300
STATUS_COLOURS = {"idle": TEXT, "busy": AMBER, "done": GREEN, "alarm": RED}
MOVING_STATES = ("enabling", "scanning", "paused", "homing")
CONNECTION_INFO = ("J1/J2: serial port of the Teensy that drives the two steppers (close the "
                   "Arduino Serial Monitor first). J3–J6: serial port of the Damiao USB-to-CAN "
                   "board. Connecting does not move the arm or enable any motor.")
RUN_INFO = ("Runs the views ticked in Scan views (Scan Path page) on the real arm, in order, waiting "
            "at each, then goes home. The first time, J3–J6 are enabled: the arm must be at "
            "the zero pose (straight up).")


class RobotPanel(QtWidgets.QWidget):
    finish_requested = QtCore.Signal()
    state_changed = QtCore.Signal(str)
    scan_started = QtCore.Signal(object)    # the ScanRunner, before its first move

    def __init__(self, model: ArmModel, hardware: Hardware, scan_plan=None,
                 teensy_port: str | None = None, can_port: str | None = None,
                 teensy_opener: Opener = open_serial, chain_opener=open_damiao_chain,
                 chain_modes=_modes, parent=None):
        super().__init__(parent)
        self.model = model
        self.hw = hardware
        self.scan_plan = scan_plan
        self._openers = (teensy_opener, chain_opener, chain_modes)
        self.arm = RealArm(model, hardware, self)
        self.arm.connection_changed.connect(self._on_connection)
        self.arm.ready_changed.connect(self._on_ready)
        self.arm.status.connect(self._append)
        self.arm.failed.connect(self._on_failed)
        self.arm.readings_changed.connect(lambda _: self._show_joints())
        self.arm.joints_changed.connect(lambda _: self._show_joints())
        self.arm.move_finished.connect(self._on_move_finished)
        self.runner: ScanRunner | None = None
        self.state = "disconnected"
        self._after_ready = None          # what to do once the motors are enabled
        self._build()
        self.refresh_ports(teensy_port, can_port)
        self._set_state("disconnected", "Not connected")

    # construction --------------------------------------------------------------------

    def _build(self) -> None:
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)
        connection = Section("Connection", CONNECTION_INFO)
        grid = QtWidgets.QGridLayout()
        grid.setHorizontalSpacing(8)
        grid.setVerticalSpacing(6)
        self._teensy_combo = self._port_combo("Serial port of the Teensy (J1, J2). Close the Arduino "
                                              "Serial Monitor first.")
        self._can_combo = self._port_combo("Serial port of the Damiao USB-to-CAN board (J3..J6).")
        self._refresh_button = QtWidgets.QToolButton()
        self._refresh_button.setText("↻")
        self._refresh_button.setToolTip("Look for serial ports again")
        self._refresh_button.clicked.connect(lambda: self.refresh_ports())
        self._connect_button = QtWidgets.QPushButton("Connect")
        set_variant(self._connect_button, "primary")
        self._connect_button.setToolTip("Opens both ports. Connecting does not move the arm or\n"
                                        "enable any motor; the CAN encoders are read.")
        self._connect_button.clicked.connect(self._toggle_connection)
        j12 = QtWidgets.QLabel("J1/J2")
        j12.setToolTip("Steppers J1 and J2, driven by the Teensy")
        j36 = QtWidgets.QLabel("J3–J6")
        j36.setToolTip("Damiao motors J3..J6 on the CAN chain")
        grid.addWidget(j12, 0, 0)
        grid.addWidget(self._teensy_combo, 0, 1)
        grid.addWidget(self._refresh_button, 0, 2)
        grid.addWidget(j36, 1, 0)
        grid.addWidget(self._can_combo, 1, 1, 1, 2)
        grid.addWidget(self._connect_button, 2, 0, 1, 3)
        grid.setColumnStretch(1, 1)
        connection.vbox().addLayout(grid)
        layout.addWidget(connection)

        run = Section("Scan run", RUN_INFO)
        run_layout = run.vbox(10)
        status_layout = QtWidgets.QVBoxLayout()
        status_layout.setSpacing(4)
        self._status_label = QtWidgets.QLabel()
        self._status_label.setWordWrap(True)
        font = self._status_label.font()
        font.setPointSizeF(font.pointSizeF() * 1.1)
        font.setWeight(QtGui.QFont.Weight.DemiBold)
        self._status_label.setFont(font)
        status_layout.addWidget(self._status_label)
        self._joints_label = set_role(QtWidgets.QLabel(), "mono")
        self._joints_label.setFont(mono_font())
        self._joints_label.setToolTip("Joint angles (deg). A joint whose [hardware] zero and direction "
                                      "are not set shows its raw motor encoder angle instead:\n"
                                      "read it with the arm at the zero pose to calibrate it.")
        status_layout.addWidget(self._joints_label)
        run_layout.addLayout(status_layout)

        row = QtWidgets.QHBoxLayout()
        self._run_button = QtWidgets.QPushButton(" Run scan")
        set_variant(self._run_button, "success")
        set_icon(self._run_button, "play", "#ffffff")
        self._run_button.setToolTip("Moves the robot through the views ticked in Scan views, in order,\n"
                                    "waiting at each, then home. The first time, J3..J6 are enabled:\n"
                                    "the arm must be at the zero pose (straight up).")
        self._run_button.clicked.connect(self.run_scan)
        self._pause_button = QtWidgets.QPushButton(" Pause")
        set_icon(self._pause_button, "pause")
        self._pause_button.setToolTip("Stops at the next view (after its wait); press again to go on")
        self._pause_button.clicked.connect(self.toggle_pause)
        self._home_button = QtWidgets.QPushButton(" Home")
        set_variant(self._home_button, "warning")
        set_icon(self._home_button, "home", AMBER)
        self._home_button.setToolTip("All joints to 0 (the zero pose), one synchronised move")
        self._home_button.clicked.connect(self.go_home)
        for b in (self._run_button, self._pause_button, self._home_button):
            b.setMinimumHeight(34)
            b.setMinimumWidth(0)    # the row shrinks with the panel instead of overflowing it
        row.addWidget(self._run_button, 2)
        row.addWidget(self._pause_button, 1)
        row.addWidget(self._home_button, 1)
        run_layout.addLayout(row)

        # with the run buttons; always live, so it never looks (or is) switched off
        self._estop_button = QtWidgets.QPushButton("E-STOP")
        set_variant(self._estop_button, "danger")
        self._estop_button.setMinimumHeight(52)
        keycap = QtWidgets.QLabel("Esc")
        keycap.setObjectName("keycap")
        keycap.setAttribute(QtCore.Qt.WidgetAttribute.WA_TransparentForMouseEvents)
        cap_row = QtWidgets.QHBoxLayout(self._estop_button)
        cap_row.setContentsMargins(0, 0, 14, 0)
        cap_row.addStretch(1)
        cap_row.addWidget(keycap, 0, QtCore.Qt.AlignmentFlag.AlignVCenter)
        self._estop_button.setCursor(QtCore.Qt.CursorShape.PointingHandCursor)
        self._estop_button.setToolTip(
            "Stops J1/J2 where they are and disables J3..J6 (they go limp: support the arm).\n"
            "Software stop over USB: if a cable or this program fails, use the power switch.")
        self._estop_button.clicked.connect(self.emergency_stop)
        run_layout.addWidget(self._estop_button)


        row2 = QtWidgets.QHBoxLayout()
        self._release_button = QtWidgets.QPushButton("Release motors")
        self._release_button.setToolTip("Disables J3..J6: they go limp. Support the arm first.\n"
                                        "J1/J2 steppers keep holding.")
        self._release_button.clicked.connect(self.release)
        self._finish_button = QtWidgets.QPushButton("Finish")
        set_variant(self._finish_button, "primary")
        self._finish_button.setToolTip("Shows the fused point cloud.")
        self._finish_button.clicked.connect(self.finish_requested)
        for b in (self._release_button, self._finish_button):
            b.setMinimumWidth(0)
        row2.addWidget(self._release_button)
        row2.addWidget(self._finish_button)
        run_layout.addLayout(row2)
        layout.addWidget(run)

        messages = Section("Messages")
        self._log = QtWidgets.QPlainTextEdit()
        self._log.setReadOnly(True)
        self._log.setMaximumBlockCount(LOG_LINES)
        self._log.setFixedHeight(110)
        self._log.setFont(mono_font())
        self._log.setPlaceholderText("Robot messages appear here")
        messages.vbox().addWidget(self._log)
        layout.addWidget(messages)
        self._show_joints()

    @staticmethod
    def _port_combo(tooltip: str) -> QtWidgets.QComboBox:
        combo = ComboBox()
        combo.setEditable(True)
        combo.setToolTip(tooltip)
        combo.setSizePolicy(QtWidgets.QSizePolicy.Policy.Expanding, QtWidgets.QSizePolicy.Policy.Fixed)
        combo.setMinimumContentsLength(6)
        # long port names must not widen the panel: the combo shrinks, and its list (as wide
        # as the combo) cuts them short; each row's tooltip has the whole name
        combo.setSizeAdjustPolicy(
            QtWidgets.QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        return combo

    def refresh_ports(self, teensy_prefer: str | None = None, can_prefer: str | None = None) -> None:
        ports = list_ports()
        self._fill(self._teensy_combo, [p for p in ports if not p.is_can], teensy_prefer)
        self._fill(self._can_combo, sorted(ports, key=lambda p: (not p.is_can, p.device)), can_prefer,
                   prefer_can=True)

    @staticmethod
    def _fill(combo: QtWidgets.QComboBox, ports, prefer: str | None, prefer_can=False) -> None:
        current = prefer or combo.currentData() or combo.currentText()
        combo.clear()
        for port in ports:
            combo.addItem(port.label, port.device)
            combo.setItemData(combo.count() - 1, port.label, QtCore.Qt.ItemDataRole.ToolTipRole)
        if prefer_can and not current:
            current = next((p.device for p in ports if p.is_can), None)
        if current:
            index = combo.findData(current)
            if index < 0:
                combo.insertItem(0, current, current)
                index = 0
            combo.setCurrentIndex(index)

    @staticmethod
    def _selected(combo: QtWidgets.QComboBox) -> str:
        index = combo.currentIndex()
        text = combo.currentText().strip()
        if index >= 0 and combo.itemText(index) == text:
            return combo.itemData(index) or text
        return text

    # display ----------------------------------------------------------------------------

    def _set_state(self, state: str, message: str, kind: str = "idle") -> None:
        self.state = state
        self._status_label.setText(message)
        self._status_label.setStyleSheet(f"color: {STATUS_COLOURS[kind]};")
        self._apply_state()
        self.state_changed.emit(state)

    def _apply_state(self) -> None:
        s = self.state
        linked = s != "disconnected"
        idle = s in ("connected", "ready", "stopped")
        self._run_button.setEnabled(idle and self.arm.connected)
        self._home_button.setEnabled(idle and self.arm.connected)
        self._pause_button.setEnabled(s in ("scanning", "paused"))
        self._pause_button.setText(" Resume" if s == "paused" else " Pause")
        set_icon(self._pause_button, "play" if s == "paused" else "pause")
        self._release_button.setEnabled(self.arm.ready and s not in MOVING_STATES)
        self._finish_button.setEnabled(s not in MOVING_STATES)
        for w in (self._teensy_combo, self._can_combo, self._refresh_button):
            w.setEnabled(not linked)
        self._connect_button.setText("Disconnect" if linked else "Connect")
        variant = "" if linked else "primary"
        if self._connect_button.property("variant") != variant:
            set_variant(self._connect_button, variant)
            self._connect_button.style().unpolish(self._connect_button)
            self._connect_button.style().polish(self._connect_button)
        self._connect_button.setEnabled(s not in MOVING_STATES)

    def _show_joints(self) -> None:
        q = np.degrees(self.arm.joints())
        readings = self.arm.chain.readings if self.arm.chain is not None else {}
        parts = []
        for i, name in enumerate(self.model.names):
            if i < 2:
                parts.append(f"{name} {q[i]:+7.1f}" if self.arm.connected else f"{name}      --")
                continue
            r = readings.get(name)
            if r is None:
                parts.append(f"{name}      --")
            elif r.joint_deg is None:
                parts.append(f"{name} motor {r.motor_deg:+.1f} (not calibrated)")
            else:
                parts.append(f"{name} {r.joint_deg:+7.1f}" + ("" if r.enabled else "  (off)"))
        self._joints_label.setText("\n".join(["   ".join(parts[:2])] + parts[2:]))

    def _append(self, text: str) -> None:
        self._log.appendPlainText(text)

    # connection -------------------------------------------------------------------------

    def _toggle_connection(self) -> None:
        if self.state == "disconnected":
            self.connect_ports(self._selected(self._teensy_combo), self._selected(self._can_combo))
        else:
            self.disconnect_ports()

    def connect_ports(self, teensy_port: str, can_port: str) -> None:
        if not teensy_port or not can_port:
            self._set_state("disconnected", "Choose both ports (Teensy and CAN board)", "alarm")
            return
        self._append(f"connecting: Teensy {teensy_port}, CAN {can_port} ...")
        self._set_state("connecting", "Connecting ...", "busy")
        t, c, m = self._openers
        self.arm.connect_ports(teensy_port, can_port, t, c, m)

    def disconnect_ports(self) -> None:
        self._stop_runner()
        self.arm.disconnect_ports()
        self._follow(False)
        self._set_state("disconnected", "Not connected")
        self._show_joints()

    def shutdown(self) -> None:
        """Stop any scan, disable J3..J6 and close the ports; for closing the window."""
        if self.state != "disconnected":
            if self.state in MOVING_STATES:
                self.emergency_stop()
            self.arm.disconnect_ports()

    def _on_connection(self, connected: bool) -> None:
        if connected:
            missing = self.hw.uncalibrated()
            note = (" Not calibrated yet: " + "; ".join(missing) + "." if missing else "")
            self._set_state("connected", "Connected. Motors J3–J6 are off." + note,
                            "alarm" if missing else "idle")
        elif self.state not in ("disconnected", "connecting"):
            self._stop_runner()
            self._follow(False)
            self._set_state("stopped", "Connection lost: motors stopped / disabled", "alarm")
        self._show_joints()

    def _on_failed(self, message: str) -> None:
        self._append(f"ERROR: {message}")
        if self.state == "connecting":
            self.arm.disconnect_ports()
            self._set_state("disconnected", message, "alarm")
        elif self.state == "enabling":
            self._after_ready = None
            self._set_state("connected", message, "alarm")
        else:
            self._status_label.setText(message)
            self._status_label.setStyleSheet(f"color: {STATUS_COLOURS['alarm']};")

    def _on_ready(self, ready: bool) -> None:
        self._show_joints()
        if ready and self.state == "enabling":
            self._set_state("ready", "Motors enabled and holding", "done")
            then, self._after_ready = self._after_ready, None
            if then is not None:
                then()
        elif not ready and self.state == "ready":
            self._set_state("connected", "Motors J3–J6 are off")
        self._apply_state()

    def _ensure_ready(self, then) -> None:
        """Run ``then`` now if the motors are enabled, else enable them first."""
        if self.arm.ready:
            then()
            return
        self._after_ready = then
        self._set_state("enabling", "Enabling J3–J6: keep the arm still at the zero pose ...", "busy")
        self.arm.prepare()

    # actions -------------------------------------------------------------------------------

    def _views(self):
        if self.scan_plan is None:
            return None, "no scan plan"
        if self.scan_plan.range is None:
            return None, "no size range: enter the object size"
        views = self.scan_plan.ticked_views()
        if not views:
            return None, "no view is ticked"
        return views, ""

    def run_scan(self) -> None:
        views, why = self._views()
        if views is None:
            self._set_state(self.state, f"Cannot run: {why}", "alarm")
            return
        self._ensure_ready(lambda: self._start_scan(views))

    def _start_scan(self, views) -> None:
        self.arm.model = self.scan_plan.scene            # safety checks against this object
        poses = views + [("home", np.zeros(6))]
        self.runner = ScanRunner(self.arm, poses, self.model.dwell_s, self,
                                 capture_at_s=self.model.capture_at_s)
        self.runner.progress.connect(self._on_progress)
        self.runner.finished.connect(self._on_scan_finished)
        self._follow(True)
        self._append(f"scan: {', '.join(n for n, _ in views)} -> home")
        self._set_state("scanning", f"Scanning {len(views)} views ...", "busy")
        self.scan_started.emit(self.runner)
        self.runner.start()

    def _on_progress(self, text: str) -> None:
        self._append(text)
        if self.state in ("scanning", "paused"):
            paused = text.startswith("paused")
            self._set_state("paused" if paused else "scanning", text[0].upper() + text[1:],
                            "alarm" if text.startswith("refused") else "busy")

    def _on_scan_finished(self, done: bool) -> None:
        self._follow(False)
        if done:
            self._set_state("ready", "Scan finished, back home. Motors holding.", "done")
        elif self.state != "stopped":
            text = self._status_label.text()
            self._set_state("ready" if self.arm.ready else "connected",
                            text if text.startswith("Refused") else "Scan stopped", "alarm")

    def toggle_pause(self) -> None:
        if self.runner is None or not self.runner.running:
            return
        if self.runner.paused:
            self.runner.resume()
            self._set_state("scanning", "Resumed", "busy")
        else:
            self.runner.pause()
            self._set_state("paused", "Pausing at the next view ...", "busy")

    def go_home(self) -> None:
        self._ensure_ready(self._start_home)

    def _start_home(self) -> None:
        if np.allclose(self.arm.joints(), 0.0, atol=np.radians(0.2)):
            self._set_state("ready", "Already at home", "done")
            return
        try:
            move = self.arm.move_to(np.zeros(6))
        except MoveRefused as exc:
            self._set_state("ready", "Home refused: " + "; ".join(exc.problems), "alarm")
            return
        self._follow(True)
        t = self.arm.move_time(move.q0, move.q1, move.duration)
        self._set_state("homing", f"Going home ({t:.0f} s)", "busy")

    def _on_move_finished(self, arrived: bool) -> None:
        if self.state == "homing":
            self._follow(False)
            self._set_state("ready" if self.arm.ready else "connected",
                            "At home" if arrived else "Home move stopped", "done" if arrived else "alarm")

    def release(self) -> None:
        self.arm.release()

    def emergency_stop(self) -> None:
        if self.state == "disconnected":
            return
        self._after_ready = None
        self._stop_runner()
        self.arm.emergency_stop()
        self._follow(False)
        self._append("E-STOP")
        self._set_state("stopped", "E-STOP: J1/J2 stopped, J3–J6 disabled (support the arm).", "alarm")

    def _stop_runner(self) -> None:
        if self.runner is not None and self.runner.running:
            self.runner.stop()

    def _follow(self, on: bool) -> None:
        """Show the real arm in the Scan plan view while it moves (and lock the preview)."""
        if self.scan_plan is not None:
            self.scan_plan.follow(self.arm if on else None)
