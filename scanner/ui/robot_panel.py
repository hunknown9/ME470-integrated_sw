"""Side-panel box that runs the scan on the arm: Start Scan, Finish, E-Stop."""

from __future__ import annotations

import time

from PySide6 import QtCore, QtGui, QtWidgets

from ..robot.teensy import (CMD_HOME, CMD_POSITION, CMD_START_SCAN, CMD_STOP, Opener, TeensyEvent,
                            TeensyLink, list_ports, open_serial)

# If the Teensy has not announced the scan this long after start_scan was sent,
# it is probably running a sketch older than v18.
SCAN_START_TIMEOUT_MS = 2000
COUNTDOWN_INTERVAL_MS = 200
LOG_LINES = 200
# States in which the arm may be moving (or about to): E-Stop matters, other commands wait.
MOVING_STATES = ("starting", "scanning", "homing")

START_STYLE = "QPushButton:enabled { background: #2e7d32; color: white; font-weight: bold; }"
HOME_STYLE = "QPushButton:enabled { background: #6d5a1f; color: white; font-weight: bold; }"
FINISH_STYLE = "QPushButton:enabled { background: #1f5f9e; color: white; font-weight: bold; }"
ESTOP_STYLE = ("QPushButton { background: #c62828; color: white; font-weight: bold; font-size: 16px;"
               " border: 2px solid #ff8a80; border-radius: 4px; }"
               "QPushButton:disabled { background: #5a2a2a; color: #b0a0a0; border-color: #6a3a3a; }"
               "QPushButton:pressed { background: #8e0000; }")
STATUS_COLOURS = {"idle": "#e6e6e6", "busy": "#ffd54f", "done": "#81c784", "alarm": "#ff6e6e"}


class RobotPanel(QtWidgets.QGroupBox):
    """Connects to the Teensy and drives the scan sequence stored in its sketch.

    States: ``disconnected``, ``idle``, ``starting`` (start_scan or home sent, no
    reply yet), ``scanning``, ``homing`` and ``stopped``. E-Stop is live in every
    connected state.
    """

    finish_requested = QtCore.Signal()

    def __init__(self, port: str | None = None, opener: Opener = open_serial, parent=None):
        super().__init__("Robot scan", parent)
        self._opener = opener
        self._link: TeensyLink | None = None
        self.state = "disconnected"
        self._status_kind = "idle"
        self._wait_until = 0.0
        self._wait_name = ""
        self._starting = ""  # "scan" or "home" while state is "starting"
        self._build()
        self.refresh_ports(prefer=port)
        self._apply_state()

    # construction ----------------------------------------------------------------

    def _build(self) -> None:
        layout = QtWidgets.QVBoxLayout(self)

        port_row = QtWidgets.QHBoxLayout()
        self._port_combo = QtWidgets.QComboBox()
        self._port_combo.setEditable(True)
        self._port_combo.setToolTip("Serial port of the Teensy. Close the Arduino Serial Monitor\n"
                                    "first: only one program can use the port.")
        self._port_combo.setSizePolicy(QtWidgets.QSizePolicy.Policy.Expanding,
                                       QtWidgets.QSizePolicy.Policy.Fixed)
        self._refresh_button = QtWidgets.QToolButton()
        self._refresh_button.setText("⟳")
        self._refresh_button.setToolTip("Look for serial ports again")
        self._refresh_button.clicked.connect(lambda: self.refresh_ports())
        self._connect_button = QtWidgets.QPushButton("Connect")
        self._connect_button.clicked.connect(self._toggle_connection)
        port_row.addWidget(self._port_combo, 1)
        port_row.addWidget(self._refresh_button)
        port_row.addWidget(self._connect_button)
        layout.addLayout(port_row)

        self._status_label = QtWidgets.QLabel()
        self._status_label.setWordWrap(True)
        font = self._status_label.font()
        font.setPointSizeF(font.pointSizeF() * 1.15)
        font.setBold(True)
        self._status_label.setFont(font)
        self._position_label = QtWidgets.QLabel("J1 --   J2 --")
        layout.addWidget(self._status_label)
        layout.addWidget(self._position_label)

        buttons = QtWidgets.QHBoxLayout()
        self._start_button = QtWidgets.QPushButton("Start Scan")
        self._start_button.setStyleSheet(START_STYLE)
        self._start_button.setToolTip("Runs the scan sequence stored on the Teensy\n"
                                      "(v18: wp6 -> wp3 -> wp1 -> home, waiting at each waypoint).")
        self._start_button.clicked.connect(self.start_scan)
        self._home_button = QtWidgets.QPushButton("Home")
        self._home_button.setStyleSheet(HOME_STYLE)
        self._home_button.setToolTip("J1 and J2 back to 0, 0: the pose the arm was in when the\n"
                                     "Teensy started. E-Stop works during this move too.")
        self._home_button.clicked.connect(self.go_home)
        self._finish_button = QtWidgets.QPushButton("Finish")
        self._finish_button.setStyleSheet(FINISH_STYLE)
        self._finish_button.setToolTip("Shows the fused point cloud.")
        self._finish_button.clicked.connect(self.finish_requested)
        for button in (self._start_button, self._home_button, self._finish_button):
            button.setMinimumHeight(34)
            buttons.addWidget(button)
        layout.addLayout(buttons)

        self._estop_button = QtWidgets.QPushButton("E-STOP  (Esc)")
        self._estop_button.setStyleSheet(ESTOP_STYLE)
        self._estop_button.setMinimumHeight(48)
        self._estop_button.setToolTip(
            "Stops the arm where it is, like sending a key in the Serial Monitor.\n"
            "Software stop over USB: if the cable or this program fails, use the power switch.")
        self._estop_button.clicked.connect(self.emergency_stop)
        layout.addWidget(self._estop_button)

        self._log = QtWidgets.QPlainTextEdit()
        self._log.setReadOnly(True)
        self._log.setMaximumBlockCount(LOG_LINES)
        self._log.setFixedHeight(90)
        self._log.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.SystemFont.FixedFont))
        self._log.setPlaceholderText("Teensy messages")
        layout.addWidget(self._log)

        self._countdown = QtCore.QTimer(self)
        self._countdown.setInterval(COUNTDOWN_INTERVAL_MS)
        self._countdown.timeout.connect(self._update_countdown)
        self._start_watchdog = QtCore.QTimer(self)
        self._start_watchdog.setSingleShot(True)
        self._start_watchdog.timeout.connect(self._scan_did_not_start)

    def refresh_ports(self, prefer: str | None = None) -> None:
        current = prefer or self._port_combo.currentData() or self._port_combo.currentText()
        self._port_combo.clear()
        for port in list_ports():
            self._port_combo.addItem(port.label, port.device)
        if current:
            index = self._port_combo.findData(current)
            if index < 0:
                self._port_combo.insertItem(0, current, current)
                index = 0
            self._port_combo.setCurrentIndex(index)

    def selected_port(self) -> str:
        index = self._port_combo.currentIndex()
        text = self._port_combo.currentText().strip()
        if index >= 0 and self._port_combo.itemText(index) == text:
            return self._port_combo.itemData(index) or text
        return text

    # connection --------------------------------------------------------------------

    def _toggle_connection(self) -> None:
        if self._link is None:
            self.connect_port(self.selected_port())
        else:
            self.disconnect_port()

    def connect_port(self, port: str) -> None:
        if self._link is not None or not port:
            return
        self._append(f"connecting to {port} ...")
        link = TeensyLink(port, self._opener, self)
        link.connection_changed.connect(self._on_connection_changed)
        link.event_received.connect(self._on_event)
        link.failed.connect(self._on_failed)
        link.finished.connect(link.deleteLater)
        self._link = link
        self._connect_button.setEnabled(False)
        link.start()

    def disconnect_port(self) -> None:
        if self._link is None:
            return
        if self.state in MOVING_STATES:
            self.emergency_stop()  # never leave the arm moving without a way to stop it
        self._link.shutdown()

    def shutdown(self, timeout_ms: int = 2000) -> None:
        """Stop any scan and close the port; for closing the window."""
        link = self._link
        self.disconnect_port()
        if link is not None:
            link.wait(timeout_ms)

    def _on_connection_changed(self, connected: bool) -> None:
        if connected:
            self._set_state("idle", "Connected. Ready to scan.")
            self._append(f"connected to {self._link.port}")
            self._link.send(CMD_POSITION)
        else:
            was_moving = self.state in MOVING_STATES
            self._link = None
            self._stop_timers()
            if was_moving:
                self._set_state("disconnected", "Connection lost while scanning: the arm may still "
                                "be moving. Use the power switch if needed.", kind="alarm")
            else:
                self._set_state("disconnected", "Not connected")
            self._append("disconnected")
        self._connect_button.setEnabled(True)

    def _on_failed(self, message: str) -> None:
        self._append(f"ERROR: {message}")
        window = self.window()
        if isinstance(window, QtWidgets.QMainWindow):
            window.statusBar().showMessage(message, 8000)

    # scan commands -------------------------------------------------------------------

    def start_scan(self) -> None:
        if self.state not in ("idle", "stopped") or self._link is None:
            return
        if self._link.send(CMD_START_SCAN):
            self._starting = "scan"
            self._set_state("starting", "Starting the scan ...", kind="busy")
            self._start_watchdog.start(SCAN_START_TIMEOUT_MS)

    def go_home(self) -> None:
        if self.state not in ("idle", "stopped") or self._link is None:
            return
        if self._link.send(CMD_HOME):
            self._starting = "home"
            self._set_state("starting", "Going home ...", kind="busy")
            self._start_watchdog.start(SCAN_START_TIMEOUT_MS)

    def emergency_stop(self) -> None:
        if self._link is None:
            return
        sent = self._link.send(CMD_STOP)
        self._stop_timers()
        if not sent:
            self._set_state(self.state, "E-STOP could not be sent! Use the power switch.",
                            kind="alarm")
        elif self.state in MOVING_STATES:
            self._set_state("stopped", "E-STOP sent: arm stopped. Home takes it back to 0, 0; "
                            "Start Scan runs the whole sequence again from here.", kind="alarm")
        self._append("E-STOP")

    def _scan_did_not_start(self) -> None:
        if self.state != "starting":
            return
        if self._starting == "scan":
            self._set_state("idle", "The Teensy did not start the scan. Is the v18 sketch "
                            "(with start_scan) uploaded?", kind="alarm")
        else:
            self._set_state("idle", "The Teensy did not answer the home command.", kind="alarm")

    # Teensy events --------------------------------------------------------------------

    def _on_event(self, event: TeensyEvent) -> None:
        self._append(event.line)
        kind = event.kind
        if kind == "position":
            self._position_label.setText(f"J1 {event.j1:+.2f}°   J2 {event.j2:+.2f}°")
        elif kind == "scan_started":
            self._start_watchdog.stop()
            self._set_state("scanning", f"Scanning: {event.stops} stops", kind="busy")
        elif kind == "home_started" and self.state == "starting" and self._starting == "home":
            self._start_watchdog.stop()
            self._set_state("homing", "Going home (0, 0) ...", kind="busy")
        elif kind == "move_done" and (self.state == "homing" or (
                self.state == "starting" and self._starting == "home")):
            self._stop_timers()
            self._set_state("idle", "At home.", kind="done")
        elif kind == "moving" and self.state in MOVING_STATES:
            self._start_watchdog.stop()
            self._countdown.stop()
            self._set_state("scanning", f"Moving to {event.name}  ({event.index}/{event.stops})",
                            kind="busy")
        elif kind == "waiting" and self.state == "scanning":
            self._wait_name = event.name
            self._wait_until = time.monotonic() + event.wait_s
            self._countdown.start()
            self._update_countdown()
        elif kind == "scan_done":
            self._stop_timers()
            self._set_state("idle", "Scan finished. Press Finish to show the point cloud.",
                            kind="done")
        elif kind == "stopped":
            # Only a move the Teensy has announced can be the one that stopped; in
            # "starting" this is a late reply to an earlier E-Stop.
            if self.state in ("scanning", "homing"):
                self._stop_timers()
                self._set_state("stopped", "Arm stopped.", kind="alarm")
        elif kind == "scan_error":
            self._stop_timers()
            self._set_state("idle", event.line, kind="alarm")

    def _update_countdown(self) -> None:
        left = max(0.0, self._wait_until - time.monotonic())
        self._status_label.setText(f"At {self._wait_name}: aim the camera  ({left:.0f} s)")

    def _stop_timers(self) -> None:
        self._countdown.stop()
        self._start_watchdog.stop()

    # display --------------------------------------------------------------------------

    def _set_state(self, state: str, message: str, kind: str = "idle") -> None:
        self.state = state
        self._status_label.setText(message)
        self._status_kind = kind
        self._apply_state()

    def _apply_state(self) -> None:
        connected = self.state != "disconnected"
        moving = self.state in MOVING_STATES
        self._start_button.setEnabled(self.state in ("idle", "stopped"))
        self._home_button.setEnabled(self.state in ("idle", "stopped"))
        self._finish_button.setEnabled(not moving)
        self._estop_button.setEnabled(connected)
        self._port_combo.setEnabled(not connected)
        self._refresh_button.setEnabled(not connected)
        self._connect_button.setText("Disconnect" if connected else "Connect")
        if self.state == "disconnected" and not self._status_label.text():
            self._status_label.setText("Not connected")
        colour = STATUS_COLOURS[self._status_kind]
        self._status_label.setStyleSheet(f"color: {colour};")

    def _append(self, text: str) -> None:
        self._log.appendPlainText(text)
