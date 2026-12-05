"""Side-panel box that runs the scan on the arm: Start Scan, Home, Finish, E-Stop.

J1 and J2 are steppers driven by the Teensy, which stores the scan sequence. J3
(optional, "J3 servo" ticked) is the Damiao servo on the CAN board, driven from
here: on the first leg of the scan it goes from the zero pose to its high-angle
limit, starting and arriving together with J1/J2; on the last leg (back home) it
returns to where it started; in between it holds. It is disabled at the end of
the scan, on E-STOP, on any servo error and on disconnect.
"""

from __future__ import annotations

import math
import time

from PySide6 import QtCore, QtGui, QtWidgets

from ..robot.servo import (HOLD_VLIM_RAD_S, J3_POS_MAX_DEG, J3_ZERO_DEG, ServoLink, ServoState,
                           clamp_vlim, open_damiao)
from ..robot.teensy import (CMD_HOME, CMD_POSITION, CMD_START_SCAN, CMD_STOP, DIR_SETUP_S, Opener,
                            TeensyEvent, TeensyLink, list_ports, move_duration_s, open_serial)
from .theme import AMBER, GREEN, RED, TEXT, mono_font, set_role, set_variant

# If the Teensy has not announced the scan this long after start_scan was sent,
# it is probably running a sketch older than v18.
SCAN_START_TIMEOUT_MS = 2000
COUNTDOWN_INTERVAL_MS = 200
LOG_LINES = 200
# States in which the arm may be moving (or about to): E-Stop matters, other commands wait.
MOVING_STATES = ("starting", "scanning", "homing")

STATUS_COLOURS = {"idle": TEXT, "busy": AMBER, "done": GREEN, "alarm": RED}


class RobotPanel(QtWidgets.QGroupBox):
    """Connects to the Teensy (and optionally the J3 servo) and drives the scan.

    States: ``disconnected``, ``idle``, ``starting`` (J3 enabling, or start_scan /
    home sent with no reply yet), ``scanning``, ``homing`` and ``stopped``. E-Stop
    is live in every connected state.
    """

    finish_requested = QtCore.Signal()
    state_changed = QtCore.Signal(str)

    def __init__(self, port: str | None = None, opener: Opener = open_serial,
                 servo_port: str | None = None, servo_opener=open_damiao, servo_modes=None,
                 parent=None):
        super().__init__("Robot scan", parent)
        self._opener = opener
        self._servo_opener = servo_opener
        self._servo_modes = servo_modes
        self._link: TeensyLink | None = None
        self._servo: ServoLink | None = None
        self.servo_state: ServoState | None = None
        self.state = "disconnected"
        self._status_kind = "idle"
        self._wait_until = 0.0
        self._wait_name = ""
        self._starting = ""  # "scan" or "home" while state is "starting"
        # scan leg bookkeeping for J3
        self._leg = (0, 0)              # (index, stops) of the current scan leg
        self._leg_pulses: dict[str, int] = {}
        self._leg_commanded = False
        self._j3_start = 0.0            # rad, where J3 was enabled
        self._j3_disable_at_start = False
        self._j3_at_start = True
        self._build()
        self.refresh_ports(prefer=port, servo_prefer=servo_port)
        self._apply_state()

    # construction ----------------------------------------------------------------

    def _build(self) -> None:
        layout = QtWidgets.QVBoxLayout(self)
        layout.setSpacing(10)

        ports = QtWidgets.QGridLayout()
        ports.setHorizontalSpacing(8)
        ports.setVerticalSpacing(6)
        ports.setColumnStretch(1, 1)
        self._port_combo = self._make_port_combo(
            "Serial port of the Teensy. Close the Arduino Serial Monitor\n"
            "first: only one program can use the port.")
        self._refresh_button = QtWidgets.QToolButton()
        self._refresh_button.setText("↻")
        self._refresh_button.setToolTip("Look for serial ports again")
        self._refresh_button.clicked.connect(lambda: self.refresh_ports())
        self._connect_button = QtWidgets.QPushButton("Connect")
        set_variant(self._connect_button, "primary")
        self._connect_button.setToolTip("Opens the J1/J2 port (and the J3 port if J3 is ticked).\n"
                                        "Connecting does not move the arm.")
        self._connect_button.clicked.connect(self._toggle_connection)
        j12_label = QtWidgets.QLabel("J1/J2")
        j12_label.setToolTip("Steppers J1 and J2, driven by the Teensy")
        ports.addWidget(j12_label, 0, 0)
        ports.addWidget(self._port_combo, 0, 1)
        ports.addWidget(self._refresh_button, 0, 2)

        self._servo_box = QtWidgets.QCheckBox("J3")
        self._servo_box.setToolTip(
            "Move the J3 servo in the scan: zero pose -> high-angle limit "
            f"({J3_POS_MAX_DEG:g} motor deg) with J1/J2 on the first leg, back on the last leg.\n"
            f"Put the forearm straight up (zero, about {J3_ZERO_DEG:g} motor deg) before Start Scan.\n"
            "J3 is disabled at the end of the scan and on E-STOP: support the forearm.")
        self._servo_combo = self._make_port_combo("Serial port of the Damiao USB-to-CAN board.")
        ports.addWidget(self._servo_box, 1, 0)
        ports.addWidget(self._servo_combo, 1, 1, 1, 2)
        ports.addWidget(self._connect_button, 2, 0, 1, 3)
        layout.addLayout(ports)

        status = QtWidgets.QFrame()
        status.setObjectName("inset")
        status_layout = QtWidgets.QVBoxLayout(status)
        status_layout.setContentsMargins(12, 10, 12, 10)
        status_layout.setSpacing(4)
        self._status_label = QtWidgets.QLabel()
        self._status_label.setWordWrap(True)
        font = self._status_label.font()
        font.setPointSizeF(font.pointSizeF() * 1.1)
        font.setWeight(QtGui.QFont.Weight.DemiBold)
        self._status_label.setFont(font)
        self._position_label = set_role(QtWidgets.QLabel("J1 --   J2 --"), "mono")
        self._servo_label = set_role(QtWidgets.QLabel("J3 not used"), "mono")
        self._servo_label.setWordWrap(True)
        status_layout.addWidget(self._status_label)
        status_layout.addWidget(self._position_label)
        status_layout.addWidget(self._servo_label)
        layout.addWidget(status)

        buttons = QtWidgets.QHBoxLayout()
        buttons.setSpacing(6)
        self._start_button = QtWidgets.QPushButton("Start Scan")
        set_variant(self._start_button, "success")
        self._start_button.setToolTip("Runs the scan sequence stored on the Teensy\n"
                                      "(v18: wp6 -> wp3 -> wp1 -> home, waiting at each waypoint),\n"
                                      "with J3 if ticked.")
        self._start_button.clicked.connect(self.start_scan)
        self._home_button = QtWidgets.QPushButton("Home")
        set_variant(self._home_button, "warning")
        self._home_button.setToolTip("J1 and J2 back to 0, 0: the pose the arm was in when the\n"
                                     "Teensy started. J3 does not move (it is disabled).\n"
                                     "E-Stop works during this move too.")
        self._home_button.clicked.connect(self.go_home)
        self._finish_button = QtWidgets.QPushButton("Finish")
        set_variant(self._finish_button, "primary")
        self._finish_button.setToolTip("Shows the fused point cloud.")
        self._finish_button.clicked.connect(self.finish_requested)
        for button, stretch in ((self._start_button, 2), (self._home_button, 1),
                                (self._finish_button, 1)):
            button.setMinimumHeight(34)
            button.setMinimumWidth(0)
            buttons.addWidget(button, stretch)
        layout.addLayout(buttons)

        self._estop_button = QtWidgets.QPushButton("E-STOP   ·   Esc")
        set_variant(self._estop_button, "danger")
        self._estop_button.setMinimumHeight(48)
        self._estop_button.setCursor(QtCore.Qt.CursorShape.PointingHandCursor)
        self._estop_button.setToolTip(
            "Stops J1/J2 where they are and disables J3 (it goes limp: support the forearm).\n"
            "Software stop over USB: if a cable or this program fails, use the power switches.")
        self._estop_button.clicked.connect(self.emergency_stop)
        layout.addWidget(self._estop_button)

        self._log = QtWidgets.QPlainTextEdit()
        self._log.setReadOnly(True)
        self._log.setMaximumBlockCount(LOG_LINES)
        self._log.setFixedHeight(110)
        self._log.setFont(mono_font())
        self._log.setPlaceholderText("Teensy messages appear here")
        layout.addWidget(self._log)

        self._countdown = QtCore.QTimer(self)
        self._countdown.setInterval(COUNTDOWN_INTERVAL_MS)
        self._countdown.timeout.connect(self._update_countdown)
        self._start_watchdog = QtCore.QTimer(self)
        self._start_watchdog.setSingleShot(True)
        self._start_watchdog.timeout.connect(self._scan_did_not_start)

    @staticmethod
    def _make_port_combo(tooltip: str) -> QtWidgets.QComboBox:
        combo = QtWidgets.QComboBox()
        combo.setEditable(True)
        combo.setToolTip(tooltip)
        combo.setSizePolicy(QtWidgets.QSizePolicy.Policy.Expanding, QtWidgets.QSizePolicy.Policy.Fixed)
        combo.setMinimumContentsLength(6)
        combo.setSizeAdjustPolicy(
            QtWidgets.QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        return combo

    def refresh_ports(self, prefer: str | None = None, servo_prefer: str | None = None) -> None:
        ports = list_ports()
        teensy = [p for p in ports if not p.is_can]
        can = sorted(ports, key=lambda p: (not p.is_can, p.device))
        self._fill(self._port_combo, teensy, prefer)
        self._fill(self._servo_combo, can, servo_prefer, only_marked=True)
        if servo_prefer:  # never ticked automatically: moving J3 is the user's choice
            self._servo_box.setChecked(True)

    @staticmethod
    def _fill(combo: QtWidgets.QComboBox, ports, prefer: str | None, only_marked=False) -> None:
        current = prefer or combo.currentData() or combo.currentText()
        combo.clear()
        for port in ports:
            combo.addItem(port.label, port.device)
        if only_marked and not current:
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

    def selected_port(self) -> str:
        return self._selected(self._port_combo)

    @property
    def servo_used(self) -> bool:
        return self._servo_box.isChecked()

    @property
    def servo_enabled(self) -> bool:
        return self._servo is not None and self._servo.enabled

    # connection --------------------------------------------------------------------

    def _toggle_connection(self) -> None:
        if self._link is None and self._servo is None:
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
        if self.servo_used:
            self._connect_servo(self._selected(self._servo_combo))

    def _connect_servo(self, port: str) -> None:
        if self._servo is not None or not port:
            return
        self._append(f"J3: connecting to the CAN board on {port} ...")
        kwargs = {} if self._servo_modes is None else {"modes": self._servo_modes}
        servo = ServoLink(port, self._servo_opener, parent=self, **kwargs)
        servo.connection_changed.connect(self._on_servo_connection)
        servo.state_changed.connect(self._on_servo_state)
        servo.ready.connect(self._on_servo_ready)
        servo.arrived.connect(self._on_servo_arrived)
        servo.disabled.connect(self._on_servo_disabled)
        servo.failed.connect(self._on_servo_failed)
        servo.finished.connect(servo.deleteLater)
        self._servo = servo
        servo.start()

    def disconnect_port(self) -> None:
        if self._link is None and self._servo is None:
            return
        if self.state in MOVING_STATES:
            self.emergency_stop()  # never leave the arm moving without a way to stop it
        if self._servo is not None:
            self._servo.shutdown()
        if self._link is not None:
            self._link.shutdown()

    def shutdown(self, timeout_ms: int = 2000) -> None:
        """Stop any scan, disable J3 and close the ports; for closing the window."""
        link, servo = self._link, self._servo
        self.disconnect_port()
        for thread in (servo, link):
            if thread is not None:
                thread.wait(timeout_ms)

    def _on_connection_changed(self, connected: bool) -> None:
        if connected:
            self._set_state("idle", "Connected. Ready to scan.")
            self._append(f"connected to {self._link.port}")
            self._link.send(CMD_POSITION)
        else:
            was_moving = self.state in MOVING_STATES
            self._link = None
            self._stop_timers()
            if self._servo is not None:
                self._servo.shutdown()  # J3 never runs without the Teensy side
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
        self._starting = "scan"
        self._leg = (0, 0)
        self._leg_commanded = False
        self._j3_disable_at_start = False
        if not self.servo_used:
            self._send_start_scan()
            return
        if self._servo is None:
            self._set_state(self.state, "J3 is ticked but its CAN board is not connected. Untick J3 "
                            "or Disconnect and Connect again.", kind="alarm")
            return
        if self.servo_state is None or not self.servo_state.near_zero:
            where = "no reading" if self.servo_state is None else f"{self.servo_state.pos_deg:.1f} deg"
            self._set_state(self.state, f"J3 is not at the zero pose ({where}; expected about "
                            f"{J3_ZERO_DEG:g}). Put the forearm straight up.", kind="alarm")
            return
        self._set_state("starting", "Enabling J3 (hold still) ...", kind="busy")
        self._servo.prepare()

    def _send_start_scan(self) -> None:
        if self._link is not None and self._link.send(CMD_START_SCAN):
            self._set_state("starting", "Starting the scan ...", kind="busy")
            self._start_watchdog.start(SCAN_START_TIMEOUT_MS)
        else:
            self._disable_servo("start_scan not sent")
            self._set_state("idle", "Could not send start_scan to the Teensy.", kind="alarm")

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
        self._disable_servo("E-STOP")
        self._stop_timers()
        if not sent:
            self._set_state(self.state, "E-STOP could not be sent! Use the power switch.",
                            kind="alarm")
        elif self.state in MOVING_STATES:
            self._set_state("stopped", "E-STOP sent: arm stopped, J3 disabled. Home takes J1/J2 "
                            "back to 0, 0; Start Scan runs the whole sequence again.", kind="alarm")
        self._append("E-STOP")

    def _disable_servo(self, why: str) -> None:
        if self._servo is not None:
            self._servo.disable(why)

    def _scan_did_not_start(self) -> None:
        if self.state != "starting":
            return
        self._disable_servo("scan did not start")
        if self._starting == "scan":
            self._set_state("idle", "The Teensy did not start the scan. Is the v18 sketch "
                            "(with start_scan) uploaded?", kind="alarm")
        else:
            self._set_state("idle", "The Teensy did not answer the home command.", kind="alarm")

    # J3 servo events ------------------------------------------------------------------

    def _on_servo_connection(self, connected: bool) -> None:
        if connected:
            self._append(f"J3: CAN board connected ({self._servo.port})")
        else:
            self._servo = None
            self.servo_state = None
            self._servo_label.setText("J3 not connected")
            self._append("J3: disconnected")
        self._apply_state()

    def _on_servo_state(self, state: ServoState) -> None:
        self.servo_state = state
        if state.enabled or state.fault:
            detail = state.status
        else:
            detail = f"{state.status}, {'at zero' if state.near_zero else 'NOT at zero'}"
        self._servo_label.setText(f"J3 {state.pos_deg:+.1f}° motor  ({detail})")

    def _on_servo_ready(self, start: float) -> None:
        if self.state != "starting" or self._starting != "scan":
            self._disable_servo("scan no longer starting")  # E-STOP pressed meanwhile
            return
        self._j3_start = start
        self._j3_at_start = True
        self._append(f"J3: enabled, holding {math.degrees(start):.2f} deg")
        self._send_start_scan()

    def _command_j3_for_leg(self, duration_s: float) -> None:
        """Start J3's part of the current leg so it arrives with J1/J2 after ``duration_s``."""
        index, stops = self._leg
        if not self.servo_enabled or self._leg_commanded or index == 0:
            return
        if index == 1:
            target = math.radians(J3_POS_MAX_DEG)
        elif index == stops:
            target = self._j3_start
        else:
            return  # middle legs: J3 holds at the limit
        self._leg_commanded = True
        here = math.radians(self.servo_state.pos_deg) if self.servo_state else self._j3_start
        vlim = clamp_vlim(abs(target - here) / duration_s) if duration_s > 0 else HOLD_VLIM_RAD_S
        self._j3_at_start = False
        self._append(f"J3: -> {math.degrees(target):.1f} deg at {vlim:.3f} rad/s "
                     f"({duration_s:.1f} s, with J1/J2)")
        servo = self._servo
        QtCore.QTimer.singleShot(int(DIR_SETUP_S * 1000), lambda: servo.move_to(target, vlim))

    def _on_servo_arrived(self, target: float) -> None:
        self._append(f"J3: arrived at {math.degrees(target):.2f} deg")
        if abs(target - self._j3_start) < 1e-6:
            self._j3_at_start = True
            if self._j3_disable_at_start:
                self._disable_servo("scan finished")

    def _on_servo_disabled(self, why: str) -> None:
        self._append(f"J3: DISABLED ({why})")

    def _on_servo_failed(self, message: str) -> None:
        self._append(f"J3 ERROR: {message}")
        if self.state in MOVING_STATES and self._link is not None:
            self._link.send(CMD_STOP)
            self._stop_timers()
            self._set_state("stopped", f"J3 problem, scan stopped: {message}", kind="alarm")
        else:
            self._set_state(self.state, f"J3: {message}", kind="alarm")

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
            self._leg = (event.index, event.stops)
            self._leg_pulses = {}
            self._leg_commanded = False
            self._set_state("scanning", f"Moving to {event.name}  ({event.index}/{event.stops})",
                            kind="busy")
        elif kind == "axis_plan" and self.state == "scanning":
            self._leg_pulses[event.name] = event.pulses
        elif kind == "lead_axis" and self.state == "scanning":
            lead = abs(self._leg_pulses.get(event.name, 0))
            self._command_j3_for_leg(move_duration_s(lead, event.rate))
        elif kind == "move_done" and self.state == "scanning":
            self._command_j3_for_leg(0.0)  # J1/J2 were already there: J3 goes at its own pace
        elif kind == "waiting" and self.state == "scanning":
            self._wait_name = event.name
            self._wait_until = time.monotonic() + event.wait_s
            self._countdown.start()
            self._update_countdown()
        elif kind == "scan_done":
            self._stop_timers()
            if self.servo_enabled:
                if self._j3_at_start:
                    self._disable_servo("scan finished")
                else:
                    self._j3_disable_at_start = True
            self._set_state("idle", "Scan finished. Press Finish to show the point cloud."
                            + (" J3 is disabled: support the forearm." if self.servo_used else ""),
                            kind="done")
        elif kind == "stopped":
            # Only a move the Teensy has announced can be the one that stopped; in
            # "starting" this is a late reply to an earlier E-Stop.
            if self.state in ("scanning", "homing"):
                self._stop_timers()
                self._disable_servo("J1/J2 stopped")
                self._set_state("stopped", "Arm stopped.", kind="alarm")
        elif kind == "scan_error":
            self._stop_timers()
            self._disable_servo("scan error")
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
        any_link = connected or self._servo is not None
        for widget in (self._port_combo, self._refresh_button, self._servo_box, self._servo_combo):
            widget.setEnabled(not any_link)
        self._connect_button.setText("Disconnect" if any_link else "Connect")
        variant = "" if any_link else "primary"
        if self._connect_button.property("variant") != variant:
            set_variant(self._connect_button, variant)
            self._connect_button.style().unpolish(self._connect_button)
            self._connect_button.style().polish(self._connect_button)
        if not self.servo_used:
            self._servo_label.setText("J3 not used")
        if self.state == "disconnected" and not self._status_label.text():
            self._status_label.setText("Not connected")
        colour = STATUS_COLOURS[self._status_kind]
        self._status_label.setStyleSheet(f"color: {colour};")
        self.state_changed.emit(self.state)

    def _append(self, text: str) -> None:
        self._log.appendPlainText(text)
