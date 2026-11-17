# J3 servo behaviour in the scan (decisions, may change)

Decided by the user on 2026-11-17. J3 is the Damiao 4340P on the CAN board. In
the scan it moves only when **J3** is ticked in the Robot scan box.

## Motion

| Scan leg | J1 / J2 (Teensy) | J3 |
|---|---|---|
| Start Scan pressed | wait | safe enable at the zero pose (mode switch MIT -> POS_VEL, hold, 1 s jump watch); the scan starts only if this works |
| 1: home -> wp6 | move | zero -> high-angle limit (-38.1 motor deg; 5 deg inside the stop at -33.06, changed from -43.1 on 2026-11-17), same start and arrival |
| 2, 3: -> wp3, -> wp1 | move | holds at the limit |
| 4: wp1 -> home | move | back to where it was enabled, same start and arrival |

J3's speed for legs 1 and 4 is |J3 distance| / (J1/J2 move time). The move time
is computed from the move plan the Teensy prints just before each move (lead
axis pulses and top rate, with the sketch's ramp): `move_duration_s()` in
`scanner/robot/teensy.py`. The speed is clamped to 0.02-1.0 rad/s.

Zero pose: forearm straight up, about -123 motor deg (+-10 accepted). Start Scan
refuses if J3 is elsewhere.

## When J3 is DISABLED (torque off, the forearm goes limp)

All chosen as "disable at once"; the alternative for each was "hold where it is".

| Situation | Where in the code |
|---|---|
| Scan finished (J3 back at its start) | `robot_panel.py`, `scan_done` branch of `_on_event` and `_on_servo_arrived` |
| E-STOP button or Esc | `robot_panel.py`, `emergency_stop()` |
| The Teensy reports J1/J2 stopped | `robot_panel.py`, `stopped` branch of `_on_event` |
| Scan error from the Teensy, or the scan did not start | `robot_panel.py`, `scan_error` branch, `_scan_did_not_start()`, `_send_start_scan()` |
| Any J3 problem: fault, past a limit by 1 deg, left its planned range, jump on enable | `servo.py`, `ServoLink._control_step()` / `_safe_enable()`; the panel then also stops J1/J2 (`_on_servo_failed`) |
| Disconnect, window closed, Teensy connection lost | `robot_panel.py`, `disconnect_port()` / `_on_connection_changed()` -> `ServoLink.shutdown()` |

**Home** moves J1/J2 only; J3 stays disabled. To scan again, put the forearm
back at zero by hand.

## To change "disable" to "hold"

`_disable_servo(why)` in `robot_panel.py` is the one call used for the first
four rows. To hold instead, replace that call in the chosen place with a hold:
`self._servo.move_to(current_position_rad, HOLD_VLIM_RAD_S)` (J3 stays enabled,
target = where it is), and disable later (for example on Disconnect). Keep the
J3-problem and disconnect rows as disable.
