// Stepper control: Teensy 4.1 -> CL57T closed-loop drivers (PUL/DIR) -> J1 and J2 steppers.
// The main J1/J2 sketch, driven by the operator app (ME470-integrated_sw) with "goto".
// Called stepper_bench_test up to v20; renamed 2026-12-06 (v21, nothing else changed).
// Angles and speeds are at the JOINT (after gearbox and belt).
//
// Wiring (per driver): Teensy pin -> PUL+ / DIR+, Teensy GND -> PUL- and DIR-.
// ENA left open (driver enabled). COM- is only for the ALM/BRK outputs: leave open.
// Driver signal switch on 5V. Teensy outputs 3.3 V. Both drivers at 1000 pulses/rev (SW1-3 ON).
//
// The Teensy counts the pulses it sends, so it knows each joint angle relative to where the arm
// was when the Teensy started (power-up or upload): that position is 0 deg, 0 deg = "home".
// Start with the arm at the zero pose of the MATLAB math (J1 forward, upper arm vertical).
//
// Use: open the Serial Monitor and send a line:
//      goto A B [S]     J1 to A deg and J2 to B deg together, at most S deg/s (default and cap
//                       kSpeedDegPerSec). Refused ("goto rejected: ...") outside kMinDeg..kMaxDeg.
//                       Used by the operator app (v19+; v20: J1 -90..90, J2 -65..85).
//      wp1 / wp3 / wp6  J1 and J2 go to that waypoint together (start and stop at the same time)
//      home             back to 0 deg, 0 deg
//      start_scan       wp6 -> wp3 -> wp1 -> home, waiting at each waypoint (kScanOrder, kScanDwellMs)
//      pos              print the current angles
//      zero             call the current position 0 deg, 0 deg
//      Relative moves, one joint: '1'/'q' = J1 +30/-30 deg, '2'/'w' = J2 +45/-45 deg (10 deg/s),
//                                 'a'/'z' = J1 +5/-5 deg,   's'/'x' = J2 +5/-5 deg   (1 deg/s).
//      Sending anything during a move stops it immediately (the position is still tracked).
//      Nothing moves until a command is sent.

struct Axis {
  const char* name;
  int pulPin;
  int dirPin;
  double gearRatio;          // motor revolutions per gearbox output revolution
  double beltRatio;          // gearbox output revolutions per joint revolution (1 = direct drive)
  double pulsesPerMotorRev;  // must match this driver's DIP SW1-4 (table on the driver)
  bool dirHighIsPositive;    // DIR pin level for the positive joint direction of the MATLAB math
};

// Pins as wired by the user (2026-11-12). Gear ratios from the BOM.
// J1 belt (2026-11-14): 22-tooth pulley on the gearbox output, 28-tooth pulley on the joint,
// so the gearbox output turns 28/22 times per joint turn. J2 is direct drive.
// Directions: J1 checked (DIR HIGH = counter-clockwise seen from above = +q1).
// J2 checked (2026-11-14): +q2 tilts the arm forward.
const int kAxisCount = 2;
const Axis kAxes[kAxisCount] = {
    {"J1", 0, 1, 10.0, 28.0 / 22.0, 1000.0, true},
    {"J2", 2, 3, 50.0, 1.0, 1000.0, true},
};

// Hard joint limits for "goto" (deg): a second check behind the app's own limits
// (ME470-integrated_sw config/robot.toml [joints], user 2026-12-04). Keep the app's limits inside these.
const double kMinDeg[kAxisCount] = {-90.0, -65.0};   // v20 (2026-12-05): J1 +-45 -> +-90, J2 max 80 -> 85
const double kMaxDeg[kAxisCount] = {90.0, 85.0};

// Demo waypoints chosen by the team (2026-11-16), joint angles in degrees {J1, J2}.
struct Waypoint {
  const char* name;
  double deg[kAxisCount];
};
const Waypoint kWaypoints[] = {
    {"home", {0.0, 0.0}},
    {"wp1", {-30.00, 62.00}},
    {"wp3", {0.00, 62.00}},
    {"wp6", {30.00, 62.00}},
};

// "start_scan": visits these waypoints in this order and waits kScanDwellMs at each one except the
// last (that is where the camera will capture). Edit the list or the wait time here.
const char* const kScanOrder[] = {"wp6", "wp3", "wp1", "home"};
const unsigned long kScanDwellMs = 5000;  // 5 s

// Speeds at the joint. In a two-joint move no joint goes faster than this.
const double kSpeedDegPerSec = 10.0;
const double kSlowSpeedDegPerSec = 1.0;
// Relative test moves.
const double kJ1MoveDeg = 30.0;
const double kJ2MoveDeg = 45.0;
const double kSlowMoveDeg = 5.0;

// Speed ramp of the axis with the most pulses (a stepper cannot jump to a high speed).
const double kRampStartPulsesPerSec = 100.0;
const double kRampPulsesPerSec2 = 500.0;

const unsigned int kDirSetupMs = 50;

// Pulses sent since start-up (or since "zero"), positive = positive joint direction.
long gPosPulses[kAxisCount] = {0, 0};

double pulsesPerDeg(const Axis& axis) {
  return axis.pulsesPerMotorRev * axis.gearRatio * axis.beltRatio / 360.0;
}

double posDeg(int i) { return gPosPulses[i] / pulsesPerDeg(kAxes[i]); }

void printPos() {
  Serial.printf("position: J1 %+.2f deg, J2 %+.2f deg\n", posDeg(0), posDeg(1));
}

void drainSerial() {
  while (Serial.available()) Serial.read();
}

// Rate of pulse number i of `total`: ramps up from the start rate and back down.
double rampRate(long i, long total, double topRate) {
  const double startRate = min(topRate, kRampStartPulsesPerSec);
  const long fromEnd = min(i, total - 1 - i);
  return min(topRate, sqrt(startRate * startRate + 2.0 * kRampPulsesPerSec2 * fromEnd));
}

// Moves both joints to absolute angles. They start together and stop together: the axis with the
// most pulses sets the timing and the other axis' pulses are spread evenly between them.
// Returns false if the user stopped the move.
bool moveTo(const double targetDeg[kAxisCount], double maxDegPerSec) {
  long delta[kAxisCount];
  long count[kAxisCount];
  for (int i = 0; i < kAxisCount; ++i) {
    delta[i] = lround(targetDeg[i] * pulsesPerDeg(kAxes[i])) - gPosPulses[i];
    count[i] = labs(delta[i]);
  }
  const int lead = count[0] >= count[1] ? 0 : 1;
  const int other = 1 - lead;
  if (count[lead] == 0) {
    Serial.println("already there");
    return true;
  }

  // Top pulse rate of the lead axis so that neither joint exceeds maxDegPerSec.
  double topRate = maxDegPerSec * pulsesPerDeg(kAxes[lead]);
  if (count[other] > 0) {
    topRate = min(topRate, maxDegPerSec * pulsesPerDeg(kAxes[other]) * count[lead] / count[other]);
  }

  for (int i = 0; i < kAxisCount; ++i) {
    const bool positive = delta[i] >= 0;
    digitalWrite(kAxes[i].dirPin, positive == kAxes[i].dirHighIsPositive ? HIGH : LOW);
    Serial.printf("%s: %+.2f -> %+.2f deg, %ld pulses\n", kAxes[i].name, posDeg(i), targetDeg[i],
                  delta[i]);
  }
  Serial.printf("lead axis %s, up to %.0f pulses/s (v21)\n", kAxes[lead].name, topRate);
  delay(kDirSetupMs);
  drainSerial();

  const long leadStep = delta[lead] >= 0 ? 1 : -1;
  const long otherStep = delta[other] >= 0 ? 1 : -1;
  long err = count[lead] / 2;
  for (long i = 0; i < count[lead]; ++i) {
    if (Serial.available()) {
      drainSerial();
      Serial.println("STOPPED by user");
      printPos();
      return false;
    }
    const unsigned long halfUs = (unsigned long)(0.5e6 / rampRate(i, count[lead], topRate));
    err -= count[other];
    const bool stepOther = err < 0;
    if (stepOther) err += count[lead];

    digitalWriteFast(kAxes[lead].pulPin, HIGH);
    if (stepOther) digitalWriteFast(kAxes[other].pulPin, HIGH);
    delayMicroseconds(halfUs);
    digitalWriteFast(kAxes[lead].pulPin, LOW);
    if (stepOther) digitalWriteFast(kAxes[other].pulPin, LOW);
    delayMicroseconds(halfUs);

    gPosPulses[lead] += leadStep;
    if (stepOther) gPosPulses[other] += otherStep;
  }
  Serial.println("done");
  printPos();
  return true;
}

// Relative move of one joint from where it is now.
void moveBy(int axisIndex, double deltaDeg, double speedDegPerSec) {
  double target[kAxisCount] = {posDeg(0), posDeg(1)};
  target[axisIndex] += deltaDeg;
  Serial.printf("--- %s: %+.1f deg at %.1f deg/s ---\n", kAxes[axisIndex].name, deltaDeg,
                speedDegPerSec);
  moveTo(target, speedDegPerSec);
}

const Waypoint* findWaypoint(const String& name) {
  for (const Waypoint& wp : kWaypoints) {
    if (name == wp.name) return &wp;
  }
  return nullptr;
}

// Waits `ms`; returns false if the user sent anything (= stop the scan).
bool waitOrStop(unsigned long ms) {
  const unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    if (Serial.available()) {
      drainSerial();
      Serial.println("STOPPED by user");
      printPos();
      return false;
    }
  }
  return true;
}

// Visits kScanOrder in order, waiting kScanDwellMs between moves. Anything sent stops it.
void startScan() {
  const int n = sizeof(kScanOrder) / sizeof(kScanOrder[0]);
  for (int i = 0; i < n; ++i) {
    if (findWaypoint(kScanOrder[i]) == nullptr) {
      Serial.printf("scan order has unknown waypoint '%s': nothing moved\n", kScanOrder[i]);
      return;
    }
  }
  Serial.printf("=== scan: %d stops, %.1f s wait between moves. Send anything to stop. ===\n", n,
                kScanDwellMs / 1000.0);
  for (int i = 0; i < n; ++i) {
    const Waypoint* wp = findWaypoint(kScanOrder[i]);
    Serial.printf("--- scan %d/%d %s: J1 %+.2f deg, J2 %+.2f deg ---\n", i + 1, n, wp->name, wp->deg[0],
                  wp->deg[1]);
    if (!moveTo(wp->deg, kSpeedDegPerSec)) return;
    if (i < n - 1) {
      Serial.printf("waiting %.1f s at %s\n", kScanDwellMs / 1000.0, wp->name);
      if (!waitOrStop(kScanDwellMs)) return;
    }
  }
  Serial.println("=== scan done ===");
}

void printHelp() {
  Serial.println("Stepper control (v21). Waypoints, J1 + J2 together: wp1, wp3, wp6, home.");
  Serial.printf("start_scan = wp6 -> wp3 -> wp1 -> home, %.1f s wait at each waypoint.\n",
                kScanDwellMs / 1000.0);
  Serial.println("goto A B [S] = J1 to A deg, J2 to B deg together, at most S deg/s.");
  Serial.println("pos = print angles, zero = call this position 0, 0.");
  Serial.println("One joint: J1 30 deg '1'/'q', J2 45 deg '2'/'w'; slow 5 deg: J1 'a'/'z', J2 's'/'x'.");
  Serial.println("Drivers at 1000 pulses/rev. Anything sent during a move = stop.");
}

// Next space-separated number of `cmd` from `pos`; false if there is none or it is not a number.
bool nextNumber(const String& cmd, int& pos, double& value) {
  while (pos < (int)cmd.length() && cmd[pos] == ' ') ++pos;
  if (pos >= (int)cmd.length()) return false;
  int end = cmd.indexOf(' ', pos);
  if (end < 0) end = cmd.length();
  const String token = cmd.substring(pos, end);
  pos = end;
  bool digit = false;
  for (unsigned int i = 0; i < token.length(); ++i) {
    const char c = token[i];
    if (c >= '0' && c <= '9') {
      digit = true;
    } else if (!(c == '-' || c == '+' || c == '.')) {
      return false;
    }
  }
  if (!digit) return false;
  value = token.toFloat();
  return true;
}

// "goto A B [S]": both joints to absolute angles, at most S deg/s.
void gotoCommand(const String& cmd) {
  int pos = 4;  // after "goto"
  double target[kAxisCount];
  double speed = kSpeedDegPerSec;
  if (!nextNumber(cmd, pos, target[0]) || !nextNumber(cmd, pos, target[1])) {
    Serial.println("goto rejected: expected 'goto <J1 deg> <J2 deg> [deg/s]'");
    return;
  }
  double s;
  if (nextNumber(cmd, pos, s)) speed = s;
  for (int i = 0; i < kAxisCount; ++i) {
    if (target[i] < kMinDeg[i] || target[i] > kMaxDeg[i]) {
      Serial.printf("goto rejected: %s %+.2f deg outside %+.1f..%+.1f\n", kAxes[i].name, target[i],
                    kMinDeg[i], kMaxDeg[i]);
      return;
    }
  }
  if (!(speed > 0.0)) {
    Serial.println("goto rejected: speed must be above 0");
    return;
  }
  speed = min(speed, kSpeedDegPerSec);
  Serial.printf("--- goto: J1 %+.2f deg, J2 %+.2f deg at %.2f deg/s ---\n", target[0], target[1], speed);
  moveTo(target, speed);
}

void runCommand(const String& cmd) {
  if (cmd.startsWith("goto")) {
    gotoCommand(cmd);
    return;
  }
  for (const Waypoint& wp : kWaypoints) {
    if (cmd == wp.name) {
      Serial.printf("--- %s: J1 %+.2f deg, J2 %+.2f deg ---\n", wp.name, wp.deg[0], wp.deg[1]);
      moveTo(wp.deg, kSpeedDegPerSec);
      return;
    }
  }
  if (cmd == "start_scan") {
    startScan();
  } else if (cmd == "pos") {
    printPos();
  } else if (cmd == "zero") {
    for (int i = 0; i < kAxisCount; ++i) gPosPulses[i] = 0;
    printPos();
  } else if (cmd == "1") {
    moveBy(0, kJ1MoveDeg, kSpeedDegPerSec);
  } else if (cmd == "q") {
    moveBy(0, -kJ1MoveDeg, kSpeedDegPerSec);
  } else if (cmd == "2") {
    moveBy(1, kJ2MoveDeg, kSpeedDegPerSec);
  } else if (cmd == "w") {
    moveBy(1, -kJ2MoveDeg, kSpeedDegPerSec);
  } else if (cmd == "a") {
    moveBy(0, kSlowMoveDeg, kSlowSpeedDegPerSec);
  } else if (cmd == "z") {
    moveBy(0, -kSlowMoveDeg, kSlowSpeedDegPerSec);
  } else if (cmd == "s") {
    moveBy(1, kSlowMoveDeg, kSlowSpeedDegPerSec);
  } else if (cmd == "x") {
    moveBy(1, -kSlowMoveDeg, kSlowSpeedDegPerSec);
  } else {
    printHelp();
  }
}

void setup() {
  for (const Axis& axis : kAxes) {
    pinMode(axis.pulPin, OUTPUT);
    pinMode(axis.dirPin, OUTPUT);
    digitalWrite(axis.pulPin, LOW);
    digitalWrite(axis.dirPin, LOW);
  }
  Serial.begin(115200);
  Serial.setTimeout(50);  // a command line ends at a newline or after 50 ms of silence
  while (!Serial && millis() < 5000) {
  }
  printHelp();
}

void loop() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  cmd.toLowerCase();
  if (cmd.length() > 0) runCommand(cmd);
}
