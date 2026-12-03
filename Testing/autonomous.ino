// autonomous.ino: maze mapping (DFS), shortest path (Dijkstra) and replay.
// Second tab. Shared pins, tof[], imu, imuOk, RGB_LED_PIN, drive() and stopMotors() come from manual.ino.
// runAutonomous() is called from manual.ino's loop() once per nav-board button press.
// No telemetry and no Serial output in this file: telem() is a no-op.
#define telem(...) ((void)0)

// ---------- Autonomous speeds (renamed from SPEED/RIGHT_SPEED to avoid clashes) ----------
const int AUTO_SPEED = 140;
const int AUTO_RIGHT_SPEED = 165;

// ---------- Timing ----------
const int CELL_MM = 310;            // 31 cm cell, for reference
const int TILE_MS = 600;            // time to drive one cell
const int CELL_STOP_MS = 5000;      // pause after each cell's readings
const int LOOP_MS = 20;             // sensor check interval during a move
const int START_DELAY_MS = 5000;    // LED red: time to place the car at the start cell
const unsigned long REPOSITION_MS = 10000; // manual return to start
const int SETTLE_READS = 3;         // fresh readings taken at each cell before sensing

// ---------- IMU turning ----------
const int IMU_SIGN = 1;                      // set to -1 if a left turn reads negative
const float TURN_TARGET_DEG = 51;          // gyro amount per 90-degree turn, before tilt correction
const float TURN_TILT_GAIN = 1.0;            // how much of the measured off-grid error to correct in the turn
const float TURN_MIN_DEG = 50.0;             // smallest turn allowed after tilt correction
const float TURN_MAX_DEG = 60.0;             // largest turn allowed after tilt correction
const unsigned long TURN_TIMEOUT_MS = 2000;  // safety stop if the gyro never reaches the target
const int GYRO_CAL_MS = 2000;                // how long the car must sit still at startup
const int GYRO_PRINT_MS = 250;               // how often the gyro readout would print during a turn

// ---------- Reorient after every turn ----------
const float TURN_DRIFT_TOL_DEG = 1.5;        // heading error allowed after a turn, before forward
const int TURN_REORIENT_TRIES = 3;           // straightening rounds after each turn

// ---------- Bias re-zero (done while the car is stopped at each cell) ----------
const int REZERO_MS = 500;                   // how long to sample the still gyro
const float REZERO_MAX_CHANGE = 0.5;         // ignore a new bias that differs by more than this (deg/s)

// ---------- Straightening (once stopped) ----------
const float DRIFT_TOL_DEG = 1.5;    // heading error allowed after a forward drive
const int SETTLE_MS = 300;          // wait for the car to stop before checking
const int PULSE_MS = 50;            // starting length of one correction pulse
const int MIN_PULSE_MS = 20;        // shortest correction pulse allowed
const int MAX_PULSE_MS = 120;       // longest correction pulse allowed
const int PULSE_STEP_MS = 10;       // how much a too-weak pulse is lengthened
const float MIN_GAIN_DEG = 0.5;     // a pulse that moves the car less than this is too weak
const int MAX_PULSES = 25;          // safety cap on correction pulses per stop
const int PULSE_SPEED = 70;         // reduced speed for correction pulses, left wheel
const int PULSE_RIGHT_SPEED = 80;   // reduced speed for correction pulses, right wheel (trim)

// ---------- Front spacing ----------
const uint16_t FRONT_MIN_MM = 70;   // back up if the front wall reads closer than this (cell stops at ~75)
const uint16_t FRONT_MAX_MM = 115;  // move forward if the front wall reads farther than this...
const uint16_t FRONT_SEEN_MM = 220; // ...but only if a wall is seen within this distance
const int BACK_SPEED = 100;         // reverse speed, left wheel
const int BACK_RIGHT_SPEED = 130;   // reverse speed, right wheel (trim)
const int BACK_STEP_MS = 100;       // length of one reverse pulse
const int MAX_BACK_STEPS = 4;       // most reverse pulses per stop
const int FORWARD_STEP_MS = 100;    // length of one forward pulse
const int MAX_FORWARD_STEPS = 4;    // most forward pulses per stop

// ---------- Crash recovery (checked only after a forward move has finished) ----------
// ToF-only: the gyro is not used to steer or realign during recovery.
const int RIGHT_CRASH_MM = 23;      // touching if right < this
const int RIGHT_WIN_MIN_MM = 35;    // recover to this window
const int RIGHT_WIN_MAX_MM = 60;
const int LEFT_CRASH_MM = 60;       // touching if left < this
const int LEFT_WIN_MIN_MM = 80;     // recover to this window
const int LEFT_WIN_MAX_MM = 90;
const int CRASH_PIVOT_MS = 50;      // one pivot pulse during recovery
const int CRASH_MAX_PIVOTS = 20;    // safety cap on pivot pulses per recovery
const int CRASH_FWD_PULSES = 2;     // forward pulses after a recovery
const int CRASH_FWD_MS = 100;       // length of one recovery forward pulse
const int CRASH_SETTLE_MS = 80;     // pause after each recovery move

// ---------- Centering between side walls ----------
// Measured with the car centered in a corridor (LEFT ~162, RIGHT ~71).
const float CENTER_L_MM = 162.4;        // LEFT reading when centered
const float CENTER_R_MM = 70.9;         // RIGHT reading when centered
const float CENTER_TOL_MM = 10.0;       // allowed error in (LEFT - RIGHT) before flagging
const bool CENTER_FIX_ENABLED = false;  // false = only check; true = nudge sideways when off center
const float NUDGE_DEG = 8.0;            // gyro angle used to angle the car toward the side
const int NUDGE_MS = 300;               // how long the car drives at that angle

// ---------- Smoothing ----------
const int SMOOTH_N = 5;                 // recent readings kept per sensor
const float JUMP_MM = 40;               // readings farther than this from the median are ignored

// ---------- ToF readings (the sensors themselves are in manual.ino) ----------
uint16_t dist[3];                        // front, left, right in mm (raw, latest)
uint8_t rstat[3];                        // 0 = valid, 2 = weak, 4 = none

// ---------- IMU state (the ICM-20948 object is in manual.ino) ----------
float biasX = 0;          // stationary gyro offsets, raw deg/s
float biasY = 0;
float biasZ = 0;
float yawDeg = 0;         // corrected rotation during the current turn, degrees
float rawYawDeg = 0;      // uncorrected rotation during the current turn, degrees
unsigned long lastHeadingUs = 0;

// Absolute heading within a run. Positive = left.
float yawAbs = 0;
// The grid direction the car should be pointing at, as an unwrapped absolute angle.
float gridYaw = 0;

// ---------- Wall thresholds (mm): at or below = wall ----------
const uint16_t FRONT_WALL_MM = 250;
const uint16_t LEFT_WALL_MM  = 300;
const uint16_t RIGHT_WALL_MM = 250;
// Front stop distance when the edge is already known to be open (only for close obstacles).
const uint16_t KNOWN_OPEN_STOP_MM = 100;

// ---------- Directions (absolute: 0 = down, 1 = west, 2 = up, 3 = east) ----------
const int ABS_FORWARD = 0;
const int ABS_RIGHT   = 1;
const int ABS_BACK    = 2;
const int ABS_LEFT    = 3;
const char* absName[4] = {"down", "west", "up", "east"};

const int DR[4] = { 1,  0, -1,  0};
const int DC[4] = { 0, -1,  0,  1};

// ---------- Start position ----------
const int START_ROW = 0;                 // set to your start row
const int START_COL = 0;                 // set to your start column
const int START_FACING = ABS_FORWARD;    // direction the car points at power-on

// ---------- Maze memory ----------
const int ROWS = 5, COLS = 5;
bool wallMap[ROWS][COLS][4];
bool openMap[ROWS][COLS][4];
bool visited[ROWS][COLS];

// Finish tile for the shortest path
const int GOAL_ROW = 0;
const int GOAL_COL = 2;

const int NODE_COUNT = ROWS * COLS;
int shortestPath[NODE_COUNT];
int pathLength = 0;
bool shortestRun = false;

int robotRow = START_ROW, robotCol = START_COL;
int facing = START_FACING;

int stackR[ROWS * COLS], stackC[ROWS * COLS];
int stackTop = 0;

bool halted = false;

int lastLeftPwm = 0, lastRightPwm = 0;

// Describes one sensor: wall, open, weak, or none
const char* sideState(uint16_t d, uint8_t st, uint16_t thr) {
  if (st == 4 || d >= 8190) return "none";
  if (st != 0) return "weak";
  return d <= thr ? "wall" : "open";
}

// ---------- Smoothing filter ----------
struct Filter { uint16_t buf[SMOOTH_N]; int n = 0; int idx = 0; };
Filter filt[3];

void resetFilters() {
  for (int i = 0; i < 3; i++) { filt[i].n = 0; filt[i].idx = 0; }
}

void pushSample(int i, uint16_t d) {
  Filter& f = filt[i];
  f.buf[f.idx] = d;
  f.idx = (f.idx + 1) % SMOOTH_N;
  if (f.n < SMOOTH_N) f.n++;
}

// Median of recent samples, then average only the ones close to it.
float smoothed(int i, bool& ok) {
  Filter& f = filt[i];
  ok = f.n >= 2;
  if (!ok) return 0;

  uint16_t tmp[SMOOTH_N];
  for (int k = 0; k < f.n; k++) tmp[k] = f.buf[k];
  for (int a = 1; a < f.n; a++) {          // insertion sort
    uint16_t v = tmp[a];
    int b = a - 1;
    while (b >= 0 && tmp[b] > v) { tmp[b + 1] = tmp[b]; b--; }
    tmp[b + 1] = v;
  }
  float median = tmp[f.n / 2];

  float sum = 0;
  int count = 0;
  for (int k = 0; k < f.n; k++) {
    if (fabsf((float)f.buf[k] - median) <= JUMP_MM) {
      sum += f.buf[k];
      count++;
    }
  }
  return count ? sum / count : median;
}

// Forward declarations
void updateHeading();
void printReadings(const char* tag);

// ---------- Motion helpers (drive() and stopMotors() are in manual.ino) ----------
// Stop smoothly: slow both wheels in steps, then a short brake.
void rampToStop(bool wasDriving) {
  if (!wasDriving) {
    stopMotors();
    return;
  }

  const int RAMP_STEPS = 10;
  const int RAMP_STEP_MS = 100;

  for (int step = RAMP_STEPS; step >= 1; step--) {
    float f = (float)step / RAMP_STEPS;
    drive((int)(AUTO_SPEED * f), (int)(AUTO_RIGHT_SPEED * f));
    unsigned long t0 = millis();
    while (millis() - t0 < RAMP_STEP_MS) {
      updateHeading();
      delay(10);
    }
  }

  // Short brake: both inputs high on each side
  digitalWrite(AIN1, HIGH); digitalWrite(AIN2, HIGH);
  digitalWrite(BIN1, HIGH); digitalWrite(BIN2, HIGH);
  delay(15);
  stopMotors();
}

// ---------- IMU ----------
void calibrateGyro() {
  float sumX = 0, sumY = 0, sumZ = 0;
  int count = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < GYRO_CAL_MS) {
    sensors_event_t accel, gyro, temp;
    imu.getEvent(&accel, &gyro, &temp);
    sumX += gyro.gyro.x * 180.0 / PI;
    sumY += gyro.gyro.y * 180.0 / PI;
    sumZ += gyro.gyro.z * 180.0 / PI;
    count++;
    delay(10);
  }
  biasX = (count > 0) ? sumX / count : 0;
  biasY = (count > 0) ? sumY / count : 0;
  biasZ = (count > 0) ? sumZ / count : 0;
  lastHeadingUs = micros();
  telem("GYRO Z bias %+.4f deg/s", biasZ);
}

// Re-measures the Z bias while the car is stopped. Ignored if the change looks too large.
void rezeroBias() {
  float sum = 0;
  int n = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < REZERO_MS) {
    sensors_event_t accel, gyro, temp;
    imu.getEvent(&accel, &gyro, &temp);
    sum += gyro.gyro.z * 180.0 / PI;
    n++;
    delay(10);
  }
  lastHeadingUs = micros();   // do not integrate the still period into the heading
  if (n == 0) return;
  float newBias = sum / n;
  if (fabsf(newBias - biasZ) <= REZERO_MAX_CHANGE) {
    biasZ = 0.5 * (biasZ + newBias);
  }
}

// How far the car is currently off its grid direction, + = rotated left
float offGrid() {
  return yawAbs - gridYaw;
}

// Adds the bias-corrected gyro rate over the time since the last call
void updateHeading() {
  sensors_event_t accel, gyro, temp;
  imu.getEvent(&accel, &gyro, &temp);
  float rate = IMU_SIGN * (gyro.gyro.z * 180.0 / PI) - IMU_SIGN * biasZ;
  unsigned long now = micros();
  yawAbs += rate * (now - lastHeadingUs) / 1000000.0;
  lastHeadingUs = now;
}

// Keeps integrating the gyro while the car sits still
void settleHeading() {
  unsigned long t0 = millis();
  while (millis() - t0 < SETTLE_MS) {
    updateHeading();
    delay(10);
  }
}

// Turns in place for ms milliseconds, integrating the gyro during the pulse
void runPulse(bool pulseRight, int ms) {
  if (pulseRight) drive(PULSE_SPEED, -PULSE_RIGHT_SPEED);
  else            drive(-PULSE_SPEED, PULSE_RIGHT_SPEED);
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    updateHeading();
    delay(5);
  }
  stopMotors();
}

// Once stopped, pulse until the car is square to the grid direction goal, within tolDeg.
void straightenCar(float goal, float tolDeg) {
  int pulseMs = PULSE_MS;

  for (int pulse = 0; pulse < MAX_PULSES; pulse++) {
    settleHeading();
    float before = yawAbs - goal;

    if (fabsf(before) <= tolDeg) {
      telem("ACT straight, off grid %+.1f deg", before);
      return;
    }

    bool pulseRight = before > 0;         // rotated left, so pulse right
    telem("ACT off grid %+.1f deg, pulse %s %d ms", before, pulseRight ? "right" : "left", pulseMs);
    runPulse(pulseRight, pulseMs);
    settleHeading();
    float after = yawAbs - goal;

    if (fabsf(after) > fabsf(before)) {            // worse: undo and shorten
      telem("ACT pulse made it worse (%+.1f), going back", after);
      runPulse(!pulseRight, pulseMs);
      pulseMs = max(MIN_PULSE_MS, pulseMs / 2);
    } else if ((after > 0) != (before > 0)) {      // overshot to the other side: shorten
      pulseMs = max(MIN_PULSE_MS, pulseMs / 2);
    } else if (fabsf(before) - fabsf(after) < MIN_GAIN_DEG) {   // too weak: lengthen
      pulseMs = min(MAX_PULSE_MS, pulseMs + PULSE_STEP_MS);
    }
  }

  settleHeading();
  telem("ACT still off grid %+.1f deg after pulses", yawAbs - goal);
}

// Turns by targetDeg as measured by the gyro, stopping when the gyro reaches it.
void turn90(bool toLeft, float targetDeg) {
  yawDeg = 0;
  rawYawDeg = 0;
  const float TARGET = targetDeg;
  unsigned long t0 = millis();
  lastHeadingUs = micros();

  if (toLeft) drive(-AUTO_SPEED, AUTO_RIGHT_SPEED);   // counterclockwise
  else        drive( AUTO_SPEED, -AUTO_RIGHT_SPEED);  // clockwise

  while (true) {
    sensors_event_t accel, gyro, temp;
    imu.getEvent(&accel, &gyro, &temp);

    float rawVel  = IMU_SIGN * (gyro.gyro.z * 180.0 / PI);
    float biasVel = IMU_SIGN * biasZ;
    float corrVel = rawVel - biasVel;

    unsigned long now = micros();
    float dt = (now - lastHeadingUs) / 1000000.0;
    lastHeadingUs = now;

    rawYawDeg += rawVel * dt;
    yawDeg    += corrVel * dt;
    yawAbs    += corrVel * dt;

    if (toLeft && yawDeg >= TARGET) break;
    if (!toLeft && yawDeg <= -TARGET) break;
    if (millis() - t0 > TURN_TIMEOUT_MS) {
      telem("ACT turn timeout, gyro only %.1f deg", yawDeg);
      break;
    }
    delay(5);
  }
  stopMotors();
  telem("ACT turned %s, gyro %.1f deg", toLeft ? "left" : "right", fabsf(yawDeg));
}

// Turns 90 degrees, then squares the car to the new grid direction.
void pivot(bool toLeft) {
  settleHeading();
  float tilt = offGrid();                       // + = off grid to the left
  float target = toLeft ? TURN_TARGET_DEG - TURN_TILT_GAIN * tilt
                        : TURN_TARGET_DEG + TURN_TILT_GAIN * tilt;
  if (target < TURN_MIN_DEG) target = TURN_MIN_DEG;
  if (target > TURN_MAX_DEG) target = TURN_MAX_DEG;

  float goal = gridYaw + (toLeft ? 90.0 : -90.0);

  telem("ACT turning %s %.1f deg (off grid %+.1f)", toLeft ? "left" : "right", target, tilt);
  turn90(toLeft, target);
  gridYaw = goal;

  for (int t = 0; t < TURN_REORIENT_TRIES; t++) {
    straightenCar(goal, TURN_DRIFT_TOL_DEG);
    settleHeading();
    if (fabsf(offGrid()) <= TURN_DRIFT_TOL_DEG) break;
  }
  telem("ACT reoriented, off grid %+.1f deg", offGrid());
}

// Turns to the target direction, then reads the sensors from there.
void turnTo(int target) {
  int diff = (target - facing + 4) % 4;
  if (diff == 0) return;
  if (diff == 1)      { telem("ACT turn right, now facing %s", absName[target]); pivot(false); }
  else if (diff == 3) { telem("ACT turn left, now facing %s", absName[target]);  pivot(true); }
  else                { telem("ACT turn around, now facing %s", absName[target]); pivot(false); pivot(false); }
  facing = target;
  printReadings("TURN");
}

// ---------- Sensors ----------
// Read one ToF and save its range status. Use 8190 to represent no range.
uint16_t readSensor(int i) {
  VL53L0X_RangingMeasurementData_t m;
  tof[i].rangingTest(&m, false);
  rstat[i] = m.RangeStatus;
  return (m.RangeStatus == 4) ? 8190 : m.RangeMilliMeter;
}

void readToFs() {
  for (int i = 0; i < 3; i++) {
    dist[i] = readSensor(i);
    if (dist[i] < 8190) pushSample(i, dist[i]);
  }
}

void settleReadings() {
  resetFilters();
  for (int k = 0; k < SETTLE_READS; k++) {
    readToFs();
    delay(30);
  }
}

void printReadings(const char* tag) {
  settleReadings();
  int fr = robotRow + DR[facing];
  int fc = robotCol + DC[facing];
  telem("%s (%d,%d) facing (%d,%d): F=%d(%s) L=%d(%s) R=%d(%s)",
        tag, robotRow, robotCol, fr, fc,
        dist[0], sideState(dist[0], rstat[0], FRONT_WALL_MM),
        dist[1], sideState(dist[1], rstat[1], LEFT_WALL_MM),
        dist[2], sideState(dist[2], rstat[2], RIGHT_WALL_MM));
}

// ---------- Centering between side walls ----------
float centerError(bool& valid) {
  bool okL, okR;
  float l = smoothed(1, okL);
  float r = smoothed(2, okR);
  valid = okL && okR && l <= LEFT_WALL_MM && r <= RIGHT_WALL_MM;
  return (l - r) - (CENTER_L_MM - CENTER_R_MM);
}

void nudgeSideways(bool toLeft) {
  turn90(toLeft, NUDGE_DEG);
  float err = offGrid();                          // + = drifting left
  int corr = (int)(err * 4.0);                    // gain: raise if slow to correct, lower if it wobbles
  int rightPwm = constrain(AUTO_RIGHT_SPEED + corr, 0, 255);
  drive(AUTO_SPEED, rightPwm);
  unsigned long t0 = millis();
  while (millis() - t0 < NUDGE_MS) {
    updateHeading();
    delay(5);
  }
  stopMotors();
  turn90(!toLeft, NUDGE_DEG);
}

void checkCentering() {
  settleReadings();
  bool valid;
  float e = centerError(valid);
  if (!valid) {
    telem("ACT centering skipped, need both side walls");
    return;
  }
  if (fabsf(e) <= CENTER_TOL_MM) {
    telem("ACT centered, error %+.0f mm", e);
    return;
  }
  telem("ACT off center %+.0f mm", e);
  if (CENTER_FIX_ENABLED) {
    nudgeSideways(e > 0);   // too close to the right wall: move left
    settleReadings();
    bool v2;
    float e2 = centerError(v2);
    if (v2) telem("ACT after nudge, error %+.0f mm", e2);
  }
}

// ---------- Front spacing ----------
void backOffIfTooClose() {
  for (int step = 0; step < MAX_BACK_STEPS; step++) {
    settleReadings();
    bool ok;
    float f = smoothed(0, ok);
    if (!ok || f >= FRONT_MIN_MM) return;
    telem("ACT back to correct, front %.0f mm, moving back %d ms", f, BACK_STEP_MS);
    drive(-BACK_SPEED, -BACK_RIGHT_SPEED);
    unsigned long t0 = millis();
    while (millis() - t0 < BACK_STEP_MS) {
      updateHeading();
      delay(5);
    }
    stopMotors();
  }
}

void forwardToWall() {
  for (int step = 0; step < MAX_FORWARD_STEPS; step++) {
    settleReadings();
    bool ok;
    float f = smoothed(0, ok);
    if (!ok || f <= FRONT_MAX_MM || f > FRONT_SEEN_MM) return;
    telem("ACT forward to correct, front %.0f mm, moving forward %d ms", f, FORWARD_STEP_MS);
    drive(AUTO_SPEED, AUTO_RIGHT_SPEED);
    unsigned long t0 = millis();
    while (millis() - t0 < FORWARD_STEP_MS) {
      updateHeading();
      delay(5);
    }
    stopMotors();
  }
}

// ---------- Mapping ----------
bool inBounds(int row, int col) {
  return row >= 0 && row < ROWS && col >= 0 && col < COLS;
}

void setWall(int row, int col, int dir) {
  if (!inBounds(row, col)) return;
  wallMap[row][col][dir] = true;
  openMap[row][col][dir] = false;
  int nr = row + DR[dir], nc = col + DC[dir];
  if (inBounds(nr, nc)) {
    wallMap[nr][nc][(dir + 2) % 4] = true;
    openMap[nr][nc][(dir + 2) % 4] = false;
  }
}

void setOpen(int row, int col, int dir) {
  if (!inBounds(row, col)) return;
  int nr = row + DR[dir], nc = col + DC[dir];
  if (!inBounds(nr, nc)) return;
  int opposite = (dir + 2) % 4;
  if (wallMap[row][col][dir] || wallMap[nr][nc][opposite]) return;
  openMap[row][col][dir] = true;
  openMap[nr][nc][opposite] = true;
}

void initMazeBoundaries() {
  for (int r = 0; r < ROWS; r++) {
    for (int c = 0; c < COLS; c++) {
      for (int d = 0; d < 4; d++) {
        if (!inBounds(r + DR[d], c + DC[d])) setWall(r, c, d);
      }
    }
  }
}

void recordSide(int sensor, int dir, uint16_t threshold) {
  bool ok;
  float reading = smoothed(sensor, ok);
  if (!ok) return;
  if (reading <= threshold) {
    setWall(robotRow, robotCol, dir);
  } else if (rstat[sensor] == 0 && dist[sensor] > threshold && dist[sensor] < 8190) {
    setOpen(robotRow, robotCol, dir);
  }
}

// ---------- Driving ----------
bool driveTile(bool knownOpen) {
  unsigned long start = millis();
  unsigned long lastLog = start;
  resetFilters();
  lastLeftPwm = 0;
  lastRightPwm = 0;
  telem("ACT moving forward into cell, up to %d ms", TILE_MS);

  const uint16_t stopMm = knownOpen ? KNOWN_OPEN_STOP_MM : FRONT_WALL_MM;

  while (millis() - start < TILE_MS) {
    readToFs();
    updateHeading();

    bool okF;
    float fF = smoothed(0, okF);

    if (okF && fF <= stopMm) {
      telem("ACT stop, front %s at %.0f mm, after %lu ms",
            knownOpen ? "obstacle" : "wall", fF, (unsigned long)(millis() - start));
      if (shortestRun) {
        // A replay obstruction makes localization uncertain. Stop now and do not try another move.
        stopMotors();
        digitalWrite(STBY, LOW);
      } else {
        rampToStop(lastLeftPwm != 0 || lastRightPwm != 0);
        if (!knownOpen) setWall(robotRow, robotCol, facing);
      }
      return false;
    }

    drive(AUTO_SPEED, AUTO_RIGHT_SPEED);
    lastLeftPwm = AUTO_SPEED;
    lastRightPwm = AUTO_RIGHT_SPEED;

    if (millis() - lastLog >= 100) {
      lastLog = millis();
      telem("ACT straight at %lu ms (F=%d L=%d R=%d) off grid %+.1f",
            (unsigned long)(millis() - start), dist[0], dist[1], dist[2], offGrid());
    }

    delay(LOOP_MS);
  }
  telem("ACT stop, cell done after %d ms", TILE_MS);
  rampToStop(lastLeftPwm != 0 || lastRightPwm != 0);
  return true;
}

// ---------- Crash recovery ----------
int readSideMedian(int sensorIdx) {
  uint16_t v[3];
  for (int k = 0; k < 3; k++) {
    v[k] = readSensor(sensorIdx);
    delay(20);
  }
  for (int a = 0; a < 2; a++) {
    for (int b = 0; b < 2 - a; b++) {
      if (v[b] > v[b + 1]) { uint16_t t = v[b]; v[b] = v[b + 1]; v[b + 1] = t; }
    }
  }
  return (v[1] >= 8190) ? -1 : (int)v[1];
}

void timedDrive(int left, int right, int ms) {
  drive(left, right);
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    updateHeading();
    delay(5);
  }
  stopMotors();
}

void crashSettle() {
  unsigned long t0 = millis();
  while (millis() - t0 < CRASH_SETTLE_MS) {
    updateHeading();
    delay(10);
  }
}

bool recoverSide(int sensorIdx, bool pivotAwayLeft, int crashMm,
                 int winMin, int winMax, const char* name) {
  int r = readSideMedian(sensorIdx);
  if (r < 0 || r >= crashMm) return false;

  telem("CRASH %s %d mm, backing up", name, r);
  timedDrive(-BACK_SPEED, -BACK_RIGHT_SPEED, BACK_STEP_MS);
  crashSettle();

  for (int p = 0; p < CRASH_MAX_PIVOTS; p++) {
    r = readSideMedian(sensorIdx);
    if (r < 0) {
      telem("CRASH %s sensor lost, stopping recovery", name);
      break;
    }
    if (r >= winMin && r <= winMax) {
      telem("CRASH %s recovered, %d mm", name, r);
      break;
    }
    bool tooClose = r < winMin;
    bool turnLeft = tooClose ? pivotAwayLeft : !pivotAwayLeft;
    telem("CRASH %s pivot %s, %d mm", name, turnLeft ? "left" : "right", r);
    if (turnLeft) timedDrive(-PULSE_SPEED, PULSE_RIGHT_SPEED, CRASH_PIVOT_MS);
    else          timedDrive(PULSE_SPEED, -PULSE_RIGHT_SPEED, CRASH_PIVOT_MS);
    crashSettle();
  }

  telem("CRASH %s forward %d pulses", name, CRASH_FWD_PULSES);
  for (int i = 0; i < CRASH_FWD_PULSES; i++) {
    timedDrive(AUTO_SPEED, AUTO_RIGHT_SPEED, CRASH_FWD_MS);
    crashSettle();
  }
  return true;
}

bool crashRecover() {
  bool right = recoverSide(2, true,  RIGHT_CRASH_MM, RIGHT_WIN_MIN_MM, RIGHT_WIN_MAX_MM, "RIGHT");
  bool left  = recoverSide(1, false, LEFT_CRASH_MM,  LEFT_WIN_MIN_MM,  LEFT_WIN_MAX_MM,  "LEFT");
  return right || left;
}

// ---------- Cell moves ----------
void ensureSquare() {
  settleHeading();
  if (fabsf(offGrid()) > TURN_DRIFT_TOL_DEG) {
    telem("ACT not square before forward, off grid %+.1f deg", offGrid());
    straightenCar(gridYaw, TURN_DRIFT_TOL_DEG);
  }
}

bool moveCell() {
  ensureSquare();
  if (shortestRun && fabsf(offGrid()) > TURN_DRIFT_TOL_DEG) {
    telem("RUN HALT: cannot align before move (error %+.1f deg)", offGrid());
    stopMotors();
    digitalWrite(STBY, LOW);
    return false;
  }

  bool knownOpen = openMap[robotRow][robotCol][facing];

  if (!driveTile(knownOpen)) {
    if (shortestRun) return false;
    backOffIfTooClose();
    forwardToWall();
    straightenCar(gridYaw, DRIFT_TOL_DEG);
    return false;
  }
  backOffIfTooClose();
  forwardToWall();
  straightenCar(gridYaw, DRIFT_TOL_DEG);
  crashRecover();
  checkCentering();
  rezeroBias();
  if (!shortestRun) setOpen(robotRow, robotCol, facing);
  robotRow += DR[facing];
  robotCol += DC[facing];
  printReadings("FWD");
  telem("ACT moved to (%d,%d)", robotRow, robotCol);
  return true;
}

void sense() {
  backOffIfTooClose();
  forwardToWall();
  settleReadings();
  recordSide(0, facing, FRONT_WALL_MM);
  recordSide(1, (facing + 3) % 4, LEFT_WALL_MM);
  recordSide(2, (facing + 1) % 4, RIGHT_WALL_MM);

  int fr = robotRow + DR[facing];
  int fc = robotCol + DC[facing];
  telem("CELL (%d,%d) facing (%d,%d): F=%d(%s) L=%d(%s) R=%d(%s)",
        robotRow, robotCol, fr, fc,
        dist[0], sideState(dist[0], rstat[0], FRONT_WALL_MM),
        dist[1], sideState(dist[1], rstat[1], LEFT_WALL_MM),
        dist[2], sideState(dist[2], rstat[2], RIGHT_WALL_MM));
  delay(CELL_STOP_MS);
}

void pushCell(int r, int c) {
  stackR[stackTop] = r;
  stackC[stackTop] = c;
  stackTop++;
}

// ---------- Exploration (DFS with a stack) ----------
void exploreMaze() {
  visited[robotRow][robotCol] = true;
  sense();
  pushCell(robotRow, robotCol);

  while (stackTop > 0 && !halted) {
    int r = stackR[stackTop - 1];
    int c = stackC[stackTop - 1];

    int next = -1;
    for (int d = 0; d < 4; d++) {
      int nr = r + DR[d], nc = c + DC[d];
      if (nr < 0 || nr >= ROWS || nc < 0 || nc >= COLS) continue;
      if (wallMap[r][c][d]) continue;
      if (visited[nr][nc]) continue;
      next = d;
      break;
    }

    if (next >= 0) {
      telem("go %s from (%d,%d)", absName[next], r, c);
      turnTo(next);
      if (!moveCell()) {
        sense();
        continue;
      }
      visited[robotRow][robotCol] = true;
      sense();
      pushCell(robotRow, robotCol);
    } else {
      stackTop--;
      if (stackTop == 0) break;
      int pr = stackR[stackTop - 1];
      int pc = stackC[stackTop - 1];
      int back = -1;
      for (int d = 0; d < 4; d++) {
        if (r + DR[d] == pr && c + DC[d] == pc) back = d;
      }
      if (back < 0) { halted = true; telem("HALT: no route back from (%d,%d)", r, c); break; }
      telem("dead end at (%d,%d), back %s", r, c, absName[back]);
      turnTo(back);
      if (!moveCell()) {
        halted = true;
        telem("HALT: could not drive back to (%d,%d)", pr, pc);
        break;
      }
    }
  }

  stopMotors();
  telem(halted ? "EXPLORE STOPPED EARLY" : "EXPLORE COMPLETE");
}

char mapSymbol(int r, int c, int d) {
  if (wallMap[r][c][d]) return '#';
  if (openMap[r][c][d]) return '.';
  return '?';
}

void printMap() {
  for (int r = 0; r < ROWS; r++) {
    char line[128];
    int p = 0;
    for (int c = 0; c < COLS; c++) {
      p += snprintf(line + p, sizeof(line) - p, "%c%c%c%c ",
        mapSymbol(r, c, ABS_FORWARD),
        mapSymbol(r, c, ABS_RIGHT),
        mapSymbol(r, c, ABS_BACK),
        mapSymbol(r, c, ABS_LEFT));
    }
    telem("%s", line);
  }
}

// ---------- Dijkstra: shortest path on the explored maze ----------
int cellId(int r, int c) { return r * COLS + c; }

bool usableEdge(int r, int c, int d) {
  if (!inBounds(r, c) || !visited[r][c]) return false;
  int nr = r + DR[d], nc = c + DC[d];
  if (!inBounds(nr, nc) || !visited[nr][nc]) return false;
  int opposite = (d + 2) % 4;
  return openMap[r][c][d] && openMap[nr][nc][opposite] &&
         !wallMap[r][c][d] && !wallMap[nr][nc][opposite];
}

bool findShortestPath(int goalRow, int goalCol) {
  pathLength = 0;
  if (!inBounds(goalRow, goalCol) || !visited[goalRow][goalCol] ||
      !visited[START_ROW][START_COL]) {
    telem("DIJKSTRA FAIL: start or goal not mapped");
    return false;
  }

  const int INF = 1000000;
  int distance[NODE_COUNT];
  int previous[NODE_COUNT];
  for (int i = 0; i < NODE_COUNT; i++) {
    distance[i] = INF;
    previous[i] = -1;
  }

  using Entry = std::pair<int, int>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> pq;
  int start = cellId(START_ROW, START_COL);
  int goal = cellId(goalRow, goalCol);
  distance[start] = 0;
  pq.push({0, start});

  while (!pq.empty()) {
    Entry current = pq.top();
    pq.pop();
    int cost = current.first;
    int u = current.second;
    if (cost != distance[u]) continue;
    if (u == goal) break;

    int r = u / COLS, c = u % COLS;
    for (int d = 0; d < 4; d++) {
      if (!usableEdge(r, c, d)) continue;
      int v = cellId(r + DR[d], c + DC[d]);
      int newCost = cost + 1;
      if (newCost < distance[v]) {
        distance[v] = newCost;
        previous[v] = u;
        pq.push({newCost, v});
      }
    }
  }

  if (distance[goal] == INF) {
    telem("DIJKSTRA FAIL: no confirmed route to (%d,%d)", goalRow, goalCol);
    return false;
  }

  for (int v = goal; v != -1; v = previous[v]) {
    if (pathLength >= NODE_COUNT) {
      pathLength = 0;
      return false;
    }
    shortestPath[pathLength++] = v;
    if (v == start) break;
  }
  if (shortestPath[pathLength - 1] != start) {
    pathLength = 0;
    return false;
  }
  for (int i = 0; i < pathLength / 2; i++) {
    int tmp = shortestPath[i];
    shortestPath[i] = shortestPath[pathLength - 1 - i];
    shortestPath[pathLength - 1 - i] = tmp;
  }

  telem("DIJKSTRA COMPLETE: %d moves, %d mm nominal distance", distance[goal], distance[goal] * CELL_MM);
  for (int i = 0; i < pathLength; i++) {
    telem("PATH %02d: (%d,%d)", i, shortestPath[i] / COLS, shortestPath[i] % COLS);
  }
  return true;
}

// ---------- Manual return to start ----------
void waitForReposition() {
  stopMotors();
  digitalWrite(STBY, LOW);
  rgbLedWrite(RGB_LED_PIN, 255, 0, 0);
  telem("REPOSITION: place robot at (%d,%d), facing %s. Release before green.",
        START_ROW, START_COL, absName[START_FACING]);

  unsigned long start = millis();
  while (millis() - start < REPOSITION_MS) {
    delay(10);
  }

  robotRow = START_ROW;
  robotCol = START_COL;
  facing = START_FACING;
  yawAbs = 0;
  gridYaw = 0;
  yawDeg = 0;
  rawYawDeg = 0;
  lastLeftPwm = 0;
  lastRightPwm = 0;
  resetFilters();
  lastHeadingUs = micros();
  stopMotors();
  digitalWrite(STBY, HIGH);
  rgbLedWrite(RGB_LED_PIN, 0, 255, 0);
}

// ---------- Replay the shortest path ----------
bool followShortestPath() {
  shortestRun = true;
  telem("RUN START: %d moves", pathLength - 1);

  for (int i = 1; i < pathLength; i++) {
    int nr = shortestPath[i] / COLS, nc = shortestPath[i] % COLS;
    int dir = -1;
    for (int d = 0; d < 4; d++) {
      if (robotRow + DR[d] == nr && robotCol + DC[d] == nc) {
        dir = d;
        break;
      }
    }
    if (dir < 0 || !usableEdge(robotRow, robotCol, dir)) {
      telem("RUN HALT: invalid planned edge to (%d,%d)", nr, nc);
      halted = true;
      break;
    }

    telem("RUN STEP %d/%d: (%d,%d) -> (%d,%d), %s", i, pathLength - 1,
          robotRow, robotCol, nr, nc, absName[dir]);
    turnTo(dir);
    if (!moveCell() || robotRow != nr || robotCol != nc) {
      telem("RUN HALT: move failed; physical position may be uncertain");
      halted = true;
      break;
    }
  }

  stopMotors();
  digitalWrite(STBY, LOW);
  shortestRun = false;
  if (halted) {
    rgbLedWrite(RGB_LED_PIN, 255, 0, 0);
    return false;
  }
  rgbLedWrite(RGB_LED_PIN, 0, 0, 255);
  telem("RUN COMPLETE: exit (%d,%d), %d moves, %d cells including start",
        robotRow, robotCol, pathLength - 1, pathLength);
  return true;
}

// ---------- Run control (called from manual.ino loop() on a nav button press) ----------
void resetMaze() {
  for (int r = 0; r < ROWS; r++) {
    for (int c = 0; c < COLS; c++) {
      visited[r][c] = false;
      for (int d = 0; d < 4; d++) {
        wallMap[r][c][d] = false;
        openMap[r][c][d] = false;
      }
    }
  }
  pathLength = 0;
  stackTop = 0;
  halted = false;
  shortestRun = false;
  robotRow = START_ROW;
  robotCol = START_COL;
  facing = START_FACING;
  yawAbs = 0;
  gridYaw = 0;
  yawDeg = 0;
  rawYawDeg = 0;
  lastLeftPwm = 0;
  lastRightPwm = 0;
  resetFilters();
}

void runAutonomous() {
  if (!imuOk) return;          // no IMU: the run cannot be done safely

  resetMaze();
  stopMotors();
  digitalWrite(STBY, HIGH);

  calibrateGyro();             // car must be still; the button is pressed after a manual run
  yawAbs = 0;
  gridYaw = 0;

  rgbLedWrite(RGB_LED_PIN, 255, 0, 0);
  delay(START_DELAY_MS);       // time to place the car at the start cell
  rgbLedWrite(RGB_LED_PIN, 0, 0, 0);

  initMazeBoundaries();
  exploreMaze();
  printMap();

  if (halted || !findShortestPath(GOAL_ROW, GOAL_COL)) {
    stopMotors();
    digitalWrite(STBY, LOW);
    rgbLedWrite(RGB_LED_PIN, 255, 0, 0);
  } else {
    waitForReposition();
    followShortestPath();
  }

  stopMotors();
  digitalWrite(STBY, HIGH);    // hand control back to manual mode
}