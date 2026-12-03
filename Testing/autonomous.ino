#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include <Adafruit_ICM20948.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <queue>
#include <vector>
#include <functional>
#include <utility>

// ---------- Motor pins (TB6612FNG, same as receiver) ----------
const int AIN1 = 4, AIN2 = 5, PWMA = 6;     // left motor
const int BIN1 = 15, BIN2 = 16, PWMB = 17;  // right motor
const int STBY = 7;

// ---------- Status LED (onboard RGB LED on ESP32-S3 DevKitC-1) ----------
const int RGB_LED_PIN = 38;

// ---------- Speeds ----------
const int SPEED = 128;
const int RIGHT_SPEED = 151;

// ---------- Timing ----------
const int CELL_MM = 310;            // 31 cm cell, for reference
const int TILE_MS = 750;            // time to drive one cell
const int CELL_STOP_MS = 5000;      // pause after each cell's readings are printed
const int LOOP_MS = 20;             // sensor check interval during a move
const int START_DELAY_MS = 5000;    // LED red: time to place the car at the start cell
const unsigned long REPOSITION_MS = 10000; // manual return to start
const int SETTLE_READS = 3;         // fresh readings taken at each cell before sensing

// ---------- IMU turning ----------
const int IMU_SIGN = 1;                      // set to -1 if a left turn reads negative
const float TURN_TARGET_DEG = 54.5;          // gyro amount per 90-degree turn, before tilt correction
const float TURN_TILT_GAIN = 1.0;            // how much of the measured off-grid error to correct in the turn
const float TURN_MIN_DEG = 50.0;             // smallest turn allowed after tilt correction
const float TURN_MAX_DEG = 60.0;             // largest turn allowed after tilt correction
const unsigned long TURN_TIMEOUT_MS = 2000;  // safety stop if the gyro never reaches the target
const int GYRO_CAL_MS = 2000;                // how long the car must sit still at startup
const int GYRO_PRINT_MS = 250;               // how often the GYRO readout prints during a turn

// ---------- Reorient after every turn ----------
const float TURN_DRIFT_TOL_DEG = 1.5;        // heading error allowed after a turn, before forward
const int TURN_REORIENT_TRIES = 3;           // straightening rounds after each turn

// ---------- Bias re-zero (done while the car is stopped at each cell) ----------
const int REZERO_MS = 500;                   // how long to sample the still gyro
const float REZERO_MAX_CHANGE = 0.5;         // ignore a new bias that differs by more than this (deg/s)

// ---------- Straightening (once stopped) ----------
const float DRIFT_TOL_DEG = 3.0;    // heading error allowed after a forward drive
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
// Recovery is ToF-only: the gyro is not used to steer or realign during recovery.
// Right wall: touching if right < RIGHT_CRASH_MM; recover to RIGHT_WIN_MIN..RIGHT_WIN_MAX.
const int RIGHT_CRASH_MM = 23;
const int RIGHT_WIN_MIN_MM = 35;
const int RIGHT_WIN_MAX_MM = 60;
// Left wall: touching if left < LEFT_CRASH_MM; recover to LEFT_WIN_MIN..LEFT_WIN_MAX.
const int LEFT_CRASH_MM = 60;
const int LEFT_WIN_MIN_MM = 80;
const int LEFT_WIN_MAX_MM = 90;
const int CRASH_PIVOT_MS = 50;      // one pivot pulse during recovery
const int CRASH_MAX_PIVOTS = 20;    // safety cap on pivot pulses per recovery
const int CRASH_FWD_PULSES = 2;     // forward pulses after a recovery
const int CRASH_FWD_MS = 100;       // length of one recovery forward pulse
const int CRASH_SETTLE_MS = 80;     // pause after each recovery move

// ---------- Centering between side walls ----------
// Measured with the car centered in a corridor (LEFT ~162, RIGHT ~71).
// The offset comes from how the sensors are mounted, so it is the reference.
const float CENTER_L_MM = 162.4;     // LEFT reading when centered
const float CENTER_R_MM = 70.9;      // RIGHT reading when centered
const float CENTER_TOL_MM = 10.0;    // allowed error in (LEFT - RIGHT) before flagging
const bool CENTER_FIX_ENABLED = false;  // false = only log; true = nudge sideways when off center
const float NUDGE_DEG = 8.0;         // gyro angle used to angle the car toward the side
const int NUDGE_MS = 300;            // how long the car drives at that angle

// ---------- Smoothing ----------
const int SMOOTH_N = 5;                       // recent readings kept per sensor
const float JUMP_MM = 40;                     // readings farther than this from the median are ignored

// ---------- I2C bus (shared by ToF sensors and IMU) ----------
const int SDA_PIN = 8, SCL_PIN = 9;

// ---------- ToF sensors ----------
const int XSHUT[3] = {41, 42, 40};          // front, left, right
const uint8_t ADDR[3] = {0x30, 0x31, 0x32};
const char* SENSOR_NAME[3] = {"FRONT", "LEFT", "RIGHT"};
Adafruit_VL53L0X tof[3];
uint16_t dist[3];                            // front, left, right in mm (raw, latest)
uint8_t rstat[3];                            // 0 = valid, 2 = weak, 4 = none

// ---------- IMU (ICM-20948, AD0 to GND = address 0x68) ----------
Adafruit_ICM20948 imu;
float biasX = 0;          // stationary gyro offsets, raw deg/s
float biasY = 0;
float biasZ = 0;
float yawDeg = 0;         // corrected rotation during the current turn, degrees
float rawYawDeg = 0;      // uncorrected rotation during the current turn, degrees
unsigned long lastHeadingUs = 0;

// Absolute heading within a run. Reset only after manual repositioning. Positive = left.
float yawAbs = 0;
// The grid direction the car should be pointing at, as an unwrapped absolute angle.
// Starts at 0 (the direction the car points at power-on). Each left turn adds 90, each right turn subtracts 90.
float gridYaw = 0;

// ---------- Wall thresholds (mm): at or below = wall ----------
const uint16_t FRONT_WALL_MM = 250;
const uint16_t LEFT_WALL_MM  = 300;
const uint16_t RIGHT_WALL_MM = 250;
// Front stop distance when the edge is already known to be open (only for close obstacles).
const uint16_t KNOWN_OPEN_STOP_MM = 100;

// ---------- Directions (absolute: 0 = down, 1 = west, 2 = up, 3 = east) ----------
// Right turns step forward through this order: down -> west -> up -> east.
const int DIR_FORWARD = 0;
const int DIR_RIGHT   = 1;
const int DIR_BACK    = 2;
const int DIR_LEFT    = 3;
const char* absName[4] = {"down", "west", "up", "east"};

// Facing down, the car's right is west (column - 1) and its left is east (column + 1).
const int DR[4] = { 1,  0, -1,  0};
const int DC[4] = { 0, -1,  0,  1};

// ---------- Start position ----------
// Rows and columns count from the top-left cell (0,0).
// START_FACING uses the direction numbers above: 0 = down, 1 = west, 2 = up, 3 = east.
const int START_ROW = 0;                 // set to your start row
const int START_COL = 0;                 // set to your start column
const int START_FACING = DIR_FORWARD;    // direction the car points at power-on

// ---------- Maze memory ----------
// Each cell is a vertex; an opening between two adjacent cells is an edge.
const int ROWS = 5, COLS = 5;
// Each cell stores four absolute directions, not relative sensor directions.
// Both maps start false. Neither wall nor open = unknown.
bool wallMap[ROWS][COLS][4];
bool openMap[ROWS][COLS][4]; // verified open edges, not merely absence of a wall
// True once DFS has entered the cell; not the same as an open passage.
bool visited[ROWS][COLS];

// Test-sketch destination (this sketch does not include an RFID reader).
// Change these two coordinates if your actual finish tile is different.
const int GOAL_ROW = 0;
const int GOAL_COL = 2;

// Flatten the grid into 25 cell IDs so Dijkstra can use one-dimensional arrays.
const int NODE_COUNT = ROWS * COLS;
int shortestPath[NODE_COUNT]; // flattened cell IDs, start through goal
int pathLength = 0;           // number of vertices, not edges
// False during DFS; true when following the stored route without changing the map.
bool shortestRun = false;

// Current estimated cell and heading, updated as the car moves or turns.
int robotRow = START_ROW, robotCol = START_COL;
int facing = START_FACING;

// DFS stack: parallel row and column arrays store the current branch.
// stackTop counts the entries; stackTop - 1 is the current cell.
int stackR[ROWS * COLS], stackC[ROWS * COLS];
int stackTop = 0;

// Set when exploration or route traversal cannot safely continue.
bool halted = false;

// Speeds applied on the most recent drive loop (used to know whether the car was moving)
int lastLeftPwm = 0, lastRightPwm = 0;

// ---------- Telemetry ----------
// USB (S3 Serial Monitor) prints everything.
// ESP-NOW (to the C6) sends all telemetry for battery-powered runs.
const uint8_t TELEM_CHANNEL = 1;     // must match CHANNEL on the C6
const bool TELEM_USB = true;         // print telemetry to the S3 Serial Monitor
const bool C6_ONLY_READINGS = false; // false = C6 gets every telemetry message
uint8_t BCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
bool telemReady = false;

// Put the S3 on the same Wi-Fi channel as the C6, without joining a router.
// Register the broadcast address as an ESP-NOW peer.
void initTelemetry() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(TELEM_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    return;
  }
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BCAST, 6);
  peer.channel = TELEM_CHANNEL;
  peer.encrypt = false;
  if (esp_now_add_peer(&peer) != ESP_OK) {
    Serial.println("ESP-NOW add peer failed");
    return;
  }
  telemReady = true;
}

// printf-style message. Always printed on USB if TELEM_USB is true.
// Sent to the C6 only if it is a reading line, or if C6_ONLY_READINGS is false.
void telem(const char* fmt, ...) {
  char buf[200];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  if (TELEM_USB) Serial.println(buf);
  // With C6_ONLY_READINGS false, every message passed to telem() is sent.
  bool reading = strncmp(buf, "CELL", 4) == 0 || strncmp(buf, "TURN", 4) == 0;
  if (telemReady && (!C6_ONLY_READINGS || reading))
    esp_now_send(BCAST, (const uint8_t*)buf, strlen(buf));
}

// Describes one sensor: wall, open, weak, or none
const char* sideState(uint16_t d, uint8_t st, uint16_t thr) {
  if (st == 4 || d >= 8190) return "none";
  if (st != 0) return "weak";
  return d <= thr ? "wall" : "open";
}

// ---------- Smoothing filter ----------
struct Filter { uint16_t buf[SMOOTH_N]; int n = 0; int idx = 0; };
Filter filt[3];

// Clear the sample history so old readings from another cell are not reused.
void resetFilters() {
  for (int i = 0; i < 3; i++) { filt[i].n = 0; filt[i].idx = 0; }
}

// Keep valid and weak readings only. "None" is stored as 8190 and skipped.
void pushSample(int i, uint16_t d) {
  Filter& f = filt[i];
  f.buf[f.idx] = d;
  f.idx = (f.idx + 1) % SMOOTH_N;
  if (f.n < SMOOTH_N) f.n++;
}

// Median of recent samples, then average only the ones close to it.
// ok = false until at least 2 samples exist.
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

// Forward declarations (also allow this sketch to be compiled as main.cpp).
void updateHeading();
void printReadings(const char* tag);

// ---------- Motors ----------
// The sign sets the motor direction; the magnitude sets the PWM duty.
void setMotor(int in1, int in2, int pwmPin, int speed) {
  digitalWrite(in1, speed > 0 ? HIGH : LOW);
  digitalWrite(in2, speed < 0 ? HIGH : LOW);
  ledcWrite(pwmPin, abs(speed));
}

// Apply the requested speed to each motor independently.
void drive(int left, int right) {
  setMotor(AIN1, AIN2, PWMA, left);
  setMotor(BIN1, BIN2, PWMB, right);
}

void stopMotors() {
  drive(0, 0);
}

// Stop smoothly: slow both wheels in steps, then a short brake.
// The gyro keeps updating during the ramp, so drift here is counted.
void rampToStop(bool wasDriving) {
  if (!wasDriving) {
    stopMotors();
    return;
  }

  const int RAMP_STEPS = 10;      // more steps = smoother slowdown
  const int RAMP_STEP_MS = 100;   // 10 x 100 ms = 1000 ms total ramp

  for (int step = RAMP_STEPS; step >= 1; step--) {
    float f = (float)step / RAMP_STEPS;
    drive((int)(SPEED * f), (int)(RIGHT_SPEED * f));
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
// Measures the stationary offset on all three axes while the car sits still.
void calibrateGyro() {
  telem("GYRO ========== CALIBRATION ==========");
  telem("GYRO Keep the car completely still.");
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
  telem("GYRO Calibration complete.");
  telem("GYRO X-axis bias: %+.4f deg/s", biasX);
  telem("GYRO Y-axis bias: %+.4f deg/s", biasY);
  telem("GYRO Z-axis bias: %+.4f deg/s", biasZ);
  telem("GYRO =================================");
}

// Re-measures the Z bias while the car is stopped, so slow drift in the
// sensor does not build up over the run. Ignored if the change looks too large.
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
    telem("GYRO Z bias re-zeroed to %+.4f deg/s", biasZ);
  } else {
    telem("GYRO Z re-zero ignored (new %+.4f deg/s)", newBias);
  }
}

// Prints the same readout as the test sketch, for the Z axis (the turn axis).
void printGyroBlock(float rawVel, float biasVel, float corrVel) {
  telem("GYRO ----------------------------------------");
  telem("GYRO Selected Axis        : Z");
  telem("GYRO Raw Velocity         : %+8.3f deg/s", rawVel);
  telem("GYRO Velocity Bias        : %+8.3f deg/s", biasVel);
  telem("GYRO Corrected Velocity   : %+8.3f deg/s", corrVel);
  telem("GYRO Raw Rotation         : %+8.2f deg", rawYawDeg);
  telem("GYRO Corrected Rotation   : %+8.2f deg", yawDeg);
  telem("GYRO Angle Correction     : %+8.2f deg", yawDeg - rawYawDeg);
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

// Once stopped, pulse until the car is square to the grid direction goal,
// within tolDeg. The pulse length adapts:
//  - a pulse that moves the car too little gets longer (overcomes friction)
//  - a pulse that overshoots gets shorter
//  - a pulse that makes the error worse is undone and the length is halved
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
// Also adds the turn to the absolute heading.
void turn90(bool toLeft, float targetDeg) {
  yawDeg = 0;
  rawYawDeg = 0;
  const float TARGET = targetDeg;
  unsigned long t0 = millis();
  lastHeadingUs = micros();
  unsigned long lastPrint = millis();

  if (toLeft) drive(-SPEED, RIGHT_SPEED);   // counterclockwise
  else        drive( SPEED, -RIGHT_SPEED);  // clockwise

  while (true) {
    sensors_event_t accel, gyro, temp;
    imu.getEvent(&accel, &gyro, &temp);

    float rawVel  = IMU_SIGN * (gyro.gyro.z * 180.0 / PI);
    float biasVel = IMU_SIGN * biasZ;
    float corrVel = rawVel - biasVel;

    unsigned long now = micros();
    float dt = (now - lastHeadingUs) / 1000000.0;
    lastHeadingUs = now;

    rawYawDeg += rawVel * dt;   // uncorrected angle for this turn
    yawDeg    += corrVel * dt;  // corrected angle for this turn, used for the stop
    yawAbs    += corrVel * dt;  // absolute heading, never reset

    if (toLeft && yawDeg >= TARGET) break;
    if (!toLeft && yawDeg <= -TARGET) break;
    if (millis() - t0 > TURN_TIMEOUT_MS) {
      telem("ACT turn timeout, gyro only %.1f deg", yawDeg);
      break;
    }

    if (millis() - lastPrint >= GYRO_PRINT_MS) {
      lastPrint = millis();
      printGyroBlock(rawVel, biasVel, corrVel);
    }
    delay(5);
  }
  stopMotors();
  telem("ACT turned %s, gyro %.1f deg", toLeft ? "left" : "right", fabsf(yawDeg));
}

// Turns 90 degrees. The gyro amount is TURN_TARGET_DEG, adjusted by how far
// the car is off grid before the turn. Then the car is squared to the new
// grid direction, within TURN_DRIFT_TOL_DEG, before anything else happens.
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

  // Reorient: straighten to the new grid direction, retrying if still off
  for (int t = 0; t < TURN_REORIENT_TRIES; t++) {
    straightenCar(goal, TURN_DRIFT_TOL_DEG);
    settleHeading();
    if (fabsf(offGrid()) <= TURN_DRIFT_TOL_DEG) break;
  }
  telem("ACT reoriented, off grid %+.1f deg", offGrid());
}

// Turns to the target direction, then reports what the sensors see from there.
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
// Hold all ToFs in shutdown, then enable one at a time to assign unique I2C addresses.
void initToFs() {
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  for (int i = 0; i < 3; i++) {
    pinMode(XSHUT[i], OUTPUT);
    digitalWrite(XSHUT[i], LOW);
  }
  delay(10);
  for (int i = 0; i < 3; i++) {
    digitalWrite(XSHUT[i], HIGH);
    delay(10);
    if (!tof[i].begin(ADDR[i])) {
      telem("ERROR %s ToF not found at 0x%02X", SENSOR_NAME[i], ADDR[i]);
    }
  }
}

// Read one ToF and save its range status. Use 8190 to represent no range.
uint16_t readSensor(int i) {
  VL53L0X_RangingMeasurementData_t m;
  tof[i].rangingTest(&m, false);
  rstat[i] = m.RangeStatus;
  return (m.RangeStatus == 4) ? 8190 : m.RangeMilliMeter;
}

// Read front, left and right; add readings other than the no-range value to the filter.
void readToFs() {
  for (int i = 0; i < 3; i++) {
    dist[i] = readSensor(i);
    if (dist[i] < 8190) pushSample(i, dist[i]);
  }
}

// Fresh readings for mapping: clear old history, then take a few new ones.
void settleReadings() {
  resetFilters();
  for (int k = 0; k < SETTLE_READS; k++) {
    readToFs();
    delay(30);
  }
}

// Takes fresh readings and sends one line: current cell, the cell it faces,
// and the front, left, right readings with their states.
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
// Returns (LEFT - RIGHT) minus the reference offset measured in a centered corridor.
// Positive = car is closer to the right wall than it should be.
// valid is false unless both side walls are seen.
float centerError(bool& valid) {
  bool okL, okR;
  float l = smoothed(1, okL);
  float r = smoothed(2, okR);
  valid = okL && okR && l <= LEFT_WALL_MM && r <= RIGHT_WALL_MM;
  return (l - r) - (CENTER_L_MM - CENTER_R_MM);
}

// Sideways correction: angle toward the side, drive a short way, then angle back.
// No gyro realign afterward; the next forward move's ensureSquare() handles heading.
// Only runs if CENTER_FIX_ENABLED.
void nudgeSideways(bool toLeft) {
  telem("ACT nudge %s", toLeft ? "left" : "right");
  turn90(toLeft, NUDGE_DEG);
  drive(SPEED, RIGHT_SPEED);
  unsigned long t0 = millis();
  while (millis() - t0 < NUDGE_MS) {
    updateHeading();
    delay(5);
  }
  stopMotors();
  turn90(!toLeft, NUDGE_DEG);
}

// Checks that a centered-between-walls car is centered. Logs the error.
// Only runs when both side walls are seen. Nudges only if CENTER_FIX_ENABLED.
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
// If the front wall is too close, reverse in short pulses, checking after each one.
void backOffIfTooClose() {
  for (int step = 0; step < MAX_BACK_STEPS; step++) {
    settleReadings();
    bool ok;
    float f = smoothed(0, ok);
    if (!ok || f >= FRONT_MIN_MM) return;   // no reading, or far enough away
    telem("ACT back to correct, front %.0f mm, moving back %d ms", f, BACK_STEP_MS);
    drive(-BACK_SPEED, -BACK_RIGHT_SPEED);
    delay(BACK_STEP_MS);
    stopMotors();
  }
}

// If a front wall is seen but too far away, drive forward in short pulses.
// Does nothing when the front is open (no wall within FRONT_SEEN_MM).
void forwardToWall() {
  for (int step = 0; step < MAX_FORWARD_STEPS; step++) {
    settleReadings();
    bool ok;
    float f = smoothed(0, ok);
    if (!ok || f <= FRONT_MAX_MM || f > FRONT_SEEN_MM) return;   // close enough, or no wall in range
    telem("ACT forward to correct, front %.0f mm, moving forward %d ms", f, FORWARD_STEP_MS);
    drive(SPEED, RIGHT_SPEED);
    delay(FORWARD_STEP_MS);
    stopMotors();
  }
}

// ---------- Mapping ----------
// Check that a cell is inside the 5 x 5 grid before accessing the arrays.
bool inBounds(int row, int col) {
  return row >= 0 && row < ROWS && col >= 0 && col < COLS;
}

// Mark a blocked edge and clear any previous open reading on that edge.
// Also mark the opposite side of the neighboring cell, if there is one.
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

// Every interior edge is shared by two neighboring cells.
// If observations conflict, keep the wall (conservative for replay).
void setOpen(int row, int col, int dir) {
  if (!inBounds(row, col)) return;
  int nr = row + DR[dir], nc = col + DC[dir];
  if (!inBounds(nr, nc)) return;
  // The neighbor sees this same opening in the opposite direction.
  int opposite = (dir + 2) % 4;
  if (wallMap[row][col][dir] || wallMap[nr][nc][opposite]) return;
  openMap[row][col][dir] = true;
  openMap[nr][nc][opposite] = true;
}

// Treat all edges leading outside the grid as walls before starting DFS.
void initMazeBoundaries() {
  for (int r = 0; r < ROWS; r++) {
    for (int c = 0; c < COLS; c++) {
      for (int d = 0; d < 4; d++) {
        if (!inBounds(r + DR[d], c + DC[d])) setWall(r, c, d);
      }
    }
  }
}

// Keep the original wall detection thresholds. Only confirm an opening
// from a smoothed reading AND a valid latest reading above the threshold.
// Missing/weak readings alone do not confirm open passages.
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
// Drive one cell straight at fixed speeds. The absolute heading keeps
// updating so the grid error can be measured afterwards.
// If the edge is already known to be open, only a close obstacle stops the move
// (KNOWN_OPEN_STOP_MM), and no wall is recorded. Otherwise the normal front-wall
// threshold applies. Returns false if the move was stopped early.
bool driveTile(bool knownOpen = false) {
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
        // A replay obstruction makes localization uncertain. Stop now,
        // preserve the explored map, and do not try another move.
        stopMotors();
        digitalWrite(STBY, LOW);
      } else {
        rampToStop(lastLeftPwm != 0 || lastRightPwm != 0);
        // Only record a wall when the passage was not already confirmed open.
        if (!knownOpen) setWall(robotRow, robotCol, facing);
      }
      return false;
    }

    drive(SPEED, RIGHT_SPEED);
    lastLeftPwm = SPEED;
    lastRightPwm = RIGHT_SPEED;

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
// Median of three readings from one side sensor (1 = left, 2 = right).
// Returns -1 if there is no reading.
int readSideMedian(int sensorIdx) {
  uint16_t v[3];
  for (int k = 0; k < 3; k++) {
    v[k] = readSensor(sensorIdx);
    delay(20);
  }
  // Sort three values
  for (int a = 0; a < 2; a++) {
    for (int b = 0; b < 2 - a; b++) {
      if (v[b] > v[b + 1]) { uint16_t t = v[b]; v[b] = v[b + 1]; v[b + 1] = t; }
    }
  }
  return (v[1] >= 8190) ? -1 : (int)v[1];
}

// Drive for ms while still integrating the gyro, so the heading stays correct.
void timedDrive(int left, int right, int ms) {
  drive(left, right);
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    updateHeading();
    delay(5);
  }
  stopMotors();
}

// Pause after a recovery move while still integrating the gyro.
void crashSettle() {
  unsigned long t0 = millis();
  while (millis() - t0 < CRASH_SETTLE_MS) {
    updateHeading();
    delay(10);
  }
}

// Recovers from touching one side wall. ToF-only: no gyro realign inside or after.
//   sensorIdx:      1 = left sensor, 2 = right sensor
//   pivotAwayLeft:  true if turning left moves the car away from this wall
//   crashMm:        reading below this = touching the wall
//   winMin/winMax:  target window for the reading
// Backs up one pulse, pivots until the reading is in the window, then drives
// forward CRASH_FWD_PULSES pulses. Returns true if a crash was handled.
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
    // Too close to the wall: pivot away from it. Too far: pivot back toward it.
    bool tooClose = r < winMin;
    bool turnLeft = tooClose ? pivotAwayLeft : !pivotAwayLeft;
    telem("CRASH %s pivot %s, %d mm", name, turnLeft ? "left" : "right", r);
    if (turnLeft) timedDrive(-PULSE_SPEED, PULSE_RIGHT_SPEED, CRASH_PIVOT_MS);
    else          timedDrive(PULSE_SPEED, -PULSE_RIGHT_SPEED, CRASH_PIVOT_MS);
    crashSettle();
  }

  telem("CRASH %s forward %d pulses", name, CRASH_FWD_PULSES);
  for (int i = 0; i < CRASH_FWD_PULSES; i++) {
    timedDrive(SPEED, RIGHT_SPEED, CRASH_FWD_MS);
    crashSettle();
  }
  return true;
}

// Checks both side walls after a finished forward move, ToF-only.
// Right wall: pivot left to move away. Left wall: pivot right to move away.
bool crashRecover() {
  bool right = recoverSide(2, true,  RIGHT_CRASH_MM, RIGHT_WIN_MIN_MM, RIGHT_WIN_MAX_MM, "RIGHT");
  bool left  = recoverSide(1, false, LEFT_CRASH_MM,  LEFT_WIN_MIN_MM,  LEFT_WIN_MAX_MM,  "LEFT");
  return right || left;
}

// Before any forward move, make sure the car is square to the grid.
// Turns already do this; this check covers anything that left it off.
void ensureSquare() {
  settleHeading();
  if (fabsf(offGrid()) > TURN_DRIFT_TOL_DEG) {
    telem("ACT not square before forward, off grid %+.1f deg", offGrid());
    straightenCar(gridYaw, TURN_DRIFT_TOL_DEG);
  }
}

// Drives one cell. Afterwards: fix front spacing with the ToF sensors,
// square up to the grid with the IMU, check for a crash on either side (ToF only),
// check centering between the side walls, then update the position.
// The pause after the reading is printed happens in sense().
bool moveCell() {
  ensureSquare();
  if (shortestRun && fabsf(offGrid()) > TURN_DRIFT_TOL_DEG) {
    telem("RUN HALT: cannot align before move (error %+.1f deg)", offGrid());
    stopMotors();
    digitalWrite(STBY, LOW);
    return false;
  }

  // If this edge was already confirmed open, skip the normal front-wall stop.
  bool knownOpen = openMap[robotRow][robotCol][facing];

  if (!driveTile(knownOpen)) {
    if (shortestRun) return false; // do not apply corrections after a blocked replay
    backOffIfTooClose();
    forwardToWall();
    straightenCar(gridYaw, DRIFT_TOL_DEG);
    return false;
  }
  backOffIfTooClose();
  forwardToWall();
  straightenCar(gridYaw, DRIFT_TOL_DEG);
  // The forward move has finished, so check both side walls now (ToF only, no gyro realign).
  crashRecover();
  checkCentering();
  rezeroBias();              // car is stopped: refresh the gyro bias
  // Successful movement confirms the passage in both directions.
  if (!shortestRun) setOpen(robotRow, robotCol, facing);
  robotRow += DR[facing];
  robotCol += DC[facing];
  printReadings("FWD");      // F/L/R after this forward move
  telem("ACT moved to (%d,%d)", robotRow, robotCol);
  return true;
}

// Adjust spacing to the front wall, then take the readings for this cell.
// Only smoothed valid-or-weak readings can create a wall.
// "None" or too few samples leave that side unknown.
// The CELL line prints right away, then the car pauses for CELL_STOP_MS.
void sense() {
  backOffIfTooClose();
  forwardToWall();
  settleReadings();
  // Convert the three relative sensor directions into absolute grid directions.
  // The rear is not sensed here; a successful move can confirm that edge.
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

// Push a newly visited cell onto the DFS stack.
void pushCell(int r, int c) {
  stackR[stackTop] = r;
  stackC[stackTop] = c;
  stackTop++;
}

// ---------- Exploration (stack version) ----------
// Explore one unvisited neighbor at a time, then backtrack when a branch ends.
// The visited array prevents loops; the stack remembers how to return.
void exploreMaze() {
  visited[robotRow][robotCol] = true;
  sense();
  pushCell(robotRow, robotCol);

  // Keep exploring until every reachable branch is exhausted or a move fails.
  while (stackTop > 0 && !halted) {
    // Look at the cell on top of the stack without removing it yet.
    int r = stackR[stackTop - 1];
    int c = stackC[stackTop - 1];

    // Pick the first in-bounds, unvisited neighbor without a known wall.
    // Unknown edges may be attempted during DFS, but not during Dijkstra.
    int next = -1;
    for (int d = 0; d < 4; d++) {
      int nr = r + DR[d], nc = c + DC[d];
      if (nr < 0 || nr >= ROWS || nc < 0 || nc >= COLS) continue;
      if (wallMap[r][c][d]) continue;
      if (visited[nr][nc]) continue;
      next = d;
      break;
    }

    // If a new neighbor exists, turn toward it and attempt one cell movement.
    if (next >= 0) {
      telem("go %s from (%d,%d)", absName[next], r, c);
      turnTo(next);
      // A blocked move leaves the logical position unchanged; sense and try again.
      if (!moveCell()) {
        sense();
        continue;
      }
      // Remember the new cell and its walls before continuing down this branch.
      visited[robotRow][robotCol] = true;
      sense();
      pushCell(robotRow, robotCol);
    } else {
      // No new neighbors: pop this cell and return to the previous stack entry.
      stackTop--;
      if (stackTop == 0) break;
      int pr = stackR[stackTop - 1];
      int pc = stackC[stackTop - 1];
      // Find which absolute direction leads back to the parent cell.
      int back = -1;
      for (int d = 0; d < 4; d++) {
        if (r + DR[d] == pr && c + DC[d] == pc) back = d;
      }
      if (back < 0) { halted = true; telem("HALT: no route back from (%d,%d)", r, c); break; }
      telem("dead end at (%d,%d), back %s", r, c, absName[back]);
      turnTo(back);
      // Backtracking must succeed or the stack no longer matches the car position.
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

// Sends one message per row: each cell shows F R B L (# wall, . open, ? unknown)
char mapSymbol(int r, int c, int d) {
  if (wallMap[r][c][d]) return '#';
  if (openMap[r][c][d]) return '.';
  return '?';
}
// Print all five rows in absolute direction order: down, west, up, east.
void printMap() {
  telem("MAP F R B L per cell (# wall, . open, ? unknown)");
  delay(20); // pace ESP-NOW bursts while the robot is stopped
  for (int r = 0; r < ROWS; r++) {
    char line[128];
    int p = 0;
    for (int c = 0; c < COLS; c++) {
      p += snprintf(line + p, sizeof(line) - p, "%c%c%c%c ",
        mapSymbol(r, c, DIR_FORWARD),
        mapSymbol(r, c, DIR_RIGHT),
        mapSymbol(r, c, DIR_BACK),
        mapSymbol(r, c, DIR_LEFT));
    }
    telem("%s", line);
    delay(20); // pace map rows for the C6
  }
}

// ---------- Dijkstra: shortest path on the explored maze ----------
// Convert (row, col) into a unique ID: row * COLS + col.
// Convert back using ID / COLS for row and ID % COLS for col.
int cellId(int r, int c) { return r * COLS + c; }

// An edge must connect two visited cells and be confirmed open on both sides.
bool usableEdge(int r, int c, int d) {
  if (!inBounds(r, c) || !visited[r][c]) return false;
  int nr = r + DR[d], nc = c + DC[d];
  if (!inBounds(nr, nc) || !visited[nr][nc]) return false;
  int opposite = (d + 2) % 4;
  return openMap[r][c][d] && openMap[nr][nc][opposite] &&
         !wallMap[r][c][d] && !wallMap[nr][nc][opposite];
}

// Find the minimum number of cell movements from the start to the goal.
// Use the explored grid as an undirected graph with a weight of 1 per edge.
// Return false if the destination cannot be reached through confirmed openings.
bool findShortestPath(int goalRow, int goalCol) {
  pathLength = 0;
  if (!inBounds(goalRow, goalCol) || !visited[goalRow][goalCol] ||
      !visited[START_ROW][START_COL]) {
    telem("DIJKSTRA FAIL: start or goal not mapped");
    return false;
  }

  // INF = no route found yet. previous[] records the cell used to reach each node.
  const int INF = 1000000;
  int distance[NODE_COUNT];
  int previous[NODE_COUNT];
  // Initialize all nodes as unreachable with no predecessor.
  for (int i = 0; i < NODE_COUNT; i++) {
    distance[i] = INF;
    previous[i] = -1;
  }

  // pair = (cost from start, cell ID). Smallest cost is popped first.
  using Entry = std::pair<int, int>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> pq;
  int start = cellId(START_ROW, START_COL);
  int goal = cellId(goalRow, goalCol);
  // The start costs zero moves to reach; it is the first entry in the queue.
  distance[start] = 0;
  pq.push({0, start});

  // Always expand the lowest-cost cell before considering more expensive ones.
  while (!pq.empty()) {
    // Remove the entry with the smallest known number of moves.
    Entry current = pq.top();
    pq.pop();
    int cost = current.first;
    int u = current.second;
    if (cost != distance[u]) continue; // skip outdated queue entries
    // Once the goal is popped with its current cost, its shortest distance is final.
    if (u == goal) break;

    // Check all four neighboring cells in the learned maze.
    int r = u / COLS, c = u % COLS;
    for (int d = 0; d < 4; d++) {
      if (!usableEdge(r, c, d)) continue;
      int v = cellId(r + DR[d], c + DC[d]);
      int newCost = cost + 1; // each tile-to-tile move has equal cost
      // Relax the edge: update only when this route is shorter than the old one.
      if (newCost < distance[v]) {
        distance[v] = newCost;
        // Store the predecessor so the route can be reconstructed later.
        previous[v] = u;
        pq.push({newCost, v});
      }
    }
  }

  // No route through visited cells and confirmed open edges was found.
  if (distance[goal] == INF) {
    telem("DIJKSTRA FAIL: no confirmed route to (%d,%d)", goalRow, goalCol);
    return false;
  }

  // Follow predecessor links backwards, then reverse into start-to-goal order.
  for (int v = goal; v != -1; v = previous[v]) {
    if (pathLength >= NODE_COUNT) {
      pathLength = 0;
      return false;
    }
    shortestPath[pathLength++] = v;
    if (v == start) break;
  }
  // The predecessor chain must end at the start cell.
  if (shortestPath[pathLength - 1] != start) {
    pathLength = 0;
    return false;
  }
  // Reverse the array in place so index 0 is the start, not the goal.
  for (int i = 0; i < pathLength / 2; i++) {
    int tmp = shortestPath[i];
    shortestPath[i] = shortestPath[pathLength - 1 - i];
    shortestPath[pathLength - 1 - i] = tmp;
  }

  // pathLength includes the start cell; the number of moves is one less.
  // CELL_MM gives a nominal distance only, not an elapsed-time measurement.
  telem("DIJKSTRA COMPLETE: %d moves, %d mm nominal distance", distance[goal], distance[goal] * CELL_MM);
  delay(20); // pace ESP-NOW path messages while stopped
  for (int i = 0; i < pathLength; i++) {
    telem("PATH %02d: (%d,%d)", i, shortestPath[i] / COLS, shortestPath[i] % COLS);
    delay(20);
  }
  return true;
}

// ---------- Manual return to start ----------
// Give the user time to physically return the car to the start cell, facing START_FACING.
// Keep the S3 powered so the maze and shortest path remain in RAM.
void waitForReposition() {
  stopMotors();
  digitalWrite(STBY, LOW); // physically disable motor driver while handling robot
  rgbLedWrite(RGB_LED_PIN, 255, 0, 0);
  telem("REPOSITION: place robot at (%d,%d), facing %s. Release before green.",
        START_ROW, START_COL, absName[START_FACING]);

  // Countdown uses wall-clock milliseconds, not one blocking delay per print.
  unsigned long start = millis();
  int lastSeconds = -1;
  while (millis() - start < REPOSITION_MS) {
    unsigned long elapsed = millis() - start;
    if (elapsed >= REPOSITION_MS) break;
    int seconds = (REPOSITION_MS - elapsed + 999) / 1000;
    // Print only when the displayed number of seconds changes.
    if (seconds != lastSeconds) {
      telem("REPOSITION: %d seconds remaining", seconds);
      lastSeconds = seconds;
    }
    delay(10);
  }

  // The physical placement is the new heading reference. Keep the maze,
  // planned route and existing calibrated gyro bias. Do not reboot.
  robotRow = START_ROW;
  robotCol = START_COL;
  facing = START_FACING;
  // The new physical heading becomes zero for both measured and desired yaw.
  yawAbs = 0;
  gridYaw = 0;
  yawDeg = 0;
  rawYawDeg = 0;
  // Clear movement history and sensor samples from the previous position.
  lastLeftPwm = 0;
  lastRightPwm = 0;
  // Restart gyro integration so the manual handling interval is not integrated.
  resetFilters();
  lastHeadingUs = micros();
  stopMotors();
  // Re-enable the motor driver and turn the LED green to begin traversal.
  digitalWrite(STBY, HIGH);
  rgbLedWrite(RGB_LED_PIN, 0, 255, 0);
}

// ---------- Execute shortest path ----------
// Follow the saved path in order, using the same cell movement and alignment code.
// No new exploration or elapsed-time tracking is needed in this phase.
bool followShortestPath() {
  shortestRun = true;
  telem("RUN START: %d moves", pathLength - 1);

  // Skip index 0 because the car is already physically at the start.
  for (int i = 1; i < pathLength; i++) {
    // Decode the next cell ID and find the direction from the current cell.
    int nr = shortestPath[i] / COLS, nc = shortestPath[i] % COLS;
    int dir = -1;
    for (int d = 0; d < 4; d++) {
      if (robotRow + DR[d] == nr && robotCol + DC[d] == nc) {
        dir = d;
        break;
      }
    }
    // Do not move if the next cell is not adjacent or the planned edge is blocked.
    if (dir < 0 || !usableEdge(robotRow, robotCol, dir)) {
      telem("RUN HALT: invalid planned edge to (%d,%d)", nr, nc);
      halted = true;
      break;
    }

    telem("RUN STEP %d/%d: (%d,%d) -> (%d,%d), %s", i, pathLength - 1,
          robotRow, robotCol, nr, nc, absName[dir]);
    // Turn, drive one cell, and check that the logical position matches the path.
    turnTo(dir);
    if (!moveCell() || robotRow != nr || robotCol != nc) {
      telem("RUN HALT: move failed; physical position may be uncertain");
      halted = true;
      break;
    }
    // No sense() call here: no exploration pauses or new map decisions.
  }

  // Disable the driver at the end of the route or after a failed move.
  stopMotors();
  digitalWrite(STBY, LOW);
  shortestRun = false;
  if (halted) {
    rgbLedWrite(RGB_LED_PIN, 255, 0, 0);
    return false;
  }
  // Blue = route finished; report moves and cells, including the start.
  rgbLedWrite(RGB_LED_PIN, 0, 0, 255);
  telem("RUN COMPLETE: exit (%d,%d), %d moves, %d cells including start",
        robotRow, robotCol, pathLength - 1, pathLength);
  return true;
}

// ---------- Setup and loop ----------
void setup() {
  Serial.begin(115200);
  delay(2000);

  initTelemetry();
  telem("BOOT. IMU turns by gyro, grid-locked heading.");

  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);
  ledcAttach(PWMA, 20000, 8);
  ledcAttach(PWMB, 20000, 8);
  stopMotors();

  rgbLedWrite(RGB_LED_PIN, 0, 0, 0);

  initToFs();

  // IMU on the same I2C bus as the ToF sensors (address 0x68)
  if (!imu.begin_I2C(0x68, &Wire)) {
    telem("ERROR ICM-20948 not found at 0x68");
    while (1) delay(100);
  }
  calibrateGyro();

  yawAbs = 0;
  gridYaw = 0;   // heading zero is the direction the car points at power-on

  // LED red: place the car at the start cell, facing START_FACING
  rgbLedWrite(RGB_LED_PIN, 255, 0, 0);
  telem("LED red. Place the car at (%d,%d) facing %s.", START_ROW, START_COL, absName[START_FACING]);
  delay(START_DELAY_MS);
  rgbLedWrite(RGB_LED_PIN, 0, 0, 0);

  // Phase 1: map the maze using DFS, then send the discovered map to the C6.
  initMazeBoundaries();
  telem("EXPLORE START");
  exploreMaze();
  printMap();

  // Do not start shortest-path traversal from an aborted exploration or missing route.
  if (halted || !findShortestPath(GOAL_ROW, GOAL_COL)) {
    stopMotors();
    digitalWrite(STBY, LOW);
    rgbLedWrite(RGB_LED_PIN, 255, 0, 0);
    telem("RUN NOT STARTED: exploration failed or no confirmed path");
    return;
  }

  // Phase 2: the route is ready. Wait for manual repositioning, then follow it once.
  waitForReposition();
  followShortestPath();
}

void loop() {
  // Exploration, repositioning and shortest-path run execute once in setup().
}