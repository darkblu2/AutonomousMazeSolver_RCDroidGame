#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

// ---------- Motor pins (TB6612FNG, same as receiver) ----------
const int AIN1 = 4, AIN2 = 5, PWMA = 6;     // left motor
const int BIN1 = 15, BIN2 = 16, PWMB = 17;  // right motor
const int STBY = 7;

// ---------- Status LED (onboard RGB LED on ESP32-S3 DevKitC-1) ----------
const int RGB_LED_PIN = 38;

// ---------- Speeds ----------
const int SPEED = 110;
const int RIGHT_SPEED = 150;

// ---------- Timing ----------
const int CELL_MM = 310;            // 31 cm cell, for reference
const int TILE_MS = 470;            // time to drive one cell (measured: ~217 mm/s, cell is 310 mm)
const int TURN_LEFT_MS = 350;       // time for a 90 degree left turn
const int TURN_RIGHT_MS = 225;      // time for a 90 degree right turn
const int CELL_STOP_MS = 5000;      // pause after entering each cell
const int LOOP_MS = 20;             // steering update interval during a move
const int START_DELAY_MS = 5000;    // LED red: time to place the car at the start cell
const int SETTLE_READS = 3;         // fresh readings taken at each cell before sensing

// ---------- Front spacing ----------
const uint16_t FRONT_MIN_MM = 80;   // back up if the front wall reads closer than this
const uint16_t FRONT_MAX_MM = 115;  // move forward if the front wall reads farther than this...
const uint16_t FRONT_SEEN_MM = 220; // ...but only if a wall is seen within this distance
const int BACK_SPEED = 100;         // reverse speed, left wheel
const int BACK_RIGHT_SPEED = 130;   // reverse speed, right wheel (trim)
const int BACK_STEP_MS = 80;        // length of one reverse pulse
const int MAX_BACK_STEPS = 3;       // most reverse pulses per stop
const int FORWARD_STEP_MS = 80;     // length of one forward pulse
const int MAX_FORWARD_STEPS = 3;    // most forward pulses per stop

// ---------- Side nudge ----------
// Each side has its own threshold. Too close to the left wall = move right.
// Too close to the right wall = move left.
const uint16_t LEFT_NUDGE_MM = 60;     // nudge right if the left wall reads closer than this
const uint16_t RIGHT_NUDGE_MM = 60;    // nudge left if the right wall reads closer than this
const int NUDGE_TURN_MS = 80;          // short spin before and after the nudge drive
const int NUDGE_DRIVE_MS = 150;        // forward drive between the two spins
const int NUDGE_FRONT_MARGIN_MM = 50;  // skip the nudge drive if the front wall is this close
const int MAX_NUDGES = 2;              // most nudges per stop

// ---------- Centering P control ----------
// Measured on this car: left minus right when centered in a corridor (two runs: 49.0 and 48.1).
const float CENTER_OFFSET_MM = 48.5;
const uint16_t MAX_TRACK_MM = 200;            // only steer when both side walls are closer than this
const float KP = 0.2;                         // PWM per mm of error
const float MAX_CORR = 30;                    // largest steering correction in PWM
const float WEAK_GAIN_SCALE = 0.5;            // gain multiplier when a side reading is only weak

// ---------- Smoothing ----------
const int SMOOTH_N = 5;                       // recent readings kept per sensor
const float JUMP_MM = 40;                     // readings farther than this from the median are ignored

// ---------- ToF sensors ----------
const int SDA_PIN = 8, SCL_PIN = 9;
const int XSHUT[3] = {41, 42, 40};          // front, left, right
const uint8_t ADDR[3] = {0x30, 0x31, 0x32};
const char* SENSOR_NAME[3] = {"FRONT", "LEFT", "RIGHT"};
Adafruit_VL53L0X tof[3];
uint16_t dist[3];                            // front, left, right in mm (raw, latest)
uint8_t rstat[3];                            // 0 = valid, 2 = weak, 4 = none

// ---------- Wall thresholds (mm): at or below = wall ----------
const uint16_t FRONT_WALL_MM = 250;
const uint16_t LEFT_WALL_MM  = 250;
const uint16_t RIGHT_WALL_MM = 290;

// ---------- Directions (absolute: 0 = down, 1 = west, 2 = up, 3 = east) ----------
const int DIR_FORWARD = 0;
const int DIR_RIGHT   = 1;
const int DIR_BACK    = 2;
const int DIR_LEFT    = 3;
const char* dirName[4] = {"forward", "right", "back", "left"};

// Start is the top-left cell (R0 C0) facing down (toward Burning, R1 C0).
// Facing down, the car's right is west (column - 1) and its left is east (column + 1).
const int DR[4] = { 1,  0, -1,  0};
const int DC[4] = { 0, -1,  0,  1};

// ---------- Maze memory ----------
const int ROWS = 5, COLS = 5;
bool wallMap[ROWS][COLS][4];
bool visited[ROWS][COLS];

int robotRow = 0, robotCol = 0;
int facing = DIR_FORWARD;

int stackR[ROWS * COLS], stackC[ROWS * COLS];
int stackTop = 0;

bool halted = false;

// Speeds applied on the most recent drive loop (used to know whether the car was moving)
int lastLeftPwm = 0, lastRightPwm = 0;

// ---------- Telemetry over ESP-NOW (to the ESP32-C6 receiver) ----------
const uint8_t TELEM_CHANNEL = 1;     // must match CHANNEL on the C6
const bool TELEM_USB = false;
const bool ONLY_READINGS = true;     // true = send only the CELL reading lines to the C6
uint8_t BCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
bool telemReady = false;
unsigned long lastDriveTelemMs = 0;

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

// printf-style message, sent to the C6 (and USB if TELEM_USB is true).
// With ONLY_READINGS on, only the CELL reading lines are sent.
void telem(const char* fmt, ...) {
  char buf[200];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  if (ONLY_READINGS && strncmp(buf, "CELL", 4) != 0) return;
  if (TELEM_USB) Serial.println(buf);
  if (telemReady) esp_now_send(BCAST, (const uint8_t*)buf, strlen(buf));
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

// ---------- Motors ----------
void setMotor(int in1, int in2, int pwmPin, int speed) {
  digitalWrite(in1, speed > 0 ? HIGH : LOW);
  digitalWrite(in2, speed < 0 ? HIGH : LOW);
  ledcWrite(pwmPin, abs(speed));
}

void drive(int left, int right) {
  setMotor(AIN1, AIN2, PWMA, left);
  setMotor(BIN1, BIN2, PWMB, right);
}

void stopMotors() {
  drive(0, 0);
}

// Works out the steering correction from the current side readings.
// Returns true if steering is active. corr > 0 slows the left wheel and speeds up the right.
bool steerCorrection(float& err, float& corr) {
  bool okL, okR;
  float fL = smoothed(1, okL);
  float fR = smoothed(2, okR);
  if (!(okL && okR && fL <= MAX_TRACK_MM && fR <= MAX_TRACK_MM)) {
    err = 0;
    corr = 0;
    return false;
  }
  // Positive error = closer to the right wall than the center offset, so steer left
  err = fL - fR - CENTER_OFFSET_MM;
  bool bothValid = (rstat[1] == 0 && rstat[2] == 0);
  float gain = bothValid ? KP : KP * WEAK_GAIN_SCALE;
  corr = constrain(gain * err, -MAX_CORR, MAX_CORR);
  return true;
}

// Stop smoothly. Steering stays active while the wheels slow down,
// so the car keeps correcting until it stops.
//  1. Slow both wheels in steps, adding the steering correction scaled to the current speed.
//  2. Short brake, then stop.
void rampToStop(bool wasDriving) {
  if (!wasDriving) {
    stopMotors();
    return;
  }

  const int RAMP_STEPS = 6;
  const int RAMP_STEP_MS = 60;

  for (int step = RAMP_STEPS; step >= 1; step--) {
    float f = (float)step / RAMP_STEPS;
    readToFs();
    float err, corr;
    float c = steerCorrection(err, corr) ? corr : 0;
    drive((int)((SPEED - c) * f), (int)((RIGHT_SPEED + c) * f));
    delay(RAMP_STEP_MS);
  }

  // Short brake: both inputs high on each side
  digitalWrite(AIN1, HIGH); digitalWrite(AIN2, HIGH);
  digitalWrite(BIN1, HIGH); digitalWrite(BIN2, HIGH);
  delay(15);
  stopMotors();
}

// Spins in place for a set time. Both wheels use the trim.
void spin(bool toLeft, int ms) {
  if (toLeft) drive(-SPEED, RIGHT_SPEED);
  else        drive( SPEED, -RIGHT_SPEED);
  delay(ms);
  stopMotors();
}

// Turns in place. Each direction has its own time.
void pivot(bool toLeft) {
  if (toLeft) {
    drive(-SPEED, RIGHT_SPEED);
    delay(TURN_LEFT_MS);
  } else {
    drive(SPEED, -RIGHT_SPEED);
    delay(TURN_RIGHT_MS);
  }
  stopMotors();
}

void turnTo(int target) {
  int diff = (target - facing + 4) % 4;
  if (diff == 0) return;
  telem("turning to face %s", dirName[target]);
  if (diff == 1)      pivot(false);
  else if (diff == 3) pivot(true);
  else if (diff == 2) { pivot(false); pivot(false); }
  facing = target;
}

// ---------- Sensors ----------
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
    if (!tof[i].begin(ADDR[i])) telem("%s ToF not found", SENSOR_NAME[i]);
  }
}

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

// Fresh readings for mapping: clear old history, then take a few new ones.
void settleReadings() {
  resetFilters();
  for (int k = 0; k < SETTLE_READS; k++) {
    readToFs();
    delay(30);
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
    drive(SPEED, RIGHT_SPEED);
    delay(FORWARD_STEP_MS);
    stopMotors();
  }
}

// ---------- Side nudge ----------
// Moves the car sideways a little: spin toward the open side, drive forward, spin back.
// The car ends up facing the same way it started.
void sideNudge(bool moveRight) {
  spin(!moveRight, NUDGE_TURN_MS);            // face the open side
  drive(SPEED, RIGHT_SPEED);
  delay(NUDGE_DRIVE_MS);
  stopMotors();
  spin(moveRight, NUDGE_TURN_MS);             // face the original direction again
}

// Checks each side on its own threshold:
//  left wall too close  -> move right
//  right wall too close -> move left
// Skips the nudge when both sides are close (a tight corridor) or the front is too close.
void nudgeFromSides() {
  for (int step = 0; step < MAX_NUDGES; step++) {
    settleReadings();
    bool okF, okL, okR;
    float fF = smoothed(0, okF);
    float fL = smoothed(1, okL);
    float fR = smoothed(2, okR);

    bool leftClose  = okL && fL < LEFT_NUDGE_MM;
    bool rightClose = okR && fR < RIGHT_NUDGE_MM;
    if (!leftClose && !rightClose) return;
    if (leftClose && rightClose) return;
    if (okF && fF < FRONT_MIN_MM + NUDGE_FRONT_MARGIN_MM) return;   // not enough room in front

    sideNudge(leftClose);   // left close: move right. right close: move left.
  }
}

// ---------- Mapping ----------
void setWall(int row, int col, int dir) {
  if (row < 0 || row >= ROWS || col < 0 || col >= COLS) return;
  wallMap[row][col][dir] = true;
  int nr = row + DR[dir], nc = col + DC[dir];
  if (nr >= 0 && nr < ROWS && nc >= 0 && nc < COLS)
    wallMap[nr][nc][(dir + 2) % 4] = true;
}

// ---------- Driving ----------
// Drive one cell with P centering. If the smoothed front shows a wall,
// stop, record it, and return false.
bool driveTile() {
  unsigned long start = millis();
  resetFilters();
  lastLeftPwm = 0;
  lastRightPwm = 0;

  while (millis() - start < TILE_MS) {
    readToFs();

    bool okF;
    float fF = smoothed(0, okF);

    if (okF && fF <= FRONT_WALL_MM) {
      rampToStop(lastLeftPwm != 0 || lastRightPwm != 0);
      setWall(robotRow, robotCol, facing);
      telem("front wall at %.0f mm, stopped in (%d,%d)", fF, robotRow, robotCol);
      return false;
    }

    int leftPwm = SPEED;
    int rightPwm = RIGHT_SPEED;
    float err = 0, corr = 0;
    bool steering = steerCorrection(err, corr);
    if (steering) {
      leftPwm  = SPEED - (int)corr;
      rightPwm = RIGHT_SPEED + (int)corr;
    }

    drive(leftPwm, rightPwm);
    lastLeftPwm = leftPwm;
    lastRightPwm = rightPwm;

    if (millis() - lastDriveTelemMs >= 500) {
      lastDriveTelemMs = millis();
      bool okL, okR;
      smoothed(1, okL);
      smoothed(2, okR);
      telem("drive F=%d(%s) L=%d(%s) R=%d(%s) e=%.1f c=%.1f pwm %d/%d %s",
            dist[0], sideState(dist[0], rstat[0], FRONT_WALL_MM),
            dist[1], sideState(dist[1], rstat[1], LEFT_WALL_MM),
            dist[2], sideState(dist[2], rstat[2], RIGHT_WALL_MM),
            err, corr, leftPwm, rightPwm, steering ? "steer" : "no-steer");
    }

    delay(LOOP_MS);
  }
  rampToStop(lastLeftPwm != 0 || lastRightPwm != 0);
  return true;
}

bool moveCell() {
  if (!driveTile()) return false;
  robotRow += DR[facing];
  robotCol += DC[facing];
  telem("moved to (%d,%d)", robotRow, robotCol);
  delay(CELL_STOP_MS);
  return true;
}

// Adjust spacing to the front wall, nudge away from close side walls,
// then take the readings for this cell.
// Only smoothed valid-or-weak readings can create a wall.
// "None" or too few samples leave that side unknown.
void sense() {
  backOffIfTooClose();
  forwardToWall();
  nudgeFromSides();
  settleReadings();
  bool okF, okL, okR;
  float fF = smoothed(0, okF);
  float fL = smoothed(1, okL);
  float fR = smoothed(2, okR);

  if (okF && fF <= FRONT_WALL_MM) setWall(robotRow, robotCol, facing);
  if (okL && fL <= LEFT_WALL_MM)  setWall(robotRow, robotCol, (facing + 3) % 4);
  if (okR && fR <= RIGHT_WALL_MM) setWall(robotRow, robotCol, (facing + 1) % 4);

  telem("CELL (%d,%d) facing %s: F=%d(%s) L=%d(%s) R=%d(%s)",
        robotRow, robotCol, dirName[facing],
        dist[0], sideState(dist[0], rstat[0], FRONT_WALL_MM),
        dist[1], sideState(dist[1], rstat[1], LEFT_WALL_MM),
        dist[2], sideState(dist[2], rstat[2], RIGHT_WALL_MM));
}

void pushCell(int r, int c) {
  stackR[stackTop] = r;
  stackC[stackTop] = c;
  stackTop++;
}

// ---------- Exploration (stack version) ----------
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
      telem("go %s from (%d,%d)", dirName[next], r, c);
      turnTo(next);
      if (!moveCell()) {
        sense();   // front wall was recorded inside driveTile; refresh this cell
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
      telem("dead end at (%d,%d), back %s", r, c, dirName[back]);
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

// Sends one message per row: each cell shows F R B L (# wall, . open)
void printMap() {
  telem("MAP F R B L per cell (# wall, . open)");
  for (int r = 0; r < ROWS; r++) {
    char line[128];
    int p = 0;
    for (int c = 0; c < COLS; c++) {
      p += snprintf(line + p, sizeof(line) - p, "%c%c%c%c ",
        wallMap[r][c][DIR_FORWARD] ? '#' : '.',
        wallMap[r][c][DIR_RIGHT]   ? '#' : '.',
        wallMap[r][c][DIR_BACK]    ? '#' : '.',
        wallMap[r][c][DIR_LEFT]    ? '#' : '.');
    }
    telem("%s", line);
  }
}

// ---------- Setup and loop ----------
void setup() {
  Serial.begin(115200);
  delay(2000);

  initTelemetry();
  telem("BOOT. Center offset fixed at %.1f mm", CENTER_OFFSET_MM);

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

  // LED red: place the car at the start cell, facing down
  rgbLedWrite(RGB_LED_PIN, 255, 0, 0);
  telem("LED red. Place the car at the start cell, facing down.");
  delay(START_DELAY_MS);
  rgbLedWrite(RGB_LED_PIN, 0, 0, 0);

  telem("EXPLORE START");
  exploreMaze();
  printMap();
}

void loop() {
  // Exploration runs once in setup()
}