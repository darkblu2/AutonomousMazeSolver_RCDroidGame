/**
 * Starship Escape | ECE 4180
 * Droid / receiver firmware — physical sensing, navigation and motor safety.
 * Formatting/comment pass: preserve the existing GPIO and executable logic.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <Wire.h>
#include <SPI.h>
#include <Adafruit_VL53L0X.h>
#include <SparkFun_APDS9960.h>
#include <MFRC522.h>
#include <stdarg.h>
#include <math.h>
#include "Maze.h"
#include "Route.h"
#include "Protocol.h"
#include <Preferences.h>
#include <esp_wifi.h>
#include <esp_random.h>
#include <freertos/queue.h>
namespace wg = wiregame;
// Existing receiver wiring is unchanged; RFID is the only added wiring.

// ============================================================================
// 01 | Existing wiring and calibration settings
// ============================================================================

constexpr int AIN1 = 4, AIN2 = 5, PWMA = 6, STBY = 7, BIN1 = 15, BIN2 = 16, PWMB = 17;
constexpr int SDA_PIN = 8, SCL_PIN = 9;
constexpr int NUM_TOF = 3, FRONT = 0, LEFT = 1, RIGHT = 2;
const int XSHUT[NUM_TOF] = {41, 42, 40};
const uint8_t ADDR[NUM_TOF] = {0x30, 0x31, 0x32};
constexpr int RFID_SS = 10, RFID_MOSI = 11, RFID_SCK = 12, RFID_MISO = 13, RFID_RST = 14;
uint8_t senderMAC[] = {0x94, 0xA9, 0x90, 0xDB, 0xC5, 0x80};
// from uploaded receiver
constexpr uint8_t DIST_TAG = 0xA0, COLOR_TAG = 0xC0, LOG_TAG = 0xD0, CONTROL_TAG = 0xE0;
enum Cmd: uint8_t {
    CMD_STOP, CMD_FWD, CMD_BACK, CMD_LEFT, CMD_RIGHT
};
Adafruit_VL53L0X tof[NUM_TOF];
SparkFun_APDS9960 apds;
MFRC522 rfid(RFID_SS, RFID_RST);
bool tofOK = false, rgbOK = false, rfidOK = false, radioOK = false, motorOK = false;
// All values below are examples or deliberately unset. Tune at operating battery voltage.
int baseL = 120, baseR = 130, turnPWM = 120;
uint32_t tileMS = 0, left90MS = 0, right90MS = 0;
// zero prevents autonomous arming
float kp = 0.30f;
int maxCorrection = 25;
int nearMM[3] = {0, 0, 0}, farMM[3] = {0, 0, 0};
// measured wall/open cutoffs (command 'walls')
int targetL = 0, targetR = 0;
// measured centered side ranges (command 'center')
int stopMM = 55;
// initial safety threshold, increase for faster motion
bool allowNoReturn = false, armed = false, verbose = false, needGems = true;
constexpr uint32_t SENSOR_AGE = 220, SETTLE_MS = 250;
uint32_t scanWindow = 1500, scanTimeout = 3000, continuousMS = 0, icyMS = 0, burnMS = 1000, skidMS = 250;
bool continuousEnabled = false, terrainEnabled = false, reverseEnabled = false;
int scanHeadings = 1;

// ============================================================================
// 02 | Debug logging and distance sensor service
// ============================================================================

// Format a bounded log message for local serial and the controller; log delivery is best-effort.
void logf(const char * fmt, ...) {
    wg::Log p;
    va_list a;
    va_start(a, fmt);
    vsnprintf(p.line, sizeof(p.line), fmt, a);
    va_end(a);
    Serial.println(p.line);
    if (radioOK) esp_now_send(senderMAC, (uint8_t * ) & p, sizeof(p));
}
// ToF continuous ranging: do not block for three consecutive full range measurements.
struct Range {
    uint16_t mm = 0;
    uint8_t status = 255;
    uint32_t at = 0, seq = 0;
};
Range ranges[3];

// Use timestamps and a sample counter to distinguish new measurements from stale or uninitialized
// readings.
bool fresh(int i) {
    return ranges[i].seq && millis() - ranges[i].at <= SENSOR_AGE;
}

// Only successful, positive range measurements are valid distance estimates.
bool valid(int i) {
    return fresh(i) && ranges[i].status == 0 && ranges[i].mm > 0 && ranges[i].mm < 8190;
}

// Optional bench configuration: out-of-range status is treated as open. Disabled by default
// because absence of reflection is not proof of clearance.
bool noReturn(int i) {
    return fresh(i) && ranges[i].status == 4 && allowNoReturn;
}

// Use separate measured near/far cutoffs. Ambiguous distance or invalid status remains UNK, not an
// invented opening.
WallState classify(int i) {
    if (noReturn(i) && nearMM[i] > 0) return NO_WALL;
    if (!valid(i) || nearMM[i] <= 0) return UNK;
    if (ranges[i].mm <= nearMM[i]) return WALL;
    if (ranges[i].mm >= farMM[i]) return NO_WALL;
    return UNK;
}

// The collision clearance threshold is independent of the wall-mapping threshold.
bool frontClear() {
    return (valid(FRONT) && ranges[FRONT].mm > stopMM) || noReturn(FRONT);
}

// Poll each continuous-ranging sensor only when ready; preserve its status and acquisition
// timestamp.
void pollToF() {
    if (!tofOK) return;
    static uint32_t pollAt = 0;
    if (millis() - pollAt < 8) return;
    pollAt = millis();
    for (int i = 0; i < 3; i++) if (tof[i].isRangeComplete()) {
        uint16_t mm = tof[i].readRangeResult();
        uint8_t s = tof[i].readRangeStatus();
        ranges[i].mm = mm;
        ranges[i].status = s;
        ranges[i].at = millis();
        ranges[i].seq++;
    }
}

// All VL53L0X devices boot at 0x29. Hold them in shutdown, release one at a time and assign
// distinct addresses before starting continuous ranging.
bool initToF() {
    for (int p : XSHUT) {
        pinMode(p, OUTPUT);
        digitalWrite(p, LOW);
    }
    delay(10);
    for (int i = 0; i < 3; i++) {
        // Release XSHUT instead of driving HIGH: use the breakout's own pull-up.
        // If your module has none, add the manufacturer-specified pull-up.
        pinMode(XSHUT[i], INPUT);
        delay(15);
        if (!tof[i].begin(ADDR[i])) {
            logf("ToF %d failed at 0x%02X", i, ADDR[i]);
            return false;
        }
        logf("ToF %d ready 0x%02X", i, ADDR[i]);
    }
    for (int i = 0; i < 3; i++) if (!tof[i].startRangeContinuous(60)) return false;
    return true;
}
// Motor functions preserve original direction conventions. Zero PWM = driver stop.

// ============================================================================
// 03 | Motor driver and wall-following feedback
// ============================================================================

int appliedL = 0, appliedR = 0;

// Map signed PWM to H-bridge direction inputs. Magnitude is 8-bit duty; sign controls direction.
void setMotor(int a, int b, int p, int speed) {
    speed = constrain(speed, -255, 255);
    digitalWrite(a, speed > 0 ? HIGH : LOW);
    digitalWrite(b, speed < 0 ? HIGH : LOW);
    ledcWrite(p, abs(speed));
}

// Enable the bridge and apply both signed wheel commands; track outputs for telemetry and motion
// estimates.
void drive(int l, int r) {
    if (!motorOK) return;
    digitalWrite(STBY, HIGH);
    setMotor(AIN1, AIN2, PWMA, l);
    setMotor(BIN1, BIN2, PWMB, r);
    appliedL = l;
    appliedR = r;
}

// Zero both outputs and deassert standby. This disables drive but does not guarantee zero physical
// coasting distance.
void stopMotors() {
    if (motorOK) {
        setMotor(AIN1, AIN2, PWMA, 0);
        setMotor(BIN1, BIN2, PWMB, 0);
    }
    digitalWrite(STBY, LOW);
    appliedL = appliedR = 0;
}
// Wall-following uses only a confirmed nearby, fresh side wall; never chase an opening.
float filteredError = 0;
int lastWallMode = 0;
uint32_t lastSteer = 0;
int correction = 0;

// Reset the feedback filter when changing movement phase or heading.
void resetSteering() {
    filteredError = 0;
    lastWallMode = 0;
    lastSteer = 0;
    correction = 0;
}
float speedScale = 1.0f;

// Combine calibrated base PWM with a bounded proportional correction. Use only nearby valid walls
// and fall back to base PWM when neither wall is available.
void straight(bool feedback) {
    if (!feedback || !targetL || !targetR) {
        drive(constrain(int(baseL * speedScale), 0, 200), constrain(int(baseR * speedScale), 0, 200));
        return;
    }
    if (millis() - lastSteer >= 55 || !lastSteer) {
        lastSteer = millis();
        bool l = classify(LEFT) == WALL, r = classify(RIGHT) == WALL;
        int mode = (l ? 1 : 0) | (r ? 2 : 0);
        float e = 0;
        if (l && r) e = (int(ranges[LEFT].mm) - targetL) - (int(ranges[RIGHT].mm) - targetR);
        else if (l) e = 2.0f * (int(ranges[LEFT].mm) - targetL);
        else if (r) e = 2.0f * (targetR - int(ranges[RIGHT].mm));
        if (mode != lastWallMode) filteredError = e;
        else filteredError = 0.5f * filteredError + 0.5f * e;
        lastWallMode = mode;
        if (!mode || fabsf(filteredError) < 3) correction = 0;
        else correction = constrain(int(kp * filteredError), -maxCorrection, maxCorrection);
    }
    drive(constrain(int(baseL * speedScale) - correction, 0, 200), constrain(int(baseR * speedScale) + correction, 0, 200));
}
// RGB calibration is per sensor. Calibration only while stopped.

// ============================================================================
// 04 | RGB white calibration and terrain sensing
// ============================================================================

float rW = 0, gW = 0, bW = 0;
uint8_t color = 0;
uint16_t rawR = 0, rawG = 0, rawB = 0;
TerrainType terrain = UNKNOWN;

// Read raw RGB channels; success requires all three I2C operations to complete.
bool readRGB() {
    if (!rgbOK) return false;
    return apds.readRedLight(rawR) && apds.readGreenLight(rawG) && apds.readBlueLight(rawB);
}
TerrainType candidate = UNKNOWN;
uint8_t colorCount = 0;
uint32_t rgbSeq = 0, rgbAt = 0;

// Normalize each channel against its white reference, then against average brightness; reject
// readings that are too dark or uncalibrated.
void pollRawRGB() {
    if (!readRGB() || rW <= 0 || gW <= 0 || bW <= 0) {
        color = 0;
        terrain = UNKNOWN;
        return;
    }
    float r = rawR / rW, g = rawG / gW, b = rawB / bW, avg = (r + g + b) / 3;
    if (avg <= 0 || (r < .3f && g < .3f && b < .3f)) {
        color = 0;
        terrain = UNKNOWN;
        return;
    }
    r /= avg;
    g /= avg;
    b /= avg;
    float best = max(r, max(g, b));
    color = best < 1.1f ? 4 : best == r ? 1 : best == g ? 2 : 3;
    terrain = color == 1 ? BURNING : color == 3 ? ICY : BLANK;
}

// Stationary calibration only. Average valid readings from a white reference; reject zero
// channels. This bench command intentionally blocks while motors are disabled.
void whiteCal() {
    armed = false;
    stopMotors();
    uint32_t rs = 0, gs = 0, bs = 0;
    int n = 0;
    for (int i = 0; i < 10; i++) {
        if (readRGB()) {
            rs += rawR;
            gs += rawG;
            bs += rawB;
            n++;
        }
        delay(110);
    }
    if (n < 8 || !rs || !gs || !bs) {
        rW = gW = bW = 0;
        logf("White calibration failed: valid samples=%d", n);
        return;
    }
    rW = float(rs) / n;
    gW = float(gs) / n;
    bW = float(bs) / n;
    logf("White calibration: %.0f %.0f %.0f", rW, gW, bW);
}

// Require three matching classifications before publishing a new stable terrain. Keep its age and
// sequence for scan validation.
void pollRGB() {
    static uint32_t last = 0;
    if (millis() - last < 100) return;
    last = millis();
    TerrainType old = terrain;
    pollRawRGB();
    TerrainType raw = terrain;
    terrain = old;
    if (raw != candidate) {
        candidate = raw;
        colorCount = 1;
    } else if (colorCount < 255) colorCount++;
    if (colorCount >= 3) {
        terrain = candidate;
        rgbAt = millis();
        rgbSeq++;
    }
}
// Radio snapshots are cumulative, so losing an individual gem packet cannot lose a gem.

// ============================================================================
// 05 | Wireless receive and heartbeat
// ============================================================================

QueueHandle_t controlQ, debugQ;
uint32_t bootID = 0, session = 0, lastSeq = 0, lastRx = 0, ack = 0, lastDebug = 0, txSeq = 0;
wg::Control ctrl;
bool linked = false;
wg::Phase phase = wg::IDLE;

// Wi-Fi callback: copy only correctly sized packets from the configured controller into FreeRTOS
// queues; motion logic runs in loop().
void onRecv(const esp_now_recv_info_t * info, const uint8_t * data, int len) {
    if (!info || memcmp(info->src_addr, senderMAC, 6) || len < int(sizeof(wg::Header))) return;
    wg::Header h;
    memcpy(&h, data, sizeof(h));
    if (h.magic != wg::MAGIC) return;
    if (h.kind == wg::CONTROL && len == sizeof(wg::Control)) {
        wg::Control x;
        memcpy(&x, data, sizeof(x));
        xQueueOverwrite(controlQ, &x);
    } else if (h.kind == wg::DEBUG_CMD && len == sizeof(wg::Debug)) {
        wg::Debug x;
        memcpy(&x, data, sizeof(x));
        xQueueSend(debugQ, &x, 0);
    }
}

// Heartbeat timeout is a motion interlock, not merely a dashboard status.
bool linkOK() {
    return linked && millis() - lastRx <= wg::LINK_MS;
}
// Tag block 4 is a MIFARE Classic data block, never a sector trailer.
// Record: 'S','E',version=1,type=1 gem/2 exit,id=1..4/5,digit, XOR checksum.

// ============================================================================
// 06 | RFID data records and provisioning
// ============================================================================

struct Tag {
    uint8_t id = 0;
    char digit = 0;
    uint8_t uid[10] = {}, len = 0;
};

// Simple XOR integrity check for tag data, not authentication or cryptographic security.
uint8_t checksum(const byte * b) {
    uint8_t s = 0;
    for (int i = 0; i < 6; i++) s ^= b[i];
    return s;
}

// Wake/select a MIFARE Classic card, authenticate data block 4, optionally provision it, read it
// back and validate the record. Halt the card and end crypto afterward.
bool readTag(Tag & t, int program = 0, char digit = '0') {
    if (!rfidOK) return false;
    byte atqa[2], n = 2;
    auto s = rfid.PICC_WakeupA(atqa, &n);
    if (s != MFRC522::STATUS_OK && s != MFRC522::STATUS_COLLISION) return false;
    if (!rfid.PICC_ReadCardSerial()) return false;
    auto type = rfid.PICC_GetType(rfid.uid.sak);
    bool classic = type == MFRC522::PICC_TYPE_MIFARE_1K || type == MFRC522::PICC_TYPE_MIFARE_4K ||
        type == MFRC522::PICC_TYPE_MIFARE_MINI;
    bool ok = false;
    byte buf[18] = {};
    byte size = sizeof(buf);
    MFRC522::MIFARE_Key key;
    memset(key.keyByte, 0xff, 6);
    t.len = rfid.uid.size <= 10 ? rfid.uid.size : 0;
    memcpy(t.uid, rfid.uid.uidByte, t.len);
    if (classic && rfid.PCD_Authenticate(MFRC522::PICC_CMD_MF_AUTH_KEY_A, 4, &key, &rfid.uid) == MFRC522::STATUS_OK) {
        if (program) {
            buf[0] = 'S';
            buf[1] = 'E';
            buf[2] = 1;
            buf[3] = program == 5 ? 2 : 1;
            buf[4] = program;
            buf[5] = program == 5 ? '0' : digit;
            buf[6] = checksum(buf);
            ok = rfid.MIFARE_Write(4, buf, 16) == MFRC522::STATUS_OK;
        } else ok = true;
        if (ok) {
            size = sizeof(buf);
            ok = rfid.MIFARE_Read(4, buf, &size) == MFRC522::STATUS_OK;
        }
        if (ok && buf[0] == 'S' && buf[1] == 'E' && buf[2] == 1 && buf[6] == checksum(buf) && ((buf[3] == 1 && buf[4] >= 1 &&
            buf[4] <= 4 && buf[5] >= '0' && buf[5] <= '9') || (buf[3] == 2 && buf[4] == 5))) {
            t.id = buf[4];
            t.digit = buf[5];
        } else ok = false;
    }
    rfid.PICC_HaltA();
    rfid.PCD_StopCrypto1();
    return ok;
}

// Print the physical UID as well as the game ID/digit for provisioning and duplicate-ID debugging.
void printTag(const Tag & t) {
    char uid[31] = {};
    for (int i = 0; i < t.len; i++) snprintf(uid + 3 * i, sizeof(uid) - 3 * i, "%02X ", t.uid[i]);
    logf("[RFID] UID=%s ID=%u digit=%c", uid, t.id, t.digit ? t.digit : '?');
}

// ============================================================================
// 07 | Learned map, route and action state
// ============================================================================

Maze maze;
Site sites[5];
Tag identities[5];
int pos = 0, goal = -1;
Direction heading = SOUTH, startHeading = SOUTH;
Direction trace[CELLS * MASKS];
int traceLen = 0;
bool runStarted = false;
Direction route[CELLS * MASKS];
int routeLen = 0, routeIndex = 0;
int dist[CELLS];
bool planValid = false, poseKnown = false;
uint8_t collected = 0;
char code[5] = "____";
uint32_t hits = 0, runAt = 0, exitAt = 0, mapAt = 0, mapMs = 0, returnAt = 0, returnMs = 0;
bool exitSeen = false, wallLatched = false;
uint32_t burnAt = 0, lastForwardAt = 0;
bool burnWaiting = false, burnLatched = false;
float icyScale = 1.25f;
enum Action {
    NONE, TURN, MOVE, SETTLE, SENSE
};
Action action = NONE;
enum Purpose {
    ARRIVE, DEPART, RESTORE, SWEEP, ALIGN, HOME, TEST_DONE
};
Purpose purpose = ARRIVE;
uint32_t actionAt = 0, actionMS = 0, lastTick = 0;
float progress = 0;
int turnStep = 0, desiredHeading = -1, sweepLeft = 0;
Direction arrivalHeading = SOUTH;
bool testFeedback = false, rolling = false, testScan = false, testBoost = false;
float priorTileMs = 0;
bool autoSkid = false;
uint32_t scanSeq[3], senseRGBSeq = 0, lastRFID = 0;
int votes[3][3], samples[3];
uint8_t sensedMask = 0;
bool sensedExit = false;
TerrainType sensedTerrain = UNKNOWN;
bool senseConflict = false;
const char * dirs[] = {"N", "E", "S", "W"};

// ============================================================================
// 08 | Safety, reset and diagnostic helpers
// ============================================================================

// Stop, disarm and invalidate the estimated pose. A new round and physical repositioning are
// required after a navigation fault.
void fault(const char * why) {
    stopMotors();
    phase = wg::FAULT;
    action = NONE;
    armed = false;
    poseKnown = false;
    logf("[FAULT] %s; reset and reposition", why);
}

// Clear discovered geometry, RFID sites, route and competitive state. Calibration is deliberately
// retained.
void resetRound() {
    stopMotors();
    phase = wg::IDLE;
    action = NONE;
    armed = false;
    poseKnown = false;
    planValid = false;
    maze.reset();
    for (int i = 0; i < 5; i++) {
        sites[i] = Site{};
        identities[i] = Tag{};
    }
    goal = -1;
    pos = 0;
    heading = startHeading;
    routeLen = routeIndex = traceLen = 0;
    runStarted = false;
    desiredHeading = -1;
    sweepLeft = 0;
    collected = 0;
    memcpy(code, "____", 5);
    hits = runAt = exitAt = mapMs = returnMs = 0;
    exitSeen = wallLatched = burnWaiting = burnLatched = false;
    lastForwardAt = 0;
    rolling = false;
}

// Clear actual collection and score counters for a new timed attempt, without erasing the
// exploration map.
void clearCompetitive() {
    collected = 0;
    memcpy(code, "____", 5);
    hits = 0;
    exitSeen = wallLatched = burnWaiting = burnLatched = false;
    lastForwardAt = 0;
    runAt = millis();
    exitAt = 0;
}

// Require explicitly measured movement, turn, side-wall and RGB parameters for autonomous mapping.
bool calibrated() {
    return tileMS && left90MS && right90MS && targetL && targetR && nearMM[0] && nearMM[1] && nearMM[2] && rW > 0 &&
        gW > 0 && bW > 0;
}

// Combined peripheral initialization status; not a guarantee of physical measurement accuracy.
bool allHealth() {
    return motorOK && tofOK && rgbOK && rfidOK && radioOK;
}

// Print estimated pose, phase, readings and motor output for staged debugging.
void status() {
    logf("[%s] arm=%d link=%d pose=%d (%d,%d) %s action=%d route=%d/%d", wg::phaseName(phase), armed, linkOK(), poseKnown,
        pos / C, pos % C, dirs[heading], action, routeIndex, routeLen);
    logf("F=%u(s%u) L=%u(s%u) R=%u(s%u) RGB=%u,%u,%u %s PWM=%d,%d mask=%X", ranges[0].mm, ranges[0].status, ranges[1].mm,
        ranges[1].status, ranges[2].mm, ranges[2].status, rawR, rawG, rawB, wg::terrainName(terrain), appliedL, appliedR,
        collected);
}

// Export discovered tile properties. The maker reference does not enter the navigation logic.
void printMap() {
    for (int p = 0; p < CELLS; p++) {
        const Tile & t = maze.tiles[p];
        logf("TILE %d %d %u %u %u %u terrain=%s explored=%d gem=%d", p / C, p % C, t.walls[0], t.walls[1], t.walls[2],
            t.walls[3], wg::terrainName(t.terrain), t.explored, t.gem);
    }
}

// Compare the direct flood-fill distance with the shortest all-gem route, then print each planned
// step.
void printRoute() {
    if (!planValid) {
        logf("No plan");
        return;
    }
    maze.flood(dist, goal);
    logf("[PLAN] direct=%d winning=%d all-on-shortest=%s", dist[0], routeLen, dist[0] == routeLen ? "PASS" : "FAIL");
    int p = 0;
    for (int i = 0; i < routeLen; i++) {
        p = neighbor(p, route[i]);
        logf("[PLAN] %d %s -> (%d,%d) %s gem=%d exit=%d", i + 1, dirs[route[i]], p / C, p % C,
            wg::terrainName(maze.tiles[p].terrain), maze.tiles[p].gem + 1, p == goal);
    }
}

// Latch one penalty per blocked approach. A later valid clear front range releases the latch.
void wallViolation() {
    if (!wallLatched) {
        wallLatched = true;
        hits++;
        logf("[GAME] Wall violation %lu", (unsigned long) hits);
    }
}

// Rearm the wall-penalty latch only after clearing the hysteresis margin.
bool frontSafe() {
    if (valid(FRONT) && ranges[FRONT].mm > stopMM + 15) wallLatched = false;
    return frontClear();
}

// Reject stale or very close ranges before and during pivots. Three ToFs cannot guarantee
// clearance of the full chassis swept volume.
bool pivotSafe() {
    for (int i = 0; i < 3; i++) if (!fresh(i) || (valid(i) && ranges[i].mm <= stopMM / 2) || (!valid(i) &&
        !noReturn(i))) return false;
    return true;
}

// ============================================================================
// 09 | RFID observations and actual gem collection
// ============================================================================

// Keep discovery and actual collection distinct. Mapping records stationary tag identity and
// successful heading; gameplay awards only fresh physical reads. ID 5 is the exit.
void handleTag(const Tag & t, bool stationary) {
    if (!t.id || t.id > 5) return;
    int i = t.id - 1;
    if (phase == wg::TEST && ((i == 4 && !sensedExit) || (i < 4 && !(sensedMask & (1 << i))))) {
        printTag(t);
        logf("[SCAN] tag %u after %lu ms", t.id, (unsigned long)(millis() - actionAt));
    }
    bool mapping = phase == wg::MAPPING;
    if (mapping && stationary) {
        Site & s = sites[i];
        if (s.tile >= 0 && s.tile != pos) {
            senseConflict = true;
            return;
        }
        if (identities[i].len && (identities[i].len != t.len || memcmp(identities[i].uid, t.uid, t.len))) {
            senseConflict = true;
            return;
        }
        if (s.tile < 0) {
            if (i < 4 && maze.tiles[pos].gem >= 0 && maze.tiles[pos].gem != i) {
                senseConflict = true;
                return;
            }
            s.tile = pos;
            identities[i] = t;
            if (i < 4) maze.tiles[pos].gem = i;
            else goal = pos;
            printTag(t);
            logf("[MAP] tag %d tile=(%d,%d) heading=%s after %lu ms", t.id, pos / C, pos % C, dirs[heading],
                (unsigned long)(millis() - actionAt));
        }
        s.headings |= 1 << heading;
    }
    if (phase == wg::MANUAL || phase == wg::RUNNING) {
        if (phase == wg::RUNNING && sites[i].tile != pos) {
            logf("[RFID] tag %d outside estimated tile; ignore until stationary", t.id);
            return;
        }
        if (phase == wg::RUNNING && (identities[i].len != t.len || memcmp(identities[i].uid, t.uid, t.len) ||
            identities[i].digit != t.digit)) {
            senseConflict = true;
            return;
        }
        if (i < 4 && !(collected & (1 << i))) {
            if (phase == wg::MANUAL) {
                for (int j = 0; j < 4; j++) if (j != i && identities[j].len == t.len && !memcmp(identities[j].uid, t.uid,
                    t.len)) {
                    fault("same UID has multiple gem IDs");
                    return;
                }
                identities[i] = t;
            }
            collected |= 1 << i;
            code[i] = t.digit;
            printTag(t);
            logf("[GAME] gem %u mask=%X code=%s", t.id, collected, code);
        }
        if (i == 4) {
            sensedExit = true;
            if (collected == 15) {
                exitSeen = true;
                exitAt = millis();
                stopMotors();
                phase = wg::EXIT_READY;
                action = NONE;
                armed = false;
                logf("[GAME] EXIT READY code=%s", code);
            }
        }
    }
    if (i < 4) sensedMask |= 1 << i;
    else sensedExit = true;
}

// Rate-limit RFID transactions. A poll is not a guarantee that a tag was physically within the
// readable footprint.
void pollRFID(bool stationary) {
    if (millis() - lastRFID < 70) return;
    lastRFID = millis();
    Tag t;
    if (readTag(t)) handleTag(t, stationary);
}
void decide();
void startSense();
void arrived();
void turnTo(Direction d, Purpose next);
void beginMove(bool continuous = false);

// ============================================================================
// 10 | Autonomous movement, mapping and route planning
// ============================================================================

// Stop drive and schedule a stationary settling interval before the next action.
void settle(Purpose next) {
    stopMotors();
    action = SETTLE;
    purpose = next;
    actionAt = millis();
}

// Choose a calibrated 90-degree step toward the requested heading. A 180-degree request requires
// two steps.
void turnTo(Direction d, Purpose next) {
    stopMotors();
    desiredHeading = d;
    purpose = next;
    if (heading == d) {
        settle(next);
        return;
    }
    int delta = (d - heading + 4) % 4;
    turnStep = delta == 3 ? -1 : 1;
    action = TURN;
    actionMS = turnStep < 0 ? left90MS : right90MS;
    actionAt = millis();
    resetSteering();
    logf("[TURN] %s %lu ms", turnStep < 0 ? "L" : "R", (unsigned long) actionMS);
}

// Move only through confirmed open edges, aligning to the requested absolute heading first.
void moveTo(Direction d) {
    if (!maze.open(pos, d)) {
        fault("planned closed edge");
        return;
    }
    if (heading != d) turnTo(d, DEPART);
    else beginMove();
}

// Start an estimated one-tile displacement. Rolling continuation uses its separately calibrated
// duration.
void beginMove(bool continuous) {
    if (!maze.open(pos, heading)) {
        fault("edge not open");
        return;
    }
    action = MOVE;
    actionAt = lastTick = millis();
    progress = 0;
    rolling = continuous;
    priorTileMs = 0;
    autoSkid = false;
    resetSteering();
    if (!continuous) logf("[MOVE] from (%d,%d) %s", pos / C, pos % C, dirs[heading]);
}

// Begin a stationary scan; snapshot sensor sequences so wall votes and RGB observations come from
// new samples.
void startSense() {
    action = SENSE;
    actionAt = millis();
    senseRGBSeq = rgbSeq;
    sensedTerrain = UNKNOWN;
    sensedMask = 0;
    sensedExit = false;
    senseConflict = false;
    memset(votes, 0, sizeof(votes));
    memset(samples, 0, sizeof(samples));
    for (int i = 0; i < 3; i++) scanSeq[i] = ranges[i].seq;
}

// On return, simply plan the next home move. On a timed run, align to a previously successful RFID
// heading or skip the scan for an eligible blank tile.
void arrived() {
    if (phase == wg::RETURNING) {
        decide();
        return;
    }
    arrivalHeading = heading;
    sweepLeft = phase == wg::MAPPING ? scanHeadings - 1 : 0;
    if (phase == wg::RUNNING) {
        int g = maze.tiles[pos].gem;
        const Site * site = nullptr;
        if (g >= 0 && !(collected & (1 << g))) site = &sites[g];
        else if (pos == goal) site = &sites[4];
        if (!site && continuousEnabled && maze.tiles[pos].terrain == BLANK && terrain == BLANK && millis() - rgbAt < 400) {
            decide();
            return;
        }
        if (site) {
            int h = headingFor(*site, heading);
            if (h < 0) {
                fault("no known scan heading");
                return;
            }
            if (h != heading) {
                turnTo(Direction(h), ALIGN);
                return;
            }
        }
    }
    startSense();
}

// Require all four discovered gems and a dynamically discovered exit before computing a shortest
// winning route. Preserve the learned map during return.
void plan() {
    if (goal < 0 || !maze.tiles[goal].explored) {
        fault("exit tag not discovered");
        return;
    }
    for (int i = 0; i < 4; i++) if (sites[i].tile < 0) {
        fault("gem missing: test tag offset or scanheadings 4");
        return;
    }
    routeLen = maze.winningRoute(0, goal, 0, route, CELLS * MASKS);
    if (routeLen < 0) {
        fault("no winning route");
        return;
    }
    planValid = true;
    mapMs = millis() - mapAt;
    printRoute();
    phase = wg::RETURNING;
    returnAt = millis();
    decide();
}

// Phase-specific navigation: nearest unexplored frontier, flood-fill home, or next direction of
// the winning route.
void decide() {
    action = NONE;
    if (phase == wg::MAPPING) {
        maze.flood(dist, 0, true);
        int d = maze.downhill(pos, heading, dist);
        if (d < 0) {
            plan();
            return;
        }
        moveTo(Direction(d));
    } else if (phase == wg::RETURNING) {
        if (pos == 0) {
            if (heading != startHeading) {
                turnTo(startHeading, HOME);
                return;
            }
            stopMotors();
            returnMs = millis() - returnAt;
            phase = wg::READY;
            armed = false;
            logf("[READY] verify physical start pose and heading, then center press");
            return;
        }
        maze.flood(dist, 0);
        int d = maze.downhill(pos, heading, dist);
        if (d < 0) {
            fault("cannot return");
            return;
        }
        moveTo(Direction(d));
    } else if (phase == wg::RUNNING) {
        if (routeIndex >= routeLen) {
            fault("planned exit reached without fresh tag and all gems");
            return;
        }
        moveTo(route[routeIndex]);
    }
}

// Commit reciprocal walls and stable terrain only during mapping. Conflicts or unknown required
// observations fault; timed runs must actually reread required tags.
void senseDone() {
    stopMotors();
    action = NONE;
    if (phase == wg::TEST) {
        status();
        for (int i = 0; i < 3; i++) logf("[SCAN] %s wall=%d open=%d unknown=%d", i == 0 ? "F" : i == 1 ? "L" : "R",
            votes[i][WALL], votes[i][NO_WALL], votes[i][UNK]);
        phase = wg::IDLE;
        armed = false;
        return;
    }
    if (senseConflict) {
        fault("RFID conflicts with map");
        return;
    }
    if (phase == wg::MAPPING) {
        // Convert front/left/right relative readings to absolute map directions.
        const int rel[] = {0, 3, 1};
        for (int i = 0; i < 3; i++) {
            Direction d = Direction((heading + rel[i]) % 4);
            if (neighbor(pos, d) < 0) continue;
            WallState w = votes[i][WALL] >= 4 ? WALL : votes[i][NO_WALL] >= 4 ? NO_WALL : UNK;
            if (w == UNK || !maze.setWall(pos, d, w)) {
                fault("ambiguous or contradictory wall; inspect pose and thresholds");
                return;
            }
        }
        if (sensedTerrain != UNKNOWN) {
            if (maze.tiles[pos].terrain != UNKNOWN && maze.tiles[pos].terrain != sensedTerrain) {
                fault("terrain differs across scan orientations");
                return;
            }
            maze.tiles[pos].terrain = sensedTerrain;
        }
        // Optional multi-heading scan finds offset RFID tags without assuming their locations.
        if (sweepLeft > 0) {
            --sweepLeft;
            turnTo(Direction((heading + 1) % 4), SWEEP);
            return;
        }
        for (int d = 0; d < 4; d++) if (maze.tiles[pos].walls[d] == UNK) {
            fault("unobserved rear wall");
            return;
        }
        if (maze.tiles[pos].terrain == UNKNOWN) {
            fault("RGB unknown at tile");
            return;
        }
        maze.tiles[pos].explored = true;
        logf("[MAP] tile (%d,%d) %s gem=%d", pos / C, pos % C, wg::terrainName(maze.tiles[pos].terrain),
            maze.tiles[pos].gem + 1);
        if (heading != arrivalHeading) {
            turnTo(arrivalHeading, RESTORE);
            return;
        }
    }
    if (phase == wg::RUNNING) {
        int g = maze.tiles[pos].gem;
        if (g >= 0 && !(collected & (1 << g))) {
            fault("expected gem not read; check pose/heading");
            return;
        }
        if (pos == goal && routeIndex >= routeLen) {
            fault("expected exit not read");
            return;
        }
        if (sensedTerrain != maze.tiles[pos].terrain) logf("[WARN] RGB differs from learned map at %d,%d (not overridden)",
            pos / C, pos % C);
    }
    decide();
}

// Collect fresh ToF votes and RGB readings while polling RFID. Exploration uses the full scan
// window; timed sensing can finish earlier once requirements are met.
void tickSense() {
    for (int i = 0; i < 3; i++) if (samples[i] < 5 && ranges[i].seq != scanSeq[i]) {
        scanSeq[i] = ranges[i].seq;
        votes[i][classify(i)]++;
        samples[i]++;
    }
    if (rgbSeq != senseRGBSeq) {
        senseRGBSeq = rgbSeq;
        if (sensedTerrain != terrain && terrain != UNKNOWN) logf("[SCAN] RGB %s after %lu ms", wg::terrainName(terrain),
            (unsigned long)(millis() - actionAt));
        sensedTerrain = terrain;
    }
    pollRFID(true);
    if (phase == wg::EXIT_READY || phase == wg::FAULT) return;
    uint32_t elapsed = millis() - actionAt;
    bool complete = samples[0] >= 5 && samples[1] >= 5 && samples[2] >= 5;
    bool required = true;
    if (phase == wg::RUNNING) {
        int g = maze.tiles[pos].gem;
        required = (g < 0 || (collected & (1 << g))) && (pos != goal || sensedExit);
    }
    if (elapsed >= (phase == wg::RUNNING ? uint32_t(300) : scanWindow) && complete && required &&
        (sensedTerrain != UNKNOWN || phase == wg::TEST) && !burnWaiting) senseDone();
    else if (elapsed >= scanTimeout) {
        if (!complete) {
            fault("ToF scan timeout");
            return;
        }
        senseDone();
    }
}
// Terrain effects use confirmed live RGB, never the maker reference map.

// ============================================================================
// 11 | Terrain and motion execution
// ============================================================================

// Live RGB triggers the one-shot BURNING pause and terrain state; the game clock continues during
// a pause.
void updateTerrain() {
    if (!terrainEnabled) return;
    if (burnWaiting && millis() - burnAt >= burnMS) {
        burnWaiting = false;
        logf("[TERRAIN] pause done");
    }
    if (millis() - rgbAt > 400 || terrain == UNKNOWN) return;
    if (terrain == BURNING && !burnLatched) {
        burnLatched = true;
        burnWaiting = true;
        burnAt = millis();
        logf("[TERRAIN] BURNING stop");
    } else if (terrain != BURNING && !burnWaiting) burnLatched = false;
}

// Cooperative motion state machine: TURN, MOVE, SETTLE and SENSE. Integrate progress only during
// driven intervals; stop on stale clearance or excessive loop delay.
void tickAction() {
    uint32_t elapsed = millis() - actionAt;
    if (action == TURN) {
        if (phase == wg::RUNNING && burnWaiting) {
            if (appliedL || appliedR) {
                fault("BURNING detected mid-pivot; heading uncertain");
                return;
            }
            stopMotors();
            actionAt = millis();
            return;
        }
        if (elapsed >= actionMS) {
            stopMotors();
            if (phase == wg::TEST) {
                phase = wg::IDLE;
                action = NONE;
                armed = false;
                return;
            }
            heading = Direction((heading + turnStep + 4) % 4);
            settle(purpose);
        } else if (!pivotSafe()) {
            fault("pivot clearance/range invalid");
        } else drive(turnStep * turnPWM, -turnStep * turnPWM);
    } else if (action == MOVE) {
        uint32_t now = millis(), dt = now - lastTick;
        lastTick = now;
        if (!frontSafe()) {
            if (valid(FRONT) && ranges[FRONT].mm <= stopMM) wallViolation();
            fault("front obstacle or invalid range");
            return;
        }
        if (dt > 200) {
            fault("motion loop delayed");
            return;
        }
        if (phase == wg::TEST) {
            if (elapsed >= actionMS) {
                stopMotors();
                action = NONE;
                phase = wg::IDLE;
                armed = false;
                logf("[TEST] movement complete");
                return;
            }
            speedScale = testBoost ? icyScale : 1;
            straight(testFeedback);
            return;
        }
        bool playing = phase == wg::RUNNING;
        bool ice = playing && terrainEnabled && terrain == ICY && millis() - rgbAt < 400;
        speedScale = ice ? icyScale : 1;
        // Integrate using the speed model of the PREVIOUS motor interval.
        if ((appliedL || appliedR) && priorTileMs > 0) progress += float(dt) / priorTileMs;
        if (playing && terrainEnabled && burnWaiting) {
            stopMotors();
            priorTileMs = 0;
            return;
        }
        priorTileMs = ice ? icyMS : (rolling && continuousMS ? continuousMS : tileMS);
        // Autonomous simulated skid is bounded by the remaining planned movement:
        // virtual forward release before a scheduled stop, followed by a powered coast.
        // Never add an unplanned extra 250 ms after arriving at a tile center.
        if (ice && skidMS && progress < 1 && ((1 - progress) * priorTileMs) <= skidMS && !autoSkid) {
            autoSkid = true;
            logf("[ICY] budgeted skid toward target");
        }
        // Each completed estimated tile updates the logical pose, even if the
        // motors continue across the boundary. Stop for a turn or sensing site.
        if (progress >= 1.0f) {
            pos = neighbor(pos, heading);
            if (pos < 0) {
                fault("pose outside maze");
                return;
            }
            if (phase == wg::RUNNING) {
                if (traceLen < CELLS * MASKS) trace[traceLen++] = heading;
                routeIndex++;
            }
            Serial.printf("[TRACE] %d %d %s\n", pos / C, pos % C, dirs[heading]);
            if (playing && continuousEnabled && terrain == BLANK && millis() - rgbAt < 400 && passThrough(maze, pos, heading,
                route, routeIndex, routeLen, collected, goal)) {
                progress -= 1.0f;
                rolling = true;
                autoSkid = false;
                return;
            }
            settle(ARRIVE);
            return;
        }
        straight(true);
    } else if (action == SETTLE && elapsed >= SETTLE_MS) {
        action = NONE;
        if (desiredHeading >= 0 && heading != desiredHeading) {
            turnTo(Direction(desiredHeading), purpose);
            return;
        }
        desiredHeading = -1;
        switch (purpose) {
            case DEPART:
            beginMove();
            break;
            case RESTORE:
            case HOME:
            decide();
            break;
            case SWEEP:
            case ALIGN:
            startSense();
            break;
            default:
            arrived();
            break;
        }
    } else if (action == SENSE) tickSense();
}

// Apply live manual direction, limited ICY momentum and ToF safety. Reverse remains opt-in because
// no rear sensor is installed.
void manualTick() {
    uint8_t cmd = ctrl.drive;
    if (cmd == wg::FWD) {
        lastForwardAt = millis();
    } else if (cmd == wg::STOPPED && terrainEnabled && terrain == ICY && lastForwardAt &&
        millis() - lastForwardAt < skidMS) cmd = wg::FWD;
    else lastForwardAt = 0;
    if (burnWaiting) {
        stopMotors();
        pollRFID(false);
        return;
    }
    speedScale = terrainEnabled && terrain == ICY && millis() - rgbAt < 400 ? icyScale : 1;
    if (cmd == wg::FWD) {
        if (frontSafe()) straight(true);
        else {
            stopMotors();
            if (valid(FRONT) && ranges[FRONT].mm <= stopMM) wallViolation();
        }
    } else {
        resetSteering();
        if (cmd == wg::BACK && reverseEnabled) drive(-baseL, -baseR);
        else if ((cmd == wg::LEFT || cmd == wg::RIGHT) && pivotSafe()) drive(cmd == wg::LEFT ? -turnPWM : turnPWM,
            cmd == wg::LEFT ? turnPWM : -turnPWM);
        else stopMotors();
    }
    pollRFID(false);
}

// ============================================================================
// 12 | Session protocol and telemetry
// ============================================================================

// Validate state transitions from the controller. RESET clears the round; STOP always disarms;
// start requests require appropriate sensor/calibration status.
void request(uint8_t r) {
    if (r == wg::RESET) {
        resetRound();
        return;
    }
    if (r == wg::STOP) {
        fault("operator stop");
        return;
    }
    if (r == wg::KEEP) return;
    if (!linkOK() || ctrl.drive != wg::STOPPED) {
        fault("start requires neutral linked controller");
        return;
    }
    if (r == wg::TEST_ENABLE) {
        if (phase == wg::IDLE && motorOK && tofOK) {
            armed = true;
            logf("[ARM] test enabled");
        }
        return;
    }
    if (!allHealth() || rW <= 0 || (r != wg::MAP_START && !terrainEnabled)) {
        fault("check all sensors, white calibration, terrain enable for play");
        return;
    }
    if (r == wg::MANUAL_START && phase == wg::IDLE) {
        armed = true;
        clearCompetitive();
        phase = wg::MANUAL;
        return;
    }
    if (r == wg::MAP_START && phase == wg::IDLE && calibrated()) {
        resetRound();
        armed = true;
        poseKnown = true;
        phase = wg::MAPPING;
        mapAt = millis();
        settle(ARRIVE);
        return;
    }
    if (r == wg::RUN_START && phase == wg::READY && planValid && poseKnown) {
        armed = true;
        clearCompetitive();
        phase = wg::RUNNING;
        routeIndex = traceLen = 0;
        runStarted = true;
        settle(ARRIVE);
        return;
    }
    fault("request invalid for current phase or calibration missing");
}

// Accept a new session only with RESET. Reject stale sequence/request IDs and stop on heartbeat
// loss or a manual override during autonomous operation.
void radioTick() {
    wg::Control x;
    if (xQueueReceive(controlQ, &x, 0) == pdTRUE && x.boot == bootID) {
        if (x.session != session) {
            if (x.request == wg::RESET) {
                session = x.session;
                lastSeq = x.seq;
                ctrl = x;
                lastRx = millis();
                linked = true;
                ack = x.requestID;
                resetRound();
                lastDebug = 0;
            }
        } else if (wg::newer(x.seq, lastSeq)) {
            lastSeq = x.seq;
            lastRx = millis();
            linked = true;
            ctrl = x;
            if (wg::newer(x.requestID, ack)) {
                ack = x.requestID;
                request(x.request);
            }
        }
    }
    if (armed && !linkOK()) fault("heartbeat lost");
    if ((phase == wg::MAPPING || phase == wg::RETURNING || phase == wg::RUNNING || phase == wg::TEST) &&
        ctrl.drive != wg::STOPPED) fault("navigation override");
}

// Publish cumulative game state, health flags and the learned map. A later snapshot can recover
// from lost individual packets.
void telemetry() {
    static uint32_t at = 0;
    if (millis() - at < 100) return;
    at = millis();
    wg::State s;
    s.boot = bootID;
    s.session = session;
    s.seq = ++txSeq;
    s.ack = ack;
    s.phase = phase;
    s.health = (motorOK ? 1 : 0) | (tofOK ? 2 : 0) | (rgbOK ? 4 : 0) | (rfidOK ? 8 : 0) | (rW > 0 ? 16 : 0) | (terrainEnabled ? 32 : 0) | (calibrated() ? 64 : 0);
    s.mask = collected;
    s.terrain = terrain;
    s.pos = poseKnown ? pos : 255;
    s.heading = heading;
    s.exitSeen = exitSeen;
    s.planMoves = routeLen > 255 ? 255 : routeLen;
    s.step = routeIndex > 255 ? 255 : routeIndex;
    s.hits = hits;
    s.elapsed = runAt ? (exitAt ? exitAt : millis()) - runAt : 0;
    s.explore = mapMs;
    s.returnMs = returnMs;
    s.pwmL = appliedL;
    s.pwmR = appliedR;
    for (int i = 0; i < 3; i++) {
        s.mm[i] = ranges[i].mm;
        s.rangeStatus[i] = fresh(i) ? ranges[i].status : 255;
    }
    memcpy(s.code, code, 5);
    s.goal = goal < 0 ? 255 : goal;
    for (int p = 0; p < CELLS; p++) {
        for (int d = 0; d < 4; d++) s.mapWalls[p] |= uint8_t(maze.tiles[p].walls[d]) << (2 * d);
        s.mapTerrain[p] = maze.tiles[p].terrain;
        s.mapGem[p] = maze.tiles[p].gem + 1;
    }
    if (radioOK) esp_now_send(senderMAC, (uint8_t * ) & s, sizeof(s));
}
// Calibration persistence is explicit. Loading never arms motors.

// ============================================================================
// 13 | Calibration persistence
// ============================================================================

Preferences prefs;
struct Calibration {
    uint32_t magic = 0x43414C32;
    int l, r, t, near[3], far[3], cl, cr, stop;
    uint32_t tile, tl, tr, cont, ice, scan, burn, skid;
    float gain, wr, wg, wb, boost;
    int correction;
    uint8_t heading, heads, continuous, terrain, reverse, noReturn;
};

// Serialize the current experimental calibration values for explicit NVS saving.
Calibration calibration() {
    Calibration x;
    x.l = baseL;
    x.r = baseR;
    x.t = turnPWM;
    memcpy(x.near, nearMM, sizeof(nearMM));
    memcpy(x.far, farMM, sizeof(farMM));
    x.cl = targetL;
    x.cr = targetR;
    x.stop = stopMM;
    x.tile = tileMS;
    x.tl = left90MS;
    x.tr = right90MS;
    x.cont = continuousMS;
    x.ice = icyMS;
    x.scan = scanWindow;
    x.burn = burnMS;
    x.skid = skidMS;
    x.gain = kp;
    x.wr = rW;
    x.wg = gW;
    x.wb = bW;
    x.boost = icyScale;
    x.correction = maxCorrection;
    x.heading = startHeading;
    x.heads = scanHeadings;
    x.continuous = continuousEnabled;
    x.terrain = terrainEnabled;
    x.reverse = reverseEnabled;
    x.noReturn = allowNoReturn;
    return x;
}

// Restore the stored calibration record only when its size/version and key fields match. Loading
// does not arm motion.
void loadCal() {
    Calibration x;
    if (prefs.getBytesLength("cal") != sizeof(x) || prefs.getBytes("cal", &x, sizeof(x)) != sizeof(x) ||
        x.magic != 0x43414C32 || x.heading > 3 || x.heads < 1 || x.heads > 4) return;
    baseL = x.l;
    baseR = x.r;
    turnPWM = x.t;
    memcpy(nearMM, x.near, sizeof(nearMM));
    memcpy(farMM, x.far, sizeof(farMM));
    targetL = x.cl;
    targetR = x.cr;
    stopMM = x.stop;
    tileMS = x.tile;
    left90MS = x.tl;
    right90MS = x.tr;
    continuousMS = x.cont;
    icyMS = x.ice;
    scanWindow = x.scan;
    scanTimeout = max(uint32_t(3000), scanWindow + 1500);
    burnMS = x.burn;
    skidMS = x.skid;
    kp = x.gain;
    rW = x.wr;
    gW = x.wg;
    bW = x.wb;
    icyScale = x.boost;
    maxCorrection = x.correction;
    startHeading = Direction(x.heading);
    scanHeadings = x.heads;
    continuousEnabled = x.continuous && continuousMS;
    terrainEnabled = x.terrain && icyMS;
    reverseEnabled = x.reverse;
    allowNoReturn = x.noReturn;
    logf("[CAL] restored; still disarmed");
}
// Audit format kept compatible with the independent laptop verifier.

// ============================================================================
// 14 | Developer audit and serial tests
// ============================================================================

// Write the exact machine-readable audit block expected by the independent laptop verifier. The
// trace represents logical, not independently measured, position.
void audit() {
    Serial.println("AUDIT BEGIN");
    Serial.printf("AUDIT META %d %d 1 %d %d %d %d 0\n", goal, int(startHeading), planValid, routeLen, runStarted, traceLen);
    for (int r = 0; r < R; r++) {
        Serial.printf("AUDIT E %d ", r);
        for (int c = 0; c < C - 1; c++) {
            auto w = maze.tiles[r * C + c].walls[EAST];
            Serial.print(w == WALL ? 'W' : w == NO_WALL ? 'O' : '?');
        }
        Serial.println();
    }
    for (int r = 0; r < R - 1; r++) {
        Serial.printf("AUDIT S %d ", r);
        for (int c = 0; c < C; c++) {
            auto w = maze.tiles[r * C + c].walls[SOUTH];
            Serial.print(w == WALL ? 'W' : w == NO_WALL ? 'O' : '?');
        }
        Serial.println();
    }
    for (int p = 0; p < CELLS; p++) {
        const Tile & t = maze.tiles[p];
        Serial.printf("AUDIT TILE %d %d %d %d\n", p, t.terrain, t.gem, t.explored);
    }
    for (int i = 0; i < routeLen; i++) Serial.printf("AUDIT PLAN %d %s\n", i, dirs[route[i]]);
    for (int i = 0; i < traceLen; i++) Serial.printf("AUDIT MOVE %d %s\n", i, dirs[trace[i]]);
    Serial.printf("AUDIT RESULT %lu %u %d\n", (unsigned long)(runAt ? (exitAt ? exitAt : millis()) - runAt : 0), collected,
        phase == wg::EXIT_READY);
    Serial.println("AUDIT END");
}

// List commands for isolated sensors, calibration, diagnostics and bounded movement tests.
void help() {
    logf("help status map route audit tag i2c white debug 0/1 !");
    logf("pwm L R turn | timing tile left right | center L R | walls Fnear Ffar Lnear Lfar Rnear Rfar");
    logf("gain Kp max | stopmm N | start E/S | scanms N | scanheadings 1/4 | contms N | icyms N | burnms N | skidms N");
    logf("terrain 0/1 | continuous 0/1 | reverse 0/1 | norange 0/1 | save | load");
    logf("arm (controller test) | raw MS | forward MS | boost MS | left MS | right MS | scan | program ID DIGIT (local USB only; 5 exit)");
}

// Validate serial command arguments and reject changes during active actions. RFID provisioning is
// restricted to local USB and disarmed operation.
void command(const char * line, bool local) {
    char word[24] = {};
    int a, b, c, d, e, f;
    float k;
    if (sscanf(line, "%23s", word) != 1) return;
    if (!strcmp(word, "!")) {
        fault("local stop");
        return;
    }
    if (!strcmp(word, "help")) {
        help();
        return;
    }
    if (!strcmp(word, "status")) {
        status();
        logf("[CAL] pwm=%d,%d,%d times=%lu,%lu,%lu cont=%lu ice=%lu scan=%lu center=%d,%d", baseL, baseR, turnPWM,
            (unsigned long) tileMS, (unsigned long) left90MS, (unsigned long) right90MS, (unsigned long) continuousMS,
            (unsigned long) icyMS, (unsigned long) scanWindow, targetL, targetR);
        logf("[CAL] walls=%d/%d %d/%d %d/%d terrain=%d continuous=%d heading=%s", nearMM[0], farMM[0], nearMM[1], farMM[1],
            nearMM[2], farMM[2], terrainEnabled, continuousEnabled, dirs[startHeading]);
        return;
    }
    if (sscanf(line, "debug %d", &a) == 1 && (a == 0 || a == 1)) {
        verbose = a;
        return;
    }
    if (action != NONE || (phase != wg::IDLE && phase != wg::READY && phase != wg::FAULT && phase != wg::EXIT_READY)) {
        logf("[CMD] busy; stop first");
        return;
    }
    if (!strcmp(word, "map")) {
        printMap();
        return;
    }
    if (!strcmp(word, "route")) {
        printRoute();
        return;
    }
    if (!strcmp(word, "audit")) {
        audit();
        return;
    }
    if (!strcmp(word, "rgb")) {
        status();
        logf("[RGB] white %.0f %.0f %.0f stable age=%lu", rW, gW, bW, (unsigned long)(millis() - rgbAt));
        return;
    }
    if (!strcmp(word, "tag")) {
        Tag t;
        bool ok = readTag(t);
        printTag(t);
        logf("[RFID] valid provisioned tag=%d", ok);
        return;
    }
    if (!strcmp(word, "program")) {
        if (!local || armed || sscanf(line, "program %d %d", &a, &b) != 2 || a < 1 || a > 5 || b < 0 || b > 9) {
            logf("Use local USB disarmed: program ID digit; overwrites MIFARE block 4");
            return;
        }
        Tag t;
        if (readTag(t, a, char('0' + b))) {
            printTag(t);
            logf("[RFID] provisioned and reread");
        } else logf("[RFID] provision failed: tag type/key/placement");
        return;
    }
    if (!strcmp(word, "i2c")) {
        armed = false;
        for (int i = 1; i < 127; i++) {
            Wire.beginTransmission(i);
            if (Wire.endTransmission() == 0) logf("I2C 0x%02X", i);
        }
        return;
    }
    if (!strcmp(word, "white")) {
        resetRound();
        whiteCal();
        return;
    }
    if (!strcmp(word, "scan")) {
        armed = false;
        phase = wg::TEST;
        testScan = true;
        startSense();
        return;
    }
    if (!strcmp(word, "raw") || !strcmp(word, "forward") || !strcmp(word, "left") || !strcmp(word, "right") || !strcmp(word,
        "boost")) {
        if (!armed || !linkOK() || ctrl.drive != wg::STOPPED || phase != wg::IDLE || sscanf(line, "%*s %d", &a) != 1 ||
            a < 50 || a > 5000) {
            logf("[TEST] use controller arm then test MS (50..5000)");
            return;
        }
        phase = wg::TEST;
        actionAt = lastTick = millis();
        actionMS = a;
        testBoost = !strcmp(word, "boost");
        testFeedback = !strcmp(word, "forward") || testBoost;
        if (!strcmp(word, "left") || !strcmp(word, "right")) {
            action = TURN;
            turnStep = !strcmp(word, "left") ? -1 : 1;
        } else action = MOVE;
        return;
    }
    if (!strcmp(word, "save")) {
        Calibration x = calibration();
        logf("[CAL] saved bytes=%u", unsigned(prefs.putBytes("cal", &x, sizeof(x))));
        return;
    }
    if (!strcmp(word, "load")) {
        loadCal();
        resetRound();
        return;
    }
    bool changed = true;
    if (sscanf(line, "pwm %d %d %d", &a, &b, &c) == 3 && a >= 70 && a <= 160 && b >= 70 && b <= 160 && c >= 70 && c <= 160) {
        baseL = a;
        baseR = b;
        turnPWM = c;
    } else if (sscanf(line, "timing %d %d %d", &a, &b, &c) == 3 && a >= 50 && a <= 5000 && b >= 50 && b <= 5000 && c >= 50 &&
        c <= 5000) {
        tileMS = a;
        left90MS = b;
        right90MS = c;
    } else if (sscanf(line, "center %d %d", &a, &b) == 2 && a > 0 && a < 1000 && b > 0 && b < 1000) {
        targetL = a;
        targetR = b;
    } else if (sscanf(line, "walls %d %d %d %d %d %d", &a, &b, &c, &d, &e, &f) == 6 && a > 0 && a < b && b < 2000 && c > 0 &&
        c < d && d < 2000 && e > 0 && e < f && f < 2000) {
        nearMM[0] = a;
        farMM[0] = b;
        nearMM[1] = c;
        farMM[1] = d;
        nearMM[2] = e;
        farMM[2] = f;
    } else if (sscanf(line, "gain %f %d", &k, &a) == 2 && k >= 0 && k <= 2 && a >= 0 && a <= 40) {
        kp = k;
        maxCorrection = a;
    } else if (sscanf(line, "stopmm %d", &a) == 1 && a >= 20 && a <= 300) stopMM = a;
    else if (sscanf(line, "scanms %d", &a) == 1 && a >= 1000 && a <= 5000) {
        scanWindow = a;
        scanTimeout = max(uint32_t(3000), scanWindow + 1500);
    } else if (sscanf(line, "scanheadings %d", &a) == 1 && (a == 1 || a == 4)) scanHeadings = a;
    else if (sscanf(line, "contms %d", &a) == 1 && a >= 50 && a <= 5000) continuousMS = a;
    else if (sscanf(line, "icyms %d", &a) == 1 && a >= 50 && a <= 5000) icyMS = a;
    else if (sscanf(line, "burnms %d", &a) == 1 && a >= 250 && a <= 5000) burnMS = a;
    else if (sscanf(line, "skidms %d", &a) == 1 && a >= 0 && a <= 500) skidMS = a;
    else if (sscanf(line, "terrain %d", &a) == 1 && (a == 0 || (a == 1 && icyMS))) terrainEnabled = a;
    else if (sscanf(line, "continuous %d", &a) == 1 && (a == 0 || (a == 1 && continuousMS))) continuousEnabled = a;
    else if (sscanf(line, "reverse %d", &a) == 1 && (a == 0 || a == 1)) reverseEnabled = a;
    else if (sscanf(line, "norange %d", &a) == 1 && (a == 0 || a == 1)) allowNoReturn = a;
    else if (!strcmp(line, "start E") || !strcmp(line, "start S")) startHeading = line[6] == 'E' ? EAST : SOUTH;
    else changed = false;
    if (changed) {
        resetRound();
        logf("[CAL] accepted; disarmed/map invalidated");
    } else logf("[CMD] unknown/invalid %s", line);
}

// Process local serial and queued remote diagnostics outside the Wi-Fi callback.
void pollCommands() {
    static char line[96];
    static int n = 0;
    static bool overflow = false;
    while (Serial.available()) {
        char c = Serial.read();
        if (c == '!') {
            n = 0;
            overflow = false;
            fault("local stop");
        } else if (c == '\r' || c == '\n') {
            if (n && !overflow) {
                line[n] = 0;
                command(line, true);
            }
            n = 0;
            overflow = false;
        } else if (n < 95 && !overflow) line[n++] = c;
        else overflow = true;
    }
    wg::Debug x;
    if (xQueueReceive(debugQ, &x, 0) == pdTRUE && x.boot == bootID && x.session == session && linkOK() && wg::newer(x.id,
        lastDebug)) {
        lastDebug = x.id;
        x.line[95] = 0;
        command(x.line, false);
    }
}

// ============================================================================
// 15 | Arduino entry points
// ============================================================================

// Disable the H-bridge before peripheral initialization; configure existing pins, PWM, I2C, SPI,
// sensors, NVS and radio.
void setup() {
    Serial.begin(115200);
    pinMode(STBY, OUTPUT);
    digitalWrite(STBY, LOW);
    const int pins[] = {AIN1, AIN2, BIN1, BIN2};
    for (int p : pins) {
        pinMode(p, OUTPUT);
        digitalWrite(p, LOW);
    }
    bool l = ledcAttach(PWMA, 20000, 8), r = ledcAttach(PWMB, 20000, 8);
    motorOK = l && r;
    stopMotors();
    Wire.begin(SDA_PIN, SCL_PIN, 100000);
    Wire.setTimeOut(20);
    tofOK = initToF();
    rgbOK = apds.init() && apds.enableLightSensor(false);
    if (rgbOK) apds.setAmbientLightGain(AGAIN_16X);
    SPI.begin(RFID_SCK, RFID_MISO, RFID_MOSI, RFID_SS);
    rfid.PCD_Init();
    byte v = rfid.PCD_ReadRegister(MFRC522::VersionReg);
    rfidOK = v != 0 && v != 0xff;
    prefs.begin("droid", false);
    loadCal();
    resetRound();
    controlQ = xQueueCreate(1, sizeof(wg::Control));
    debugQ = xQueueCreate(4, sizeof(wg::Debug));
    bootID = esp_random();
    if (!bootID) bootID = 1;
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    esp_wifi_set_channel(wg::CHANNEL, WIFI_SECOND_CHAN_NONE);
    Serial.println(WiFi.macAddress());
    if (controlQ && debugQ && esp_now_init() == ESP_OK) {
        esp_now_peer_info_t peer{};
        memcpy(peer.peer_addr, senderMAC, 6);
        peer.channel = wg::CHANNEL;
        peer.ifidx = WIFI_IF_STA;
        radioOK = esp_now_add_peer(&peer) == ESP_OK;
        if (radioOK) esp_now_register_recv_cb(onRecv);
    }
    logf("[BOOT] motor=%d ToF=%d RGB=%d RFID=%d version=%02X radio=%d", motorOK, tofOK, rgbOK, rfidOK, v, radioOK);
    help();
}

// Service radio and sensors before advancing the motion state. The watchdog and local stop paths
// remain active during normal actions.
void loop() {
    radioTick();
    pollToF();
    pollRGB();
    pollCommands();
    if (armed && !linkOK()) fault("heartbeat lost");
    if (phase == wg::MANUAL || phase == wg::RUNNING) updateTerrain();
    if (phase == wg::MANUAL) manualTick();
    else if (action != NONE) {
        tickAction();
        if ((phase == wg::RUNNING || phase == wg::MAPPING) && action == MOVE && millis() - lastRFID >= 100) {
            lastRFID = millis();
            Tag t;
            if (readTag(t)) {
                static uint32_t reported = 0;
                if (millis() - reported >= 500) {
                    reported = millis();
                    logf("[RFID] moving sighting %u; confirm at centered pose", t.id);
                }
            }
        }
    }
    telemetry();
    static uint32_t at = 0;
    if (verbose && millis() - at >= 1000) {
        at = millis();
        status();
    }
    delay(1);
}
