// ESP32-S3 RC Mouse Droid
// Handles motor control, sensor readings, Manual mode, Gem collection,
// terrain effects, scoring and communication with the Player Controller.
// autonomous.ino is included as a separate tab in the same Arduino sketch.

// Libraries and API References:
// VL53L0X: https://github.com/adafruit/Adafruit_VL53L0X
// ICM-20948: https://github.com/adafruit/Adafruit_ICM20X
// APDS-9960: https://github.com/sparkfun/SparkFun_APDS-9960_Sensor_Arduino_Library
// MFRC522: https://github.com/miguelbalboa/rfid
// TB6612FNG: https://learn.sparkfun.com/tutorials/tb6612fng-hookup-guide
// NVS: https://docs.espressif.com/projects/arduino-esp32/en/latest/api/preferences.html
// ESP-NOW: https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-reference/network/esp_now.html
// PWM: https://docs.espressif.com/projects/arduino-esp32/en/latest/api/ledc.html
// I2C: https://docs.espressif.com/projects/arduino-esp32/en/latest/api/i2c.html
// SPI: https://docs.espressif.com/projects/arduino-esp32/en/latest/libraries/spi.html

// ESP-NOW configuration also follows ECE 4180 course slides (Slide 35).
// AI assistance using ChatGPT and Claude is described in README.md.
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Wire.h>
#include <SPI.h>
#include <string.h>
#include <stdarg.h>
#include <stdio.h>
#include <math.h>
#include <queue>
#include <vector>
#include <functional>
#include <utility>
#include <Adafruit_VL53L0X.h>
#include <Adafruit_ICM20948.h>
#include <SparkFun_APDS9960.h>
#include <MFRC522.h>
#include <Preferences.h>

// Motor pins
const int AIN1 = 4, AIN2 = 5, PWMA = 6;    // left motor
const int BIN1 = 15, BIN2 = 16, PWMB = 17; // right motor
const int STBY = 7;

// I2C pins
const int SDA_PIN = 8, SCL_PIN = 9;

// RGB status LED (onboard, ESP32-S3 DevKitC-1), used by the autonomous run
const int RGB_LED_PIN = 38;

// VL53L0X XSHUT pins and addresses
const int NUM_TOF = 3;
const int XSHUT_PINS[NUM_TOF] = {41, 42, 40};        // front, left, right
const uint8_t TOF_ADDR[NUM_TOF] = {0x30, 0x31, 0x32};
const int SENSOR_FRONT = 0, SENSOR_LEFT = 1, SENSOR_RIGHT = 2;
Adafruit_VL53L0X tof[NUM_TOF];                        // shared by manual and autonomous modes

// IMU (ICM-20948 at 0x68), shared by the autonomous run
Adafruit_ICM20948 imu;
bool imuOk = false;

// RC522 RFID pins
#define RST_PIN   14
#define SS_PIN    10
#define SCK_PIN   12
#define MOSI_PIN  11
#define MISO_PIN  13
MFRC522 mfrc522(SS_PIN, RST_PIN);
bool rfidOk = false;

// Wi-Fi / ESP-NOW settings (slide 35 style)
#define ESPNOW_WIFI_MODE WIFI_STA
#define ESPNOW_WIFI_IF   WIFI_IF_STA
#define ESPNOW_WIFI_CHANNEL 1

// Nav board (sender) MAC, raw bytes used by esp_now_send and esp_now_add_peer
const uint8_t senderMAC[6] = {0x94, 0xA9, 0x90, 0xDB, 0xC5, 0x80};

// ---------- Game packets (one ESP-NOW packet each: [tag][payload]) ----------
const uint8_t CMD_TAG = 0x01;                // nav -> motor: 1 byte command
const uint8_t CODE_OK_TAG = 0xD0;            // nav -> motor: code correct, 2 bytes seconds
const uint8_t AUTO_START_TAG = 0xF0;         // nav -> motor: start the autonomous run (1 byte, no payload)
const uint8_t RESET_GAME_TAG = 0xF1;         // nav -> motor: reset game (1 byte, no payload)
const uint8_t DIST_PACKET_TAG = 0xA0;        // motor -> nav: front distance, 2 bytes
const uint8_t COLOR_PACKET_TAG = 0xC0;       // motor -> nav: color code, 1 byte
const uint8_t SCORE_PACKET_TAG = 0xB0;       // motor -> nav: score and high score, 4 payload bytes
const uint8_t STATS_PACKET_TAG = 0xB1;       // motor -> nav: bumps, gems, exit state, 4 bytes
const uint8_t SIDE_PACKET_TAG = 0xE0;        // motor -> nav: left/right distances and flags, 5 bytes
const uint8_t GEM_PACKET_TAG = 0xB2;         // motor -> nav: gem index and total, 2 bytes

// Settings
const int SPEED = 130;
const int RIGHT_SPEED = 160;
// Turn settings (lower TURN_SPEED = smaller turn per tap)
const int TURN_SPEED = 100;        // left wheel speed while turning
const int TURN_RIGHT_SPEED = 115;  // right wheel speed while turning (trim so the turn is even)

const int BOOST_SPEED = 180;               // blue tile: autonomous speed
const unsigned long TIMEOUT_MS = 300;      // stop if no command for this long
const unsigned long DIST_READ_MS = 50;
const unsigned long COLOR_CHECK_MS = 100;  // floor color check for terrain
const unsigned long PRINT_MS = 1000;       // status line once per second
const unsigned long RFID_STATUS_MS = 2000; // "waiting for card" line every 2 seconds

// Terrain timing (milliseconds)
const unsigned long RED_STOP_MS = 5000;    // red tile: stop 5 seconds
const unsigned long BLUE_BOOST_MS = 1000;  // blue tile: fast for 1 second

// Limits (mm). A blocked side clears only after the distance grows past its resume value.
const uint16_t FRONT_STOP_MM = 40;
const uint16_t FRONT_RESUME_MM = 55;
const uint16_t LEFT_STOP_MM = 65;
const uint16_t LEFT_RESUME_MM = 75;
const uint16_t RIGHT_STOP_MM = 20;
const uint16_t RIGHT_RESUME_MM = 30;

// Game scoring
const int16_t GEM_POINTS = 100;            // each unique gem card, before the exit
const int16_t EXIT_POINTS = 500;           // all gems first, then exit, then correct code
const int16_t BUMP_PENALTY = -20;          // each time a side goes from clear to blocked
const unsigned long SCORE_SEND_MS = 300;   // resend score and stats this often even if unchanged

// UID of the exit card (D6 B6 16 3E)
const uint8_t EXIT_UID_SIZE = 4;
const uint8_t EXIT_UID[10] = {0xD6, 0xB6, 0x16, 0x3E, 0, 0, 0, 0, 0, 0};

// Gems and exit
const uint8_t GEM_COUNT = 4;
const uint8_t GEM_UID_SIZE = 4;
const uint8_t GEM_UIDS[GEM_COUNT][4] = {
  {0x50, 0x30, 0x16, 0x3E},
  {0x07, 0x5A, 0x16, 0x3E},
  {0xFE, 0x96, 0x16, 0x3E},
  {0xF6, 0xCF, 0x16, 0x3E},
};
bool gemCollected[GEM_COUNT] = {false, false, false, false};
bool exitReached = false;                  // exit card has been read
bool exitEligible = false;                 // all gems were collected before the exit card
bool exitAwarded = false;                  // +500 given
volatile bool codeReceived = false;        // correct code arrived from the nav board
volatile uint16_t timeTaken = 0;           // elapsed seconds sent with the correct code
volatile bool autoRequested = false;       // nav button pressed: run the autonomous maze in loop()
int16_t score = 0;
Preferences prefs;                        // persistent flash storage
int16_t highScore = 0;                     // highest completed game score
volatile bool resetRequested = false;      // reset requested by nav board
uint16_t bumpCount = 0;                    // number of wall hits this game
int16_t lastScoreSent = 0;
unsigned long lastScoreSend = 0;

enum Cmd : uint8_t { CMD_STOP, CMD_FWD, CMD_BACK, CMD_LEFT, CMD_RIGHT };

// Terrain (floor color)
enum Terrain : uint8_t { TERRAIN_NONE, TERRAIN_RED, TERRAIN_BLUE };
Terrain currentTerrain = TERRAIN_NONE;
bool terrainStop = false;                  // true while stopped on red
bool boostActive = false;                  // true while autonomously fast on blue
unsigned long terrainStopStart = 0;
unsigned long boostStart = 0;
unsigned long lastColorCheck = 0;

SparkFun_APDS9960 apds = SparkFun_APDS9960();

volatile uint8_t currentCmd = CMD_STOP;
volatile unsigned long lastRx = 0;
uint16_t sensDist[NUM_TOF] = {8190, 8190, 8190};
bool frontBlocked = false;
bool leftBlocked = false;
bool rightBlocked = false;
unsigned long lastDistRead = 0;
unsigned long lastPrint = 0;
unsigned long lastRfidStatus = 0;

float rW = 1, gW = 1, bW = 1;   // white reference

void setMotor(int in1, int in2, int pwmPin, int speed) {
  if (speed > 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
  } else if (speed < 0) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
  } else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
  }
  ledcWrite(pwmPin, abs(speed));
}

void drive(int left, int right) {
  setMotor(AIN1, AIN2, PWMA, left);
  setMotor(BIN1, BIN2, PWMB, right);
}

void stopMotors() {
  drive(0, 0);
}

void applyCommand(uint8_t cmd) {
  if (terrainStop) cmd = CMD_STOP;           // red tile: hold still, no operator input
  else if (boostActive) cmd = CMD_FWD;       // blue tile: autonomous forward

  if (cmd == CMD_FWD && frontBlocked) cmd = CMD_STOP;
  if (cmd == CMD_LEFT && leftBlocked) cmd = CMD_STOP;
  if (cmd == CMD_RIGHT && rightBlocked) cmd = CMD_STOP;

  int spd = boostActive ? BOOST_SPEED : SPEED;
  int rspd = boostActive ? BOOST_SPEED : RIGHT_SPEED;

  switch (cmd) {
    case CMD_FWD:   drive( spd,  rspd); break;
    case CMD_BACK:  drive(-spd, -rspd); break;
    case CMD_LEFT:  drive(-TURN_SPEED, TURN_RIGHT_SPEED); break;
    case CMD_RIGHT: drive( TURN_SPEED, -TURN_RIGHT_SPEED); break;
    default:        drive(0, 0);        break;
  }
}

// ---------- Game scoring ----------
void addScore(int16_t points, const char *reason) {
  score += points;
  Serial.print(reason);
  Serial.print("  Score: ");
  Serial.println(score);
}

// A side went from clear to blocked: count it and apply the penalty
void wallHit(const char *reason) {
  bumpCount++;
  addScore(BUMP_PENALTY, reason);
}

bool sameUid(const uint8_t *a, uint8_t sizeA, const uint8_t *b, uint8_t sizeB) {
  return sizeA == sizeB && memcmp(a, b, sizeA) == 0;
}

int gemsCollected() {
  int n = 0;
  for (int i = 0; i < GEM_COUNT; i++) {
    if (gemCollected[i]) n++;
  }
  return n;
}

// Tells the nav board which gem was collected, and how many there are now
void sendGemEvent(uint8_t idx) {
  uint8_t pkt[3] = {GEM_PACKET_TAG, idx, (uint8_t)gemsCollected()};
  for (int i = 0; i < 3; i++) {
    esp_now_send(senderMAC, pkt, 3);
    delay(20);
  }
}

// 0 = not reached, 1 = reached but gems missing, 2 = reached and eligible, 3 = exit awarded
uint8_t exitState() {
  if (exitAwarded) return 3;
  if (!exitReached) return 0;
  return exitEligible ? 2 : 1;
}

// Called for every card read. Gems score once each, only before the exit card.
void onCardRead(const uint8_t *uid, uint8_t size) {
  if (size != 4) return;

  if (sameUid(uid, size, EXIT_UID, EXIT_UID_SIZE)) {
    if (exitReached) return;
    exitReached = true;
    exitEligible = (gemsCollected() == GEM_COUNT);
    if (exitEligible) {
      Serial.println("EXIT card read. All gems found. Enter the code on the nav board for +500.");
    } else {
      Serial.println("EXIT card read, but not all gems were collected. No +500 possible.");
    }
    return;
  }

  if (exitReached) {
    Serial.println("Gem after exit card. No points.");
    return;
  }

  for (int i = 0; i < GEM_COUNT; i++) {
    if (sameUid(uid, size, GEM_UIDS[i], GEM_UID_SIZE)) {
      if (gemCollected[i]) {
        Serial.println("Gem already counted");
        return;
      }
      gemCollected[i] = true;
      sendGemEvent(i);
      addScore(GEM_POINTS, "New gem +100");
      return;
    }
  }

  Serial.println("Unknown card. No points.");
}

// Save a new high score in flash
void updateHighScore() {
  if (score > highScore) {
    if (prefs.putShort("highscore", score) == 2) {
      highScore = score;
      Serial.print("NEW HIGH SCORE: ");
      Serial.println(highScore);
    } else {
      Serial.println("High score save failed");
    }
  }
}

// Awards the exit points only after all gems, then the exit card, then the correct code
void checkExitCode() {
  if (!codeReceived) return;
  codeReceived = false;

  if (!exitReached) {
    Serial.println("Code received before exit card. Ignored.");
    return;
  }
  if (!exitEligible) {
    Serial.println("Code correct, but not all gems were collected first. No +500.");
    return;
  }
  if (!exitAwarded) {
    exitAwarded = true;
    addScore(EXIT_POINTS, "Code correct after exit! +500");
    if (timeTaken < 45)       addScore(400, "Time bonus +400");
    else if (timeTaken < 90)  addScore(300, "Time bonus +300");
    else if (timeTaken < 135) addScore(200, "Time bonus +200");
    else if (timeTaken < 180) addScore(100, "Time bonus +100");

    // Save high score after all points are awarded
    updateHighScore();
  }
}

void resetGame() {
  // Stop the motors and clear pending autonomous start
  currentCmd = CMD_STOP;
  autoRequested = false;
  stopMotors();

  // Reset score and collected gems
  score = 0;
  bumpCount = 0;
  for (int i = 0; i < GEM_COUNT; i++) gemCollected[i] = false;

  // Reset exit state
  exitReached = false;
  exitEligible = false;
  exitAwarded = false;
  codeReceived = false;
  timeTaken = 0;

  // Reset terrain effects
  terrainStop = false;
  boostActive = false;
  currentTerrain = TERRAIN_NONE;

  // Force the updated score to be sent
  lastScoreSend = millis() - SCORE_SEND_MS;

  // High score is preserved
  Serial.println("Game reset. Score: 0");
  Serial.print("High score: ");
  Serial.println(highScore);
}

// Sends the score and high score to the nav board, and repeats them so a lost packet is corrected
void sendScore() {
  unsigned long now = millis();
  if (score == lastScoreSent && now - lastScoreSend < SCORE_SEND_MS) return;
  lastScoreSent = score;
  lastScoreSend = now;
  uint16_t u = (uint16_t)score;
  uint16_t h = (uint16_t)highScore;
  uint8_t pkt[5] = {SCORE_PACKET_TAG,
                    (uint8_t)(u & 0xFF), (uint8_t)(u >> 8),
                    (uint8_t)(h & 0xFF), (uint8_t)(h >> 8)};
  esp_now_send(senderMAC, pkt, 5);
}

// Sends bumps, gems and exit state to the nav board for the web page
void sendStats() {
  static unsigned long lastStats = 0;
  unsigned long now = millis();
  if (now - lastStats < SCORE_SEND_MS) return;
  lastStats = now;
  uint8_t pkt[5] = {STATS_PACKET_TAG,
                    (uint8_t)(bumpCount & 0xFF), (uint8_t)(bumpCount >> 8),
                    (uint8_t)gemsCollected(),
                    exitState()};
  esp_now_send(senderMAC, pkt, 5);
}

// ---------- Distance sensors (manual mode) ----------
bool updateBlock(bool blocked, uint16_t d, uint16_t stopMM, uint16_t resumeMM) {
  if (!blocked && d <= stopMM) return true;
  if (blocked && d > resumeMM) return false;
  return blocked;
}

void reportDistance(uint16_t mm) {
  uint8_t pkt[3] = {DIST_PACKET_TAG, (uint8_t)(mm & 0xFF), (uint8_t)(mm >> 8)};
  esp_now_send(senderMAC, pkt, 3);
}

void updateDistances() {
  for (int i = 0; i < NUM_TOF; i++) {
    VL53L0X_RangingMeasurementData_t m;
    tof[i].rangingTest(&m, false);
    sensDist[i] = (m.RangeStatus == 4) ? 8190 : m.RangeMilliMeter;   // 4 = out of range
  }

  bool wasFront = frontBlocked;
  bool wasLeft = leftBlocked;
  bool wasRight = rightBlocked;

  frontBlocked = updateBlock(frontBlocked, sensDist[SENSOR_FRONT], FRONT_STOP_MM, FRONT_RESUME_MM);
  leftBlocked  = updateBlock(leftBlocked,  sensDist[SENSOR_LEFT],  LEFT_STOP_MM,  LEFT_RESUME_MM);
  rightBlocked = updateBlock(rightBlocked, sensDist[SENSOR_RIGHT], RIGHT_STOP_MM, RIGHT_RESUME_MM);

  // Wall penalty -20 each time a side goes from clear to blocked
  if (!wasFront && frontBlocked) wallHit("Wall hit front -20");
  if (!wasLeft  && leftBlocked)  wallHit("Wall hit left -20");
  if (!wasRight && rightBlocked) wallHit("Wall hit right -20");

  reportDistance(sensDist[SENSOR_FRONT]);   // nav board uses front

  // Left/right distances and blocked flags for the nav board's status line
  uint16_t leftMM = sensDist[SENSOR_LEFT];
  uint16_t rightMM = sensDist[SENSOR_RIGHT];
  uint8_t flags = (frontBlocked ? 1 : 0) | (leftBlocked ? 2 : 0) | (rightBlocked ? 4 : 0);
  uint8_t sidePkt[6] = {SIDE_PACKET_TAG,
                        (uint8_t)(leftMM & 0xFF), (uint8_t)(leftMM >> 8),
                        (uint8_t)(rightMM & 0xFF), (uint8_t)(rightMM >> 8),
                        flags};
  esp_now_send(senderMAC, sidePkt, 6);
}

// Turn each sensor on one at a time and give it its own address
bool initToFs() {
  for (int i = 0; i < NUM_TOF; i++) {
    pinMode(XSHUT_PINS[i], OUTPUT);
    digitalWrite(XSHUT_PINS[i], LOW);        // hold all sensors off
  }
  delay(10);

  bool allOk = true;
  for (int i = 0; i < NUM_TOF; i++) {
    digitalWrite(XSHUT_PINS[i], HIGH);       // this sensor wakes at 0x29
    delay(10);
    if (tof[i].begin(TOF_ADDR[i])) {
      Serial.print("ToF ");
      Serial.print(i);
      Serial.print(" ready at 0x");
      Serial.println(TOF_ADDR[i], HEX);
    } else {
      Serial.print("ToF ");
      Serial.print(i);
      Serial.println(" not found. Check wiring.");
      allOk = false;
    }
  }
  return allOk;
}

// ---------- RFID (RC522) ----------
bool initRfid() {
  Serial.println("=== RC522 RFID TEST ===");

  SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, SS_PIN);

  mfrc522.PCD_Init();
  delay(4);

  mfrc522.PCD_DumpVersionToSerial();

  byte v = mfrc522.PCD_ReadRegister(MFRC522::VersionReg);
  if (v == 0x00 || v == 0xFF) {        // no response = wiring problem
    Serial.println("RFID not found. Check wiring.");
    return false;
  }

  Serial.println(F("Scan PICC to see UID, SAK, type, and data blocks..."));
  return true;
}

void readRfid() {
  if (!rfidOk) return;

  unsigned long now = millis();
  if (now - lastRfidStatus >= RFID_STATUS_MS) {
    lastRfidStatus = now;
    Serial.println("RFID: waiting for card...");
  }

  if (!mfrc522.PICC_IsNewCardPresent()) return;
  if (!mfrc522.PICC_ReadCardSerial()) return;

  Serial.print("RFID card UID:");
  for (byte i = 0; i < mfrc522.uid.size; i++) {
    Serial.print(mfrc522.uid.uidByte[i] < 0x10 ? " 0" : " ");
    Serial.print(mfrc522.uid.uidByte[i], HEX);
  }
  Serial.println();

  onCardRead(mfrc522.uid.uidByte, mfrc522.uid.size);

  mfrc522.PICC_HaltA();         // stop talking to this card so it isn't read again right away
  mfrc522.PCD_StopCrypto1();
}

// ---------- Color ----------
void calibrateWhite() {
  Serial.println("Place a WHITE card in front of the sensor. Starting in 5 s...");
  delay(5000);
  uint16_t r, g, b;
  long sr = 0, sg = 0, sb = 0;
  for (int i = 0; i < 10; i++) {
    apds.readRedLight(r);
    apds.readGreenLight(g);
    apds.readBlueLight(b);
    sr += r;
    sg += g;
    sb += b;
    delay(150);
  }
  rW = sr / 10.0;
  gW = sg / 10.0;
  bW = sb / 10.0;
  Serial.print("White reference  R:");
  Serial.print(rW, 0);
  Serial.print("  G:");
  Serial.print(gW, 0);
  Serial.print("  B:");
  Serial.println(bW, 0);
}

String classifyColor(uint16_t r, uint16_t g, uint16_t b) {
  float rs = r / rW;
  float gs = g / gW;
  float bs = b / bW;

  if (rs < 0.3 && gs < 0.3 && bs < 0.3) return "Too dark to read";

  // Remove overall brightness so only the color balance remains
  float avg = (rs + gs + bs) / 3.0;
  float rn = rs / avg;
  float gn = gs / avg;
  float bn = bs / avg;

  float best = max(rn, max(gn, bn));
  if (best < 1.10) return "Unclear";
  if (best == rn) return "Red";
  if (best == gn) return "Green";
  return "Blue";
}

// Color label as a number for the nav board: 0 = too dark, 1 = red, 2 = green, 3 = blue, 4 = unclear
uint8_t colorCode(const String &name) {
  if (name == "Red") return 1;
  if (name == "Green") return 2;
  if (name == "Blue") return 3;
  if (name == "Unclear") return 4;
  return 0;
}

void sendColor(uint8_t code) {
  uint8_t pkt[2] = {COLOR_PACKET_TAG, code};
  esp_now_send(senderMAC, pkt, 2);
}

// Status line (once per second)
void printStatus() {
  Serial.print("Front: ");
  Serial.print(sensDist[SENSOR_FRONT]);
  Serial.print(frontBlocked ? " BLOCKED" : " ok");
  Serial.print("  Left: ");
  Serial.print(sensDist[SENSOR_LEFT]);
  Serial.print(leftBlocked ? " BLOCKED" : " ok");
  Serial.print("  Right: ");
  Serial.print(sensDist[SENSOR_RIGHT]);
  Serial.print(rightBlocked ? " BLOCKED" : " ok");

  uint16_t a, r, g, b;
  bool readOk = apds.readAmbientLight(a) &&
                apds.readRedLight(r) &&
                apds.readGreenLight(g) &&
                apds.readBlueLight(b);
  if (!readOk) {
    Serial.println("  |  Color: read error");
    return;
  }

  String name = classifyColor(r, g, b);
  Serial.print("  |  Color: ");
  Serial.print(name);
  Serial.print("  R:");
  Serial.print(r);
  Serial.print("  G:");
  Serial.print(g);
  Serial.print("  B:");
  Serial.println(b);
  sendColor(colorCode(name));
}

// ---------- ESP-NOW receive from nav board ----------
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  // Reset game packet received from nav board
  if (len == 1 && data[0] == RESET_GAME_TAG) {
    resetRequested = true;
    return;
  }
  if (len == 1 && data[0] == AUTO_START_TAG) {
    Serial.println("Start packet received");   // debug: confirms the nav button packet arrived
    autoRequested = true;        // loop() runs the maze after this callback returns
    return;
  }
  if (len == 3 && data[0] == CODE_OK_TAG) {
    timeTaken = data[1] | (data[2] << 8);
    codeReceived = true;
    return;
  }
  if (len != 1 || data[0] > CMD_RIGHT) return;
  if (terrainStop || boostActive) return;    // red or blue action running

  currentCmd = data[0];
  lastRx = millis();
}

// ---------- Terrain ----------
void startRedStop() {
  terrainStop = true;
  terrainStopStart = millis();
  Serial.println("RED tile: stopping for 5 s");
}

void startBlueBoost() {
  boostActive = true;
  boostStart = millis();
  Serial.println("BLUE tile: forward boost speed 180 for 1 s");
}

void updateTerrainTimers() {
  unsigned long now = millis();
  if (terrainStop && now - terrainStopStart >= RED_STOP_MS) terrainStop = false;
  if (boostActive && now - boostStart >= BLUE_BOOST_MS) boostActive = false;
}

void checkTerrain() {
  unsigned long now = millis();
  if (now - lastColorCheck < COLOR_CHECK_MS) return;
  lastColorCheck = now;

  uint16_t a, r, g, b;
  // reading from 4 channels: ambient, red, green, blue
  bool readOk = apds.readAmbientLight(a) && apds.readRedLight(r) && apds.readGreenLight(g) && apds.readBlueLight(b);
  if (!readOk) return;

  String name = classifyColor(r, g, b);
  if (name == "Red") {
    if (currentTerrain != TERRAIN_RED) {
      currentTerrain = TERRAIN_RED;
      startRedStop();
    }
  } else if (name == "Blue") {
    if (currentTerrain != TERRAIN_BLUE) {
      currentTerrain = TERRAIN_BLUE;
      startBlueBoost();
    }
  } else {
    currentTerrain = TERRAIN_NONE;
  }
}

// ---------- Setup and loop ----------
void setup() {
  Serial.begin(115200);
  delay(2000);

  // Load saved high score from flash
  if (prefs.begin("maze", false)) {
    highScore = prefs.getShort("highscore", 0);
    Serial.print("Saved high score: ");
    Serial.println(highScore);
  } else {
    Serial.println("High score storage unavailable");
  }

  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);                 // TB6612FNG must be enabled
  ledcAttach(PWMA, 20000, 8);
  ledcAttach(PWMB, 20000, 8);
  drive(0, 0);

  rgbLedWrite(RGB_LED_PIN, 0, 0, 0);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  Wire.setTimeOut(20);                      // don't hang if a sensor stops responding

  if (!initToFs()) {
    Serial.println("One or more distance sensors missing. Blocking will be unreliable.");
  }

  rfidOk = initRfid();

  if (apds.init()) {
    Serial.println("APDS-9960 initialization complete");
  } else {
    Serial.println("Something went wrong during APDS-9960 init!");
  }
  if (apds.enableLightSensor(false)) {
    Serial.println("Light sensor enabled");
  } else {
    Serial.println("Something went wrong during light sensor init!");
  }
  apds.setAmbientLightGain(AGAIN_16X);

  // IMU on the same I2C bus as the ToF sensors (ICM-20948 at 0x68)
  if (imu.begin_I2C(0x68, &Wire)) {
    imuOk = true;
    Serial.println("ICM-20948 ready");
  } else {
    Serial.println("ICM-20948 not found. Autonomous mode disabled.");
  }

  // Same Wi-Fi order as the slides (slide 35 macros)
  WiFi.mode(ESPNOW_WIFI_MODE);
  WiFi.setChannel(ESPNOW_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  WiFi.STA.begin();
  while (!WiFi.STA.started()) {
    delay(100);
  }
  Serial.print("Receiver MAC: ");
  Serial.println(WiFi.macAddress());
  Serial.print("ESP-NOW channel: ");
  Serial.println(ESPNOW_WIFI_CHANNEL);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    while (true) delay(10);
  }
  esp_now_register_recv_cb(onRecv);

  esp_now_peer_info_t sp = {};
  memcpy(sp.peer_addr, senderMAC, 6);
  sp.channel = ESPNOW_WIFI_CHANNEL;
  sp.encrypt = false;
  sp.ifidx = ESPNOW_WIFI_IF;
  if (esp_now_add_peer(&sp) != ESP_OK) {
    Serial.println("Failed to add sender peer. Check senderMAC.");
  }

  delay(1000);
  calibrateWhite();                          // place white card in front of the sensor
  Serial.println("Receiver ready. Score: 0");
}

void loop() {
  // Reset requested by the nav board
  if (resetRequested) {
    resetRequested = false;
    resetGame();
    sendScore();
    sendStats();
    return;
  }

  // Nav button: run the autonomous maze once, then return to manual control.
  if (autoRequested) {
    autoRequested = false;
    currentCmd = CMD_STOP;
    Serial.println(imuOk ? "Auto run: IMU ok" : "Auto run: IMU missing, run will do nothing");   // debug
    runAutonomous();
    currentCmd = CMD_STOP;
    return;
  }

  unsigned long now = millis();

  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'c') calibrateWhite();
    if (c == 'z') resetGame();
  }

  // Stop if no input from nav board
  if (now - lastRx > TIMEOUT_MS) currentCmd = CMD_STOP;

  if (now - lastDistRead >= DIST_READ_MS) {
    lastDistRead = now;
    updateDistances();
  }

  updateTerrainTimers();
  checkTerrain();
  readRfid();

  if (now - lastPrint >= PRINT_MS) {
    lastPrint = now;
    printStatus();
  }

  checkExitCode();
  sendScore();
  sendStats();
  applyCommand(currentCmd);
  delay(10);
}
