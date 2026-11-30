// RECEIVER: ESP32-S3 motor board (TB6512FNG) + 3x VL53L0X + APDS-9960 color + RC522 RFID + ESP-NOW from nav board
// Sensors: 0 = front, 1 = left, 2 = right
// Libraries: Adafruit VL53L0X, SparkFun APDS9960, MFRC522
// Serial Monitor: "c" = recalibrate color with a white card (pauses motors ~5 s)
//                 "z" = reset score, gems and exit
#include <WiFi.h>
#include <esp_now.h>
#include <Wire.h>
#include <SPI.h>
#include <string.h>
#include <Adafruit_VL53L0X.h>
#include <SparkFun_APDS9960.h>
#include <MFRC522.h>

// ---- Motor pins (TB6612FNG) ----
const int AIN1 = 4, AIN2 = 5, PWMA = 6;    // left motor
const int BIN1 = 15, BIN2 = 16, PWMB = 17; // right motor
const int STBY = 7;

// ---- I2C pins (shared by all sensors) ----
const int SDA_PIN = 8, SCL_PIN = 9;

// ---- VL53L0X XSHUT pins and addresses ----
const int NUM_TOF = 3;
const int XSHUT_PINS[NUM_TOF] = {41, 42, 40};        // front, left, right
const uint8_t TOF_ADDR[NUM_TOF] = {0x30, 0x31, 0x32};
const int SENSOR_FRONT = 0, SENSOR_LEFT = 1, SENSOR_RIGHT = 2;
Adafruit_VL53L0X tof[NUM_TOF];

// ---- RC522 RFID pins ----
#define RST_PIN   14
#define SS_PIN    10
#define SCK_PIN   12
#define MOSI_PIN  11
#define MISO_PIN  13
MFRC522 mfrc522(SS_PIN, RST_PIN);  // Create MFRC522 instance
bool rfidOk = false;

// ---- Nav board (sender) MAC ----
uint8_t senderMAC[] = {0x94, 0xA9, 0x90, 0xDB, 0xC5, 0x80};

// ---- Settings ----
const int SPEED = 120;
const int RIGHT_SPEED = 130;
const unsigned long TIMEOUT_MS = 300;      // stop if no command for this long
const unsigned long DIST_READ_MS = 50;
const unsigned long PRINT_MS = 1000;       // status line once per second
const unsigned long RFID_STATUS_MS = 2000; // "waiting for card" line every 2 seconds
const uint8_t DIST_PACKET_TAG = 0xA0;
const uint8_t COLOR_PACKET_TAG = 0xC0;
const uint8_t SCORE_PACKET_TAG = 0xB0;
const uint8_t SIDE_PACKET_TAG = 0xE0;      // left/right distances and blocked flags
const uint8_t CODE_OK_TAG = 0xD0;          // sent by the nav board when the code is correct

// Limits (mm). A blocked side clears only after the distance grows past its resume value.
const uint16_t FRONT_STOP_MM = 40;
const uint16_t FRONT_RESUME_MM = 55;
const uint16_t LEFT_STOP_MM = 65;
const uint16_t LEFT_RESUME_MM = 75;     // stop + 10
const uint16_t RIGHT_STOP_MM = 20;
const uint16_t RIGHT_RESUME_MM = 30;    // stop + 10

// ---- Game scoring ----
const int16_t GEM_POINTS = 100;            // each unique gem card, before the exit
const int16_t EXIT_POINTS = 500;           // all gems first, then exit, then correct code
const int16_t BUMP_PENALTY = -20;          // each time a side goes from clear to blocked
const unsigned long SCORE_SEND_MS = 300;   // resend score this often even if unchanged

// UID of the exit card (D6 B6 16 3E)
const uint8_t EXIT_UID_SIZE = 4;
const uint8_t EXIT_UID[10] = {0xD6, 0xB6, 0x16, 0x3E, 0, 0, 0, 0, 0, 0};

// ---- Gems and exit ----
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
int16_t score = 0;
int16_t lastScoreSent = 0;
unsigned long lastScoreSend = 0;

enum Cmd : uint8_t { CMD_STOP, CMD_FWD, CMD_BACK, CMD_LEFT, CMD_RIGHT };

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

// ---- Motor control ----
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

void applyCommand(uint8_t cmd) {
  if (cmd == CMD_FWD && frontBlocked) cmd = CMD_STOP;    // wall ahead
  if (cmd == CMD_LEFT && leftBlocked) cmd = CMD_STOP;    // wall on the left
  if (cmd == CMD_RIGHT && rightBlocked) cmd = CMD_STOP;  // wall on the right
  switch (cmd) {
    case CMD_FWD:   drive( SPEED,  RIGHT_SPEED); break;
    case CMD_BACK:  drive(-SPEED, -RIGHT_SPEED); break;
    case CMD_LEFT:  drive(-SPEED,  SPEED); break;   // pivot left
    case CMD_RIGHT: drive( SPEED, -SPEED); break;   // pivot right
    default:        drive(0, 0);           break;
  }
}

// ---- Game scoring ----
void addScore(int16_t points, const char *reason) {
  score += points;
  Serial.print(reason);
  Serial.print("  Score: ");
  Serial.println(score);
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
      addScore(GEM_POINTS, "New gem +100");
      return;
    }
  }

  Serial.println("Unknown card. No points.");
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
  }
}

void resetGame() {
  score = 0;
  for (int i = 0; i < GEM_COUNT; i++) gemCollected[i] = false;
  exitReached = false;
  exitEligible = false;
  exitAwarded = false;
  codeReceived = false;
  Serial.println("Game reset. Score: 0");
}

// Sends the score to the nav board when it changes, and repeats it so a lost packet is corrected
void sendScore() {
  unsigned long now = millis();
  if (score == lastScoreSent && now - lastScoreSend < SCORE_SEND_MS) return;
  lastScoreSent = score;
  lastScoreSend = now;
  uint16_t u = (uint16_t)score;
  uint8_t pkt[3] = {SCORE_PACKET_TAG, (uint8_t)(u & 0xFF), (uint8_t)(u >> 8)};
  esp_now_send(senderMAC, pkt, 3);
}

// ---- Distance sensors ----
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

  // Wall penalty: -20 each time a side goes from clear to blocked, whichever way the robot is moving
  if (!wasFront && frontBlocked) addScore(BUMP_PENALTY, "Wall hit front -20");
  if (!wasLeft  && leftBlocked)  addScore(BUMP_PENALTY, "Wall hit left -20");
  if (!wasRight && rightBlocked) addScore(BUMP_PENALTY, "Wall hit right -20");

  reportDistance(sensDist[SENSOR_FRONT]);   // nav board uses the front reading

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

// ---- RFID (RC522) ----
bool initRfid() {
  Serial.println("=== RC522 RFID TEST ===");

  SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, SS_PIN);

  mfrc522.PCD_Init();            // Init MFRC522
  delay(4);                      // Some boards need more time after init to be ready

  mfrc522.PCD_DumpVersionToSerial();   // Show details of PCD - MFRC522 Card Reader details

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

  // No card present: nothing to read yet
  if (!mfrc522.PICC_IsNewCardPresent()) return;

  // Select one of the cards
  if (!mfrc522.PICC_ReadCardSerial()) return;

  Serial.print("RFID card UID:");
  for (byte i = 0; i < mfrc522.uid.size; i++) {
    Serial.print(mfrc522.uid.uidByte[i] < 0x10 ? " 0" : " ");
    Serial.print(mfrc522.uid.uidByte[i], HEX);
  }
  Serial.println();

  onCardRead(mfrc522.uid.uidByte, mfrc522.uid.size);   // gem or exit scoring

  mfrc522.PICC_HaltA();         // stop talking to this card so it isn't read again right away
  mfrc522.PCD_StopCrypto1();
}

// ---- Color ----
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

// ---- Status line (once per second) ----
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

// ---- ESP-NOW receive ----
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len == 1 && data[0] == CODE_OK_TAG) {
    codeReceived = true;                    // handled in loop()
    return;
  }
  if (len == 1 && data[0] <= CMD_RIGHT) {
    currentCmd = data[0];
    lastRx = millis();
  }
}

void setup() {
  Serial.begin(115200);
  delay(2000);                              // give the USB serial monitor time to connect

  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);                 // TB6612FNG must be enabled
  ledcAttach(PWMA, 20000, 8);
  ledcAttach(PWMB, 20000, 8);
  drive(0, 0);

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

  WiFi.mode(WIFI_STA);
  WiFi.STA.begin();
  delay(200);
  Serial.print("Receiver MAC: ");
  Serial.println(WiFi.macAddress());

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    while (true) delay(10);
  }
  esp_now_register_recv_cb(onRecv);

  esp_now_peer_info_t sp = {};
  memcpy(sp.peer_addr, senderMAC, 6);
  sp.channel = 0;
  sp.encrypt = false;
  if (esp_now_add_peer(&sp) != ESP_OK) {
    Serial.println("Failed to add sender peer. Check senderMAC.");
  }

  delay(1000);
  calibrateWhite();                          // place white card in front of the sensor
  Serial.println("Receiver ready. Score: 0");
}

void loop() {
  unsigned long now = millis();

  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'c') calibrateWhite();
    if (c == 'z') resetGame();
  }

  // Stop if the nav board has gone quiet
  if (now - lastRx > TIMEOUT_MS) currentCmd = CMD_STOP;

  if (now - lastDistRead >= DIST_READ_MS) {
    lastDistRead = now;
    updateDistances();
  }

  readRfid();   // check for a card on every loop pass

  if (now - lastPrint >= PRINT_MS) {
    lastPrint = now;
    printStatus();
  }

  checkExitCode();
  sendScore();
  applyCommand(currentCmd);
  delay(10);
}