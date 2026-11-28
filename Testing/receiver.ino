// RECEIVER: ESP32-S3 motor board (TB6612FNG) + 3x VL53L0X + APDS-9960 color + ESP-NOW from nav board
// Sensors: 0 = front, 1 = left, 2 = right
// Libraries: Adafruit VL53L0X, SparkFun APDS9960
// Serial Monitor: send "c" to recalibrate the color with a white card (pauses motors ~5 s)
#include <WiFi.h>
#include <esp_now.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include <SparkFun_APDS9960.h>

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

// ---- Nav board (sender) MAC ----
uint8_t senderMAC[] = {0x94, 0xA9, 0x90, 0xDB, 0xC5, 0x80};

// ---- Settings ----
const int SPEED = 120;
const int RIGHT_SPEED = 130;
const unsigned long TIMEOUT_MS = 300;      // stop if no command for this long
const unsigned long DIST_READ_MS = 50;
const unsigned long PRINT_MS = 1000;       // status line once per second
const uint8_t DIST_PACKET_TAG = 0xA0;
const uint8_t COLOR_PACKET_TAG = 0xC0;

// Same limits for every direction (mm). Blocked at or below STOP, cleared above RESUME.
const uint16_t STOP_DIST_MM = 40;
const uint16_t RESUME_DIST_MM = 55;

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

// ---- Distance sensors ----
bool updateBlock(bool blocked, uint16_t d) {
  if (!blocked && d <= STOP_DIST_MM) return true;
  if (blocked && d > RESUME_DIST_MM) return false;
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

  frontBlocked = updateBlock(frontBlocked, sensDist[SENSOR_FRONT]);
  leftBlocked  = updateBlock(leftBlocked,  sensDist[SENSOR_LEFT]);
  rightBlocked = updateBlock(rightBlocked, sensDist[SENSOR_RIGHT]);

  reportDistance(sensDist[SENSOR_FRONT]);   // nav board uses the front reading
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
  if (len == 1 && data[0] <= CMD_RIGHT) {
    currentCmd = data[0];
    lastRx = millis();
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);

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
  Serial.println("Receiver ready");
}

void loop() {
  unsigned long now = millis();

  if (Serial.available() && Serial.read() == 'c') {
    calibrateWhite();
  }

  // Stop if the nav board has gone quiet
  if (now - lastRx > TIMEOUT_MS) currentCmd = CMD_STOP;

  if (now - lastDistRead >= DIST_READ_MS) {
    lastDistRead = now;
    updateDistances();
  }

  if (now - lastPrint >= PRINT_MS) {
    lastPrint = now;
    printStatus();
  }

  applyCommand(currentCmd);
  delay(10);
}