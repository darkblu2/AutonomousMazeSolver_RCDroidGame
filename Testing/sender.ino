#include <WiFi.h>
#include <esp_now.h>
#include <Wire.h>
#include <string.h>
#include "driver/gpio.h"
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <Adafruit_MPR121.h>

// Soft AP
const char *AP_SSID = "ESP32-Nav";
const char *AP_PASS = "12345678";
WiFiServer server(80);

// Receiver MAC (motor board) from the motor board's Serial Monitor
uint8_t receiverMAC[] = {0x1C, 0xDB, 0xD4, 0x9C, 0x2D, 0x9C};

// Packet tags from the motor board
const uint8_t DIST_PACKET_TAG = 0xA0;
const uint8_t COLOR_PACKET_TAG = 0xC0;
const uint8_t SCORE_PACKET_TAG = 0xB0;
const uint8_t SIDE_PACKET_TAG = 0xE0;        // left/right distances and blocked flags
const uint8_t CODE_OK_TAG = 0xD0;            // sent to the motor board when the code is correct
const uint16_t STOP_DIST_MM = 40;            // no forward at or below this distance
const unsigned long DIST_MAX_AGE_MS = 1000;  // older reading counts as missing
const unsigned long STATUS_MS = 1000;        // status line once per second

// ---- Display: software SPI, RES not wired ----
// cs = 4, dc = 5, mosi = 6 (SDA label), sclk = 7 (SCL label), rst = -1
Adafruit_ST7789 tft(4, 5, 6, 7, -1);

// ---- Keypad: MPR121 on I2C ----
#define KEYPAD_SDA 8
#define KEYPAD_SCL 9
#define KEYPAD_ADDR 0x5A
Adafruit_MPR121 keypad = Adafruit_MPR121();
// Pads 0-8 = digits, 9 = unused, 10 = Enter, 11 = Clear
const char KEYS[] = "012345678 #*";
bool keypadOK = false;
uint8_t stableCount[12] = {0};   // consecutive reads each pad has been touched
uint16_t reported = 0;           // pads already reported as pressed

// ---- Buzzer and potentiometer ----
#define BUZZER_PIN 2             // piezo: one leg to GPIO 2, other to GND
#define POT_PIN 1                // pot middle leg; outer legs to 3V3 and GND
bool winMode = false;            // true after a correct code, until Clear
int lastFreq = 0;

// ---- Game score (sent from the motor board) ----
volatile int16_t gameScore = 0;
volatile bool scoreChanged = false;

// ---- Passcode ----
const char PASSCODE[] = "4180";
char entered[5] = "";
int count = 0;
String resultMsg = "";
uint16_t resultColor = ST77XX_WHITE;

enum Cmd : uint8_t { CMD_STOP, CMD_FWD, CMD_BACK, CMD_LEFT, CMD_RIGHT };

struct NavInput {
  uint8_t pin;
  uint8_t cmd;
};
NavInput navInputs[] = {
  {13, CMD_FWD},    // UP
  {11, CMD_BACK},   // DOWN
  {12, CMD_LEFT},   // LEFT
  {10, CMD_RIGHT},  // RIGHT
};
const int NUM_INPUTS = 4;

volatile uint8_t activeCmd = CMD_STOP;
volatile uint16_t frontDistMM = 0;
volatile unsigned long frontDistTime = 0;   // 0 = no reading yet
volatile uint16_t leftDistMM = 0;
volatile uint16_t rightDistMM = 0;
volatile uint8_t blockFlags = 0;            // bit 0 = front, bit 1 = left, bit 2 = right
uint8_t lastPrinted = 255;
uint8_t lastColorSeen = 255;
unsigned long lastStatusPrint = 0;

// One ISR for all four directions: only records the button state
void IRAM_ATTR navISR(void *arg) {
  NavInput *n = (NavInput *)arg;
  if (gpio_get_level((gpio_num_t)n->pin) == 0) {
    activeCmd = n->cmd;
  } else if (activeCmd == n->cmd) {
    activeCmd = CMD_STOP;
  }
}

// Prints at most one failure message per second so it doesn't bury other output
void onSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
  static unsigned long lastFailPrint = 0;
  if (status != ESP_NOW_SEND_SUCCESS && millis() - lastFailPrint > 1000) {
    lastFailPrint = millis();
    Serial.println("Send failed (receiver not answering)");
  }
}

const char *colorName(uint8_t code) {
  switch (code) {
    case 1: return "RED";
    case 2: return "GREEN";
    case 3: return "BLUE";
    case 4: return "UNCLEAR";
    default: return "TOO DARK";
  }
}

// Receives distance, color, side distances and score reports from the motor board
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len == 3 && data[0] == DIST_PACKET_TAG) {
    frontDistMM = data[1] | (data[2] << 8);
    frontDistTime = millis();
  } else if (len == 2 && data[0] == COLOR_PACKET_TAG) {
    if (data[1] != lastColorSeen) {          // print only when the color changes
      lastColorSeen = data[1];
      Serial.print("[color] ");
      Serial.println(colorName(data[1]));
    }
  } else if (len == 6 && data[0] == SIDE_PACKET_TAG) {
    leftDistMM = data[1] | (data[2] << 8);
    rightDistMM = data[3] | (data[4] << 8);
    blockFlags = data[5];
  } else if (len == 3 && data[0] == SCORE_PACKET_TAG) {
    int16_t s = (int16_t)(data[1] | (data[2] << 8));
    if (s != gameScore) {                    // ignore repeats of the same score
      gameScore = s;
      scoreChanged = true;                   // drawn from loop(), not from this callback
    }
  }
}

// Empty string = forward is allowed. Otherwise returns the error text.
String forwardBlockReason() {
  if (frontDistTime == 0 || millis() - frontDistTime > DIST_MAX_AGE_MS) {
    return "Error: no distance reading from motor board. Forward blocked.";
  }
  if (frontDistMM <= STOP_DIST_MM) {
    return "Error: too close to maze. Forward blocked.";
  }
  return "";
}

// Status line once per second, same information as the motor board's status line
void printStatus() {
  if (frontDistTime == 0) {
    Serial.println("Waiting for motor board...");
    return;
  }
  uint8_t flags = blockFlags;
  Serial.print("Front: ");
  Serial.print(frontDistMM);
  Serial.print((flags & 1) ? " BLOCKED" : " ok");
  Serial.print("  Left: ");
  Serial.print(leftDistMM);
  Serial.print((flags & 2) ? " BLOCKED" : " ok");
  Serial.print("  Right: ");
  Serial.print(rightDistMM);
  Serial.print((flags & 4) ? " BLOCKED" : " ok");
  Serial.print("  |  Score: ");
  Serial.print((int)gameScore);
  Serial.print("  |  Color: ");
  Serial.println(lastColorSeen == 255 ? "none" : colorName(lastColorSeen));
}

void sendStopBurst() {
  uint8_t stop = CMD_STOP;
  for (int i = 0; i < 5; i++) {
    esp_now_send(receiverMAC, &stop, 1);
    delay(50);
  }
}

// Run a command for a set time. Stops early if the nav switch is pressed
// or if forward is blocked. Returns true if it ran the full time.
bool runTimed(uint8_t cmd, unsigned long ms) {
  unsigned long end = millis() + ms;
  while (millis() < end) {
    if (activeCmd != CMD_STOP) {
      sendStopBurst();
      return false;
    }
    if (cmd == CMD_FWD && forwardBlockReason().length() > 0) {
      sendStopBurst();
      return false;
    }
    esp_now_send(receiverMAC, &cmd, 1);
    delay(50);
  }
  sendStopBurst();
  return true;
}

// isError = true shows the message in red
void sendPage(WiFiClient &client, const String &message, bool isError) {
  client.println("HTTP/1.1 200 OK");
  client.println("Content-type:text/html");
  client.println("Connection: close");
  client.println();
  client.println("<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'>");
  client.println("<title>Robot Control</title></head>");
  client.println("<body style='font-family:sans-serif;text-align:center;margin-top:10vh'>");
  client.println("<h1>Robot Control</h1>");
  client.println("<p>Type a command: F, B, L, R (forward, back, left, right), or S (stop), then seconds.</p>");
  client.println("<p>Examples: F2, L2, B1</p>");
  client.println("<form action='/go' method='get'>");
  client.println("<input name='cmd' placeholder='F2' autocomplete='off' style='font-size:1.5em;width:8em;text-align:center'>");
  client.println("<button style='font-size:1.5em'>Go</button>");
  client.println("</form>");
  if (message.length() > 0) {
    if (isError) {
      client.print("<p style='color:red;font-weight:bold'>");
    } else {
      client.print("<p>");
    }
    client.print(message);
    client.println("</p>");
  }
  client.println("</body></html>");
}

void handleClient() {
  WiFiClient client = server.available();
  if (!client) return;

  // Read the request line, then skip headers until the blank line
  String requestLine = "";
  unsigned long start = millis();
  while (client.connected() && millis() - start < 1000) {
    if (client.available()) {
      String line = client.readStringUntil('\n');
      line.trim();
      if (requestLine.length() == 0) {
        requestLine = line;               // e.g. "GET /go?cmd=F2 HTTP/1.1"
      } else if (line.length() == 0) {
        break;
      }
    }
  }

  // Path is between the first and second space
  String path = "/";
  int first = requestLine.indexOf(' ');
  int second = requestLine.indexOf(' ', first + 1);
  if (first >= 0 && second > first) {
    path = requestLine.substring(first + 1, second);
  }

  String message = "";
  bool isError = false;

  if (path.startsWith("/go?cmd=")) {
    String text = path.substring(8);      // e.g. "F2"
    text.toUpperCase();
    char letter = text.length() > 0 ? text.charAt(0) : 0;
    int secs = text.length() > 1 ? text.substring(1).toInt() : 1;
    if (secs <= 0) secs = 1;
    if (secs > 10) secs = 10;             // safety limit

    uint8_t cmd = CMD_STOP;
    bool valid = true;
    switch (letter) {
      case 'F': cmd = CMD_FWD;   break;
      case 'B': cmd = CMD_BACK;  break;
      case 'L': cmd = CMD_LEFT;  break;
      case 'R': cmd = CMD_RIGHT; break;
      case 'S': cmd = CMD_STOP;  secs = 0; break;
      default:  valid = false;   break;
    }

    if (!valid) {
      message = "Unknown command. Use F, B, L, R, or S.";
      isError = true;
    } else if (activeCmd != CMD_STOP) {
      message = "Nav switch is in use. Web command ignored.";
      isError = true;
    } else if (cmd == CMD_FWD && forwardBlockReason().length() > 0) {
      message = forwardBlockReason();
      isError = true;
    } else {
      Serial.print("Timed command: ");
      Serial.print(letter);
      Serial.print(" for ");
      Serial.print(secs);
      Serial.println(" s");
      bool full = runTimed(cmd, secs * 1000UL);
      if (full) {
        message = "Ran " + String(letter) + " for " + String(secs) + " s.";
      } else if (activeCmd != CMD_STOP) {
        message = "Stopped early: nav switch took over.";
        isError = true;
      } else {
        message = forwardBlockReason();   // stopped because forward got blocked
        isError = true;
      }
    }
  }

  sendPage(client, message, isError);
  client.stop();
}

// ---- Display ----
// Title is drawn once. Digits, result line and score are redrawn after that.
void drawTitle() {
  tft.fillScreen(ST77XX_BLACK);
  tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
  tft.setTextSize(2);
  tft.setCursor(20, 30);
  tft.print("Enter code");
}

void drawDigits() {
  // Background color is set, so each slot repaints itself without a full-screen clear
  tft.setTextSize(4);
  tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
  for (int i = 0; i < 4; i++) {
    tft.setCursor(30 + i * 45, 90);
    tft.print(i < count ? entered[i] : '_');
  }
}

void drawMessage() {
  tft.fillRect(0, 155, 240, 45, ST77XX_BLACK);   // clear old text, lengths differ
  if (resultMsg.length() > 0) {
    tft.setTextSize(2);
    tft.setTextColor(resultColor, ST77XX_BLACK);
    tft.setCursor(20, 170);
    tft.print(resultMsg);
  }
}

// Score line at the bottom of the screen
void drawScore() {
  tft.fillRect(0, 205, 240, 35, ST77XX_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK);
  tft.setCursor(20, 212);
  tft.print("Score: ");
  tft.print((int)gameScore);
}

// ---- Buzzer ----
// After a correct code, the buzzer sounds and the pot sets its pitch.
// Clear (pad 11) stops it.
void updateWinTone() {
  if (!winMode) return;
  int freq = map(analogRead(POT_PIN), 0, 4095, 262, 1047);   // about C4 to C6
  if (abs(freq - lastFreq) > 5) {        // retune only when the pot moves
    tone(BUZZER_PIN, freq);
    lastFreq = freq;
  }
}

void stopWinTone() {
  winMode = false;
  lastFreq = 0;
  noTone(BUZZER_PIN);
}

// Tells the motor board the code was correct. Sent a few times in case one is lost.
void sendCodeOk() {
  uint8_t tagOk = CODE_OK_TAG;
  for (int i = 0; i < 3; i++) {
    esp_now_send(receiverMAC, &tagOk, 1);
    delay(30);
  }
}

// ---- Keypad logic ----
void handleKey(char k) {
  if (k == '*') {                         // pad 11: clear, also stops the buzzer
    count = 0;
    entered[0] = '\0';
    resultMsg = "";
    stopWinTone();
    Serial.println("Cleared");
  }
  else if (k == '#') {                    // pad 10: Enter
    if (count == 4) {
      bool ok = strcmp(entered, PASSCODE) == 0;
      resultMsg = ok ? "You can escape" : "Error";
      resultColor = ok ? ST77XX_GREEN : ST77XX_RED;
      Serial.println(ok ? "Result: correct" : "Result: wrong");
      if (ok) {
        winMode = true;
        lastFreq = 0;                     // forces the tone to start on the next loop
        sendCodeOk();
      }
    }
  }
  else if (k >= '0' && k <= '9') {        // digits 0-8
    if (count < 4) {
      entered[count++] = k;
      entered[count] = '\0';
      resultMsg = "";
      Serial.print("Code so far: ");
      Serial.println(entered);
    }
  }
  drawDigits();
  drawMessage();
}

// Reports a pad only after it has been touched for 5 reads in a row (about 100 ms).
void checkKeypad() {
  if (!keypadOK) return;
  uint16_t touch = keypad.touched();

  for (uint8_t i = 0; i < 12; i++) {
    if (i == 9) continue;                 // pad 9 is unused
    bool down = touch & (1 << i);

    if (down) {
      if (stableCount[i] < 5) stableCount[i]++;
      if (stableCount[i] == 5 && !(reported & (1 << i))) {
        reported |= (1 << i);
        handleKey(KEYS[i]);
      }
    } else {
      stableCount[i] = 0;
      reported &= ~(1 << i);
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);

  for (int i = 0; i < NUM_INPUTS; i++) {
    pinMode(navInputs[i].pin, INPUT_PULLUP);
    attachInterruptArg(navInputs[i].pin, navISR, &navInputs[i], CHANGE);
  }

  // Pot reads 0 to 3.1 V on GPIO 1
  analogSetAttenuation(ADC_11db);

  // I2C for the keypad on GPIO 8 (SDA) and GPIO 9 (SCL)
  Wire.begin(KEYPAD_SDA, KEYPAD_SCL);
  Wire.setClock(100000);
  Wire.setTimeOut(20);

  // Touch threshold 30, release threshold 15, automatic calibration
  keypadOK = keypad.begin(KEYPAD_ADDR, &Wire, 30, 15, true);
  if (keypadOK) {
    delay(500);                           // let baselines settle
    Serial.println("Keypad found. Touch a key.");
  } else {
    Serial.println("MPR121 not found. Keypad disabled, robot still runs.");
  }

  // Display init. The library can't confirm the screen is attached,
  // so this message means init ran without error.
  tft.init(240, 240);
  drawTitle();
  drawDigits();
  drawMessage();
  drawScore();
  Serial.println("ulcd found");
  Serial.println("Enter code");

  WiFi.mode(WIFI_AP_STA);
  WiFi.STA.begin();
  delay(200);
  Serial.print("Sender MAC: ");
  Serial.println(WiFi.macAddress());      // copy this into senderMAC on the receiver

  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("AP IP address: ");
  Serial.println(WiFi.softAPIP());
  server.begin();

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    while (true) delay(10);
  }
  esp_now_register_send_cb(onSent);
  esp_now_register_recv_cb(onRecv);

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, receiverMAC, 6);
  peer.channel = 0;
  peer.encrypt = false;
  if (esp_now_add_peer(&peer) != ESP_OK) {
    Serial.println("Failed to add peer. Check the MAC address.");
    while (true) delay(10);
  }
  Serial.println("Sender ready");
}

void loop() {
  handleClient();
  checkKeypad();
  updateWinTone();

  if (scoreChanged) {
    scoreChanged = false;
    drawScore();
    Serial.print("Score: ");
    Serial.println((int)gameScore);
  }

  if (millis() - lastStatusPrint >= STATUS_MS) {
    lastStatusPrint = millis();
    printStatus();
  }

  // Nav switch state is sent every loop, so it always takes priority
  uint8_t cmd = activeCmd;
  esp_now_send(receiverMAC, &cmd, 1);

  if (cmd != lastPrinted) {
    Serial.print("Command: ");
    Serial.println(cmd);
    lastPrinted = cmd;
  }
  delay(20);
}