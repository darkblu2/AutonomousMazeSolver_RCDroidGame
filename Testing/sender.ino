#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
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

// Wi-Fi / ESP-NOW settings (slide 35 style)
// The nav board hosts the web access point and also sends ESP-NOW, so it runs both modes.
#define ESPNOW_WIFI_MODE WIFI_AP_STA
#define ESPNOW_WIFI_CHANNEL 1

// Motor board MAC (raw bytes used by esp_now_send and esp_now_add_peer)
const uint8_t receiverMAC[6] = {0x1C, 0xDB, 0xD4, 0x9C, 0x2D, 0x9C};

// Packet tags from the motor board
const uint8_t DIST_PACKET_TAG = 0xA0;
const uint8_t COLOR_PACKET_TAG = 0xC0;
const uint8_t SCORE_PACKET_TAG = 0xB0;
const uint8_t STATS_PACKET_TAG = 0xB1;       // bumps, gems and exit state
const uint8_t SIDE_PACKET_TAG = 0xE0;        // left/right distances and blocked flags
const uint8_t CODE_OK_TAG = 0xD0;            // sent to the motor board when the code is correct
const uint8_t GEM_PACKET_TAG = 0xB2;         // a gem was collected: gem index and total
const uint8_t AUTO_START_TAG = 0xF0;         // sent to the motor board on a button press (no payload)

// Pushbutton on GPIO 6: starts the autonomous run on the motor board (wired to GND)
const uint8_t AUTO_BUTTON_PIN = 6;
bool autoBtnLast = HIGH;                     // INPUT_PULLUP: HIGH = released
unsigned long autoBtnChangeMs = 0;

const uint16_t STOP_DIST_MM = 40;            // no forward at or below this distance
const unsigned long DIST_MAX_AGE_MS = 1000;  // older reading counts as missing
const unsigned long STATUS_MS = 1000;        // status line once per second

// Display
Adafruit_ST7789 tft(35, 42, 41, 40, 36);

// Keypad
#define KEYPAD_SDA 8
#define KEYPAD_SCL 9
#define KEYPAD_ADDR 0x5A
Adafruit_MPR121 keypad = Adafruit_MPR121();
// Pads 0-8 = digits, 9 = unused, 10 = Enter, 11 = Clear
const char KEYS[] = "012345678 #*";
bool keypadOK = false;
uint8_t stableCount[12] = {0};   // consecutive reads each pad has been touched
uint16_t reported = 0;           // pads already reported as pressed

#define BUZZER_PIN 2
#define POT_PIN 1
bool winMode = false;            // true after a correct code, until Clear
int lastFreq = 0;

// Game state from the motor board
volatile int16_t gameScore = 0;
volatile bool scoreChanged = false;
volatile uint16_t bumpCount = 0;
volatile uint8_t gemsFound = 0;
volatile uint8_t exitState = 0;

// Passcode
const char PASSCODE[] = "4180";
char entered[5] = "";
int count = 0;
String resultMsg = "";
uint16_t resultColor = ST77XX_WHITE;

// Game time
unsigned long gameStart = 0;        // 0 = not started yet
bool gameDone = false;              // true after a correct code
unsigned long gameDoneMs = 0;       // elapsed time when frozen
uint32_t lastTimerSecs = 0xFFFFFFFF;

// Gem codes revealed so far: one slot per gem (slot = gem index), "_" until found
char revealed[5] = "____";
uint8_t revealedCount = 0;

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
volatile uint8_t lastColorSeen = 255;
uint8_t lastPrinted = 255;
unsigned long lastStatusPrint = 0;

unsigned long elapsedMs() {
  if (gameStart == 0) return 0;
  if (gameDone) return gameDoneMs;
  return millis() - gameStart;
}

void updateGameTimer() {
  if (gameStart == 0 && activeCmd != CMD_STOP) gameStart = millis();
}

// Redraws when time changes
void drawTimer() {
  uint32_t secs = elapsedMs() / 1000;
  if (secs == lastTimerSecs) return;
  lastTimerSecs = secs;

  char buf[12];
  snprintf(buf, sizeof(buf), "Time %02lu:%02lu", (unsigned long)(secs / 60), (unsigned long)(secs % 60));
  tft.fillRect(0, 125, 240, 28, ST77XX_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
  tft.setCursor(20, 130);
  tft.print(buf);
}

// NAV switch ISR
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

// Receives distance, color, side distances, score, stats and gem events from the motor board
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len == 3 && data[0] == DIST_PACKET_TAG) {
    frontDistMM = data[1] | (data[2] << 8);
    frontDistTime = millis();
  } else if (len == 2 && data[0] == COLOR_PACKET_TAG) {
    lastColorSeen = data[1];         // main loop prints changes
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
  } else if (len == 5 && data[0] == STATS_PACKET_TAG) {
    bumpCount = data[1] | (data[2] << 8);
    gemsFound = data[3];
    exitState = data[4];
  } else if (len == 3 && data[0] == GEM_PACKET_TAG) {
    uint8_t idx = data[1];
    uint8_t total = data[2];
    if (idx < 4 && total > revealedCount) {  // total stops repeats from being counted twice
      revealed[idx] = PASSCODE[idx];         // put the digit in its gem's own slot
      revealedCount = total;
      Serial.print("Code so far: ");
      Serial.println(revealed);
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

// JSON with the game stats, polled by the web page
String statsJson() {
  String s = "{\"score\":";
  s += (int)gameScore;
  s += ",\"bumps\":";
  s += (int)bumpCount;
  s += ",\"gems\":";
  s += (int)gemsFound;
  s += ",\"exit\":";
  s += (int)exitState;
  s += ",\"code\":\"";
  s += revealed;
  s += "\"";
  s += "}";
  return s;
}

void sendJson(WiFiClient &client, const String &json) {
  client.println("HTTP/1.1 200 OK");
  client.println("Content-type:application/json");
  client.println("Connection: close");
  client.println();
  client.println(json);
}

// isError = true shows the message in red
void sendPage(WiFiClient &client, const String &message, bool isError) {
  client.println("HTTP/1.1 200 OK");
  client.println("Content-type:text/html");
  client.println("Connection: close");
  client.println();
  client.println("<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'>");
  client.println("<title>Robot Control</title></head>");
  client.println("<body style='font-family:sans-serif;text-align:center;margin-top:6vh'>");
  client.println("<h1>Robot Control</h1>");
  client.println("<p>Type a command: F, B, L, R (forward, back, left, right), or S (stop), then seconds.</p>");
  client.println("<p>Examples: F2, L2, B1, F.5</p>");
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
  client.println("<div id='stats' style='margin-top:24px;font-size:1.3em'>Loading stats...</div>");
  client.println("<script>");
  client.println("var exitNames=['Not reached','Reached, gems missing (no +500)','Reached, enter 4180 for +500','Exited successfully (+500)'];");
  client.println("function refreshStats(){");
  client.println("  fetch('/stats').then(function(r){return r.json();}).then(function(d){");
  client.println("    document.getElementById('stats').innerHTML =");
  client.println("      '<p>Score: <b>' + d.score + '</b></p>' +");
  client.println("      '<p>Wall bumps: <b>' + d.bumps + '</b></p>' +");
  client.println("      '<p>RFID gems collected: <b>' + d.gems + ' / 4</b></p>' +");
  client.println("      '<p>Code: <b>' + d.code + '</b></p>' +");
  client.println("      '<p>Exit: <b>' + exitNames[d.exit] + '</b></p>';");
  client.println("  }).catch(function(){ document.getElementById('stats').innerHTML = '<p>Robot not responding</p>'; });");
  client.println("}");
  client.println("refreshStats();");
  client.println("setInterval(refreshStats, 1000);");
  client.println("</script>");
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

  // Stats for the web page's live panel
  if (path == "/stats") {
    sendJson(client, statsJson());
    client.stop();
    return;
  }

  String message = "";
  bool isError = false;

  if (path.startsWith("/go?cmd=")) {
    String text = path.substring(8);      // e.g. "F2" or "F.2"
    text.toUpperCase();
    char letter = text.length() > 0 ? text.charAt(0) : 0;
    float secs = text.length() > 1 ? text.substring(1).toFloat() : 1.0;
    if (secs <= 0) secs = 1.0;
    if (secs > 10) secs = 10.0;           // safety limit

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
      Serial.print(secs, 1);
      Serial.println(" s");
      if (gameStart == 0) gameStart = millis();
      bool full = runTimed(cmd, (unsigned long)(secs * 1000));
      if (full) {
        message = "Ran " + String(letter) + " for " + String(secs, 1) + " s.";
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

// Display
void drawTitle() {
  tft.fillScreen(ST77XX_BLACK);
  tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
  tft.setTextSize(2);
  tft.setCursor(20, 30);
  tft.print("Enter code");
}

void drawDigits() {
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

// Score at the bottom of the screen
void drawScore() {
  tft.fillRect(0, 205, 240, 35, ST77XX_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK);
  tft.setCursor(20, 212);
  tft.print("Score: ");
  tft.print((int)gameScore);
}

// Buzzer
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

// Tells the motor board the code was correct, plus the elapsed seconds. Sent a few times in case one is lost.
void sendCodeOk(uint16_t secs) {
  uint8_t pkt[3] = {CODE_OK_TAG, (uint8_t)(secs & 0xFF), (uint8_t)(secs >> 8)};
  for (int i = 0; i < 3; i++) {
    esp_now_send(receiverMAC, pkt, 3);
    delay(30);
  }
}

// Keypad logic
void handleKey(char k) {
  if (k == '*') {                         // pad 11: clear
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
        lastFreq = 0;
        gameDoneMs = elapsedMs();
        gameDone = true;
        sendCodeOk((uint16_t)(gameDoneMs / 1000));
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

// Sends one start packet on a press (button wired to GND)
void checkAutoButton() {
  bool level = digitalRead(AUTO_BUTTON_PIN);
  if (level == autoBtnLast) return;
  if (millis() - autoBtnChangeMs < 50) return;     // debounce
  autoBtnChangeMs = millis();
  autoBtnLast = level;
  if (level == LOW) {
    uint8_t tag = AUTO_START_TAG;
    esp_now_send(receiverMAC, &tag, 1);
    Serial.println("Autonomous start sent");
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);

  for (int i = 0; i < NUM_INPUTS; i++) {
    pinMode(navInputs[i].pin, INPUT_PULLUP);
    attachInterruptArg(navInputs[i].pin, navISR, &navInputs[i], CHANGE);
  }

  pinMode(AUTO_BUTTON_PIN, INPUT_PULLUP);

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

  tft.init(240, 240);
  drawTitle();
  drawDigits();
  drawMessage();
  drawScore();
  Serial.println("Enter code");

  // Wi-Fi in the same order as the slides (slide 35 macros)
  WiFi.mode(ESPNOW_WIFI_MODE);
  WiFi.setChannel(ESPNOW_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  WiFi.STA.begin();
  while (!(WiFi.STA.started() || WiFi.AP.started())) {
    delay(100);
  }
  Serial.print("Sender MAC: ");
  Serial.println(WiFi.macAddress());

  // Access point on the same channel as ESP-NOW
  WiFi.softAP(AP_SSID, AP_PASS, ESPNOW_WIFI_CHANNEL);
  Serial.print("AP IP address: ");
  Serial.println(WiFi.softAPIP());
  Serial.print("ESP-NOW channel: ");
  Serial.println(ESPNOW_WIFI_CHANNEL);
  server.begin();

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    while (true) delay(10);
  }
  esp_now_register_send_cb(onSent);
  esp_now_register_recv_cb(onRecv);

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, receiverMAC, 6);
  peer.channel = ESPNOW_WIFI_CHANNEL;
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
  checkAutoButton();
  updateWinTone();

  if (scoreChanged) {
    scoreChanged = false;
    drawScore();
    Serial.print("Score: ");
    Serial.println((int)gameScore);
  }

  // Code slots reset when the motor board's game is reset
  if (gemsFound == 0) {
    revealedCount = 0;
    strcpy(revealed, "____");
  }

  updateGameTimer();

  drawTimer();

  if (millis() - lastStatusPrint >= STATUS_MS) {
    lastStatusPrint = millis();
    printStatus();
  }

  // Nav switch state is sent every loop
  uint8_t cmd = activeCmd;
  esp_now_send(receiverMAC, &cmd, 1);

  if (cmd != lastPrinted) {
    Serial.print("Command: ");
    Serial.println(cmd);
    lastPrinted = cmd;
  }
  delay(20);
}