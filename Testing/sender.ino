#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Wire.h>
#include <string.h>
#include "driver/gpio.h"
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <Adafruit_MPR121.h>

// Time in milliseconds as uint32_t (wraps after about 49 days, same as before)
static inline uint32_t nowMs() {
  return (uint32_t)millis();
}

// Soft AP
const char *AP_SSID = "ESP32-Nav";
const char *AP_PASS = "12345678";
WiFiServer server(80);

// Station + Soft AP
#define ESPNOW_WIFI_MODE WIFI_AP_STA
#define ESPNOW_WIFI_CHANNEL 1

// Motor board MAC 
const uint8_t receiverMAC[6] = {0x1C, 0xDB, 0xD4, 0x9C, 0x2D, 0x9C};

// Packet tags from the motor board
const uint8_t DIST_PACKET_TAG = 0xA0;
const uint8_t COLOR_PACKET_TAG = 0xC0;
const uint8_t SCORE_PACKET_TAG = 0xB0;
const uint8_t STATS_PACKET_TAG = 0xB1;       // bumps, gems and exit state
const uint8_t SIDE_PACKET_TAG = 0xE0;        // left/right distances and blocked flags
const uint8_t CODE_OK_TAG = 0xD0;            // sent to the motor board when the code is correct
const uint8_t GEM_PACKET_TAG = 0xB2;         // a gem was collected: gem index and total
const uint8_t AUTO_START_TAG = 0xF0;         // sent to the motor board on a short press
const uint8_t RESET_GAME_TAG = 0xF1;         // sent to the motor board on a long press

const uint8_t AUTO_BUTTON_PIN = 6;
bool autoBtnLast = HIGH;                     
uint32_t autoBtnChangeMs = 0;
uint32_t buttonPressStart = 0;
const uint32_t RESET_HOLD_MS = 2000;

const uint16_t STOP_DIST_MM = 40;            
const uint32_t DIST_MAX_AGE_MS = 1000;  
const uint32_t STATUS_MS = 1000;        

// Display
Adafruit_ST7789 tft(35, 42, 41, 40, 36);

// Keypad
#define KEYPAD_SDA 8
#define KEYPAD_SCL 9
#define KEYPAD_ADDR 0x5A
Adafruit_MPR121 keypad = Adafruit_MPR121();
const char KEYS[] = "012345678 #*";
bool keypadOK = false;
uint8_t stableCount[12] = {0};   
uint16_t reported = 0;         

#define BUZZER_PIN 1
#define POT_PIN 2
// Feedback is updated from loop() and timed web commands.
uint32_t feedbackReset = 0; // incremented on a game reset
uint32_t feedbackMute = 0;  // incremented when Clear is pressed

// Game state from the motor board
volatile int16_t gameScore = 0;
volatile int16_t highScore = 0;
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
uint32_t gameStart = 0;        // 0 = not started yet
bool gameDone = false;              // true after a correct code
uint32_t gameDoneMs = 0;       // elapsed time when frozen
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
volatile uint32_t frontDistTime = 0;   // 0 = no reading yet
volatile uint16_t leftDistMM = 0;
volatile uint16_t rightDistMM = 0;
volatile uint8_t blockFlags = 0;            // bit 0 = front, bit 1 = left, bit 2 = right
volatile uint8_t lastColorSeen = 255;
uint8_t lastPrinted = 255;
uint32_t lastStatusPrint = 0;

uint32_t elapsedMs() {
  if (gameStart == 0) return 0;
  if (gameDone) return gameDoneMs;
  return nowMs() - gameStart;
}

void updateGameTimer() {
  if (gameStart == 0 && activeCmd != CMD_STOP) gameStart = nowMs();
}

// Redraws when time changes
void drawTimer() {
  uint32_t secs = elapsedMs() / 1000;
  if (secs == lastTimerSecs) return;
  lastTimerSecs = secs;

  char buf[12];
  snprintf(buf, sizeof(buf), "Time %02u:%02u", (unsigned int)(secs / 60), (unsigned int)(secs % 60));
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
  static uint32_t lastFailPrint = 0;
  if (status != ESP_NOW_SEND_SUCCESS && nowMs() - lastFailPrint > 1000) {
    lastFailPrint = nowMs();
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
    frontDistTime = nowMs();
  } else if (len == 2 && data[0] == COLOR_PACKET_TAG) {
    lastColorSeen = data[1];         // main loop prints changes
  } else if (len == 6 && data[0] == SIDE_PACKET_TAG) {
    leftDistMM = data[1] | (data[2] << 8);
    rightDistMM = data[3] | (data[4] << 8);
    blockFlags = data[5];
  } else if (len == 5 && data[0] == SCORE_PACKET_TAG) {
    int16_t s = (int16_t)(data[1] | (data[2] << 8));
    int16_t h = (int16_t)(data[3] | (data[4] << 8));
    if (s != gameScore || h != highScore) {   
      gameScore = s;
      highScore = h;
      scoreChanged = true;                  
    }
  } else if (len == 5 && data[0] == STATS_PACKET_TAG) {
    bumpCount = data[1] | (data[2] << 8);
    gemsFound = data[3];
    exitState = data[4];
  } else if (len == 3 && data[0] == GEM_PACKET_TAG) {
    uint8_t idx = data[1];
    uint8_t total = data[2];
    if (idx < 4 && total > revealedCount) {  
      revealed[idx] = PASSCODE[idx];         
      revealedCount = total;
      gemsFound = total;
      Serial.print("Code so far: ");
      Serial.println(revealed);
    }
  }
}

String forwardBlockReason() {
  if (frontDistTime == 0 || nowMs() - frontDistTime > DIST_MAX_AGE_MS) {
    return "Error: no distance reading from motor board. Forward blocked.";
  }
  if (frontDistMM <= STOP_DIST_MM) {
    return "Error: too close to maze. Forward blocked.";
  }
  return "";
}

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

void updateFeedback();
void feedbackDelay(uint32_t ms) {
  uint32_t start = nowMs();
  while (nowMs() - start < ms) {
    updateFeedback();
    uint32_t elapsed = nowMs() - start;
    if (elapsed >= ms) break;
    delay(min(10UL, ms - elapsed));
  }
}

void sendStopBurst() {
  uint8_t stop = CMD_STOP;
  for (int i = 0; i < 5; i++) {
    esp_now_send(receiverMAC, &stop, 1);
    feedbackDelay(50);
  }
}

// Run a command for a set time. Stops early if the nav switch is pressed
// or if forward is blocked. Returns true if it ran the full time.
bool runTimed(uint8_t cmd, uint32_t ms) {
  uint32_t end = nowMs() + ms;
  while (nowMs() < end) {
    if (activeCmd != CMD_STOP) {
      sendStopBurst();
      return false;
    }
    if (cmd == CMD_FWD && forwardBlockReason().length() > 0) {
      sendStopBurst();
      return false;
    }
    esp_now_send(receiverMAC, &cmd, 1);
    feedbackDelay(50);
  }
  sendStopBurst();
  return true;
}

// JSON with the game stats and current floor colour, polled by the web page
String statsJson() {
  String s = "{\"score\":";
  s += (int)gameScore;
  s += ",\"highScore\":";
  s += (int)highScore;
  s += ",\"bumps\":";
  s += (int)bumpCount;
  s += ",\"gems\":";
  s += (int)gemsFound;
  s += ",\"exit\":";
  s += (int)exitState;
  s += ",\"color\":";
  s += (int)lastColorSeen;               // 1 = red, 3 = blue, 255 = none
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
  client.println("      '<p>High Score: <b>' + d.highScore + '</b></p>' +");
  client.println("      '<p>Wall bumps: <b>' + d.bumps + '</b></p>' +");
  client.println("      '<p>RFID gems collected: <b>' + d.gems + ' / 4</b></p>' +");
  client.println("      '<p>Code: <b>' + d.code + '</b></p>' +");
  client.println("      '<p>Exit: <b>' + exitNames[d.exit] + '</b></p>';");
  client.println("    document.body.style.background = d.color==1 ? '#ff6b6b' : (d.color==3 ? '#6bb8ff' : '');");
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
  uint32_t start = nowMs();
  while (client.connected() && nowMs() - start < 1000) {
    updateFeedback();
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
      if (gameStart == 0) gameStart = nowMs();
      bool full = runTimed(cmd, (uint32_t)(secs * 1000));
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

// Current score and high score at the bottom of the screen
void drawScore() {
  tft.fillRect(0, 205, 240, 35, ST77XX_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK);
  tft.setCursor(20, 205);
  tft.print("Score: ");
  tft.print((int)gameScore);

  tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
  tft.setCursor(20, 223);
  tft.print("High Score: ");
  tft.print((int)highScore);
}

// ---------- Buzzer and RGB feedback ----------
// Existing GPIO 1 buzzer and GPIO 2 pot. Requires Arduino ESP32 core 3.x.
// Assumes a passive piezo or a suitable speaker driver, not an active buzzer.
// Each step has a fixed pitch and length. The pot controls PWM duty only.
struct SoundStep {
  uint16_t hz;
  uint16_t ms;
};

const SoundStep START_SOUND[] = {{523,70},{0,30},{784,110}};
const SoundStep GEM_SOUND[] = {{880,75},{0,25},{1320,90}};
const SoundStep BUMP_SOUND[] = {{330,100}};
const SoundStep EXIT_SOUND[] = {{660,120},{0,40},{990,180}};
const SoundStep WIN_SOUND[] = {{523,100},{659,100},{784,120},{1047,320}};

// Onboard RGB LED: GPIO 38 matches the Droid S3 board.
// Use 48 instead if the Sender is an older DevKitC-1 v1.0.
const uint8_t FEEDBACK_RGB_PIN = 38;

void setFeedbackRGB(uint8_t r, uint8_t g, uint8_t b) {
  static uint32_t last = 0xFFFFFFFF;
  uint32_t rgb = ((uint32_t)r << 16) | ((uint32_t)g << 8) | b;
  if (rgb != last) {
    rgbLedWrite(FEEDBACK_RGB_PIN, r, g, b);
    last = rgb;
  }
}

// Priority: win > exit > gem > bump > game start.
// Initialize PWM and RGB once in setup().
bool audioOK = false;
void setupFeedback() {
  analogReadResolution(12);
  pinMode(POT_PIN, INPUT);
  audioOK = ledcAttach(BUZZER_PIN, 1000, 10);
  Serial.print("Buzzer PWM initialized: ");
  Serial.println(audioOK);
  Serial.print("Pot ADC: ");
  Serial.println(analogRead(POT_PIN));
  if (audioOK) ledcWrite(BUZZER_PIN, 0);
  setFeedbackRGB(0, 0, 0);
}

// Run one update at a time; static variables retain the current note and events.
void updateFeedback() {
  static uint32_t lastUpdate = 0;
  uint32_t now = nowMs();
  if (now - lastUpdate < 10) return;
  lastUpdate = now;

  static const SoundStep *sound = nullptr;
  static size_t length = 0, step = 0;
  static uint8_t priority = 0;
  static uint32_t stepStart = 0, bumpFlashStart = 0, winFlashStart = 0;
  static bool bumpFlash = false, winFlash = false;
  static uint32_t seenReset = feedbackReset, seenMute = feedbackMute;
  static uint8_t oldGems = 0, oldExit = 0;
  static bool oldWin = false;
  static bool oldStarted = false;
  static uint16_t oldBumps = 0;
  static int filteredPot = analogRead(POT_PIN);
  static uint16_t lastHz = 0;
  static uint32_t lastDuty = 0;

  auto play = [&](const SoundStep *notes, size_t n, uint8_t p, uint32_t now) {
    if (sound && p < priority) return;
    sound = notes;
    length = n;
    step = 0;
    stepStart = now;
    priority = p;
  };

  uint8_t gems = gemsFound, exit = exitState, color = lastColorSeen;
  uint16_t bumps = bumpCount;
  bool won = gameDone || exit == 3;
  bool started = gameStart != 0;
  bool playingGame = started && !won;

  if (feedbackReset != seenReset) {
    seenReset = feedbackReset;
    sound = nullptr;
    priority = 0;
    bumpFlash = false;
    winFlash = false;
    oldGems = gems;
    oldBumps = bumps;
    oldExit = exit;
    oldWin = won;
  }
  if (feedbackMute != seenMute) {
    seenMute = feedbackMute;
    sound = nullptr;
    priority = 0;
    lastDuty = 0xFFFFFFFF; // force PWM update after immediate mute
  }

  // Events are checked from the existing ESP-NOW game data, not packet repeats.
  // RGB flashes are independent of sound priority so a bump is still visible.
  if (playingGame && bumps > oldBumps) {
    bumpFlash = true;
    bumpFlashStart = now;
  }
  if (won && !oldWin) {
    winFlash = true;
    winFlashStart = now;
    bumpFlash = false;
    play(WIN_SOUND, sizeof(WIN_SOUND)/sizeof(WIN_SOUND[0]), 6, now);
  } else if (!won && (exit == 1 || exit == 2) && oldExit == 0) {
    play(EXIT_SOUND, sizeof(EXIT_SOUND)/sizeof(EXIT_SOUND[0]), 5, now);
  } else if (!won && gems > oldGems) {
    play(GEM_SOUND, sizeof(GEM_SOUND)/sizeof(GEM_SOUND[0]), 4, now);
  } else if (playingGame && bumps > oldBumps) {
    play(BUMP_SOUND, sizeof(BUMP_SOUND)/sizeof(BUMP_SOUND[0]), 3, now);
  }

  // Game start: plays once when the timer begins (nav switch or web command)
  if (started && !oldStarted && !won) {
    play(START_SOUND, sizeof(START_SOUND)/sizeof(START_SOUND[0]), 2, now);
  }
  oldStarted = started;

  oldGems = gems;
  oldExit = exit;
  oldWin = won;
  oldBumps = bumps;

  // Advance the sound without delay() between notes.
  while (sound && now - stepStart >= sound[step].ms) {
    stepStart += sound[step].ms;
    if (++step >= length) {
      sound = nullptr;
      priority = 0;
    }
  }
  uint16_t hz = sound ? sound[step].hz : 0;

  // Read the pot during every note, including the win and exit melodies.
  // 0% = no PWM; 100% = 50% duty. Frequency is independent of the pot.
  filteredPot = (3 * filteredPot + analogRead(POT_PIN)) / 4;
  uint32_t duty = (uint32_t)map(constrain(filteredPot, 0, 4095), 0, 4095, 0, 512);
  if (filteredPot < 24 || hz == 0) duty = 0;
  if (audioOK) {
    if (hz != 0 && hz != lastHz) {
      ledcWrite(BUZZER_PIN, 0);
      ledcChangeFrequency(BUZZER_PIN, hz, 10);
      ledcWrite(BUZZER_PIN, duty);
    } else if (duty != lastDuty) {
      ledcWrite(BUZZER_PIN, duty);
    }
  }
  lastHz = hz;
  lastDuty = duty;

  // Simple RGB feedback: win > wall bump > terrain > normal play.
  // Terrain colors remain on while the latest color reading reports that tile.
  if (bumpFlash && now - bumpFlashStart >= 400) bumpFlash = false;
  if (winFlash && now - winFlashStart >= 3200) winFlash = false;

  if (won) {
    if (winFlash) {
      bool on = ((now - winFlashStart) / 200) % 2 == 0;
      setFeedbackRGB(0, on ? 40 : 0, 0); // flash green on win
    } else setFeedbackRGB(0, 0, 0);      // finished
  } else if (gameStart == 0) {
    setFeedbackRGB(0, 0, 0);              // idle or reset
  } else if (bumpFlash) {
    setFeedbackRGB(40, 0, 0);            // wall bump: red
  } else if (color == 1) {
    setFeedbackRGB(40, 12, 0);           // burning: orange
  } else if (color == 3) {
    setFeedbackRGB(0, 0, 40);            // icy: blue
  } else {
    setFeedbackRGB(0, 25, 0);            // normal play: green
  }
}

// Retain the existing Clear/reset call sites. No continuous win tone anymore.
void stopWinTone() {
  ++feedbackMute;
  if (audioOK) ledcWrite(BUZZER_PIN, 0);
}

// Tells the motor board the code was correct, plus the elapsed seconds. Sent a few times in case one is lost.
void sendCodeOk(uint16_t secs) {
  uint8_t pkt[3] = {CODE_OK_TAG, (uint8_t)(secs & 0xFF), (uint8_t)(secs >> 8)};
  for (int i = 0; i < 3; i++) {
    esp_now_send(receiverMAC, pkt, 3);
    feedbackDelay(30);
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
        // Win feedback starts only when the droid confirms exitState == 3.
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

// Reset the nav board's game state
void resetLocalGame() {
  activeCmd = CMD_STOP;
  gameScore = 0;
  bumpCount = 0;
  gemsFound = 0;
  exitState = 0;
  lastColorSeen = 255;

  // Clear entered and revealed codes
  count = 0;
  entered[0] = '\0';
  revealedCount = 0;
  strcpy(revealed, "____");

  resultMsg = "";
  resultColor = ST77XX_WHITE;

  // Reset the game timer
  gameStart = 0;
  gameDone = false;
  gameDoneMs = 0;
  lastTimerSecs = 0xFFFFFFFF;

  // Stop feedback and clear its event history
  ++feedbackReset;
  stopWinTone();
  setFeedbackRGB(0, 0, 0);

  // Redraw the screen
  drawTitle();
  drawDigits();
  drawMessage();
  drawTimer();
  drawScore();

  Serial.println("Local game reset");
  Serial.print("High score retained: ");
  Serial.println(highScore);
}

// Short press: start autonomous. Long press: reset game (button wired to GND)
void checkAutoButton() {
  bool level = digitalRead(AUTO_BUTTON_PIN);
  uint32_t now = nowMs();

  // Debounce the button before accepting a change
  static bool lastRaw = HIGH;
  if (level != lastRaw) {
    lastRaw = level;
    autoBtnChangeMs = now;
  }
  if (now - autoBtnChangeMs < 50) return;
  if (level == autoBtnLast) return;
  autoBtnLast = level;

  if (level == LOW) {
    buttonPressStart = now;
  } else {
    uint32_t duration = now - buttonPressStart;
    if (duration >= RESET_HOLD_MS) {
      // Long press: reset game on both boards
      activeCmd = CMD_STOP;
      uint8_t tag = RESET_GAME_TAG;
      // Repeat the existing reset packet in case one transmission is lost.
      for (int i = 0; i < 3; i++) {
        esp_now_send(receiverMAC, &tag, 1);
        delay(30);
      }
      resetLocalGame();
      Serial.println("Game reset packets sent (receiver reset not confirmed)");
    } else {
      // Short press: start autonomous
      uint8_t tag = AUTO_START_TAG;
      esp_now_send(receiverMAC, &tag, 1);
      Serial.println("Autonomous start sent");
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

  pinMode(AUTO_BUTTON_PIN, INPUT_PULLUP);

  // Pot reads 0 to 3.1 V on GPIO 2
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

  setupFeedback();
}

void loop() {
  handleClient();
  checkKeypad();
  checkAutoButton();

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

  if (nowMs() - lastStatusPrint >= STATUS_MS) {
    lastStatusPrint = nowMs();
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
  feedbackDelay(20);
}