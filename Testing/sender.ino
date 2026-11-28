// SENDER: ESP32-S3 nav switch (interrupts) + ESP-NOW to motor board + Soft AP web page
#include <WiFi.h>
#include <esp_now.h>
#include "driver/gpio.h"

// ---- Soft AP ----
const char *AP_SSID = "ESP32-Nav";
const char *AP_PASS = "12345678";   // at least 8 characters
WiFiServer server(80);

// ---- Receiver MAC (motor board) from the motor board's Serial Monitor ----
uint8_t receiverMAC[] = {0x1C, 0xDB, 0xD4, 0x9C, 0x2D, 0x9C};

// ---- Packet tags from the motor board ----
const uint8_t DIST_PACKET_TAG = 0xA0;
const uint8_t COLOR_PACKET_TAG = 0xC0;
const uint16_t STOP_DIST_MM = 40;            // no forward at or below this distance
const unsigned long DIST_MAX_AGE_MS = 1000;  // older reading counts as missing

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
uint8_t lastPrinted = 255;
uint8_t lastColorSeen = 255;

// One ISR for all four directions: only records the button state
void IRAM_ATTR navISR(void *arg) {
  NavInput *n = (NavInput *)arg;
  if (gpio_get_level((gpio_num_t)n->pin) == 0) {
    activeCmd = n->cmd;
  } else if (activeCmd == n->cmd) {
    activeCmd = CMD_STOP;
  }
}

void onSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
  if (status != ESP_NOW_SEND_SUCCESS) Serial.println("Send failed");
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

// Receives distance and color reports from the motor board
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

void setup() {
  Serial.begin(115200);
  delay(500);

  for (int i = 0; i < NUM_INPUTS; i++) {
    pinMode(navInputs[i].pin, INPUT_PULLUP);
    attachInterruptArg(navInputs[i].pin, navISR, &navInputs[i], CHANGE);
  }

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

  // Nav switch state is sent every loop, so it always takes priority
  uint8_t cmd = activeCmd;
  esp_now_send(receiverMAC, &cmd, 1);

  if (cmd != lastPrinted) {
    Serial.print("Command: ");
    Serial.println(cmd);
    lastPrinted = cmd;
  }
  delay(50);
}