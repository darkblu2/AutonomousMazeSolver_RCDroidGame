// ESP32-C6 Telemetry Receiver
// Receives ESP-NOW telemetry from the battery-powered droid during testing.
// Prints the received messages over Serial for collection using collect.py.

// API Reference:
// ESP-NOW: https://docs.espressif.com/projects/esp-idf/en/stable/esp32c6/api-reference/network/esp_now.html

// AI assistance using ChatGPT and Claude is described in README.md.
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <string.h>

const uint8_t CHANNEL = 1;   // must match TELEM_CHANNEL on the S3

// Called when a message arrives from the S3
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  char buf[251];
  int n = len < 250 ? len : 250;
  memcpy(buf, data, n);
  buf[n] = '\0';
  Serial.printf("[S3] %s\n", buf);
}

void setup() {
  Serial.begin(115200);
  delay(2000);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(CHANNEL, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    return;
  }
  esp_now_register_recv_cb(onRecv);
  Serial.println("C6 receiver ready. Waiting for S3 messages.");
}

void loop() {
}
