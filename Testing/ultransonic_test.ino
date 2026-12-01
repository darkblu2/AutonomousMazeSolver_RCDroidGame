#include <HCSR04.h>
// lib: https://github.com/d03n3rfr1tz3/HC-SR04
// ================= PIN CONFIGURATION =================

byte triggerPin = 21;
byte echoCount = 3;

// Left, Front, Right
byte echoPins[] = {18, 19, 20};

const char* sensorNames[] = {"LEFT", "FRONT", "RIGHT"};

// ================= SETUP =================

void setup() {
  Serial.begin(115200);

  HCSR04.begin(triggerPin, echoPins, echoCount);

  delay(1000);
  Serial.println("=== 3 ULTRASONIC SENSOR TEST ===");
}

// ================= MAIN LOOP =================

void loop() {
  double* distances = HCSR04.measureDistanceCm();

  for (int i = 0; i < echoCount; i++) {
    Serial.print(sensorNames[i]);
    Serial.print(": ");
    Serial.print(distances[i], 2);
    Serial.print(" cm");

    if (i < echoCount - 1) {
      Serial.print(" | ");
    }
  }

  Serial.println();
  delay(250);
}
