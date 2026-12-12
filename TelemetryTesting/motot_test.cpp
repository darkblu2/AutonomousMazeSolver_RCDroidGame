// DC Motor and Motor Driver Testing
// Used to test motor direction, speed and PWM control
// during the initial calibration of the droid.

// Library Reference:
// SparkFun TB6612FNG Arduino Library:
// https://github.com/sparkfun/SparkFun_TB6612FNG_Arduino_Library
#include <Arduino.h>
#include <SparkFun_TB6612.h>

// Motor A (left)
#define AIN1 4
#define AIN2 5
#define PWMA 6

// Motor B (right)
#define BIN1 15
#define BIN2 16
#define PWMB 17

#define STBY 7

// Change to -1 if a motor spins backward
const int offsetA = 1;
const int offsetB = -1;

Motor motorA(AIN1, AIN2, PWMA, offsetA, STBY);
Motor motorB(BIN1, BIN2, PWMB, offsetB, STBY);

int motorSpeed = 180;
const unsigned long TEST_TIME = 700;

unsigned long startTime = 0;
bool motorsRunning = false;

// Stop both motors
void stopMotors() {
  motorA.brake();
  motorB.brake();

  motorsRunning = false;
  Serial.println("Motors stopped");
}

// Test motors for a limited time
// direction: -1 = reverse, 0 = stop, 1 = forward
void runMotors(int leftDir, int rightDir) {
  if (leftDir == 0) {
    motorA.brake();
  } else {
    motorA.drive(leftDir * motorSpeed);
  }

  if (rightDir == 0) {
    motorB.brake();
  } else {
    motorB.drive(rightDir * motorSpeed);
  }

  startTime = millis();
  motorsRunning = true;
}

void setup() {
  Serial.begin(115200);
  delay(1500);

  stopMotors();
  motorA.standby();

  Serial.println("\nDG01D Dual Motor Test");
  Serial.println("-------------------------");
  Serial.println("a = Motor A forward");
  Serial.println("z = Motor A reverse");
  Serial.println("d = Motor B forward");
  Serial.println("c = Motor B reverse");
  Serial.println("f = Both forward");
  Serial.println("b = Both backward");
  Serial.println("l = Turn left");
  Serial.println("r = Turn right");
  Serial.println("s = Stop");
  Serial.println("x = Standby");
  Serial.println("1-9 = Set PWM speed");
}

void loop() {
  // Automatically stop after test duration
  if (motorsRunning &&
      millis() - startTime >= TEST_TIME) {
    stopMotors();
    motorA.standby();
  }

  if (!Serial.available()) {
    return;
  }

  char cmd = Serial.read();

  switch (cmd) {
    case 'a':
      Serial.println("Motor A forward");
      runMotors(1, 0);
      break;

    case 'z':
      Serial.println("Motor A reverse");
      runMotors(-1, 0);
      break;

    case 'd':
      Serial.println("Motor B forward");
      runMotors(0, 1);
      break;

    case 'c':
      Serial.println("Motor B reverse");
      runMotors(0, -1);
      break;

    case 'f':
      Serial.println("Both forward");
      runMotors(1, 1);
      break;

    case 'b':
      Serial.println("Both backward");
      runMotors(-1, -1);
      break;

    case 'l':
      Serial.println("Turn left");
      runMotors(-1, 1);
      break;

    case 'r':
      Serial.println("Turn right");
      runMotors(1, -1);
      break;

    case 's':
      stopMotors();
      break;

    case 'x':
      stopMotors();
      motorA.standby();
      Serial.println("Standby enabled");
      break;

    default:
      if (cmd >= '1' && cmd <= '9') {
        motorSpeed = (cmd - '0') * 28;
        Serial.printf("PWM: %d/255\n", motorSpeed);
      }
      break;
  }
}
