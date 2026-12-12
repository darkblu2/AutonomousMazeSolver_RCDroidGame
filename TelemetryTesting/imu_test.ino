// ICM-20948 IMU Testing
// Used to test angular velocity readings, gyroscope bias calibration
// and angular displacement estimation before integration with the droid.

// Library Reference:
// https://github.com/adafruit/Adafruit_ICM20X
#include <Wire.h>
#include <Adafruit_ICM20948.h>

Adafruit_ICM20948 imu;

// =====================================================
// VARIABLES
// =====================================================

// Selected rotation axis
char axis = 'z';

// Raw and corrected angular displacement (degrees)
float rawAngle = 0.0;
float correctedAngle = 0.0;

// Raw and corrected angular velocity (deg/s)
float rawVelocity = 0.0;
float correctedVelocity = 0.0;

// Stationary gyroscope bias for each axis (deg/s)
float biasX = 0.0;
float biasY = 0.0;
float biasZ = 0.0;

// Timing variables
unsigned long previousTime = 0;
unsigned long previousPrintTime = 0;

// Number of samples used for calibration
const int CALIBRATION_SAMPLES = 400;

// =====================================================
// GYROSCOPE BIAS CALIBRATION
// =====================================================

void calibrateGyro() {

  Serial.println();
  Serial.println("========== CALIBRATION ==========");
  Serial.println("Keep the IMU completely stationary.");

  delay(2000);

  float sumX = 0.0;
  float sumY = 0.0;
  float sumZ = 0.0;

  for (int i = 0; i < CALIBRATION_SAMPLES; i++) {

    sensors_event_t accel, gyro, temp;

    imu.getEvent(&accel, &gyro, &temp);

    // Convert angular velocity from rad/s to deg/s
    sumX += gyro.gyro.x * 180.0 / PI;
    sumY += gyro.gyro.y * 180.0 / PI;
    sumZ += gyro.gyro.z * 180.0 / PI;

    delay(10);
  }

  // Average stationary angular velocity
  biasX = sumX / CALIBRATION_SAMPLES;
  biasY = sumY / CALIBRATION_SAMPLES;
  biasZ = sumZ / CALIBRATION_SAMPLES;

  Serial.println("Calibration complete.");

  Serial.printf("X-axis bias: %+.4f deg/s\n", biasX);
  Serial.printf("Y-axis bias: %+.4f deg/s\n", biasY);
  Serial.printf("Z-axis bias: %+.4f deg/s\n", biasZ);

  Serial.println("=================================");

  // Reset accumulated rotation after calibration
  rawAngle = 0.0;
  correctedAngle = 0.0;

  previousTime = micros();
}

// =====================================================
// SERIAL MONITOR MENU
// =====================================================

void printMenu() {

  Serial.println();
  Serial.println("====== ICM-20948 ROTATION TEST ======");
  Serial.println("x : X-axis rotation (YZ plane)");
  Serial.println("y : Y-axis rotation (XZ plane)");
  Serial.println("z : Z-axis rotation (XY plane)");
  Serial.println("r : Reset both rotation angles");
  Serial.println("c : Recalibrate gyroscope bias");
  Serial.println("h : Display menu");
  Serial.println("=====================================");
  Serial.println();
}

// =====================================================
// SETUP
// =====================================================

void setup() {

  Serial.begin(115200);
  delay(1000);

  // Existing ESP32-C6 pin configuration
  Wire.begin(23, 22);  // SDA = 23, SCL = 22

  // Original Adafruit library initialization
  if (!imu.begin_I2C(0x68, &Wire)) {

    Serial.println("ICM-20948 not found. Check wiring and AD0.");

    while (1) {
      delay(100);
    }
  }

  Serial.println("ICM-20948 found.");

  // Measure stationary gyroscope bias
  calibrateGyro();

  printMenu();

  Serial.println("Default: Z-axis rotation (XY plane)");

  previousTime = micros();
}

// =====================================================
// MAIN LOOP
// =====================================================

void loop() {

  // ========== SERIAL COMMANDS ==========

  if (Serial.available()) {

    char command = Serial.read();

    if (command == 'x' || command == 'y' || command == 'z') {

      axis = command;

      rawAngle = 0.0;
      correctedAngle = 0.0;

      Serial.printf("\nSelected axis: %c\n", axis);
      Serial.println("Both angles reset to 0 degrees.");

      previousTime = micros();
    }

    else if (command == 'r') {

      rawAngle = 0.0;
      correctedAngle = 0.0;

      Serial.println("\nBoth angles reset to 0 degrees.");

      previousTime = micros();
    }

    else if (command == 'c') {

      calibrateGyro();
    }

    else if (command == 'h') {

      printMenu();
    }
  }

  // ========== READ IMU ==========

  sensors_event_t accel, gyro, temp;

  imu.getEvent(&accel, &gyro, &temp);

  // Original library readings converted to deg/s
  float gyroXdeg = gyro.gyro.x * 180.0 / PI;
  float gyroYdeg = gyro.gyro.y * 180.0 / PI;
  float gyroZdeg = gyro.gyro.z * 180.0 / PI;

  // ========== SELECT AXIS AND APPLY CORRECTION ==========

  float selectedBias = 0.0;

  if (axis == 'x') {

    rawVelocity = gyroXdeg;
    selectedBias = biasX;
  }

  else if (axis == 'y') {

    rawVelocity = gyroYdeg;
    selectedBias = biasY;
  }

  else {

    rawVelocity = gyroZdeg;
    selectedBias = biasZ;
  }

  // Remove stationary angular velocity offset
  correctedVelocity = rawVelocity - selectedBias;

  // ========== CALCULATE ELAPSED TIME ==========

  unsigned long currentTime = micros();

  // Time difference in seconds
  float dt = (currentTime - previousTime) / 1000000.0;

  previousTime = currentTime;

  // ========== CALCULATE ROTATION ANGLES ==========

  // Rotation without correction
  rawAngle += rawVelocity * dt;

  // Rotation with angular velocity bias correction
  correctedAngle += correctedVelocity * dt;

  // ========== DISPLAY MEASUREMENTS ==========

  if (millis() - previousPrintTime >= 250) {

    previousPrintTime = millis();

    Serial.println("----------------------------------------");

    Serial.printf("Selected Axis        : %c\n", axis);

    Serial.printf("Raw Velocity         : %+8.3f deg/s\n",
                  rawVelocity);

    Serial.printf("Velocity Bias        : %+8.3f deg/s\n",
                  selectedBias);

    Serial.printf("Corrected Velocity   : %+8.3f deg/s\n",
                  correctedVelocity);

    Serial.printf("Raw Rotation         : %+8.2f deg\n",
                  rawAngle);

    Serial.printf("Corrected Rotation   : %+8.2f deg\n",
                  correctedAngle);

    Serial.printf("Angle Correction     : %+8.2f deg\n",
                  correctedAngle - rawAngle);
  }

  delay(10);
}
