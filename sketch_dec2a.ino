#include <Wire.h>
#include <Adafruit_ICM20948.h>

Adafruit_ICM20948 imu;

void setup() {
  Serial.begin(115200);
  delay(1000);

  Wire.begin(23, 22);  // SDA = GPIO 23, SCL = GPIO 22 (ESP32-C6)

  if (!imu.begin_I2C(0x68, &Wire)) {
    Serial.println("ICM-20948 not found. Check wiring and AD0.");
    while (1) delay(100);
  }
  Serial.println("ICM-20948 found. Keep the car still for 2 seconds...");
  delay(2000);
  Serial.println("gyroZ (deg/s) - rotate the board by hand to see the sign");
}

void loop() {
  sensors_event_t accel, gyro, temp;
  imu.getEvent(&accel, &gyro, &temp);

  // gyro.gyro.z is in rad/s, so convert to deg/s
  float gyroZdeg = gyro.gyro.z * 180.0 / PI;
  Serial.printf("gyroZ: %.2f deg/s\n", gyroZdeg);

  delay(100);
}