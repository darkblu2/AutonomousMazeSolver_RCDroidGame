Contains the code used for testing individual peripherals and collecting telemetry from the RC Mouse Droid. This includes tests for the DC motors, IMU, RFID Reader and Ultrasonic sensors.

The c6python.ino file is uploaded to the ESP32-C6, which receives telemetry wirelessly from the droid via ESP-NOW. The collect.py script records the received data with timestamps and saves it to a text file for debugging and calibration.
