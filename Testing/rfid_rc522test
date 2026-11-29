
/*
 * --------------------------------------------------------------------------------------------------------------------
 * Example sketch/program showing how to read data from a PICC to serial.
 * --------------------------------------------------------------------------------------------------------------------
 * This is a MFRC522 library example; for further details and other examples see: https://github.com/miguelbalboa/rfid
 *
 * Example sketch/program showing how to read data from a PICC (that is: a RFID Tag or Card) using a MFRC522 based RFID
 * Reader on the Arduino SPI interface.
 *
 * @license Released into the public domain.
 */

#include <Arduino.h>
#include <SPI.h>
#include <MFRC522.h>

// ESP32-C6 pin assignments (modified from Arduino Uno example)
#define RST_PIN   14
#define SS_PIN    10

#define SCK_PIN   12
#define MOSI_PIN  11
#define MISO_PIN  13

MFRC522 mfrc522(SS_PIN, RST_PIN);  // Create MFRC522 instance

void setup() {
    Serial.begin(115200);          // Initialize serial communications with the PC

    // ESP32-C6: Avoid waiting indefinitely for the USB serial monitor.
    delay(2000);

    Serial.println("=== RC522 RFID TEST ===");

    // ESP32-C6: Explicitly set the SPI pins.
    SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, SS_PIN);

    mfrc522.PCD_Init();            // Init MFRC522

    delay(4);                      // Optional delay. Some board do need more time after init to be ready, see Readme

    mfrc522.PCD_DumpVersionToSerial(); // Show details of PCD - MFRC522 Card Reader details

    Serial.println(F("Scan PICC to see UID, SAK, type, and data blocks..."));
}

void loop() {
    // Reset the loop if no new card present on the sensor/reader. This saves the entire process when idle.
    if ( ! mfrc522.PICC_IsNewCardPresent()) {
        return;
    }

    // Select one of the cards
    if ( ! mfrc522.PICC_ReadCardSerial()) {
        return;
    }

    // Dump debug info about the card; PICC_HaltA() is automatically called
    mfrc522.PICC_DumpToSerial(&(mfrc522.uid));
}
