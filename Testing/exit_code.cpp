#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <MFRC522.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <Adafruit_MPR121.h>
#include <esp_random.h>
#include <cstring>

// ========== PIN CONFIGURATION ==========
// RFID uses hardware SPI.
constexpr int RFID_SS = 7, RFID_RST = 10;
constexpr int RFID_SCK = 21, RFID_MOSI = 19, RFID_MISO = 20;

// TFT uses software SPI to isolate it from RFID.
constexpr int TFT_CS = 3, TFT_DC = 2, TFT_MOSI = 1;
constexpr int TFT_SCK = 6, TFT_RST = 11;

// Capacitive keypad uses I2C.
constexpr int KEYPAD_SDA = 22, KEYPAD_SCL = 23;
constexpr uint8_t KEYPAD_ADDR = 0x5A;

// Audio and analog volume control.
constexpr int BUZZER_PIN = 18, POT_PIN = 0;

// Game configuration.
constexpr uint8_t GEM_BLOCK = 4;
constexpr uint8_t GEM_COUNT = 4;
constexpr char PROVISION_DIGITS[] = "4180";
constexpr char KEYS[] = "*7410852#963";

// Hardware objects.
MFRC522 rfid(RFID_SS, RFID_RST);
MFRC522::MIFARE_Key rfidKey;

Adafruit_ST7789 tft(
    TFT_CS, TFT_DC, TFT_MOSI, TFT_SCK, TFT_RST
);

Adafruit_MPR121 keypad;

bool rfidReady = false;
bool keypadReady = false;
bool audioReady = false;


// ========== GAME STATE ==========
// Digits are indexed by code position, not collection order.
char fragments[GEM_COUNT + 1] = "____";
char entered[GEM_COUNT + 1] = "";

uint8_t enteredLength = 0;
uint8_t gemMask = 0;

uint32_t sessionId = 0;
uint32_t failedAttempts = 0;

bool escaped = false;
bool displayDirty = true;

const char *message = "Scan four crystals";

enum class ScanMode {
    Collect,
    Provision,
    Inspect
};

ScanMode scanMode = ScanMode::Collect;
uint8_t provisionId = 0;


// Count the number of collected gems in the bitmask.
uint8_t collectedCount() {
    uint8_t count = 0;

    for (uint8_t i = 0; i < GEM_COUNT; ++i) {
        if (gemMask & (1u << i)) {
            ++count;
        }
    }

    return count;
}


// Clear the player's entered security code.
void clearEntry() {
    enteredLength = 0;
    entered[0] = '\0';
}


// Update both serial monitor and LCD status.
void setMessage(const char *text) {
    message = text;
    displayDirty = true;
    Serial.println(text);
}


// ========== NONBLOCKING AUDIO ==========
// Original space-adventure-inspired sound effects.
// Compatible with Arduino-ESP32 3.x LEDC API.

struct Note {
    uint16_t hz;
    uint16_t ms;
};

const Note KEY_SOUND[] = {
    {1200, 65}
};

const Note GEM_SOUND[] = {
    {740, 90},
    {0, 30},
    {1109, 100},
    {1480, 140}
};

const Note READY_SOUND[] = {
    {784, 110},
    {988, 110},
    {1319, 220}
};

const Note ERROR_SOUND[] = {
    {440, 150},
    {0, 70},
    {330, 150},
    {220, 300}
};

const Note WIN_SOUND[] = {
    {392, 150},
    {523, 150},
    {659, 150},
    {784, 280},
    {0, 60},
    {659, 140},
    {784, 140},
    {1047, 400}
};

const Note *melody = nullptr;

size_t melodyLength = 0;
size_t noteIndex = 0;

uint32_t noteStart = 0;
uint32_t lastVolumeRead = 0;

uint8_t volumeDuty = 0;


// Read potentiometer and adjust PWM duty cycle.
// Duty cycle is limited to approximately 50%.
void applyVolume() {
    if (!audioReady) {
        return;
    }

    int adc = analogRead(POT_PIN);

    volumeDuty = (adc < 40)
        ? 0
        : static_cast<uint8_t>(
            map(adc, 0, 4095, 0, 128)
        );

    if (melody && melody[noteIndex].hz) {
        ledcWrite(BUZZER_PIN, volumeDuty);
    }
}


void stopSound() {
    if (audioReady) {
        ledcWrite(BUZZER_PIN, 0);
    }

    melody = nullptr;
}


// Begin playing the current note.
void startNote() {
    noteStart = millis();

    if (!audioReady) {
        return;
    }

    ledcWrite(BUZZER_PIN, 0);

    if (melody[noteIndex].hz != 0) {
        ledcChangeFrequency(
            BUZZER_PIN,
            melody[noteIndex].hz,
            8
        );

        ledcWrite(BUZZER_PIN, volumeDuty);
    }
}


// Start a new melody without blocking the main loop.
template<size_t N>
void play(const Note (&notes)[N]) {
    if (!audioReady) {
        return;
    }

    stopSound();

    melody = notes;
    melodyLength = N;
    noteIndex = 0;

    startNote();
}


// Advance through notes using millis() instead of delay().
void updateAudio() {
    uint32_t now = millis();

    if (now - lastVolumeRead >= 30) {
        lastVolumeRead = now;
        applyVolume();
    }

    if (!melody ||
        now - noteStart < melody[noteIndex].ms) {
        return;
    }

    if (++noteIndex >= melodyLength) {
        stopSound();
    } else {
        startNote();
    }
}


// ========== ROUND MANAGEMENT ==========

void printStatus() {
    Serial.printf(
        "Round=%08lX | Gems=%u/4 | Code=%s | "
        "Attempts=%lu | %s\n",
        static_cast<unsigned long>(sessionId),
        static_cast<unsigned>(collectedCount()),
        fragments,
        static_cast<unsigned long>(failedAttempts),
        escaped ? "ESCAPED" : "LOCKED"
    );
}


// Generate a new game session.
// Tags collected in previous rounds become logically uncollected.
void newRound() {
    uint32_t old = sessionId;

    do {
        sessionId = esp_random();
    } while (sessionId == 0 || sessionId == old);

    gemMask = 0;

    memcpy(
        fragments,
        "____",
        sizeof(fragments)
    );

    clearEntry();

    failedAttempts = 0;
    escaped = false;

    scanMode = ScanMode::Collect;
    provisionId = 0;

    stopSound();

    setMessage("Scan four crystals");
    printStatus();
}


// ========== SECURITY CODE VALIDATION ==========

void handleKey(char key) {
    Serial.printf("Key: %c\n", key);

    if (escaped) {
        return;
    }

    if (scanMode != ScanMode::Collect) {
        Serial.println(
            "Finish or cancel RFID test mode first (c)."
        );
        return;
    }

    // Clear button.
    if (key == '*') {
        clearEntry();
        setMessage("Code cleared");
        play(KEY_SOUND);
    }

    // Enter button.
    else if (key == '#') {

        // Cannot escape without collecting every gem.
        if (collectedCount() != GEM_COUNT) {
            clearEntry();
            setMessage("Need all 4 crystals");
            play(ERROR_SOUND);
        }

        // Require exactly four digits.
        else if (enteredLength != GEM_COUNT) {
            setMessage("Enter all 4 digits");
            play(ERROR_SOUND);
        }

        // Compare entered code with RFID fragments.
        else if (strcmp(entered, fragments) == 0) {
            escaped = true;

            setMessage(
                "May the Force be with you"
            );

            Serial.println(
                "ACCESS GRANTED - MISSION COMPLETE"
            );

            play(WIN_SOUND);
            printStatus();
        }

        // Incorrect security code.
        else {
            ++failedAttempts;
            clearEntry();

            setMessage("Wrong code - try again");

            Serial.println("ACCESS DENIED");

            play(ERROR_SOUND);
            printStatus();
        }
    }

    // Number keys.
    else if (key >= '0' && key <= '9') {

        if (collectedCount() != GEM_COUNT) {
            setMessage("Collect crystals first");
            play(ERROR_SOUND);
        }

        else if (enteredLength < GEM_COUNT) {
            entered[enteredLength++] = key;
            entered[enteredLength] = '\0';

            setMessage("Press ENT to submit");
            play(KEY_SOUND);
        }

        else {
            setMessage("Code full - ENT or CLR");
        }
    }
}


// ========== CAPACITIVE KEYPAD ==========
// Require a stable touch followed by a release.
// This prevents held fingers from repeatedly entering digits.

uint16_t candidateTouch = 0;
uint16_t stableTouch = 0;

uint32_t touchChangedAt = 0;
uint32_t lastKeyPoll = 0;

bool keyArmed = true;


void updateKeypad() {
    uint32_t now = millis();

    if (!keypadReady ||
        now - lastKeyPoll < 15) {
        return;
    }

    lastKeyPoll = now;

    uint16_t raw = keypad.touched() & 0x0FFF;

    if (raw != candidateTouch) {
        candidateTouch = raw;
        touchChangedAt = now;
    }

    // Debounce for 30 milliseconds.
    if (candidateTouch == stableTouch ||
        now - touchChangedAt < 30) {
        return;
    }

    stableTouch = candidateTouch;

    // Rearm only after all electrodes are released.
    if (stableTouch == 0) {
        keyArmed = true;
        return;
    }

    if (!keyArmed) {
        return;
    }

    keyArmed = false;

    // Reject simultaneous touches.
    if (stableTouch & (stableTouch - 1)) {
        return;
    }

    for (uint8_t i = 0; i < 12; ++i) {
        if (stableTouch & (1u << i)) {
            handleKey(KEYS[i]);
            break;
        }
    }
}


// ========== RFID EEPROM FORMAT ==========
//
// MIFARE Classic 1K, block 4 (16 bytes).
//
// Bytes 0-3:  Game identifier "GEM1"
// Byte 4:     Gem ID (1-4)
// Byte 5:     ASCII security code digit
// Byte 6:     Code position (1-4)
// Byte 7:     Collected flag (0 or 1)
// Bytes 8-11: Game session ID
// Bytes 12-15: Reserved
//
// Never write to manufacturer block or sector trailers.


// Decode the stored session ID.
uint32_t tagSession(const byte *data) {
    uint32_t value = 0;

    for (uint8_t i = 0; i < 4; ++i) {
        value |= uint32_t(data[8 + i]) << (8 * i);
    }

    return value;
}


// Encode the session ID into EEPROM data.
void setTagSession(byte *data, uint32_t value) {
    for (uint8_t i = 0; i < 4; ++i) {
        data[8 + i] = byte(value >> (8 * i));
    }
}


// Validate the stored gem format.
bool validGem(const byte *data) {
    return memcmp(data, "GEM1", 4) == 0 &&
           data[4] >= 1 &&
           data[4] <= GEM_COUNT &&
           data[5] >= '0' &&
           data[5] <= '9' &&
           data[6] == data[4] &&
           data[7] <= 1;
}


// Initialize a new gem's EEPROM contents.
void makeGem(byte *data, uint8_t id) {
    memset(data, 0, 16);

    memcpy(data, "GEM1", 4);

    data[4] = id;
    data[5] = PROVISION_DIGITS[id - 1];
    data[6] = id;
}


// Print RFID errors in a readable format.
bool checkRFID(
    MFRC522::StatusCode status,
    const char *operation
) {
    if (status == MFRC522::STATUS_OK) {
        return true;
    }

    Serial.print(operation);
    Serial.print(": ");
    Serial.println(rfid.GetStatusCodeName(status));

    return false;
}


// Read 16 bytes from the gem's EEPROM block.
bool readBlock(byte *data) {
    byte buffer[18];

    // Library requires 16 data bytes + 2 CRC bytes.
    byte length = sizeof(buffer);

    if (!checkRFID(
        rfid.MIFARE_Read(
            GEM_BLOCK,
            buffer,
            &length
        ),
        "Read failed"
    )) {
        return false;
    }

    memcpy(data, buffer, 16);

    return true;
}


// Write EEPROM and read it again to verify the write.
bool writeVerified(byte *data) {
    if (!checkRFID(
        rfid.MIFARE_Write(
            GEM_BLOCK,
            data,
            16
        ),
        "Write failed"
    )) {
        return false;
    }

    byte verify[16];

    if (!readBlock(verify) ||
        memcmp(data, verify, 16) != 0) {

        Serial.println(
            "EEPROM read-back verification failed"
        );

        return false;
    }

    return true;
}


// Display all stored gem information.
void printGem(const byte *data) {
    Serial.printf(
        "Gem %u | Digit %c | Position %u | "
        "Stored flag %u | Tag round %08lX | "
        "This round: %s\n",
        unsigned(data[4]),
        char(data[5]),
        unsigned(data[6]),
        unsigned(data[7]),
        static_cast<unsigned long>(
            tagSession(data)
        ),
        (data[7] == 1 &&
         tagSession(data) == sessionId)
            ? "COLLECTED"
            : "NOT COLLECTED"
    );
}


// ========== RFID TAG PROCESSING ==========

void processTag() {
    auto type = rfid.PICC_GetType(rfid.uid.sak);

    // Only accept MIFARE Classic 1K tags.
    if (type != MFRC522::PICC_TYPE_MIFARE_1K) {
        setMessage("Need MIFARE 1K tag");
        return;
    }

    // Authenticate using the default sector key.
    if (!checkRFID(
        rfid.PCD_Authenticate(
            MFRC522::PICC_CMD_MF_AUTH_KEY_A,
            GEM_BLOCK,
            &rfidKey,
            &rfid.uid
        ),
        "Authentication failed"
    )) {
        setMessage("RFID auth failed");
        return;
    }

    byte data[16];


    // ----- PROVISIONING MODE -----
    // Program a tag with a gem ID and code fragment.
    if (scanMode == ScanMode::Provision) {
        makeGem(data, provisionId);

        if (!writeVerified(data)) {
            setMessage("Write failed - retry");
            return;
        }

        Serial.println("Provisioning VERIFIED");

        printGem(data);

        scanMode = ScanMode::Collect;
        provisionId = 0;

        setMessage("Gem programmed");
        play(GEM_SOUND);

        return;
    }


    // ----- READ EXISTING GEM -----

    if (!readBlock(data)) {
        setMessage("Read failed - retry");
        return;
    }

    if (!validGem(data)) {
        setMessage("Unprogrammed RFID tag");

        if (scanMode == ScanMode::Inspect) {
            scanMode = ScanMode::Collect;
        }

        return;
    }

    printGem(data);


    // ----- INSPECTION MODE -----
    // Read data without modifying EEPROM.
    if (scanMode == ScanMode::Inspect) {
        scanMode = ScanMode::Collect;

        setMessage("Tag read - no write");

        return;
    }


    // ----- COLLECTION MODE -----

    if (escaped) {
        Serial.println(
            "Round finished. Use n for a new round."
        );

        return;
    }

    uint8_t index = data[6] - 1;
    uint8_t bit = 1u << index;

    // Prevent duplicate collections.
    if (gemMask & bit) {
        setMessage("Gem already counted");
        return;
    }

    // Write the collected flag and current round ID.
    // If the tag was already written in this session,
    // recover its data without another EEPROM write.
    if (data[7] != 1 ||
        tagSession(data) != sessionId) {

        data[7] = 1;

        setTagSession(data, sessionId);

        if (!writeVerified(data)) {
            setMessage("Write failed - retry");
            return;
        }

        Serial.println("Collection write VERIFIED");
    }

    // Store the digit in its correct code position.
    fragments[index] = char(data[5]);

    // Mark this gem as collected in the bitmask.
    gemMask |= bit;

    if (collectedCount() == GEM_COUNT) {
        setMessage("Enter security code");
        play(READY_SOUND);
    } else {
        setMessage("Kyber crystal found!");
        play(GEM_SOUND);
    }

    printStatus();
}


// Poll RFID reader for newly presented tags.
void updateRFID() {
    if (!rfidReady ||
        !rfid.PICC_IsNewCardPresent() ||
        !rfid.PICC_ReadCardSerial()) {
        return;
    }

    Serial.print("UID:");

    for (byte i = 0; i < rfid.uid.size; ++i) {
        Serial.printf(
            " %02X",
            unsigned(rfid.uid.uidByte[i])
        );
    }

    Serial.println();

    processTag();

    // End authenticated communication.
    rfid.PICC_HaltA();
    rfid.PCD_StopCrypto1();
}


// ========== TFT LCD DISPLAY ==========

// RGB565 colors.
constexpr uint16_t BG = 0x0843;
constexpr uint16_t PANEL = 0x18E5;
constexpr uint16_t GOLD = 0xFEA0;
constexpr uint16_t MUTED = 0x9CF3;
constexpr uint16_t CYAN = 0x07FF;


// Draw horizontally centered text.
void centered(
    const char *text,
    int y,
    uint8_t size,
    uint16_t color
) {
    tft.setTextSize(size);
    tft.setTextColor(color);

    int x = (240 - int(strlen(text)) * 6 * size) / 2;

    tft.setCursor(x < 0 ? 0 : x, y);
    tft.print(text);
}


// Draw the permanent screen header.
void drawHeader() {
    tft.fillScreen(BG);

    tft.fillRect(0, 0, 240, 39, PANEL);

    centered(
        "IMPERIAL SECURITY",
        9, 2, GOLD
    );

    centered(
        "ESCAPE SHIP TERMINAL",
        28, 1, MUTED
    );

    tft.drawFastHLine(0, 40, 240, GOLD);
}


// Update only changed screen elements.
// Avoid repainting the whole screen on every keypress.
void updateDisplay() {
    if (!displayDirty) {
        return;
    }

    displayDirty = false;

    static const char *previousTitle = nullptr;
    static const char *previousMessage = nullptr;

    static uint8_t previousMask = 0xFF;
    static uint32_t previousAttempts = UINT32_MAX;

    static char previousEntry[8] = "";

    static uint16_t previousTitleColor = 0;
    static uint16_t previousEntryColor = 0;

    const bool denied =
        strcmp(
            message,
            "Wrong code - try again"
        ) == 0;

    const char *title = "ACCESS LOCKED";

    uint16_t titleColor = GOLD;


    // ----- ACCESS STATUS -----

    if (escaped) {
        title = "ACCESS GRANTED";
        titleColor = ST77XX_GREEN;
    }

    else if (denied) {
        title = "ACCESS DENIED";
        titleColor = ST77XX_RED;
    }

    else if (scanMode == ScanMode::Provision) {
        title = "PROGRAM GEM";
    }

    else if (scanMode == ScanMode::Inspect) {
        title = "INSPECT GEM";
        titleColor = CYAN;
    }

    if (!previousTitle ||
        strcmp(title, previousTitle) ||
        titleColor != previousTitleColor) {

        tft.fillRect(0, 53, 240, 20, BG);

        centered(title, 56, 2, titleColor);

        previousTitle = title;
        previousTitleColor = titleColor;
    }

    char line[32];


    // ----- GEM COLLECTION INDICATORS -----

    if (gemMask != previousMask) {
        tft.fillRect(0, 83, 240, 10, BG);

        snprintf(
            line,
            sizeof(line),
            "KYBER CRYSTALS %u/4",
            unsigned(collectedCount())
        );

        centered(line, 85, 1, MUTED);

        for (uint8_t i = 0; i < GEM_COUNT; ++i) {

            // Skip gem indicators that have not changed.
            if (previousMask != 0xFF &&
                !((previousMask ^ gemMask) & (1u << i))) {
                continue;
            }

            int x = 24 + 50 * i;

            bool collected = gemMask & (1u << i);

            uint16_t color =
                collected ? CYAN : MUTED;

            tft.fillRect(
                x, 103, 42, 34, BG
            );

            tft.drawRoundRect(
                x, 103, 42, 34, 5, color
            );

            if (collected) {
                tft.fillRoundRect(
                    x + 3, 106, 36, 28, 4, PANEL
                );
            }

            tft.setTextSize(2);
            tft.setTextColor(color);
            tft.setCursor(x + 15, 112);
            tft.print(i + 1);
        }

        if (previousMask == 0xFF) {
            centered(
                "SECURITY CODE",
                148, 1, MUTED
            );
        }

        previousMask = gemMask;
    }


    // ----- PLAYER CODE ENTRY -----

    char visible[8];

    for (uint8_t i = 0; i < GEM_COUNT; ++i) {

        visible[i * 2] =
            i < enteredLength ? entered[i] : '_';

        if (i < GEM_COUNT - 1) {
            visible[i * 2 + 1] = ' ';
        }
    }

    visible[7] = '\0';

    uint16_t entryColor =
        escaped ? ST77XX_GREEN : ST77XX_WHITE;

    if (strcmp(visible, previousEntry) ||
        entryColor != previousEntryColor) {

        tft.fillRect(54, 161, 132, 26, BG);

        centered(visible, 163, 3, entryColor);

        memcpy(
            previousEntry,
            visible,
            sizeof(visible)
        );

        previousEntryColor = entryColor;
    }


    // ----- GAME MESSAGE -----

    if (!previousMessage ||
        strcmp(message, previousMessage)) {

        tft.fillRect(0, 197, 240, 10, BG);

        centered(message, 199, 1, CYAN);

        previousMessage = message;
    }


    // ----- FAILED ATTEMPT COUNTER -----

    if (failedAttempts != previousAttempts) {

        tft.fillRect(0, 216, 240, 10, BG);

        snprintf(
            line,
            sizeof(line),
            "FAILED ATTEMPTS: %lu",
            static_cast<unsigned long>(
                failedAttempts
            )
        );

        centered(line, 218, 1, MUTED);

        previousAttempts = failedAttempts;
    }
}


// ========== SERIAL TEST COMMANDS ==========

void help() {
    Serial.println("\n=== AVAILABLE COMMANDS ===");

    Serial.println(
        "p1/p2/p3/p4 = program next tag"
    );

    Serial.println(
        "r = inspect next tag without writing"
    );

    Serial.println(
        "c = cancel RFID test mode"
    );

    Serial.println(
        "n = new round"
    );

    Serial.println(
        "s = game status"
    );

    Serial.println(
        "k4180# = simulate keypad"
    );

    Serial.println(
        "k* = clear code"
    );

    Serial.println(
        "a1 = success audio"
    );

    Serial.println(
        "a2 = incorrect code audio"
    );

    Serial.println(
        "? = display commands"
    );

    Serial.println(
        "Remove each tag before presenting another."
    );
}


// Process a complete serial command.
void command(const char *cmd) {

    // Program a particular gem.
    if (cmd[0] == 'p' &&
        cmd[1] >= '1' &&
        cmd[1] <= '4' &&
        cmd[2] == '\0') {

        if (gemMask || escaped) {
            Serial.println(
                "Start a new round with n before provisioning."
            );

            return;
        }

        provisionId = cmd[1] - '0';
        scanMode = ScanMode::Provision;

        Serial.printf(
            "Present the tag for gem %u (digit %c).\n",
            unsigned(provisionId),
            PROVISION_DIGITS[provisionId - 1]
        );

        setMessage("Present tag to program");
    }

    // Inspect an EEPROM block.
    else if (!strcmp(cmd, "r")) {
        scanMode = ScanMode::Inspect;
        setMessage("Present tag to inspect");
    }

    // Return to collection mode.
    else if (!strcmp(cmd, "c")) {
        scanMode = ScanMode::Collect;
        provisionId = 0;

        setMessage("Collection mode");
    }

    // Reset game.
    else if (!strcmp(cmd, "n")) {
        newRound();
    }

    // Print game status.
    else if (!strcmp(cmd, "s")) {
        printStatus();
    }

    // Print command reference.
    else if (!strcmp(cmd, "?")) {
        help();
    }

    // Test audio independently.
    else if (!strcmp(cmd, "a1")) {
        play(WIN_SOUND);
    }

    else if (!strcmp(cmd, "a2")) {
        play(ERROR_SOUND);
    }

    // Simulate keypad through serial monitor.
    else if (cmd[0] == 'k') {
        for (size_t i = 1; cmd[i] != '\0'; ++i) {
            handleKey(cmd[i]);
        }
    }

    else {
        Serial.println(
            "Unknown command. Type ? for help."
        );
    }
}


// Nonblocking serial input.
void updateSerial() {
    static char input[32];
    static size_t length = 0;
    static bool overflow = false;

    while (Serial.available()) {
        char c = char(Serial.read());

        if (c == '\r' || c == '\n') {

            if (overflow) {
                Serial.println("Command too long");
            }

            else if (length) {
                input[length] = '\0';
                command(input);
            }

            length = 0;
            overflow = false;
        }

        else if (length < sizeof(input) - 1) {
            input[length++] = c;
        }

        else {
            overflow = true;
        }
    }
}


// ========== SETUP ==========

void setup() {
    Serial.begin(115200);

    delay(300);

    Serial.println(
        "\n=== MOUSE DROID EXIT STATION ==="
    );


    // ----- INITIALIZE RFID -----

    pinMode(RFID_SS, OUTPUT);
    digitalWrite(RFID_SS, HIGH);

    SPI.begin(
        RFID_SCK,
        RFID_MISO,
        RFID_MOSI,
        RFID_SS
    );

    rfid.PCD_Init();

    // Default MIFARE authentication key:
    // FF FF FF FF FF FF
    memset(
        rfidKey.keyByte,
        0xFF,
        sizeof(rfidKey.keyByte)
    );

    byte version =
        rfid.PCD_ReadRegister(
            MFRC522::VersionReg
        );

    rfidReady =
        version != 0 && version != 0xFF;

    Serial.printf(
        "RC522 version: 0x%02X (%s)\n",
        unsigned(version),
        rfidReady ? "OK" : "CHECK WIRING"
    );


    // ----- INITIALIZE MPR121 -----

    Wire.begin(KEYPAD_SDA, KEYPAD_SCL);
    Wire.setClock(100000);

    // Initialize MPR121 with automatic electrode configuration.
    keypadReady = keypad.begin(
        KEYPAD_ADDR,
        &Wire,
        12,     // Touch threshold
        6,      // Release threshold
        true    // Enable auto-configuration
    );

    // Allow electrode baselines to stabilize.
    delay(500);

    Serial.println(
        keypadReady
            ? "MPR121 OK"
            : "MPR121 NOT FOUND - serial keypad available"
    );

    if (keypadReady) {
        candidateTouch =
            stableTouch =
                keypad.touched() & 0x0FFF;

        keyArmed = (stableTouch == 0);
    }


    // ----- INITIALIZE AUDIO -----

    analogReadResolution(12);

    pinMode(POT_PIN, INPUT);

    audioReady = ledcAttach(
        BUZZER_PIN,
        1000,
        8
    );

    Serial.println(
        audioReady
            ? "Audio PWM OK"
            : "Audio PWM failed"
    );

    stopSound();
    applyVolume();


    // ----- INITIALIZE LCD -----

    tft.init(240, 240);
    tft.setRotation(0);
    tft.setTextWrap(false);

    drawHeader();

    Serial.println(
        "TFT initialized (check screen visually)"
    );


    // ----- INITIALIZE GAME -----

    newRound();
    help();
}


// ========== MAIN LOOP ==========

void loop() {
    updateSerial();
    updateKeypad();
    updateRFID();
    updateAudio();
    updateDisplay();

    delay(2);
}
