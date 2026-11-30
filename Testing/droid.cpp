/**
 * Starship Escape | ECE 4180
 * Controller / sender firmware — UI, radio and authoritative game results.
 * Formatting/comment pass: preserve the existing GPIO and executable logic.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_random.h>
#include <Wire.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <Adafruit_MPR121.h>
#include <Preferences.h>
#include <freertos/queue.h>
#include "Protocol.h"
#include "GameCore.h"
namespace wg = wiregame;
// Original sender navigation pins preserved. Remaining pins are the last proposed S3 layout.

// ============================================================================
// 01 | Pin assignments and controller state
// ============================================================================

constexpr int NAV[] = {13, 11, 12, 10}, CENTER = 14, BUTTON = 18;
constexpr int TFT_CS = 4, TFT_SCK = 5, TFT_MOSI = 6, TFT_DC = 7, TFT_RST = 15;
constexpr int KEY_SDA = 8, KEY_SCL = 9, AUDIO = 17, POT = 1;
Adafruit_ST7789 lcd(&SPI, TFT_CS, TFT_DC, TFT_RST);
// custom hardware SPI pins initialized in setup
Adafruit_MPR121 keypad;
Preferences prefs;
bool lcdOK = false, keyOK = false, audioOK = false, radioOK = false;
starship::Button modeButton, centerButton;
bool autoMode = false, physicalPlay = false, operatorArmed = false, buttonAbort = false, won = false, failed = false;
uint32_t session = 0, boot = 0, seq = 0, requestID = 0, debugID = 0, lastState = 0, lastTx = 0, exitLocal = 0, finalTime = 0,
    high[2] = {}, lastScore[2] = {}, lastTime[2] = {}, lastTraverse[2] = {};
bool lastWin[2] = {};
wg::Request request = wg::RESET;
wg::State state;
uint8_t previousPhase = 255, previousMask = 0, previousTerrain = 0;
uint32_t previousHits = 0;
bool sim = false;
starship::Game simGame;
char entry[5] = {};
uint8_t entryLen = 0;
const char * message = "Connect droid";
String lastLog;
QueueHandle_t stateQ, logQ;

// ============================================================================
// 02 | Radio receive and session helpers
// ============================================================================

// ESP-NOW receive callback (Wi-Fi task). Validate peer, magic and packet size, then enqueue a
// copy. Do not update peripherals from this callback.
void onRecv(const esp_now_recv_info_t * info, const uint8_t * data, int len) {
    if (!info || memcmp(info->src_addr, wg::DROID_MAC, 6) || len < int(sizeof(wg::Header))) return;
    wg::Header h;
    memcpy(&h, data, sizeof(h));
    if (h.magic != wg::MAGIC) return;
    if (h.kind == wg::STATE && len == sizeof(wg::State)) {
        wg::State s;
        memcpy(&s, data, sizeof(s));
        xQueueOverwrite(stateQ, &s);
    } else if (h.kind == wg::LOG && len == sizeof(wg::Log)) {
        wg::Log l;
        memcpy(&l, data, sizeof(l));
        xQueueSend(logQ, &l, 0);
    }
}

// The link is healthy only while fresh droid snapshots are arriving.
bool linkOK() {
    return boot && millis() - lastState <= wg::LINK_MS;
}

// Require an acknowledged request in the current game session before issuing new gameplay
// commands.
bool synced() {
    return linkOK() && state.session == session && state.ack == requestID;
}

// Include pending start requests so an operator can stop before the droid acknowledges motion.
bool active() {
    return !won && !failed && (state.phase == wg::MANUAL || state.phase == wg::RUNNING || state.phase == wg::MAPPING ||
        state.phase == wg::RETURNING || state.phase == wg::EXIT_READY || request == wg::MANUAL_START ||
        request == wg::MAP_START || request == wg::RUN_START);
}
void log(const char * s) {
    Serial.println(s);
    lastLog = s;
}
void clearEntry() {
    entryLen = 0;
    entry[0] = 0;
}

// Droid owns traversal time; controller adds keypad/authorization time after the exit event.
// Freeze on a terminal result.
uint32_t elapsed() {
    if (won) return finalTime;
    if (failed) return finalTime;
    return state.elapsed + (exitLocal ? millis() - exitLocal : 0);
}
// Audio driver is opt-in because the exact speaker is not yet verified. Pot controls PWM duty.

// ============================================================================
// 03 | Audio sequencer and volume control
// ============================================================================

struct Note {
    uint16_t hz, ms;
};
const Note startSound[] = {{440, 90}, {660, 90}, {880, 150}}, gemSound[] = {{784, 80}, {1047, 100}, {1319, 120}},
    iceSound[] = {{1200, 70}, {1700, 100}}, burnSound[] = {{600, 120}, {300, 150}}, badSound[] = {{230, 150}, {0, 60}, {230,
    150}}, winSound[] = {{523, 100}, {659, 100}, {784, 100}, {1047, 250}}, keySound[] = {{900, 55}};
const Note * notes = nullptr;
size_t noteCount = 0, noteIndex = 0;
uint32_t noteAt = 0;
uint16_t currentHz = 0;

// Silence the configured PWM output without enabling an unverified audio circuit.
void quiet() {
    if (audioOK) ledcWrite(AUDIO, 0);
    currentHz = 0;
}

// Start one tone; zero frequency is a silent interval.
void setNote() {
    if (!audioOK) return;
    currentHz = notes[noteIndex].hz;
    if (currentHz) ledcWriteTone(AUDIO, currentHz);
    else quiet();
}
template < size_t N > void play(const Note(&n)[N]) {
    if (!audioOK) return;
    notes = n;
    noteCount = N;
    noteIndex = 0;
    noteAt = millis();
    setNote();
}

// Nonblocking note sequencer. The potentiometer changes duty, not pitch. A new event can replace a
// previous sound.
void audioTick() {
    if (!audioOK || !notes) return;
    if (millis() - noteAt >= notes[noteIndex].ms) {
        if (++noteIndex >= noteCount) {
            notes = nullptr;
            quiet();
            return;
        }
        noteAt = millis();
        setNote();
    }
    if (currentHz) ledcWrite(AUDIO, map(analogRead(POT), 0, 4095, 0, 127));
}

// ============================================================================
// 04 | Mission lifecycle and physical controls
// ============================================================================

// Increment the request ID only for a new command; radioTick repeats it until acknowledged.
void newRequest(wg::Request r) {
    request = r;
    requestID++;
}
uint32_t webUntil = 0;
uint8_t webDrive = wg::STOPPED;

// Begin a new session and clear transient state, preserving persistent high scores and droid
// calibration.
void resetGame() {
    session = esp_random();
    if (!session) session = 1;
    seq = 0;
    requestID = 1;
    debugID = 0;
    request = wg::RESET;
    operatorArmed = false;
    won = failed = false;
    finalTime = exitLocal = 0;
    previousPhase = 255;
    previousMask = previousTerrain = 0;
    previousHits = 0;
    webDrive = wg::STOPPED;
    webUntil = 0;
    clearEntry();
    message = "Reset - arm to start";
    log("[GAME] Reset requested; waiting for droid acknowledgement");
}

// Cancel manual and web movement and request a stop. A stop is not an earned win.
void stopGame() {
    if (!failed && !won) finalTime = elapsed();
    failed = !won;
    operatorArmed = false;
    webDrive = wg::STOPPED;
    webUntil = 0;
    newRequest(wg::STOP);
    message = "Mission stopped";
    log("[SAFETY] STOP requested");
    play(badSound);
}

// Active-low directional inputs. Multiple simultaneous directions resolve to STOP rather than
// ambiguous movement.
uint8_t rawNav() {
    uint8_t cmd = wg::STOPPED;
    const uint8_t cmds[] = {wg::FWD, wg::BACK, wg::LEFT, wg::RIGHT};
    for (int i = 0; i < 4; i++) if (!digitalRead(NAV[i])) {
        if (cmd != wg::STOPPED) return wg::STOPPED;
        cmd = cmds[i];
    }
    return cmd;
}

// Gate motion on synchronization, neutral controls, hardware readiness and explicit arming.
// Autonomous mapping and timed traversal are separate starts.
void startMission() {
    if (sim) {
        log("[SIM] use sim start");
        return;
    }
    if ((!operatorArmed && !physicalPlay) || !synced() || rawNav() != wg::STOPPED || won || failed) {
        log("[START] arm, synced link, neutral nav and idle/ready required");
        return;
    }
    if ((state.health & 95) != 95 && autoMode && state.phase == wg::IDLE) {
        log("[START] autonomous mapping requires sensors and calibration");
        return;
    }
    if (autoMode && state.phase == wg::READY && state.health != 127) {
        log("[START] enable calibrated terrain before timed run");
        return;
    }
    if ((state.health & 63) != 63 && !autoMode) {
        log("[START] manual requires sensors, white calibration and terrain enable");
        return;
    }
    if (!autoMode && (!keyOK || !lcdOK)) {
        log("[START] manual requires LCD and keypad");
        return;
    }
    if (state.phase == wg::IDLE) {
        newRequest(autoMode ? wg::MAP_START : wg::MANUAL_START);
        message = autoMode ? "Mapping" : "Mission started";
        operatorArmed = false;
        play(startSound);
    } else if (autoMode && state.phase == wg::READY) {
        newRequest(wg::RUN_START);
        message = "Timed run";
        operatorArmed = false;
        play(startSound);
    } else log("[START] wrong phase");
}

// Arming is permitted only in a synchronized, stationary state; it does not itself start the
// motors.
void armMission() {
    if (synced() && (state.phase == wg::IDLE || state.phase == wg::READY) && !failed && !won && rawNav() == wg::STOPPED) {
        operatorArmed = true;
        log("[ARM] center press to start");
    } else log("[ARM] requires synchronized IDLE/READY and neutral nav; reset after fault");
}

// A mode change starts a fresh session. An active mission must be stopped first.
void selectMode() {
    if (active() || state.phase == wg::READY) {
        stopGame();
        return;
    }
    autoMode = !autoMode;
    resetGame();
    log(autoMode ? "[MODE] Autonomous" : "[MODE] Manual");
}

// A press during motion aborts immediately after debounce; release changes mode only if that press
// did not abort. Holding resets once.
void buttons() {
    if (sim) return;
    uint32_t now = millis();
    auto b = modeButton.update(!digitalRead(BUTTON), now);
    if (b == starship::ButtonEvent::Press) {
        buttonAbort = active() || state.phase == wg::READY || state.phase == wg::TEST;
        if (buttonAbort) stopGame();
    } else if (b == starship::ButtonEvent::Long) {
        resetGame();
        buttonAbort = false;
    } else if (b == starship::ButtonEvent::Short) {
        if (!buttonAbort) selectMode();
        buttonAbort = false;
    }
    auto c = centerButton.update(!digitalRead(CENTER), now);
    if (c == starship::ButtonEvent::Press) {
        startMission();
    }
}

// ============================================================================
// 05 | Exit authorization, scoring and keypad
// ============================================================================

// Only an authorized fresh exit snapshot with all four gems can update real scores. Keep traversal
// and total mission time separately.
void recordWin() {
    if (won || failed || !synced() || state.mask != 15 || !state.exitSeen || state.phase != wg::EXIT_READY) return;
    finalTime = elapsed();
    won = true;
    operatorArmed = false;
    const int m = autoMode ? 1 : 0;
    lastTime[m] = finalTime;
    lastTraverse[m] = state.elapsed;
    lastScore[m] = wg::score(state.mask, state.hits, finalTime, true);
    lastWin[m] = true;
    if (lastScore[m] > high[m]) {
        high[m] = lastScore[m];
        prefs.putUInt(m ? "autoHigh" : "manualHigh", high[m]);
    }
    message = "Mission Complete";
    log("[GAME] Mission Complete");
    Serial.printf("[RESULT] session=%lu mode=%s traversal_ms=%lu mission_ms=%lu gems=%X hits=%lu score=%lu PIN=PASS\n",
        (unsigned long) session, autoMode ? "Autonomous" : "Manual", (unsigned long) state.elapsed,
        (unsigned long) finalTime, state.mask, (unsigned long) state.hits, (unsigned long) lastScore[m]);
    play(winSound);
}

// Both electronic and keypad submissions use the same authorization checks; electronic submission
// is reserved for autonomous mode.
void submit(const char * pin, bool electronic) {
    if (!synced() || state.phase != wg::EXIT_READY || state.mask != 15 || !state.exitSeen || won || failed ||
        electronic != autoMode) {
        log("[PIN] Not authorized");
        return;
    }
    if (strlen(pin) == 4 && !memcmp(pin, state.code, 4)) {
        recordWin();
    } else {
        message = "Wrong code - retry";
        log("[PIN] Incorrect");
        play(badSound);
        clearEntry();
    }
}

// Interpret one debounced electrode event. Simulation is isolated from actual high-score writes;
// manual digits are accepted only at the exit.
void key(char k) {
    Serial.printf("[KEY] %c\n", k);
    if (sim) {
        if (k == '*') {
            clearEntry();
            return;
        }
        if (k == '#') {
            bool ok = simGame.submit(simGame.session, entry, millis(), false);
            log(ok ? "[SIM] PIN PASS" : "[SIM] PIN rejected");
            if (ok) play(winSound);
            else {
                play(badSound);
                clearEntry();
            }
            return;
        }
        if (k >= '0' && k <= '9' && entryLen < 4) {
            entry[entryLen++] = k;
            entry[entryLen] = 0;
            play(keySound);
        }
        return;
    }
    if (k == '*') {
        clearEntry();
        return;
    }
    if (k == '#') {
        submit(entry, false);
        return;
    }
    if (state.phase == wg::EXIT_READY && !autoMode && !won && !failed && entryLen < 4 && k >= '0' && k <= '9') {
        entry[entryLen++] = k;
        entry[entryLen] = 0;
        play(keySound);
    }
}
uint16_t keyCandidate = 0, keyStable = 0;
uint32_t keyAt = 0;
bool keyArmed = false, keyVerbose = false;
char keyMap[13] = "123456789*0#";

// Poll the twelve electrodes, debounce the touch mask, reject simultaneous touches and require a
// release before another key.
void keypadTick() {
    if (!keyOK) return;
    static uint32_t poll = 0;
    if (millis() - poll < 25) return;
    poll = millis();
    uint16_t t = keypad.touched() & 0xfff;
    if (t != keyCandidate) {
        keyCandidate = t;
        keyAt = millis();
    }
    if (t != keyStable && millis() - keyAt >= 40) {
        keyStable = t;
        if (keyVerbose) Serial.printf("[KEYPAD] mask=%03X\n", t);
        if (!t) keyArmed = true;
        else if (keyArmed) {
            keyArmed = false;
            if ((t & (t - 1)) == 0) for (int i = 0; i < 12; i++) if (t & (1 << i)) key(keyMap[i]);
        }
    }
}

// ============================================================================
// 06 | Radio service and remote diagnostics
// ============================================================================

// Consume cumulative droid snapshots; detect reboot, acknowledge requests, report events and
// transmit a 50 ms heartbeat. Physical nav overrides web driving.
void radioTick() {
    wg::State x;
    if (xQueueReceive(stateQ, &x, 0) == pdTRUE) {
        if (x.boot != boot) {
            boot = x.boot;
            lastState = millis();
            state = x;
            resetGame();
            log("[RADIO] New droid boot; reset handshake");
        } else if (wg::newer(x.seq, state.seq)) {
            lastState = millis();
            state = x;
        }
        if (state.session == session && state.ack == requestID) {
            if (request != wg::KEEP) request = wg::KEEP;
            // repeat ID until acknowledged; KEEP same ID is inert
            if (state.phase != previousPhase) {
                Serial.printf("[DROID] phase=%s\n", wg::phaseName(state.phase));
                if (state.phase == wg::READY) message = "Verify start pose";
                if (state.phase == wg::EXIT_READY) {
                    exitLocal = millis();
                    message = "Enter exit code";
                }
                if (state.phase == wg::FAULT && !failed && !won) {
                    finalTime = elapsed();
                    failed = true;
                    operatorArmed = false;
                    message = "Mission Failed";
                    play(badSound);
                }
                previousPhase = state.phase;
            }
            if (state.mask != previousMask) {
                if (state.mask & ~previousMask) play(gemSound);
                previousMask = state.mask;
            }
            if (state.hits > previousHits) {
                play(badSound);
                previousHits = state.hits;
            }
            if (state.terrain != previousTerrain) {
                if (state.terrain == 2) play(iceSound);
                if (state.terrain == 3) play(burnSound);
                previousTerrain = state.terrain;
            }
            if (!sim && autoMode && state.phase == wg::EXIT_READY && !won && !failed) submit(state.code, true);
        }
    }
    if (boot && !linkOK() && !failed && !won && (active() || operatorArmed || state.phase == wg::READY ||
        state.phase == wg::TEST)) stopGame();
    if (radioOK && boot && millis() - lastTx >= 50) {
        lastTx = millis();
        wg::Control c;
        c.boot = boot;
        c.session = session;
        c.seq = ++seq;
        c.requestID = requestID;
        c.request = request;
        c.drive = wg::STOPPED;
        uint8_t nav = rawNav();
        if (!sim && !won && !failed && synced() && state.phase == wg::MANUAL) {
            if (webDrive != wg::STOPPED && int32_t(webUntil - millis()) <= 0) webDrive = wg::STOPPED;
            if (nav != wg::STOPPED) {
                webDrive = wg::STOPPED;
                c.drive = nav;
            } else c.drive = webDrive;
        } else if (!sim && !failed && !won && synced() && (state.phase == wg::RUNNING || state.phase == wg::MAPPING ||
            state.phase == wg::RETURNING || state.phase == wg::TEST)) c.drive = nav;
        esp_now_send(wg::DROID_MAC, (uint8_t * ) & c, sizeof(c));
    }
    wg::Log l;
    for (int i = 0; i < 4 && xQueueReceive(logQ, &l, 0) == pdTRUE; i++) {
        l.line[179] = 0;
        Serial.print("[DROID] ");
        log(l.line);
    }
}

// Send a bounded diagnostic command to the synchronized droid. Unlike the repeated game request,
// this send is not retried automatically.
void remote(const char * line) {
    if (!synced()) {
        log("[RADIO] no synchronized peer");
        return;
    }
    wg::Debug p;
    p.boot = boot;
    p.session = session;
    p.id = ++debugID;
    snprintf(p.line, sizeof(p.line), "%s", line);
    if (esp_now_send(wg::DROID_MAC, (uint8_t * ) & p, sizeof(p)) != ESP_OK) log("[RADIO] diagnostic send failed; retry");
}

// ============================================================================
// 07 | LCD dashboard
// ============================================================================

uint32_t lcdTestAt = 0;
bool navDebug = false;

// Refresh the 240 x 240 dashboard periodically. Simulation and real gameplay use separate state.
void displayTick() {
    if (!lcdOK || (lcdTestAt && millis() - lcdTestAt < 2000)) return;
    static uint32_t last = 0;
    if (millis() - last < 250) return;
    last = millis();
    if (sim) {
        lcd.fillScreen(ST77XX_BLACK);
        lcd.setCursor(5, 8);
        lcd.setTextSize(2);
        lcd.setTextColor(ST77XX_YELLOW);
        lcd.println("SIMULATION ONLY");
        lcd.setTextColor(ST77XX_WHITE);
        lcd.printf("State %d\n", int(simGame.state));
        lcd.printf("Time %lus\n", (unsigned long)(simGame.elapsed(millis()) / 1000));
        lcd.printf("Gems %u/4\n", simGame.count());
        lcd.printf("Code %s\n", simGame.code);
        lcd.printf("PIN %s\n", entry);
        lcd.printf("Score %lu\n", (unsigned long) simGame.score(millis()));
        if (simGame.state == starship::State::Won) lcd.println("Mission Complete");
        return;
    }
    static uint32_t signature = 0;
    uint32_t sig = elapsed() / 1000 + 31 * state.phase + 997 * state.mask + 8191 * state.hits + 65537 * state.terrain + 131071 * autoMode + 262147 * won + 524309 * failed + 1048583 * operatorArmed + 2097169 * synced() + 4194319 * entryLen + 8388617 * uint32_t(reinterpret_cast < uintptr_t > (message));
    if (sig == signature && !lcdTestAt) return;
    signature = sig;
    lcdTestAt = 0;
    lcd.fillScreen(ST77XX_BLACK);
    lcd.setTextColor(ST77XX_YELLOW);
    lcd.setTextSize(2);
    lcd.setCursor(5, 8);
    lcd.println("STARSHIP ESCAPE");
    lcd.setTextColor(ST77XX_WHITE);
    lcd.setTextSize(2);
    lcd.setCursor(5, 40);
    lcd.println(autoMode ? "Autonomous" : "Manual");
    lcd.println(won ? "Mission Complete" : failed ? "Mission Failed" : !synced() ? "Link / reset" : wg::phaseName(state.phase));
    lcd.printf("Time %lus\n", (unsigned long)(elapsed() / 1000));
    lcd.printf("Score %lu\n", (unsigned long) wg::score(state.mask, state.hits, elapsed(), won));
    lcd.printf("Gems %d/4\n", __builtin_popcount(state.mask & 15));
    lcd.printf("Code %s\n", state.code);
    lcd.printf("PIN %s\n", entry);
    lcd.println(wg::terrainName(state.terrain));
    lcd.setTextSize(1);
    lcd.println(message);
    if (operatorArmed) lcd.println("ARMED - center starts");
}
// Minimal dashboard: incremental bounded request reading. Timed commands never block the loop.

// ============================================================================
// 08 | Local web dashboard and HTTP server
// ============================================================================

WiFiServer server(80);
WiFiClient client;
String requestLine;
uint32_t clientAt = 0;
const char PAGE[] PROGMEM = R"HTML(
<!doctype html>
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Starship Escape</title>
<style>
    body {
        background: #111827;
        color: #eee;
        font: 16px system-ui;
        max-width: 700px;
        margin: auto;
        padding: 20px;
    }
    h1 {
        color: #facc15;
    }
    button, input {
        padding: 10px;
        margin: 4px;
    }
    pre {
        white-space: pre-wrap;
        background: #1f2937;
        padding: 16px;
    }
    small {
        color: #aaa;
    }
</style>
<h1>STARSHIP ESCAPE</h1>
<p id="status">Connecting...</p>
<pre id="stats"></pre>
<h2>Learned maze</h2>
<div id="maze" style="display:grid;grid-template-columns:repeat(5,1fr);max-width:400px"></div>
<input id="cmd" placeholder="F2, L1, B1, S">
<button onclick="go(document.querySelector('#cmd').value)">Drive</button>
<button onclick="go('S')">Stop drive</button>
<button onclick="fetch('/stop')">Emergency stop</button>
<p><small>Physical mode/reset and center start. Web driving works in Manual only.</small></p>
<script>
    // Send a bounded manual movement request to the controller.
    async function go(c) {
        await fetch('/drive?cmd=' + encodeURIComponent(c));
    }

    // Display cumulative telemetry. The browser never chooses autonomous routes.
    async function update() {
        try {
            let x = await (await fetch('/state')).json();
            document.querySelector('#status').textContent = x.mode + ' | ' + x.phase;
            document.querySelector('#stats').textContent = Object.entries(x)
                .filter(([k]) => !k.startsWith('map_'))
                .map(([k, v]) => k + ': ' + v).join('\n');

            // Each tile has four two-bit wall states, plus terrain and gem data.
            let grid = document.querySelector('#maze');
            grid.replaceChildren();
            for (let i = 0; i < 25; i++) {
                let z = document.createElement('div'),
                    w = parseInt(x.map_walls.slice(i * 2, i * 2 + 2), 16);
                z.style.cssText = 'height:50px;display:grid;place-items:center;background:' +
                    (['#111827', '#334155', '#1d4ed8', '#b91c1c'][+x.map_terrain[i]] || '#111827');
                ['Top', 'Right', 'Bottom', 'Left'].forEach((d, j) =>
                    z.style['border' + d] = ((w >> (j * 2)) & 3) == 2 ? '3px solid #eee' :
                        ((w >> (j * 2)) & 3) == 1 ? '1px solid #334155' : '2px dashed #64748b');
                z.textContent = (i == x.tile ? 'D ' : '') +
                    (i == 0 ? 'S ' : i == x.goal ? 'EXIT ' : '') +
                    (+x.map_gems[i] ? 'G' + x.map_gems[i] : '');
                grid.append(z);
            }
        } catch (e) {
            document.querySelector('#status').textContent = 'Disconnected';
        }
    }

    // Refresh twice per second, plus the initial page load.
    setInterval(update, 500);
    update();
</script>
)HTML";

// Serialize live stats and the learned map for the browser. Walls are packed as two bits per
// direction, encoded as two hex digits per tile.
String json() {
    char b[1200];
    snprintf(b, sizeof(b),
        "{\"mode\":\"%s\",\"phase\":\"%s\",\"connected\":%s,\"time_ms\":%lu,\"traversal_ms\":%lu,\"score\":%lu,\"gems\":%d,\"code\":\"%s\",\"wall_violations\":%lu,\"terrain\":\"%s\",\"front_mm\":%u,\"left_mm\":%u,\"right_mm\":%u,\"left_pwm\":%d,\"right_pwm\":%d,\"tile\":%d,\"heading\":%u,\"plan_moves\":%u,\"route_step\":%u,\"exploration_ms\":%lu,\"return_ms\":%lu,\"manual_high\":%lu,\"auto_high\":%lu,\"manual_last_score\":%lu,\"auto_last_score\":%lu,\"manual_last_ms\":%lu,\"auto_last_ms\":%lu,\"manual_traverse_ms\":%lu,\"auto_traverse_ms\":%lu}",
        autoMode ? "Autonomous" : "Manual",
        won ? "Mission Complete" : failed ? "Mission Failed" : wg::phaseName(state.phase), synced() ? "true" : "false",
        (unsigned long) elapsed(), (unsigned long) state.elapsed, (unsigned long) wg::score(state.mask, state.hits,
        elapsed(), won), __builtin_popcount(state.mask & 15), state.code, (unsigned long) state.hits,
        wg::terrainName(state.terrain), state.mm[0], state.mm[1], state.mm[2], state.pwmL, state.pwmR,
        state.pos == 255 ? -1 : state.pos, state.heading, state.planMoves, state.step, (unsigned long) state.explore,
        (unsigned long) state.returnMs, (unsigned long) high[0], (unsigned long) high[1], (unsigned long) lastScore[0],
        (unsigned long) lastScore[1], (unsigned long) lastTime[0], (unsigned long) lastTime[1],
        (unsigned long) lastTraverse[0], (unsigned long) lastTraverse[1]);
    String j(b);
    if (j.endsWith("}")) j.remove(j.length() - 1);
    char walls[51], terr[26], gems[26];
    for (int i = 0; i < 25; i++) {
        snprintf(walls + 2 * i, 3, "%02X", state.mapWalls[i]);
        terr[i] = '0' + state.mapTerrain[i];
        gems[i] = '0' + state.mapGem[i];
    }
    terr[25] = gems[25] = 0;
    j += ",\"map_walls\":\"";
    j += walls;
    j += "\",\"map_terrain\":\"";
    j += terr;
    j += "\",\"map_gems\":\"";
    j += gems;
    j += "\",\"goal\":";
    j += String(state.goal == 255 ? -1 : state.goal);
    j += "}";
    return j;
}

// Send one HTTP response and close the client. This minimal server is intended for a local
// demonstration network.
void reply(const char * type, const String & body) {
    client.printf("HTTP/1.1 200 OK\r\nContent-Type: %s\r\nContent-Length: %u\r\nConnection: close\r\n\r\n", type,
        unsigned(body.length()));
    client.print(body);
    client.stop();
    requestLine = "";
}

// Bound request length, per-loop input work and connection age; timed driving is represented by a
// deadline rather than a blocking delay.
void webTick() {
    if (!client || !client.connected()) {
        client = server.available();
        requestLine = "";
        clientAt = millis();
        if (!client) return;
    }
    if (millis() - clientAt > 300) {
        client.stop();
        return;
    }
    for (int i = 0; i < 128 && client.available(); i++) {
        char c = client.read();
        if (c == '\n') {
            if (requestLine.startsWith("GET /state ")) reply("application/json", json());
            else if (requestLine.startsWith("GET /stop ")) {
                stopGame();
                reply("text/plain", "Stopped");
            } else if (requestLine.startsWith("GET /drive?cmd=")) {
                char k = requestLine.charAt(15);
                if (k == 'S' || k == 's') {
                    webDrive = wg::STOPPED;
                } else if (synced() && state.phase == wg::MANUAL && !won && !failed) {
                    int seconds = requestLine.substring(16).toInt();
                    seconds = constrain(seconds ? seconds : 1, 1, 10);
                    uint8_t d = k == 'F' || k == 'f' ? wg::FWD : k == 'B' || k == 'b' ? wg::BACK : k == 'L' ||
                        k == 'l' ? wg::LEFT : k == 'R' || k == 'r' ? wg::RIGHT : wg::STOPPED;
                    webDrive = d;
                    webUntil = millis() + 1000 * seconds;
                }
                reply("text/plain", "OK");
            } else reply("text/html", String(PAGE));
            return;
        }
        if (c != '\r') {
            if (requestLine.length() >= 256) {
                client.stop();
                return;
            }
            requestLine += c;
        }
    }
}

// ============================================================================
// 09 | Serial diagnostics and staged simulation
// ============================================================================

// Serial dispatcher for staged hardware tests, simulated events, local controls and forwarded
// droid diagnostics.
void command(const char * line) {
    if (!strcmp(line, "sim on")) {
        stopGame();
        sim = true;
        simGame.reset();
        clearEntry();
        log("[SIM] motors disabled; no high score writes");
        return;
    }
    if (!strcmp(line, "sim off")) {
        sim = false;
        modeButton.begin(!digitalRead(BUTTON), millis());
        centerButton.begin(!digitalRead(CENTER), millis());
        resetGame();
        return;
    }
    if (sim) {
        int id, digit;
        uint32_t sid = simGame.session;
        if (!strcmp(line, "sim start")) {
            simGame.start(millis());
            play(startSound);
        } else if (sscanf(line, "sim gem %d %d", &id, &digit) == 2 && id >= 1 && id <= 4 && digit >= 0 && digit <= 9) {
            if (simGame.gem(sid, id - 1, '0' + digit)) play(gemSound);
        } else if (!strcmp(line, "sim hit")) {
            simGame.wall(sid, true, true, false);
            play(badSound);
        } else if (!strcmp(line, "sim clear")) simGame.wall(sid, false, false, true);
        else if (!strcmp(line, "sim exit")) simGame.exitTag(sid);
        else if (!strcmp(line, "sim reset")) {
            simGame.reset();
            clearEntry();
        } else if (!strncmp(line, "pin ", 4)) {
            log(simGame.submit(sid, line + 4, millis(), false) ? "[SIM] PIN PASS" : "[SIM] PIN rejected");
        } else if (!strcmp(line, "sim status")) {
            Serial.printf("[SIM] state=%d mask=%X code=%s score=%lu\n", int(simGame.state), simGame.mask, simGame.code,
                (unsigned long) simGame.score(millis()));
        } else if (strcmp(line, "audio on") && strcmp(line, "audio off") && strcmp(line, "audio test") && strcmp(line,
            "keypad raw") && strcmp(line, "lcd test")) {
            log("[SIM] start/gem/hit/clear/exit/reset/status/off");
            return;
        } else goto peripheral;
        return;
    }
    peripheral:
    if (!strcmp(line, "!")) {
        stopGame();
        return;
    }
    if (!strcmp(line, "help")) {
        log("help status arm start mode reset ! | play 0/1 | testarm | sim on/off | d <droid command> | keypad raw | keypad map 123456789*0# | lcd test | audio on/off/test | pin 4180");
        return;
    }
    if (!strcmp(line, "status")) {
        Serial.println(json());
        Serial.printf("[IO] nav=%u center=%d button=%d keypad=%d audio=%d\n", rawNav(), !digitalRead(CENTER),
            !digitalRead(BUTTON), keyOK, audioOK);
        return;
    }
    if (!strcmp(line, "nav debug")) {
        navDebug = !navDebug;
        return;
    }
    if (!strcmp(line, "play 1")) {
        if (synced() && state.phase == wg::IDLE) {
            physicalPlay = true;
            log("[PLAY] center start enabled until reboot or play 0");
        }
        return;
    }
    if (!strcmp(line, "play 0")) {
        physicalPlay = false;
        operatorArmed = false;
        return;
    }
    if (!strcmp(line, "arm")) {
        armMission();
        return;
    }
    if (!strcmp(line, "start")) {
        startMission();
        return;
    }
    if (!strcmp(line, "mode")) {
        selectMode();
        return;
    }
    if (!strcmp(line, "reset")) {
        resetGame();
        return;
    }
    if (!strcmp(line, "testarm")) {
        if (synced() && state.phase == wg::IDLE && !failed && !won && rawNav() == wg::STOPPED) newRequest(wg::TEST_ENABLE);
        else log("[TEST] reset/link required");
        return;
    }
    if (!strncmp(line, "d ", 2)) {
        remote(line + 2);
        return;
    }
    if (!strcmp(line, "keypad raw")) {
        keyVerbose = !keyVerbose;
        Serial.printf("[KEYPAD] ready=%d raw logs=%d\n", keyOK, keyVerbose);
        return;
    }
    if (!strncmp(line, "keypad map ", 11) && strlen(line + 11) == 12) {
        memcpy(keyMap, line + 11, 12);
        return;
    }
    if (!strcmp(line, "lcd test")) {
        lcdTestAt = millis();
        lcd.fillScreen(ST77XX_BLUE);
        log("[LCD] blue test; dashboard refresh resumes");
        return;
    }
    if (!strcmp(line, "audio on")) {
        if (!audioOK) audioOK = ledcAttach(AUDIO, 1000, 8);
        quiet();
        log(audioOK ? "[AUDIO] enabled" : "[AUDIO] attach failed");
        return;
    }
    if (!strcmp(line, "audio off")) {
        notes = nullptr;
        quiet();
        if (audioOK) ledcDetach(AUDIO);
        audioOK = false;
        return;
    }
    if (!strcmp(line, "audio test")) {
        play(winSound);
        return;
    }
    if (!strncmp(line, "pin ", 4)) {
        submit(line + 4, false);
        return;
    }
    log("Unknown command; help");
}

// Read bounded LF/CR-delimited commands. The emergency-stop character bypasses the line parser.
void serialTick() {
    static char line[96];
    static size_t n = 0;
    static bool overflow = false;
    while (Serial.available()) {
        char c = Serial.read();
        if (c == '!') {
            n = 0;
            overflow = false;
            stopGame();
        } else if (c == '\r' || c == '\n') {
            if (n && !overflow) {
                line[n] = 0;
                command(line);
            }
            n = 0;
            overflow = false;
        } else if (n < 95 && !overflow) line[n++] = c;
        else overflow = true;
    }
}

// ============================================================================
// 10 | Arduino entry points
// ============================================================================

// Initialize peripherals and radio in a safe order. Audio remains disabled; MPR121 auto-
// configuration is enabled.
void setup() {
    Serial.begin(115200);
    for (int p : NAV) pinMode(p, INPUT_PULLUP);
    pinMode(CENTER, INPUT_PULLUP);
    pinMode(BUTTON, INPUT_PULLUP);
    modeButton.begin(!digitalRead(BUTTON), millis());
    centerButton.begin(!digitalRead(CENTER), millis());
    pinMode(AUDIO, INPUT);
    pinMode(POT, INPUT);
    analogReadResolution(12);
    Wire.begin(KEY_SDA, KEY_SCL, 100000);
    Wire.setTimeOut(20);
    keyOK = keypad.begin(0x5A, &Wire, 12, 6, true);
    if (keyOK) {
        keyStable = keyCandidate = keypad.touched() & 0xfff;
        keyArmed = !keyStable;
    }
    SPI.begin(TFT_SCK, -1, TFT_MOSI, TFT_CS);
    lcd.init(240, 240);
    lcd.setRotation(0);
    lcd.setTextWrap(false);
    lcdOK = true;
    prefs.begin("starship", false);
    high[0] = prefs.getUInt("manualHigh", 0);
    high[1] = prefs.getUInt("autoHigh", 0);
    stateQ = xQueueCreate(1, sizeof(wg::State));
    logQ = xQueueCreate(12, sizeof(wg::Log));
    WiFi.mode(WIFI_AP_STA);
    WiFi.disconnect();
    WiFi.softAP("ESP32-Nav", "12345678", wg::CHANNEL);
    Serial.print("Controller STA MAC: ");
    Serial.println(WiFi.macAddress());
    Serial.println(WiFi.softAPIP());
    if (stateQ && logQ && esp_now_init() == ESP_OK) {
        esp_now_peer_info_t peer{};
        memcpy(peer.peer_addr, wg::DROID_MAC, 6);
        peer.channel = wg::CHANNEL;
        peer.ifidx = WIFI_IF_STA;
        radioOK = esp_now_add_peer(&peer) == ESP_OK;
        if (radioOK) esp_now_register_recv_cb(onRecv);
    }
    server.begin();
    resetGame();
    Serial.printf("[BOOT] keypad=%d LCD initialized (visual check) radio=%d; audio disabled\n", keyOK, radioOK);
    command("help");
}

// Cooperative scheduler: service communication, input, audio, web and display each iteration. No
// timed motor command sleeps in this loop.
void loop() {
    if (navDebug) {
        static uint8_t prior = 255;
        uint8_t n = rawNav();
        if (n != prior) {
            prior = n;
            Serial.printf("[NAV] %u\n", n);
        }
    }
    radioTick();
    buttons();
    serialTick();
    keypadTick();
    audioTick();
    webTick();
    displayTick();
    delay(1);
}
