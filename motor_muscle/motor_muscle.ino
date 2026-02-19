/*
 * motor_muscle.ino — Road Rever Motor Controller (ESP32 #2)
 * ==========================================================
 * Hardware:
 *   - ESP32 (any variant with WiFi — tested on ESP32 DevKit v1)
 *   - BTS7960 dual H-bridge motor driver (high-current, 43A peak)
 *   - 6 × DC motors:  3 LEFT (wired in parallel to Channel A)
 *                     3 RIGHT (wired in parallel to Channel B)
 *
 * Protocol:
 *   Listens on UDP port 4210 for ASCII command strings:
 *     "ROAM_FWD"   → drive forward at cruise speed
 *     "TURN_LEFT"  → left motors backward, right motors forward
 *     "TURN_RIGHT" → right motors backward, left motors forward
 *     "STOP"       → halt all motors (PWM = 0)
 *
 * Safety:
 *   If no command is received within WATCHDOG_MS milliseconds,
 *   the rover stops automatically (fail-safe).
 *
 * BTS7960 Channel mapping:
 *   Channel A (RPWM_A / LPWM_A / EN_A) → LEFT  motors
 *   Channel B (RPWM_B / LPWM_B / EN_B) → RIGHT motors
 *
 * Author: Road Rever System  |  Date: 2026-02-19
 */

#include <WiFi.h>
#include <WiFiUdp.h>

// ─────────────────────────────────────────────
//  USER CONFIGURATION  (edit before flashing)
// ─────────────────────────────────────────────

const char* WIFI_SSID     = "YourNetworkSSID";
const char* WIFI_PASSWORD = "YourNetworkPassword";

const uint16_t UDP_PORT   = 4210;     // Must match master_brain.py

// Cruise PWM (0–255). Tune to your motor / voltage.
const uint8_t  PWM_CRUISE = 180;
const uint8_t  PWM_TURN   = 150;

// Safety watchdog: stop if silent for this many ms
const unsigned long WATCHDOG_MS = 500;

// ─────────────────────────────────────────────
//  BTS7960 PIN ASSIGNMENTS  (GPIO numbers)
// ─────────────────────────────────────────────
//
//  BTS7960 pin  | ESP32 GPIO | Description
//  ─────────────────────────────────────────
//  R_EN (A)     |    25      | Right-direction enable, Channel A (LEFT  motors)
//  L_EN (A)     |    26      | Left-direction  enable, Channel A (LEFT  motors)
//  RPWM (A)     |    27      | PWM for forward  drive, Channel A
//  LPWM (A)     |    14      | PWM for backward drive, Channel A
//  ─────────────────────────────────────────
//  R_EN (B)     |    32      | Right-direction enable, Channel B (RIGHT motors)
//  L_EN (B)     |    33      | Left-direction  enable, Channel B (RIGHT motors)
//  RPWM (B)     |    18      | PWM for forward  drive, Channel B
//  LPWM (B)     |    19      | PWM for backward drive, Channel B

#define R_EN_A  25
#define L_EN_A  26
#define RPWM_A  27   // LEFT  forward
#define LPWM_A  14   // LEFT  backward

#define R_EN_B  32
#define L_EN_B  33
#define RPWM_B  18   // RIGHT forward
#define LPWM_B  19   // RIGHT backward

// LEDC channels (ESP32 uses its own PWM peripheral)
#define LEDC_RPWM_A  0
#define LEDC_LPWM_A  1
#define LEDC_RPWM_B  2
#define LEDC_LPWM_B  3

#define LEDC_FREQ    1000   // 1 kHz PWM
#define LEDC_RES     8      // 8-bit (0–255)

// ─────────────────────────────────────────────
//  RUNTIME STATE
// ─────────────────────────────────────────────
WiFiUDP udp;
char    rxBuffer[64];
unsigned long lastCmdTime = 0;

// ─────────────────────────────────────────────
//  MOTOR DRIVER HELPERS
// ─────────────────────────────────────────────

void initPWM() {
    ledcSetup(LEDC_RPWM_A, LEDC_FREQ, LEDC_RES);
    ledcSetup(LEDC_LPWM_A, LEDC_FREQ, LEDC_RES);
    ledcSetup(LEDC_RPWM_B, LEDC_FREQ, LEDC_RES);
    ledcSetup(LEDC_LPWM_B, LEDC_FREQ, LEDC_RES);

    ledcAttachPin(RPWM_A, LEDC_RPWM_A);
    ledcAttachPin(LPWM_A, LEDC_LPWM_A);
    ledcAttachPin(RPWM_B, LEDC_RPWM_B);
    ledcAttachPin(LPWM_B, LEDC_LPWM_B);
}

/** Drive left-side motors.
 *  speed > 0  → forward
 *  speed < 0  → backward
 *  speed == 0 → coast stop
 */
void setLeft(int speed) {
    speed = constrain(speed, -255, 255);
    if (speed > 0) {
        ledcWrite(LEDC_RPWM_A, speed);
        ledcWrite(LEDC_LPWM_A, 0);
    } else if (speed < 0) {
        ledcWrite(LEDC_RPWM_A, 0);
        ledcWrite(LEDC_LPWM_A, -speed);
    } else {
        ledcWrite(LEDC_RPWM_A, 0);
        ledcWrite(LEDC_LPWM_A, 0);
    }
}

/** Drive right-side motors.
 *  Same sign convention as setLeft().
 */
void setRight(int speed) {
    speed = constrain(speed, -255, 255);
    if (speed > 0) {
        ledcWrite(LEDC_RPWM_B, speed);
        ledcWrite(LEDC_LPWM_B, 0);
    } else if (speed < 0) {
        ledcWrite(LEDC_RPWM_B, 0);
        ledcWrite(LEDC_LPWM_B, -speed);
    } else {
        ledcWrite(LEDC_RPWM_B, 0);
        ledcWrite(LEDC_LPWM_B, 0);
    }
}

void motorStop() {
    setLeft(0);
    setRight(0);
    Serial.println("[MOTOR] STOP");
}

void motorForward() {
    setLeft(PWM_CRUISE);
    setRight(PWM_CRUISE);
    Serial.println("[MOTOR] FORWARD");
}

void motorTurnLeft() {
    // Tank-style pivot: left backward, right forward
    setLeft(-PWM_TURN);
    setRight(PWM_TURN);
    Serial.println("[MOTOR] TURN_LEFT");
}

void motorTurnRight() {
    // Tank-style pivot: right backward, left forward
    setLeft(PWM_TURN);
    setRight(-PWM_TURN);
    Serial.println("[MOTOR] TURN_RIGHT");
}

// ─────────────────────────────────────────────
//  COMMAND DISPATCHER
// ─────────────────────────────────────────────

void handleCommand(const char* cmd) {
    if (strcmp(cmd, "ROAM_FWD") == 0) {
        motorForward();
    } else if (strcmp(cmd, "TURN_LEFT") == 0) {
        motorTurnLeft();
    } else if (strcmp(cmd, "TURN_RIGHT") == 0) {
        motorTurnRight();
    } else if (strcmp(cmd, "STOP") == 0) {
        motorStop();
    } else {
        Serial.print("[MOTOR] Unknown command: ");
        Serial.println(cmd);
    }
}

// ─────────────────────────────────────────────
//  SETUP
// ─────────────────────────────────────────────

void setup() {
    Serial.begin(115200);
    delay(200);

    // ── GPIO enable pins ────────────────────
    pinMode(R_EN_A, OUTPUT); digitalWrite(R_EN_A, HIGH);
    pinMode(L_EN_A, OUTPUT); digitalWrite(L_EN_A, HIGH);
    pinMode(R_EN_B, OUTPUT); digitalWrite(R_EN_B, HIGH);
    pinMode(L_EN_B, OUTPUT); digitalWrite(L_EN_B, HIGH);

    // ── PWM channels ────────────────────────
    initPWM();
    motorStop();

    // ── WiFi connection ─────────────────────
    Serial.print("[WiFi] Connecting to ");
    Serial.println(WIFI_SSID);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    int attempts = 0;
    while (WiFi.status() != WL_CONNECTED && attempts < 30) {
        delay(500);
        Serial.print(".");
        attempts++;
    }

    if (WiFi.status() == WL_CONNECTED) {
        Serial.println("\n[WiFi] Connected!");
        Serial.print("[WiFi] IP address: ");
        Serial.println(WiFi.localIP());
    } else {
        Serial.println("\n[WiFi] FAILED — retrying on next boot.");
        // Motors remain stopped; watchdog will keep them stopped
    }

    // ── Start UDP listener ──────────────────
    udp.begin(UDP_PORT);
    Serial.print("[UDP] Listening on port ");
    Serial.println(UDP_PORT);

    lastCmdTime = millis();
}

// ─────────────────────────────────────────────
//  MAIN LOOP
// ─────────────────────────────────────────────

void loop() {
    // ── Receive UDP packet ──────────────────
    int packetSize = udp.parsePacket();
    if (packetSize > 0) {
        int len = udp.read(rxBuffer, sizeof(rxBuffer) - 1);
        if (len > 0) {
            rxBuffer[len] = '\0';
            // Trim trailing newline / carriage return
            for (int i = len - 1; i >= 0 && (rxBuffer[i] == '\n' || rxBuffer[i] == '\r'); i--) {
                rxBuffer[i] = '\0';
            }
            lastCmdTime = millis();
            handleCommand(rxBuffer);
        }
    }

    // ── Watchdog: stop if no command within timeout ──
    if (millis() - lastCmdTime > WATCHDOG_MS) {
        // Only print once every 2 s to avoid serial spam
        static unsigned long lastWatchdogPrint = 0;
        if (millis() - lastWatchdogPrint > 2000) {
            Serial.println("[WATCHDOG] No command — motors stopped for safety.");
            lastWatchdogPrint = millis();
        }
        motorStop();
    }
}
