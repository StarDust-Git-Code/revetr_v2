/*
 * lidar_sender.ino — ESP32 #1 LiDAR Streamer
 * ==========================================
 * Reads distance data from a serial LiDAR (e.g., TF-Luna, TF-Mini)
 * connected to Serial2 (GPIO 16/17) and broadcasts it via UDP.
 *
 * Hardware:
 *   - ESP32
 *   - TF-Luna / TF-Mini LiDAR (5V, GND, TX->GPIO16, RX->GPIO17)
 *
 * Protocol:
 *   Sends ASCII string "X.XXX" (metres) to Master Laptop port 5001.
 */

#include <WiFi.h>
#include <WiFiUdp.h>

// ── CONFIGURATION ──────────────────────────
const char *SSID = "YourNetworkSSID";
const char *PASSWORD = "YourNetworkPassword";

const char *LAPTOP_IP = "192.168.1.200";
const uint16_t LAPTOP_PORT = 5001;

// ── PINS (Default for ESP32 Serial2) ───────
#define RXD2 16
#define TXD2 17

WiFiUDP udp;
HardwareSerial lidarSerial(2); // UART2

void setup() {
  Serial.begin(115200);

  // Initialize LiDAR serial connection (usually 115200 for TF-series)
  lidarSerial.begin(115200, SERIAL_8N1, RXD2, TXD2);

  Serial.print("Connecting to WiFi");
  WiFi.begin(SSID, PASSWORD);

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWiFi connected.");

  udp.begin(5001); // Local port (not critical, but good practice)
}

void loop() {
  // Parser for TF-Luna / TF-Mini (9-byte frame)
  // Frame: 0x59 0x59 Dist_L Dist_H Strength_L Strength_H Temp_L Temp_H Checksum

  if (lidarSerial.available() >= 9) {
    if (lidarSerial.read() == 0x59) {
      if (lidarSerial.read() == 0x59) {
        // Header found, read remaining 7 bytes
        uint8_t buf[7];
        lidarSerial.readBytes(buf, 7);

        // Checksum calculation: 0x59 + 0x59 + first 6 payload bytes
        uint16_t checksum = 0x59 + 0x59;
        for (int i = 0; i < 6; i++)
          checksum += buf[i];

        if ((checksum & 0xFF) == buf[6]) {
          // Valid frame
          uint16_t dist_cm = buf[0] | (buf[1] << 8);
          float dist_m = dist_cm / 100.0f;

          // Send UDP packet
          udp.beginPacket(LAPTOP_IP, LAPTOP_PORT);
          char msg[16];
          // Format: "1.234" (metres)
          snprintf(msg, sizeof(msg), "%.3f", dist_m);
          udp.print(msg);
          udp.endPacket();

          // Debug print (optional)
          // Serial.print("Dist: "); Serial.println(dist_m);
        }
      }
    }
  }

  // Small yield to let WiFi stack run
  // TF-Mini runs at 100Hz max, loop can run faster
  // but UDP send might block slightly.
}
