/*
 * IronForm IMU node — ESP32 + MPU6050 → WiFi UDP
 *
 * Reads accelerometer + gyroscope from an MPU6050 over I2C and streams
 * binary packets to the backend over UDP. Each node is assigned a unique
 * DEVICE_ID (1, 2, or 3) that the server maps to "IMU_1" / "IMU_2" / "IMU_3".
 *
 * WiFi modes:
 *   - One ESP must have IS_AP set to true — it creates the WiFi network.
 *   - The other ESPs (IS_AP false) join that network as stations.
 *   - Your computer running backend/server.py also joins the AP's network.
 *     The AP assigns IPs via DHCP starting at 192.168.4.2.
 *
 * Before flashing each board:
 *   1. Set DEVICE_ID (1, 2, or 3)
 *   2. Set IS_AP to true on exactly one board
 *   3. Keep AP_SSID / AP_PASSWORD the same on all boards
 *   4. Set SERVER_IP to the backend computer's IP on the AP network
 *
 * Wiring (MPU6050 → ESP32, default I2C pins):
 *   VCC → 3V3      GND → GND
 *   SCL → GPIO 22  SDA → GPIO 21
 *   AD0 → GND (I2C address 0x68)
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiUdp.h>

// ----- Configuration ---------------------------------------------------------
#define DEVICE_ID 1                 // 1 = IMU_1, 2 = IMU_2, 3 = IMU_3

// Set to true on exactly ONE ESP — that board hosts the WiFi network.
// All other boards (and your computer) connect to it as stations.
#define IS_AP true

#define AP_SSID     "IronForm"
#define AP_PASSWORD "ironform123"

// Backend server IP + UDP port (must match UDP_PORT in backend/server.py)
// When using AP mode, your computer will get an IP like 192.168.4.2
// (the AP ESP itself is 192.168.4.1). Set this to your computer's IP.
const IPAddress SERVER_IP(192, 168, 4, 2);
const uint16_t  SERVER_PORT = 9870;

// MPU6050 I2C address (0x68 with AD0=LOW, 0x69 with AD0=HIGH)
#define MPU_ADDR 0x68

// 50 ms = 20 Hz — matches the backend Madgwick filter frequency
const unsigned long SAMPLE_INTERVAL_MS = 50;

// ----- Packet format ---------------------------------------------------------
// Little-endian, 15 bytes. Server parses with struct '<BH6h'.
typedef struct __attribute__((packed)) {
  uint8_t  device_id;
  uint16_t sequence_num;
  int16_t  ax, ay, az;
  int16_t  gx, gy, gz;
} IMUPayload;

IMUPayload    payload;
WiFiUDP       udp;
unsigned long previousMillis = 0;

// ----- MPU6050 helpers -------------------------------------------------------
void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

void mpuInit() {
  Wire.begin();
  Wire.setClock(400000);            // 400 kHz I2C
  mpuWrite(0x6B, 0x00);             // PWR_MGMT_1: wake up (clear sleep bit)
  mpuWrite(0x1B, 0x00);             // GYRO_CONFIG:  ±250 °/s  (131  LSB/°/s)
  mpuWrite(0x1C, 0x00);             // ACCEL_CONFIG: ±2 g      (16384 LSB/g)
  mpuWrite(0x19, 0x07);             // SMPLRT_DIV: 1 kHz / 8 = 125 Hz internal
  mpuWrite(0x1A, 0x03);             // CONFIG: DLPF ~44 Hz
}

bool mpuRead(int16_t &ax, int16_t &ay, int16_t &az,
             int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);                 // ACCEL_XOUT_H — start of sensor burst
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)14) != 14) return false;

  ax = (int16_t)((Wire.read() << 8) | Wire.read());
  ay = (int16_t)((Wire.read() << 8) | Wire.read());
  az = (int16_t)((Wire.read() << 8) | Wire.read());
  Wire.read(); Wire.read();         // skip TEMP_OUT_H/L
  gx = (int16_t)((Wire.read() << 8) | Wire.read());
  gy = (int16_t)((Wire.read() << 8) | Wire.read());
  gz = (int16_t)((Wire.read() << 8) | Wire.read());
  return true;
}

// ----- WiFi ------------------------------------------------------------------
void wifiSetup() {
  if (IS_AP) {
    // This ESP hosts the network — other ESPs and your computer connect to it.
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASSWORD);
    delay(100);
    Serial.printf("[WiFi] AP started. SSID=%s  IP=%s\n",
                  AP_SSID,
                  WiFi.softAPIP().toString().c_str());
    Serial.printf("[WiFi] Connect your computer to '%s' and note the IP it gets.\n", AP_SSID);
    Serial.printf("[WiFi] Sending to server %s:%u\n",
                  SERVER_IP.toString().c_str(), SERVER_PORT);
  } else {
    // Station mode — connect to the AP ESP's network.
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.begin(AP_SSID, AP_PASSWORD);

    Serial.print("[WiFi] Connecting to AP");
    unsigned long start = millis();
    while (WiFi.status() != WL_CONNECTED) {
      delay(250);
      Serial.print('.');
      if (millis() - start > 20000) {
        Serial.println("\n[WiFi] Timeout — restarting");
        ESP.restart();
      }
    }
    Serial.printf("\n[WiFi] Connected. IP=%s  → server %s:%u\n",
                  WiFi.localIP().toString().c_str(),
                  SERVER_IP.toString().c_str(),
                  SERVER_PORT);
  }
}

// ----- Arduino entry points --------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(200);

  mpuInit();
  wifiSetup();

  payload.device_id    = DEVICE_ID;
  payload.sequence_num = 0;
  previousMillis       = millis();
}

void loop() {
  if (!IS_AP && WiFi.status() != WL_CONNECTED) {
    wifiSetup();
    return;
  }

  unsigned long now = millis();
  if (now - previousMillis < SAMPLE_INTERVAL_MS) return;
  previousMillis += SAMPLE_INTERVAL_MS;  // additive timing, no drift

  int16_t ax, ay, az, gx, gy, gz;
  if (!mpuRead(ax, ay, az, gx, gy, gz)) return;

  payload.ax = ax; payload.ay = ay; payload.az = az;
  payload.gx = gx; payload.gy = gy; payload.gz = gz;

  udp.beginPacket(SERVER_IP, SERVER_PORT);
  udp.write((const uint8_t*)&payload, sizeof(payload));
  udp.endPacket();

  payload.sequence_num++;
}
