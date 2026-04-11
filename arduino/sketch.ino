#include "CurieIMU.h"
#include "CurieBLE.h"

#define DEVICE_NAME "IMU_3"

BLEService imuService("19B10000-E8F2-537E-4F6C-D104768A1214");
BLECharacteristic imuChar("19B10001-E8F2-537E-4F6C-D104768A1214", BLERead | BLENotify, 14);

typedef struct __attribute__((packed)) {
  uint16_t sequence_num;
  int16_t ax, ay, az;
  int16_t gx, gy, gz;
} IMUPayload;

IMUPayload payload;
unsigned long microsPerReading = 50000; // 20 Hz
unsigned long microsPrevious;
bool wasConnected = false;

// Watchdog: if no successful BLE send in this many micros, force re-advertise
unsigned long lastSuccessfulSend = 0;
const unsigned long BLE_TIMEOUT_US = 5000000; // 5 seconds

void setup() {
  CurieIMU.begin();
  CurieIMU.setGyroRange(250);
  CurieIMU.setAccelerometerRange(2);
  CurieIMU.setGyroRate(25);
  CurieIMU.setAccelerometerRate(25);

  microsPrevious = micros();
  payload.sequence_num = 0;

  BLE.begin();
  BLE.setLocalName(DEVICE_NAME);
  BLE.setDeviceName(DEVICE_NAME);

  // Request faster connection interval (7.5ms–30ms) for lower latency
  // Default is often 30–50ms which can cause buffering issues
  BLE.setConnectionInterval(6, 24); // units of 1.25ms → 7.5ms to 30ms

  BLE.setAdvertisedService(imuService);
  imuService.addCharacteristic(imuChar);
  BLE.addService(imuService);
  BLE.advertise();

  lastSuccessfulSend = micros();
}

void loop() {
  BLE.poll();

  BLEDevice central = BLE.central();

  if (central && central.connected()) {
    wasConnected = true;

    unsigned long microsNow = micros();

    if (microsNow - microsPrevious >= microsPerReading) {
      int rax, ray, raz, rgx, rgy, rgz;
      CurieIMU.readMotionSensor(rax, ray, raz, rgx, rgy, rgz);

      payload.ax = (int16_t)rax;
      payload.ay = (int16_t)ray;
      payload.az = (int16_t)raz;
      payload.gx = (int16_t)rgx;
      payload.gy = (int16_t)rgy;
      payload.gz = (int16_t)rgz;

      if (imuChar.setValue((unsigned char*)&payload, sizeof(payload))) {
        payload.sequence_num++;
        lastSuccessfulSend = microsNow;
      }

      microsPrevious += microsPerReading; // additive timing, no drift
    }

    // Watchdog: if we haven't successfully sent in 5s, connection is stale
    if (microsNow - lastSuccessfulSend > BLE_TIMEOUT_US) {
      // Force disconnect and re-advertise
      wasConnected = false;
      payload.sequence_num = 0;
      BLE.advertise();
      lastSuccessfulSend = micros();
    }
  } else {
    if (wasConnected) {
      // Connection dropped — restart advertising
      wasConnected = false;
      payload.sequence_num = 0;
      BLE.advertise();
    }
    // Keep polling while disconnected so we pick up new connections quickly
  }
}