// SPDX-License-Identifier: MIT
#pragma once
#include <Wire.h>

// Wire is VENTUNO I2C4 (PH11 SCL, PH12 SDA). Only loop() touches the bus.
namespace imu {
struct Sample {
  uint32_t stamp;
  int16_t axes[6];
  uint8_t id;
};
Sample latest{};
int unsupported = -1;
K_MUTEX_DEFINE(sample_lock);
uint32_t requested;
bool active = false;
uint8_t address, identity;

bool readRegisters(uint8_t reg, uint8_t *out, size_t count) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  if (Wire.endTransmission(false) || Wire.requestFrom(address, count) != count) return false;
  for (size_t i=0; i<count; ++i) {
    int value = Wire.read();
    if (value < 0) return false;
    out[i] = value;
  }
  return true;
}

bool configure(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  Wire.write(value);
  uint8_t actual;
  return !Wire.endTransmission() && readRegisters(reg, &actual, 1) && actual == value;
}

bool start() {
  Wire.begin();
  int unknown = -1;
  for (uint8_t candidate : {0x68, 0x69}) {
    address = candidate;
    uint8_t id;
    if (!readRegisters(0x75, &id, 1)) continue;
    // MPU-6500, MPU-9250, MPU-9255. Never configure an unidentified device.
    if (id != 0x70 && id != 0x71 && id != 0x73) {
      unknown = id;
      continue;
    }
    if (!configure(0x6b, 1)) return false;
    delay(100);
    // Enable all axes, 20 Hz low-pass, 100 Hz samples, +/-250 dps and +/-2 g.
    if (!configure(0x6c, 0) || !configure(0x1a, 4) || !configure(0x19, 9) ||
        !configure(0x1b, 0) || !configure(0x1c, 0) || !configure(0x1d, 4) ||
        !configure(0x38, 1)) return false;
    identity = id;
    return true;
  }
  k_mutex_lock(&sample_lock, K_FOREVER);
  unsupported = unknown;
  k_mutex_unlock(&sample_lock);
  return false;
}

void update() {
  k_mutex_lock(&sample_lock, K_FOREVER);
  // Stop bus traffic one second after the preview client leaves.
  if (active && (uint32_t)(millis()-requested) > 1000) {
    active = false;
    latest = {};
    unsupported = -1;
  }
  bool wanted = active;
  k_mutex_unlock(&sample_lock);
  if (!wanted) { identity = 0; return; }
  if (!identity && !start()) { delay(250); return; }
  // Read DATA_RDY and both vectors in one burst, skipping temperature.
  uint8_t bytes[15];
  Sample next{};
  if (!readRegisters(0x3a, bytes, sizeof(bytes))) {
    identity = 0;
  } else {
    if (!(bytes[0] & 1)) return;
    next.stamp = millis();
    next.id = identity;
    for (int i=0; i<6; ++i) {
      int j = 1 + 2*i + (i>=3 ? 2 : 0);
      next.axes[i] = (int16_t)((bytes[j]<<8) | bytes[j+1]);
    }
  }
  k_mutex_lock(&sample_lock, K_FOREVER);
  unsupported = -1;
  latest = next;
  k_mutex_unlock(&sample_lock);
}

String snapshot(uint32_t boot) {
  k_mutex_lock(&sample_lock, K_FOREVER);
  uint32_t now = millis();
  requested = now;
  active = true;
  Sample sample = latest;
  int unknown = unsupported;
  k_mutex_unlock(&sample_lock);
  if (unknown >= 0) return "{\"unsupported\":" + String(unknown) + "}";
  // Reject cached measurements older than 50 ms, including a stuck bus.
  if (!sample.id || (uint32_t)(now-sample.stamp)>50) return "null";
  String result = "[1," + String(boot) + "," + String(sample.stamp) + "," + String((int)sample.id);
  for (int value : sample.axes) result += "," + String(value);
  return result + "]";
}
}  // namespace imu
