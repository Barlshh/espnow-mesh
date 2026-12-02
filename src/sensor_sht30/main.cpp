// Climate sensor — SHT30 over I2C on a battery-powered ESP32-C3.
//
// Wakes every 5 minutes, takes one high-repeatability measurement, reports it
// through the mesh and goes back to deep sleep.
#include <Arduino.h>
#include <Wire.h>
#include <esp_sleep.h>

#include "EspNowMesh.h"

using namespace mesh;

const uint8_t kUnsetMac[6] = {}; // sleepy::send() fills in our MAC

constexpr int kSdaPin = 5;
constexpr int kSclPin = 6;
constexpr int kBatteryPin = 0; // through a 1:2 divider
constexpr uint8_t kShtAddr = 0x44;
constexpr uint64_t kIntervalUs = 5ULL * 60 * 1000000;       // 5 min
constexpr uint64_t kRetryDiscoveryUs = 60ULL * 1000000;     // 1 min

// CRC-8, polynomial 0x31, init 0xFF (SHT3x datasheet §4.12)
uint8_t shtCrc(const uint8_t *data, int len) {
  uint8_t crc = 0xFF;
  for (int i = 0; i < len; i++) {
    crc ^= data[i];
    for (int b = 0; b < 8; b++) crc = (crc & 0x80) ? (crc << 1) ^ 0x31 : crc << 1;
  }
  return crc;
}

bool readSht30(float &tempC, float &humidity) {
  Wire.beginTransmission(kShtAddr);
  Wire.write(0x2C); // single shot, clock stretching,
  Wire.write(0x06); // high repeatability
  if (Wire.endTransmission() != 0) return false;
  delay(20);

  uint8_t d[6];
  if (Wire.requestFrom(kShtAddr, (uint8_t)6) != 6) return false;
  for (auto &b : d) b = Wire.read();
  if (shtCrc(d, 2) != d[2] || shtCrc(d + 3, 2) != d[5]) return false;

  tempC = -45.0f + 175.0f * ((d[0] << 8) | d[1]) / 65535.0f;
  humidity = 100.0f * ((d[3] << 8) | d[4]) / 65535.0f;
  return true;
}

void sleepFor(uint64_t us) {
  esp_sleep_enable_timer_wakeup(us);
  esp_deep_sleep_start();
}

void setup() {
  Wire.begin(kSdaPin, kSclPin);
  Wire.setClock(400000);

  float t, h;
  if (!readSht30(t, h)) sleepFor(kIntervalUs); // sensor missing or bad CRC: skip this round

  Packet pkt;
  initPacket(pkt, MSG_DATA, kUnsetMac, NODE_TEMP_HUM);
  pkt.value1 = t;
  pkt.value2 = h;
  pkt.battery = analogReadMilliVolts(kBatteryPin) * 2.0f / 1000.0f;

  sleepy::Result r = sleepy::send(pkt);
  sleepFor(r.noParent ? kRetryDiscoveryUs : kIntervalUs);
}

void loop() {} // never reached
