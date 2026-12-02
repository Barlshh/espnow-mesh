// Door sensor — reed switch on a battery-powered ESP32-C3.
//
// Sleeps until the door changes state (GPIO wake-up) or the heartbeat timer
// fires, reports once through the mesh, and goes back to sleep. Everything
// mesh-related (parent lookup, discovery, ACK, self-healing) is in
// mesh::sleepy::send().
#include <Arduino.h>
#include <driver/gpio.h>
#include <esp_sleep.h>

#include "EspNowMesh.h"

using namespace mesh;

const uint8_t kUnsetMac[6] = {}; // sleepy::send() fills in our MAC

constexpr gpio_num_t kReedPin = GPIO_NUM_2; // to GND when the magnet is near (door closed)
constexpr int kBatteryPin = 0;              // through a 1:2 divider
constexpr int kLedPin = 8;                  // active LOW
constexpr uint64_t kHeartbeatUs = 6ULL * 60 * 60 * 1000000;    // 6 h
constexpr uint64_t kRetryDiscoveryUs = 60ULL * 1000000;        // 1 min

float readBattery() { return analogReadMilliVolts(kBatteryPin) * 2.0f / 1000.0f; }

void blink(int times, int ms) {
  for (int i = 0; i < times; i++) {
    digitalWrite(kLedPin, LOW);
    delay(ms);
    digitalWrite(kLedPin, HIGH);
    delay(ms);
  }
}

void sleepUntilChange(int doorLevel, uint64_t timerUs) {
  // Keep the pull-up alive during sleep, wake on the opposite level.
  gpio_hold_en(kReedPin);
  esp_deep_sleep_enable_gpio_wakeup(1ULL << kReedPin, doorLevel == LOW ? ESP_GPIO_WAKEUP_GPIO_HIGH
                                                                       : ESP_GPIO_WAKEUP_GPIO_LOW);
  esp_sleep_enable_timer_wakeup(timerUs);
  esp_deep_sleep_start();
}

void setup() {
  gpio_hold_dis(kReedPin);
  pinMode(kLedPin, OUTPUT);
  digitalWrite(kLedPin, HIGH);
  pinMode(kReedPin, INPUT_PULLUP);
  delay(20);

  int level = digitalRead(kReedPin);

  Packet pkt;
  initPacket(pkt, MSG_DATA, kUnsetMac, NODE_DOOR);
  pkt.value1 = (level == HIGH) ? 1.0f : 0.0f; // 1 = open
  pkt.battery = readBattery();

  sleepy::Result r = sleepy::send(pkt);

  if (r.joinedNewParent) blink(3, 150);
  if (r.repairRequested) blink(5, 80);
  if (r.noParent) sleepUntilChange(level, kRetryDiscoveryUs);
  if (!r.delivered) blink(2, 60);

  // The door moved while we were talking: report again right away.
  if (digitalRead(kReedPin) != level) ESP.restart();

  sleepUntilChange(level, kHeartbeatUs);
}

void loop() {} // never reached
