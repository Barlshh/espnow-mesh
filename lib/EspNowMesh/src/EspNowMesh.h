// EspNowMesh.h — radio, persistence and discovery helpers shared by every node.
#pragma once

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>

#include "mesh_core.h"

namespace mesh {

// ---------------------------------------------------------------------------
// Radio
// ---------------------------------------------------------------------------
namespace radio {

extern const uint8_t kBroadcast[6];

// Puts Wi-Fi in STA mode (without connecting) and starts ESP-NOW.
bool begin(wifi_power_t txPower = WIFI_POWER_19_5dBm);

void setChannel(uint8_t channel);
uint8_t currentChannel();
void ownMac(uint8_t out[6]);

// Adds `mac` as an unencrypted peer on the current channel if it is not one yet.
bool ensurePeer(const uint8_t mac[6]);
void dropPeer(const uint8_t mac[6]);

esp_err_t send(const uint8_t mac[6], const Packet &p);

} // namespace radio

// ---------------------------------------------------------------------------
// Parent link, stored in NVS so it survives deep sleep and power loss
// ---------------------------------------------------------------------------
struct ParentLink {
  uint8_t mac[6];
  uint8_t channel;
  uint8_t hops; // parent's distance to the hub
};

namespace store {
bool load(const char *ns, ParentLink &out);
void save(const char *ns, const ParentLink &link);
void clear(const char *ns);
} // namespace store

// ---------------------------------------------------------------------------
// Discovery
// ---------------------------------------------------------------------------
// Blocking sweep over channels 1..13: broadcasts `probe` (a MSG_DISCOVERY) on
// each one, collects every DISCOVERY_ACK and returns the best parent by
// parentScore(). MACs in `ignore` are skipped (e.g. a repeater's own children).
//
// While it runs it owns the ESP-NOW receive callback; callers must register
// their own callback again afterwards.
bool discoverParent(const Packet &probe, ParentLink &out, int8_t &rssiOut,
                    uint16_t dwellMs = 100, const uint8_t (*ignore)[6] = nullptr,
                    int ignoreCount = 0);

// ---------------------------------------------------------------------------
// Sleepy node: one call = one reading delivered (or not) through the mesh
// ---------------------------------------------------------------------------
namespace sleepy {

struct Result {
  bool delivered;       // got an ACK from the parent
  bool noParent;        // discovery found nobody; try again later
  bool joinedNewParent; // discovery ran during this call
  bool repairRequested; // hub asked us to re-pair; parent was forgotten
};

// Fills origin, seq, rssi_to_parent, uptime and FLAG_FRESH_BOOT in `pkt`,
// finds (or recalls) a parent, sends, waits for the ACK and applies the
// self-healing rules: kMaxSendFailures misses in a row -> forget the parent.
// State that must survive deep sleep is kept in RTC memory.
Result send(Packet &pkt, wifi_power_t txPower = WIFI_POWER_15dBm);

} // namespace sleepy

// "AA:BB:CC:DD:EE:FF" in a rotating static buffer (safe for a few calls per printf).
const char *macStr(const uint8_t mac[6]);

} // namespace mesh
