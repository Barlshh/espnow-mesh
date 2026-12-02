// Repeater — mains-powered node that extends the mesh.
//
// * Finds the best parent (hub or another repeater) and stays on its channel.
// * Forwards DATA from its children upward and ACKs them.
// * Re-broadcasts CONTROL / RESET packets heard from its own parent downward.
// * Optionally drives up to 4 relays with local wall switches (RELAY_COUNT),
//   reporting their state as a NODE_RELAY every few seconds (= heartbeat).
//
// Self-healing: three failed sends to the parent, a re-pair request, or a
// routing loop sends the repeater back to discovery.
#include <Arduino.h>
#include <Preferences.h>
#include <esp_now.h>

#include <cmath>

#include "EspNowMesh.h"

#ifndef RELAY_COUNT
#define RELAY_COUNT 4
#endif
static_assert(RELAY_COUNT >= 0 && RELAY_COUNT <= mesh::kMaxRelays, "RELAY_COUNT must be 0..4");

using namespace mesh;

// ---------------------------------------------------------------------------
// Hardware (ESP32-C3 SuperMini)
// ---------------------------------------------------------------------------
constexpr int kLedPin = 8;
constexpr int kRelayPins[kMaxRelays] = {0, 1, 2, 3};  // active-LOW relay module
constexpr int kSwitchPins[kMaxRelays] = {4, 5, 6, 7}; // external pull-up + RC filter, switch to GND
constexpr uint32_t kDebounceMs = 50;
constexpr uint32_t kStatusIntervalMs = 5000;

bool relayOn[4] = {};
int lastReading[4] = {HIGH, HIGH, HIGH, HIGH};
int stableState[4] = {HIGH, HIGH, HIGH, HIGH};
uint32_t lastChange[4] = {};
Preferences relayPrefs;

// ---------------------------------------------------------------------------
// Mesh state
// ---------------------------------------------------------------------------
constexpr const char *kNs = "mesh_rep";

enum class State { Discovery, Connected };
State state = State::Discovery;

uint8_t selfMac[6];
ParentLink parent;
uint8_t myHops = 1; // distance to the hub
int8_t parentRssi = -127;
uint16_t seq = 0;
bool freshBoot = true;
uint8_t sendFailures = 0; // counted in onSent(), reset in loop(); a lost update only delays rediscovery
volatile bool parentLost = false;

// Nodes that recently sent us DATA. When we lose our parent we must not pick
// one of them, or we would build a loop.
struct Child {
  uint8_t mac[6];
  uint32_t lastSeenMs;
};
constexpr int kMaxChildren = 16;
constexpr uint32_t kChildMemoryMs = 10UL * 60 * 1000;
Child children[kMaxChildren];
int childCount = 0;

// A parent that bounced our own data back at us; skipped on the next sweep.
uint8_t avoidMac[6];
bool avoid = false;

uint32_t packetsForwarded = 0, packetsDropped = 0;

// ---------------------------------------------------------------------------
// Relays
// ---------------------------------------------------------------------------
void applyRelay(int i) { digitalWrite(kRelayPins[i], relayOn[i] ? LOW : HIGH); }

void saveRelays() {
  uint8_t mask = 0;
  for (int i = 0; i < RELAY_COUNT; i++) mask |= relayOn[i] << i;
  relayPrefs.putUChar("mask", mask);
}

void loadRelays() {
  uint8_t mask = relayPrefs.getUChar("mask", 0);
  for (int i = 0; i < RELAY_COUNT; i++) {
    relayOn[i] = mask & (1 << i);
    applyRelay(i);
  }
}

// ---------------------------------------------------------------------------
// Upstream status (also serves as heartbeat)
// ---------------------------------------------------------------------------
void sendStatus() {
  if (state != State::Connected) return;
  Packet p;
  initPacket(p, MSG_DATA, selfMac, NODE_RELAY);
  uint8_t mask = 0;
  for (int i = 0; i < RELAY_COUNT; i++) mask |= relayOn[i] << i;
  p.value1 = mask;
  p.value2 = RELAY_COUNT;
  p.battery = 5.0f; // mains powered
  p.rssi_to_parent = parentRssi;
  p.seq = ++seq;
  p.uptime_ms = millis();
  if (freshBoot) p.flags |= FLAG_FRESH_BOOT;
  freshBoot = false;
  radio::send(parent.mac, p);
}

// ---------------------------------------------------------------------------
// Callbacks — keep them short, they run in the Wi-Fi task
// ---------------------------------------------------------------------------
struct Rx {
  Packet pkt;
  uint8_t src[6];
  int8_t rssi;
};
QueueHandle_t rxQueue;

void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (!isValid(data, len)) return;
  Rx rx;
  memcpy(&rx.pkt, data, sizeof(Packet));
  memcpy(rx.src, info->src_addr, 6);
  rx.rssi = info->rx_ctrl->rssi;
  xQueueSend(rxQueue, &rx, 0);
}

// IDF 5.5 signature. (Casting an old-style (mac, status) callback compiles but
// receives a wifi_tx_info_t*, so a MAC comparison on it never matches.)
void onSent(const esp_now_send_info_t *info, esp_now_send_status_t status) {
  if (state != State::Connected || !info || !sameMac(info->des_addr, parent.mac)) return;
  if (status == ESP_NOW_SEND_SUCCESS) {
    sendFailures = 0;
  } else if (++sendFailures >= kMaxSendFailures) {
    parentLost = true;
  }
}

// ---------------------------------------------------------------------------
// Parent management
// ---------------------------------------------------------------------------
void dropParent(const char *why) {
  Serial.printf("[rep] leaving parent %s: %s\n", macStr(parent.mac), why);
  radio::dropPeer(parent.mac);
  store::clear(kNs);
  memset(&parent, 0, sizeof(parent));
  state = State::Discovery;
  sendFailures = 0;
  parentLost = false;
}

void connectTo(const ParentLink &link, int8_t rssi) {
  parent = link;
  parentRssi = rssi;
  myHops = link.hops + 1;
  radio::setChannel(link.channel);
  radio::ensurePeer(link.mac);
  state = State::Connected;
  sendFailures = 0;
  Serial.printf("[rep] parent %s, channel %u, %u hop(s) to hub\n", macStr(link.mac), link.channel,
                myHops);
  sendStatus();
}

void runDiscovery() {
  uint8_t ignore[kMaxChildren + 1][6];
  int n = 0;
  for (int i = 0; i < childCount; i++)
    if (millis() - children[i].lastSeenMs < kChildMemoryMs) memcpy(ignore[n++], children[i].mac, 6);
  if (avoid) memcpy(ignore[n++], avoidMac, 6);

  Packet probe;
  initPacket(probe, MSG_DISCOVERY, selfMac, NODE_RELAY);
  ParentLink link;
  int8_t rssi;
  bool found = discoverParent(probe, link, rssi, 100, ignore, n);
  esp_now_register_recv_cb(onRecv); // discovery borrowed the callback

  if (found) {
    avoid = false;
    store::save(kNs, link);
    connectTo(link, rssi);
  }
}

void rememberChild(const uint8_t mac[6]) {
  for (int i = 0; i < childCount; i++) {
    if (sameMac(children[i].mac, mac)) {
      children[i].lastSeenMs = millis();
      return;
    }
  }
  int slot;
  if (childCount < kMaxChildren) {
    slot = childCount++;
  } else { // full: replace the one we heard from least recently
    slot = 0;
    for (int i = 1; i < childCount; i++)
      if (children[i].lastSeenMs < children[slot].lastSeenMs) slot = i;
  }
  memcpy(children[slot].mac, mac, 6);
  children[slot].lastSeenMs = millis();
}

// ---------------------------------------------------------------------------
// Packet handling
// ---------------------------------------------------------------------------
void handleControl(const Packet &p) {
  // Range-check the float before converting: out-of-range float -> int is UB.
  if (!std::isfinite(p.value1) || p.value1 < 0 || p.value1 > kRelayAll) return;
  bool on = p.value2 > 0.5f;
  int idx = (int)p.value1;
  if (idx == kRelayAll) {
    for (int i = 0; i < RELAY_COUNT; i++) {
      relayOn[i] = on;
      applyRelay(i);
    }
  } else if (idx >= 0 && idx < RELAY_COUNT) {
    relayOn[idx] = on;
    applyRelay(idx);
  } else {
    return;
  }
  saveRelays();
  sendStatus(); // confirms the new state to the hub
}

void handle(const Rx &rx) {
  const Packet &p = rx.pkt;
  bool fromParent = state == State::Connected && sameMac(rx.src, parent.mac);
  if (fromParent) parentRssi = rx.rssi;

  // Addressed to us. Commands travel down the tree, so they must arrive from
  // our parent. (MACs can be spoofed: this filters stray traffic, it is not
  // authentication; see "Security model" in the README.)
  if (sameMac(p.origin, selfMac) && (p.type == MSG_CONTROL || p.type == MSG_RESET_CMD)) {
    if (!fromParent) return;
    if (p.type == MSG_CONTROL) handleControl(p);
    else dropParent("re-pair requested");
    return;
  }

  switch (p.type) {
  case MSG_ACK:
    if (fromParent && (p.flags & FLAG_REPAIR)) dropParent("re-pair requested");
    return;

  case MSG_DISCOVERY:
    // Only offer ourselves as a parent while we have a path to the hub.
    if (state == State::Connected) {
      Packet ack;
      initPacket(ack, MSG_DISCOVERY_ACK, selfMac, ROLE_REPEATER);
      ack.hop_count = myHops;
      ack.channel = parent.channel;
      radio::send(rx.src, ack);
    }
    return;

  case MSG_DATA: {
    if (state != State::Connected) return; // no ACK -> child will look elsewhere
    if (fromParent) {
      // Our parent is sending *its* data to us: it picked us as its parent.
      memcpy(avoidMac, parent.mac, 6);
      avoid = true;
      dropParent("parent uses us as its parent (loop)");
      return;
    }
    Packet fwd = p;
    if (inHopChain(fwd, selfMac) || !appendHop(fwd, selfMac)) {
      packetsDropped++;
      return;
    }
    if (radio::send(parent.mac, fwd) == ESP_OK) {
      packetsForwarded++;
      rememberChild(rx.src);
      Packet ack;
      initPacket(ack, MSG_ACK, selfMac, ROLE_REPEATER);
      radio::send(rx.src, ack);
    }
    return;
  }

  case MSG_CONTROL:
  case MSG_RESET_CMD: {
    // Downstream: only relay what our parent sent, otherwise siblings and
    // children would bounce the same broadcast around the mesh.
    if (!fromParent) return;
    Packet fwd = p;
    if (inHopChain(fwd, selfMac) || !appendHop(fwd, selfMac)) return;
    radio::send(radio::kBroadcast, fwd);
    return;
  }

  default:
    return;
  }
}

// ---------------------------------------------------------------------------
void pollSwitches() {
  for (int i = 0; i < RELAY_COUNT; i++) {
    int reading = digitalRead(kSwitchPins[i]);
    if (reading != lastReading[i]) lastChange[i] = millis();
    lastReading[i] = reading;
    if (millis() - lastChange[i] > kDebounceMs && reading != stableState[i]) {
      stableState[i] = reading;
      if (reading == LOW) { // press = falling edge
        relayOn[i] = !relayOn[i];
        applyRelay(i);
        saveRelays();
        sendStatus();
      }
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(kLedPin, OUTPUT);
  digitalWrite(kLedPin, HIGH);
  relayPrefs.begin("relays", false);
  for (int i = 0; i < RELAY_COUNT; i++) {
    pinMode(kRelayPins[i], OUTPUT);
    pinMode(kSwitchPins[i], INPUT);
  }
  loadRelays(); // restore state after a power cut

  rxQueue = xQueueCreate(32, sizeof(Rx));
  if (!radio::begin(WIFI_POWER_19_5dBm)) ESP.restart();
  radio::ownMac(selfMac);
  esp_now_register_recv_cb(onRecv);
  esp_now_register_send_cb(onSent);
  Serial.printf("[rep] %s booting\n", macStr(selfMac));

  ParentLink saved;
  if (store::load(kNs, saved)) connectTo(saved, -127);
}

void loop() {
  if (state == State::Discovery) {
    runDiscovery();
    if (state == State::Discovery) {
      digitalWrite(kLedPin, !digitalRead(kLedPin)); // blink while searching
      uint32_t until = millis() + 2000;
      while (millis() < until) {
        pollSwitches(); // local switches keep working without a parent
        delay(5);
      }
    }
    return;
  }

  if (parentLost) dropParent("3 sends failed");

  Rx rx;
  while (xQueueReceive(rxQueue, &rx, 0) == pdTRUE) handle(rx);

  pollSwitches();

  static uint32_t lastStatus = 0;
  if (millis() - lastStatus > kStatusIntervalMs) {
    lastStatus = millis();
    sendStatus();
  }
  delay(2);
}
