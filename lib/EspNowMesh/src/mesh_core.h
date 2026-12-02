// mesh_core.h — wire format and pure routing logic.
//
// Nothing in this file depends on Arduino or ESP-IDF, so it can be unit tested
// on the host (see test/test_core). Everything that touches the radio lives in
// EspNowMesh.h.
#pragma once

#include <stdint.h>
#include <string.h>

namespace mesh {

// ---------------------------------------------------------------------------
// Constants
// ---------------------------------------------------------------------------
constexpr uint8_t kMagic = 0xA5;          // first byte of every packet
constexpr uint8_t kMaxHops = 5;           // max repeaters between a node and the hub
constexpr uint8_t kFirstChannel = 1;
constexpr uint8_t kLastChannel = 13;
constexpr uint16_t kAckTimeoutMs = 500;   // how long a sleepy node waits for an ACK
constexpr uint8_t kMaxSendFailures = 3;   // failures before a node forgets its parent
constexpr int kHopPenalty = 10;           // dB a candidate parent loses per hop
constexpr uint8_t kRelayAll = 10;         // MSG_CONTROL index meaning "every relay"
constexpr int kMaxRelays = 4;             // relays one repeater can drive

// ---------------------------------------------------------------------------
// Enums
// ---------------------------------------------------------------------------
enum MsgType : uint8_t {
  MSG_DATA = 0,          // node -> hub: a reading or status report
  MSG_DISCOVERY = 1,     // broadcast: "who can be my parent?"
  MSG_DISCOVERY_ACK = 2, // "I can": sent by the hub or a connected repeater
  MSG_RESET_CMD = 3,     // hub -> node: forget your parent and re-pair
  MSG_PING = 4,          // reserved
  MSG_ACK = 5,           // next hop received and forwarded the packet
  MSG_CONTROL = 6        // hub -> node: e.g. switch a relay
};

enum Role : uint8_t {
  ROLE_HUB = 0,
  ROLE_REPEATER = 1,
  ROLE_SENSOR = 2,
};

// Kept above the Role values so the two never collide in node_type.
enum NodeType : uint8_t {
  NODE_TEMP_HUM = 10, // value1 = °C, value2 = %RH
  NODE_DOOR = 11,     // value1 = 1 open / 0 closed
  NODE_MOTION = 12,
  NODE_LIGHT = 13,
  NODE_RELAY = 21,    // value1 = relay bitmask; also acts as a repeater
};

enum Flags : uint8_t {
  FLAG_FRESH_BOOT = 1 << 0, // DATA: node just powered on (not a deep-sleep wake)
  FLAG_REPAIR = 1 << 1,     // ACK: receiver should forget its parent and re-pair
};

// ---------------------------------------------------------------------------
// Packet — one struct for every message type (67 bytes, ESP-NOW max is 250)
// ---------------------------------------------------------------------------
struct __attribute__((packed)) Packet {
  uint8_t magic;                  // kMagic
  uint8_t type;                   // MsgType
  uint8_t origin[6];              // MAC of the node the packet is about
  uint8_t node_type;              // NodeType, or Role in DISCOVERY_ACK
  uint8_t hop_count;              // repeaters traversed so far
  uint8_t hop_chain[kMaxHops][6]; // their MACs, nearest-to-origin first
  int8_t rssi_to_parent;          // last RSSI the origin saw from its parent

  float value1;
  float value2;
  float battery;                  // volts; mains-powered nodes send 5.0

  uint32_t uptime_ms;
  uint16_t seq;                   // per-origin sequence number
  uint8_t flags;                  // Flags
  uint8_t channel;                // DISCOVERY_ACK: Wi-Fi channel of the sender
  uint8_t reserved[6];
};

static_assert(sizeof(Packet) == 67, "wire format changed");
static_assert(sizeof(Packet) <= 250, "ESP-NOW payload limit");

// ---------------------------------------------------------------------------
// Packet helpers
// ---------------------------------------------------------------------------
inline bool sameMac(const uint8_t *a, const uint8_t *b) { return memcmp(a, b, 6) == 0; }

inline bool isZeroMac(const uint8_t *m) {
  static const uint8_t zero[6] = {0};
  return sameMac(m, zero);
}

inline void initPacket(Packet &p, MsgType type, const uint8_t origin[6], uint8_t nodeType) {
  memset(&p, 0, sizeof(p));
  p.magic = kMagic;
  p.type = type;
  memcpy(p.origin, origin, 6);
  p.node_type = nodeType;
}

// Raw bytes from the radio -> is this one of ours?
inline bool isValid(const uint8_t *data, int len) {
  return data != nullptr && len == (int)sizeof(Packet) && data[0] == kMagic;
}

// True if `mac` already forwarded this packet (routing loop).
inline bool inHopChain(const Packet &p, const uint8_t mac[6]) {
  for (uint8_t i = 0; i < p.hop_count && i < kMaxHops; i++)
    if (sameMac(p.hop_chain[i], mac)) return true;
  return false;
}

// Record that `mac` is forwarding the packet. Fails when the path is full.
inline bool appendHop(Packet &p, const uint8_t mac[6]) {
  if (p.hop_count >= kMaxHops) return false;
  memcpy(p.hop_chain[p.hop_count], mac, 6);
  p.hop_count++;
  return true;
}

// ---------------------------------------------------------------------------
// Parent selection
// ---------------------------------------------------------------------------
struct Candidate {
  uint8_t mac[6];
  int8_t rssi;
  uint8_t role;
  uint8_t hops;    // candidate's distance to the hub (hub = 0)
  uint8_t channel;
};

// Strong signal is good, every extra hop costs kHopPenalty dB.
inline int parentScore(int8_t rssi, uint8_t hops) { return rssi - hops * kHopPenalty; }

// Index of the best candidate, or -1 if there is none.
inline int pickBestParent(const Candidate *c, int n) {
  int best = -1;
  for (int i = 0; i < n; i++) {
    if (best < 0 || parentScore(c[i].rssi, c[i].hops) > parentScore(c[best].rssi, c[best].hops))
      best = i;
  }
  return best;
}

// Keep one entry per MAC (a parent can answer on more than one sweep step).
// Returns the new count. Keeps the stronger reading on duplicates.
inline int addCandidate(Candidate *list, int n, int cap, const Candidate &c) {
  for (int i = 0; i < n; i++) {
    if (sameMac(list[i].mac, c.mac)) {
      if (c.rssi > list[i].rssi) list[i] = c;
      return n;
    }
  }
  if (n < cap) list[n++] = c;
  return n;
}

// ---------------------------------------------------------------------------
// Duplicate filter (hub side)
// ---------------------------------------------------------------------------
// A packet can reach the hub twice, e.g. when a node retries after a lost ACK.
// Same origin + same seq within `windowMs` is treated as a duplicate.
template <int N> class DedupFilter {
public:
  bool isDuplicate(const uint8_t mac[6], uint16_t seq, uint32_t nowMs, uint32_t windowMs = 5000) {
    int freeSlot = -1, oldest = 0;
    for (int i = 0; i < N; i++) {
      if (!used_[i]) {
        if (freeSlot < 0) freeSlot = i;
        continue;
      }
      if (sameMac(mac_[i], mac)) {
        bool dup = seq_[i] == seq && (nowMs - at_[i]) < windowMs;
        seq_[i] = seq;
        at_[i] = nowMs;
        return dup;
      }
      if (at_[i] < at_[oldest]) oldest = i;
    }
    int slot = freeSlot >= 0 ? freeSlot : oldest;
    used_[slot] = true;
    memcpy(mac_[slot], mac, 6);
    seq_[slot] = seq;
    at_[slot] = nowMs;
    return false;
  }

private:
  bool used_[N] = {};
  uint8_t mac_[N][6] = {};
  uint16_t seq_[N] = {};
  uint32_t at_[N] = {};
};

// ---------------------------------------------------------------------------
// Misc
// ---------------------------------------------------------------------------
// RSSI (dBm) -> rough link quality 0..100 %
inline int rssiToQuality(int8_t rssi) {
  if (rssi >= -50) return 100;
  if (rssi <= -100) return 0;
  return 2 * (rssi + 100);
}

// "AA:BB:CC:DD:EE:FF" -> bytes. Accepts ':' or '-' separators.
inline bool parseMac(const char *s, uint8_t out[6]) {
  if (s == nullptr) return false;
  for (int i = 0; i < 6; i++) {
    unsigned v = 0;
    for (int d = 0; d < 2; d++) {
      char ch = *s++;
      v <<= 4;
      if (ch >= '0' && ch <= '9') v |= ch - '0';
      else if (ch >= 'a' && ch <= 'f') v |= ch - 'a' + 10;
      else if (ch >= 'A' && ch <= 'F') v |= ch - 'A' + 10;
      else return false;
    }
    out[i] = (uint8_t)v;
    if (i < 5) {
      if (*s != ':' && *s != '-') return false;
      s++;
    }
  }
  return *s == '\0';
}

// Strict parsing of a relay command from user input (serial console, HTTP):
// relay is "all" or a single digit 0..kMaxRelays-1, on is exactly "0" or "1".
// Anything else is rejected rather than coerced into a valid command.
inline bool parseRelayCommand(const char *relay, const char *on, uint8_t &idx, bool &turnOn) {
  if (relay == nullptr || on == nullptr) return false;
  if (strcmp(relay, "all") == 0) idx = kRelayAll;
  else if (relay[0] >= '0' && relay[0] < '0' + kMaxRelays && relay[1] == '\0') idx = relay[0] - '0';
  else return false;
  if (strcmp(on, "1") == 0) turnOn = true;
  else if (strcmp(on, "0") == 0) turnOn = false;
  else return false;
  return true;
}

inline void formatMac(const uint8_t mac[6], char out[18]) {
  static const char hex[] = "0123456789ABCDEF";
  for (int i = 0; i < 6; i++) {
    out[i * 3] = hex[mac[i] >> 4];
    out[i * 3 + 1] = hex[mac[i] & 0xF];
    out[i * 3 + 2] = (i < 5) ? ':' : '\0';
  }
}

} // namespace mesh
