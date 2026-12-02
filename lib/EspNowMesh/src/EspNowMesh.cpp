#include "EspNowMesh.h"

#include <Preferences.h>
#include <esp_mac.h>
#include <esp_wifi.h>

namespace mesh {

// ===========================================================================
// Radio
// ===========================================================================
namespace radio {

const uint8_t kBroadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

bool begin(wifi_power_t txPower) {
  WiFi.mode(WIFI_STA);
  WiFi.setTxPower(txPower);
  return esp_now_init() == ESP_OK && ensurePeer(kBroadcast);
}

void setChannel(uint8_t channel) {
  if (channel < kFirstChannel || channel > kLastChannel) return;
  // Changing channel while the STA is not associated needs promiscuous mode
  // toggled around the call on some IDF versions.
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);
}

uint8_t currentChannel() {
  uint8_t primary = 0;
  wifi_second_chan_t second;
  esp_wifi_get_channel(&primary, &second);
  return primary;
}

void ownMac(uint8_t out[6]) { esp_read_mac(out, ESP_MAC_WIFI_STA); }

namespace {

// ESP-NOW holds at most ESP_NOW_MAX_TOTAL_PEER_NUM (20) peers. A hub or
// repeater answers every node it hears, so peers added just to reply are
// "transient": kept in a small LRU list and evicted when it is full. Peers
// added with ensurePeer() (the parent) are never evicted.
constexpr int kMaxTransientPeers = 16;
struct TransientPeer {
  bool used;
  uint8_t mac[6];
  uint32_t lastUsedMs;
};
TransientPeer gTransient[kMaxTransientPeers];

TransientPeer *findTransient(const uint8_t mac[6]) {
  for (auto &t : gTransient)
    if (t.used && sameMac(t.mac, mac)) return &t;
  return nullptr;
}

bool addPeer(const uint8_t mac[6]) {
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, mac, 6);
  peer.channel = 0; // 0 = whatever channel the radio is on
  peer.encrypt = false;
  return esp_now_add_peer(&peer) == ESP_OK;
}

bool ensureTransientPeer(const uint8_t mac[6]) {
  if (TransientPeer *t = findTransient(mac)) {
    t->lastUsedMs = millis();
    return true;
  }
  if (esp_now_is_peer_exist(mac)) return true; // pinned (parent, broadcast)

  TransientPeer *slot = nullptr;
  for (auto &t : gTransient) {
    if (!t.used) {
      slot = &t;
      break;
    }
    if (!slot || millis() - t.lastUsedMs > millis() - slot->lastUsedMs) slot = &t;
  }
  if (slot->used) {
    esp_now_del_peer(slot->mac);
    slot->used = false;
  }
  if (!addPeer(mac)) return false;
  slot->used = true;
  memcpy(slot->mac, mac, 6);
  slot->lastUsedMs = millis();
  return true;
}

} // namespace

bool ensurePeer(const uint8_t mac[6]) {
  if (TransientPeer *t = findTransient(mac)) {
    t->used = false; // promote to pinned: it stays a peer, just no longer evictable
    return true;
  }
  return esp_now_is_peer_exist(mac) || addPeer(mac);
}

void dropPeer(const uint8_t mac[6]) {
  if (TransientPeer *t = findTransient(mac)) t->used = false;
  if (esp_now_is_peer_exist(mac)) esp_now_del_peer(mac);
}

esp_err_t send(const uint8_t mac[6], const Packet &p) {
  if (!ensureTransientPeer(mac)) return ESP_ERR_ESPNOW_FULL;
  return esp_now_send(mac, reinterpret_cast<const uint8_t *>(&p), sizeof(p));
}

} // namespace radio

// ===========================================================================
// NVS
// ===========================================================================
namespace store {

bool load(const char *ns, ParentLink &out) {
  Preferences prefs;
  if (!prefs.begin(ns, true)) return false;
  bool ok = prefs.getBytesLength("parent") == sizeof(ParentLink) &&
            prefs.getBytes("parent", &out, sizeof(ParentLink)) == sizeof(ParentLink);
  prefs.end();
  return ok && !isZeroMac(out.mac) && out.channel >= kFirstChannel && out.channel <= kLastChannel;
}

void save(const char *ns, const ParentLink &link) {
  Preferences prefs;
  prefs.begin(ns, false);
  prefs.putBytes("parent", &link, sizeof(link));
  prefs.end();
}

void clear(const char *ns) {
  Preferences prefs;
  prefs.begin(ns, false);
  prefs.remove("parent");
  prefs.end();
}

} // namespace store

// ===========================================================================
// Discovery
// ===========================================================================
namespace {

constexpr int kMaxCandidates = 16;
Candidate gCandidates[kMaxCandidates];
volatile int gCandidateCount = 0;
portMUX_TYPE gCandidateLock = portMUX_INITIALIZER_UNLOCKED;
const uint8_t (*gIgnore)[6] = nullptr;
int gIgnoreCount = 0;

void onDiscoveryRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (!isValid(data, len)) return;
  Packet p;
  memcpy(&p, data, sizeof(p));
  if (p.type != MSG_DISCOVERY_ACK) return;
  if (p.node_type != ROLE_HUB && p.node_type != ROLE_REPEATER) return;
  if (p.hop_count >= kMaxHops) return; // joining it would exceed the hop limit
  if (p.channel && (p.channel < kFirstChannel || p.channel > kLastChannel)) return;
  for (int i = 0; i < gIgnoreCount; i++)
    if (sameMac(gIgnore[i], info->src_addr)) return;

  Candidate c;
  memcpy(c.mac, info->src_addr, 6);
  c.rssi = info->rx_ctrl->rssi;
  c.role = p.node_type;
  c.hops = p.hop_count;
  c.channel = p.channel ? p.channel : radio::currentChannel();

  portENTER_CRITICAL(&gCandidateLock);
  gCandidateCount = addCandidate(gCandidates, gCandidateCount, kMaxCandidates, c);
  portEXIT_CRITICAL(&gCandidateLock);
}

} // namespace

bool discoverParent(const Packet &probe, ParentLink &out, int8_t &rssiOut, uint16_t dwellMs,
                    const uint8_t (*ignore)[6], int ignoreCount) {
  gCandidateCount = 0;
  gIgnore = ignore;
  gIgnoreCount = ignoreCount;
  esp_now_register_recv_cb(onDiscoveryRecv);

  for (uint8_t ch = kFirstChannel; ch <= kLastChannel; ch++) {
    radio::setChannel(ch);
    radio::send(radio::kBroadcast, probe);
    delay(dwellMs);
  }

  esp_now_unregister_recv_cb();
  gIgnore = nullptr;
  gIgnoreCount = 0;

  Candidate snapshot[kMaxCandidates];
  portENTER_CRITICAL(&gCandidateLock);
  int n = gCandidateCount;
  memcpy(snapshot, gCandidates, sizeof(Candidate) * n);
  portEXIT_CRITICAL(&gCandidateLock);

  int best = pickBestParent(snapshot, n);
  if (best < 0) return false;

  memcpy(out.mac, snapshot[best].mac, 6);
  out.channel = snapshot[best].channel;
  out.hops = snapshot[best].hops;
  rssiOut = snapshot[best].rssi;
  return true;
}

// ===========================================================================
// Sleepy node
// ===========================================================================
namespace sleepy {
namespace {

constexpr const char *kNs = "mesh_node";

RTC_DATA_ATTR uint16_t rtcSeq = 0;
RTC_DATA_ATTR int8_t rtcLastRssi = -127;
RTC_DATA_ATTR uint8_t rtcFailures = 0;

uint8_t gSelf[6];
uint8_t gParent[6];
volatile bool gGotAck = false;
volatile bool gRepair = false;
volatile int8_t gAckRssi = -127;

void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (!isValid(data, len)) return;
  // Only our parent may ACK us or relay a re-pair request to us. (A MAC is
  // easy to spoof, so this filters noise and casual misuse, not an attacker;
  // see "Security model" in the README.)
  if (!sameMac(info->src_addr, gParent)) return;
  Packet p;
  memcpy(&p, data, sizeof(p));
  if (p.type == MSG_ACK) {
    gAckRssi = info->rx_ctrl->rssi;
    gRepair = (p.flags & FLAG_REPAIR) != 0;
    gGotAck = true;
  } else if (p.type == MSG_RESET_CMD && sameMac(p.origin, gSelf)) {
    gRepair = true;
    gGotAck = true;
  }
}

} // namespace

Result send(Packet &pkt, wifi_power_t txPower) {
  Result r = {};
  radio::ownMac(gSelf);
  if (!radio::begin(txPower)) {
    r.noParent = true;
    return r;
  }

  ParentLink link;
  if (!store::load(kNs, link)) {
    // Random back-off so nodes that power up together don't collide.
    delay(random(100, 1000));
    Packet probe;
    initPacket(probe, MSG_DISCOVERY, gSelf, pkt.node_type);
    int8_t rssi;
    if (!discoverParent(probe, link, rssi)) {
      r.noParent = true;
      return r;
    }
    store::save(kNs, link);
    rtcLastRssi = rssi;
    rtcFailures = 0;
    r.joinedNewParent = true;
  }

  radio::setChannel(link.channel);
  memcpy(gParent, link.mac, 6);
  esp_now_register_recv_cb(onRecv);

  memcpy(pkt.origin, gSelf, 6);
  pkt.magic = kMagic;
  pkt.type = MSG_DATA;
  pkt.hop_count = 0;
  pkt.seq = ++rtcSeq;
  pkt.rssi_to_parent = rtcLastRssi;
  pkt.uptime_ms = millis();
  if (esp_reset_reason() != ESP_RST_DEEPSLEEP) pkt.flags |= FLAG_FRESH_BOOT;

  gGotAck = false;
  gRepair = false;
  radio::send(link.mac, pkt);

  uint32_t start = millis();
  while (!gGotAck && millis() - start < kAckTimeoutMs) delay(5);

  if (gGotAck) {
    r.delivered = true;
    rtcFailures = 0;
    rtcLastRssi = gAckRssi;
    if (gRepair) {
      store::clear(kNs);
      r.repairRequested = true;
    }
  } else if (++rtcFailures >= kMaxSendFailures) {
    // Parent is gone or out of range: next wake runs discovery again.
    store::clear(kNs);
    rtcFailures = 0;
  }
  return r;
}

} // namespace sleepy

const char *macStr(const uint8_t mac[6]) {
  static char buf[4][18];
  static uint8_t idx = 0;
  char *out = buf[idx++ & 3];
  formatMac(mac, out);
  return out;
}

} // namespace mesh
