// Hub — mesh coordinator.
//
// * Answers discovery, ACKs every packet it receives, keeps a node table.
// * Sends relay commands and re-pair requests down the mesh.
// * Interfaces: serial console (always) and a small web UI + JSON API
//   (when src/hub/secrets.h provides Wi-Fi credentials).
//
// The ESP-NOW callback runs in the Wi-Fi task, so it only copies the packet
// into a queue; all real work happens in loop().
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>

#include <cmath>

#include "EspNowMesh.h"

#if __has_include("secrets.h")
#include "secrets.h"
#define HUB_HAS_WIFI 1
#include <WebServer.h>
#if !defined(HUB_WEB_USER) || !defined(HUB_WEB_PASS)
#error "secrets.h must define HUB_WEB_USER and HUB_WEB_PASS (see secrets.example.h)"
#endif
#else
#define HUB_HAS_WIFI 0
#endif

#ifndef MESH_CHANNEL
#define MESH_CHANNEL 1 // used only when the hub is not on Wi-Fi
#endif

using namespace mesh;

// ---------------------------------------------------------------------------
// Node table
// ---------------------------------------------------------------------------
constexpr int kMaxNodes = 32;

struct Node {
  bool used;
  bool online;
  uint8_t mac[6];
  uint8_t type;
  uint8_t hops;
  uint8_t path[kMaxHops][6]; // repeaters, nearest-to-node first
  int8_t rssi;               // node -> its parent
  float value1, value2, battery;
  uint32_t lastSeenMs;
  uint32_t packets;
};

Node nodes[kMaxNodes];
DedupFilter<kMaxNodes> dedup;
uint8_t selfMac[6];
uint16_t hubSeq = 0;

// Re-pair requests for nodes that are asleep: delivered in the ACK to their
// next report (only works when that node talks to the hub directly).
constexpr int kMaxPendingRepair = 4;
uint8_t pendingRepair[kMaxPendingRepair][6];
int pendingRepairCount = 0;

uint32_t timeoutFor(uint8_t type) {
  switch (type) {
  case NODE_RELAY: return 30UL * 1000;             // heartbeat every 5 s
  case NODE_TEMP_HUM: return 20UL * 60 * 1000;     // reports every 5 min
  case NODE_DOOR: return 13UL * 60 * 60 * 1000;    // heartbeat every 6 h
  default: return 30UL * 60 * 1000;
  }
}

Node *findNode(const uint8_t mac[6], bool create) {
  Node *freeSlot = nullptr;
  Node *oldestOffline = nullptr;
  for (auto &n : nodes) {
    if (n.used && sameMac(n.mac, mac)) return &n;
    if (!n.used && !freeSlot) freeSlot = &n;
    if (n.used && !n.online &&
        (!oldestOffline || millis() - n.lastSeenMs > millis() - oldestOffline->lastSeenMs))
      oldestOffline = &n;
  }
  if (!freeSlot) freeSlot = oldestOffline; // table full: recycle the longest-silent offline node
  if (!create || !freeSlot) return nullptr;
  memset(freeSlot, 0, sizeof(Node));
  freeSlot->used = true;
  memcpy(freeSlot->mac, mac, 6);
  return freeSlot;
}

const char *typeName(uint8_t t) {
  switch (t) {
  case NODE_TEMP_HUM: return "temp_hum";
  case NODE_DOOR: return "door";
  case NODE_MOTION: return "motion";
  case NODE_LIGHT: return "light";
  case NODE_RELAY: return "relay";
  default: return "unknown";
  }
}

// ---------------------------------------------------------------------------
// Receive path
// ---------------------------------------------------------------------------
struct Rx {
  Packet pkt;
  uint8_t src[6]; // immediate sender (the origin itself or the last repeater)
  int8_t rssi;
};

QueueHandle_t rxQueue;

void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (!isValid(data, len)) return;
  Rx rx;
  memcpy(&rx.pkt, data, sizeof(Packet));
  memcpy(rx.src, info->src_addr, 6);
  rx.rssi = info->rx_ctrl->rssi;
  xQueueSend(rxQueue, &rx, 0); // drop if full rather than block the Wi-Fi task
}

bool takePendingRepair(const uint8_t mac[6]) {
  for (int i = 0; i < pendingRepairCount; i++) {
    if (sameMac(pendingRepair[i], mac)) {
      memmove(pendingRepair[i], pendingRepair[i + 1], (pendingRepairCount - i - 1) * 6);
      pendingRepairCount--;
      return true;
    }
  }
  return false;
}

void sendDiscoveryAck(const uint8_t to[6]) {
  Packet ack;
  initPacket(ack, MSG_DISCOVERY_ACK, selfMac, ROLE_HUB);
  ack.hop_count = 0;
  ack.channel = radio::currentChannel();
  radio::send(to, ack);
}

void sendAck(const uint8_t to[6], bool repair) {
  Packet ack;
  initPacket(ack, MSG_ACK, selfMac, ROLE_HUB);
  if (repair) ack.flags |= FLAG_REPAIR;
  radio::send(to, ack);
}

void printNodeJson(Print &out, const Node &n);

void handle(const Rx &rx) {
  const Packet &p = rx.pkt;

  if (p.type == MSG_DISCOVERY) {
    sendDiscoveryAck(rx.src);
    return;
  }
  if (p.type != MSG_DATA) return;
  // Readings arrive over an unauthenticated radio: never let NaN/Inf reach
  // the node table, the JSON output or the dashboard.
  if (!std::isfinite(p.value1) || !std::isfinite(p.value2) || !std::isfinite(p.battery)) return;

  // Accept first, then ACK: a node we cannot store gets no ACK and will look
  // for another parent. Duplicates are still ACKed, because the sender most
  // likely retried after our previous ACK was lost.
  bool duplicate = dedup.isDuplicate(p.origin, p.seq, millis());
  Node *n = duplicate ? nullptr : findNode(p.origin, true);
  if (!duplicate && !n) {
    Serial.println("[hub] node table full");
    return;
  }

  // ACK the hop that handed us the packet, not the origin: in a multi-hop
  // path the origin is out of our radio range.
  bool directLink = sameMac(rx.src, p.origin);
  sendAck(rx.src, directLink && takePendingRepair(p.origin));
  if (duplicate) return;
  n->online = true;
  n->type = p.node_type;
  n->hops = p.hop_count;
  memcpy(n->path, p.hop_chain, sizeof(n->path));
  n->rssi = directLink ? rx.rssi : p.rssi_to_parent;
  n->value1 = p.value1;
  n->value2 = p.value2;
  n->battery = p.battery;
  n->lastSeenMs = millis();
  n->packets++;

  printNodeJson(Serial, *n);
  Serial.println();
}

void checkTimeouts() {
  for (auto &n : nodes) {
    if (n.used && n.online && millis() - n.lastSeenMs > timeoutFor(n.type)) {
      n.online = false;
      Serial.printf("[hub] %s went offline\n", macStr(n.mac));
    }
  }
}

// ---------------------------------------------------------------------------
// Commands sent down the mesh
// ---------------------------------------------------------------------------
// Downstream traffic is broadcast; each repeater re-broadcasts what it hears
// from its own parent until the addressed node picks it up.
void sendControl(const uint8_t target[6], uint8_t relay, bool on) {
  Packet p;
  initPacket(p, MSG_CONTROL, target, NODE_RELAY);
  p.value1 = relay;
  p.value2 = on ? 1.0f : 0.0f;
  p.seq = ++hubSeq;
  radio::send(radio::kBroadcast, p);
}

// Returns false if the queue for sleeping nodes is full.
bool requestRepair(const uint8_t target[6]) {
  Packet p;
  initPacket(p, MSG_RESET_CMD, target, 0);
  p.seq = ++hubSeq;
  radio::send(radio::kBroadcast, p); // reaches nodes that are awake
  for (int i = 0; i < pendingRepairCount; i++)
    if (sameMac(pendingRepair[i], target)) return true; // already queued
  if (pendingRepairCount >= kMaxPendingRepair) return false;
  memcpy(pendingRepair[pendingRepairCount++], target, 6);
  return true;
}

// ---------------------------------------------------------------------------
// Output
// ---------------------------------------------------------------------------
void printNodeJson(Print &out, const Node &n) {
  out.printf("{\"mac\":\"%s\",\"type\":\"%s\",\"online\":%s,\"hops\":%u,\"path\":[",
             macStr(n.mac), typeName(n.type), n.online ? "true" : "false", n.hops);
  for (int i = 0; i < n.hops && i < kMaxHops; i++)
    out.printf("%s\"%s\"", i ? "," : "", macStr(n.path[i]));
  out.printf("],\"rssi\":%d,\"quality\":%d,\"value1\":%.2f,\"value2\":%.2f,"
             "\"battery\":%.2f,\"age_s\":%lu,\"packets\":%lu}",
             n.rssi, rssiToQuality(n.rssi), n.value1, n.value2, n.battery,
             (unsigned long)((millis() - n.lastSeenMs) / 1000), (unsigned long)n.packets);
}

void printNodes(Print &out) {
  out.print('[');
  bool first = true;
  for (auto &n : nodes) {
    if (!n.used) continue;
    if (!first) out.print(',');
    printNodeJson(out, n);
    first = false;
  }
  out.print(']');
}

// ---------------------------------------------------------------------------
// Serial console
// ---------------------------------------------------------------------------
//   nodes                      list the node table as JSON
//   relay <mac> <idx|all> <0|1>
//   repair <mac>
void handleSerial() {
  static char line[96];
  static size_t len = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') {
      if (len < sizeof(line) - 1) line[len++] = c;
      continue;
    }
    if (len == 0) continue;
    line[len] = '\0';
    len = 0;

    char *cmd = strtok(line, " ");
    char *a = strtok(nullptr, " ");
    char *b = strtok(nullptr, " ");
    char *c3 = strtok(nullptr, " ");
    uint8_t mac[6], idx;
    bool on;
    if (!cmd) continue; // line was only spaces

    if (!strcmp(cmd, "nodes")) {
      printNodes(Serial);
      Serial.println();
    } else if (!strcmp(cmd, "relay") && parseMac(a, mac) && parseRelayCommand(b, c3, idx, on)) {
      sendControl(mac, idx, on);
      Serial.println("ok");
    } else if (!strcmp(cmd, "repair") && parseMac(a, mac)) {
      Serial.println(requestRepair(mac) ? "ok" : "repair queue full, try later");
    } else {
      Serial.println("commands: nodes | relay <mac> <idx|all> <0|1> | repair <mac>");
    }
  }
}

// ---------------------------------------------------------------------------
// Web UI (only with Wi-Fi credentials)
// ---------------------------------------------------------------------------
#if HUB_HAS_WIFI
WebServer server(80);
bool webEnabled = true;

// Every handler starts with this. Digest auth keeps the password off the
// wire, but plain HTTP is still readable on the LAN: see "Security model".
bool authorised() {
  if (server.authenticate(HUB_WEB_USER, HUB_WEB_PASS)) return true;
  server.requestAuthentication(DIGEST_AUTH, "espnow-mesh");
  return false;
}

// Commands must come from our own dashboard (or a non-browser client that
// sends no Origin), not from some other web page the user has open.
bool sameOrigin() {
  String origin = server.header("Origin");
  if (origin.isEmpty() || origin == "http://" + WiFi.localIP().toString()) return true;
  server.send(403, "text/plain", "cross-origin request refused");
  return false;
}

const char kIndexHtml[] PROGMEM = R"HTML(<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>espnow-mesh hub</title>
<style>
body{font:14px system-ui,sans-serif;margin:2rem;color:#222}
table{border-collapse:collapse;width:100%}td,th{padding:.4rem .6rem;border-bottom:1px solid #ddd;text-align:left}
.off{color:#999}code{font-size:12px}
</style></head><body>
<h1>espnow-mesh</h1><p id="s"></p>
<table><thead><tr><th>Node</th><th>Type</th><th>Path to hub</th><th>Link</th><th>Value</th><th>Battery</th><th>Seen</th></tr></thead>
<tbody id="t"></tbody></table>
<script>
async function r(){
 const n=await (await fetch('/api/nodes')).json();
 document.getElementById('s').textContent=n.filter(x=>x.online).length+' of '+n.length+' nodes online';
 document.getElementById('t').innerHTML=n.map(x=>`<tr class="${x.online?'':'off'}">
 <td><code>${x.mac}</code></td><td>${x.type}</td>
 <td><code>${[x.mac,...x.path,'HUB'].join(' → ')}</code></td>
 <td>${x.quality}% (${x.rssi} dBm)</td>
 <td>${x.type=='door'?(x.value1?'open':'closed'):x.type=='temp_hum'?x.value1.toFixed(1)+' °C / '+x.value2.toFixed(0)+' %':x.value1}</td>
 <td>${x.battery.toFixed(2)} V</td><td>${x.age_s}s ago</td></tr>`).join('');
}
r();setInterval(r,3000);
</script></body></html>)HTML";

void setupWeb() {
  static const char *kHeaders[] = {"Origin"};
  server.collectHeaders(kHeaders, 1);

  server.on("/", [] {
    if (!authorised()) return;
    server.send_P(200, "text/html", kIndexHtml);
  });
  server.on("/api/nodes", [] {
    if (!authorised()) return;
    String body;
    struct StringPrint : Print {
      String &s;
      explicit StringPrint(String &s) : s(s) {}
      size_t write(uint8_t c) override { s += (char)c; return 1; }
    } out(body);
    printNodes(out);
    server.send(200, "application/json", body);
  });
  // POST /api/control?mac=AA:BB:..&relay=0..3|all&on=0|1
  server.on("/api/control", HTTP_POST, [] {
    if (!authorised() || !sameOrigin()) return;
    uint8_t mac[6], idx;
    bool on;
    if (!parseMac(server.arg("mac").c_str(), mac) ||
        !parseRelayCommand(server.arg("relay").c_str(), server.arg("on").c_str(), idx, on)) {
      server.send(400, "text/plain", "need mac, relay=0..3|all, on=0|1");
      return;
    }
    sendControl(mac, idx, on);
    server.send(202, "text/plain", "sent");
  });
  // POST /api/repair?mac=AA:BB:..
  server.on("/api/repair", HTTP_POST, [] {
    if (!authorised() || !sameOrigin()) return;
    uint8_t mac[6];
    if (!parseMac(server.arg("mac").c_str(), mac)) {
      server.send(400, "text/plain", "need mac");
      return;
    }
    if (requestRepair(mac)) server.send(202, "text/plain", "sent");
    else server.send(503, "text/plain", "repair queue full, try later");
  });
  server.begin();
}
#endif

// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(500);
  rxQueue = xQueueCreate(32, sizeof(Rx));

  WiFi.mode(WIFI_STA);
#if HUB_HAS_WIFI
  // ESP-NOW shares the radio with the station link, so the mesh runs on the
  // router's channel. Nodes find it by sweeping all channels.
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("[hub] connecting to Wi-Fi");
  for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; i++) {
    delay(250);
    Serial.print('.');
  }
  Serial.println(WiFi.status() == WL_CONNECTED ? " ok" : " failed (mesh still runs)");
#else
  radio::setChannel(MESH_CHANNEL);
#endif

  if (esp_now_init() != ESP_OK) {
    Serial.println("[hub] esp_now_init failed");
    ESP.restart();
  }
  radio::ensurePeer(radio::kBroadcast); // pinned, so commands always go out
  esp_now_register_recv_cb(onRecv);
  radio::ownMac(selfMac);
  Serial.printf("[hub] %s on channel %u\n", macStr(selfMac), radio::currentChannel());

#if HUB_HAS_WIFI
  if (!strcmp(HUB_WEB_PASS, "change-me")) {
    webEnabled = false;
    Serial.println("[hub] web UI disabled: set HUB_WEB_PASS in secrets.h");
  } else {
    setupWeb();
    if (WiFi.status() == WL_CONNECTED)
      Serial.printf("[hub] web UI: http://%s/\n", WiFi.localIP().toString().c_str());
  }
#endif
}

void loop() {
  Rx rx;
  while (xQueueReceive(rxQueue, &rx, 0) == pdTRUE) handle(rx);

  static uint32_t lastTimeoutCheck = 0;
  if (millis() - lastTimeoutCheck > 10000) {
    lastTimeoutCheck = millis();
    checkTimeouts();
  }

  handleSerial();
#if HUB_HAS_WIFI
  if (webEnabled) server.handleClient();
#endif
  delay(2);
}
