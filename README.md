# espnow-mesh

[![build](https://github.com/Barlshh/espnow-mesh/actions/workflows/build.yml/badge.svg)](https://github.com/Barlshh/espnow-mesh/actions/workflows/build.yml)
![ESP32](https://img.shields.io/badge/ESP32%20%7C%20ESP32--C3-E7352C?logo=espressif&logoColor=white)
![PlatformIO](https://img.shields.io/badge/PlatformIO-arduino-F5822A?logo=platformio&logoColor=white)
![License: MIT](https://img.shields.io/badge/license-MIT-blue)

A self-organising, multi-hop mesh network for ESP32 boards, built directly on
[ESP-NOW](https://www.espressif.com/en/solutions/low-power-solutions/esp-now).
No router is needed between nodes and there is no external mesh library.
Battery sensors wake up, find a route to the hub, deliver one reading and
go back to sleep. Mains-powered repeaters extend the range, and the network
repairs itself when a link drops.

It grew out of the home automation system in my flat: door and climate
sensors, a 4-channel lighting relay that also works as a repeater, and an
ESP32 hub.

```mermaid
flowchart BT
    D1["🚪 Door sensor<br/><sub>ESP32-C3 · deep sleep</sub>"]
    T1["🌡️ SHT30 sensor<br/><sub>ESP32-C3 · deep sleep</sub>"]
    T2["🌡️ SHT30 sensor"]
    R1["📡 Repeater + 4-ch relay<br/><sub>ESP32-C3 · mains</sub>"]
    R2["📡 Repeater"]
    H["🧠 Hub<br/><sub>ESP32 · web UI · serial CLI</sub>"]

    D1 -- "DATA" --> R1
    T1 -- "DATA" --> R2
    R2 -- "DATA + hop_chain" --> R1
    T2 -- "DATA" --> H
    R1 -- "DATA + hop_chain" --> H
    H -. "CONTROL (broadcast, relayed)" .-> R1
```

## Features

- **Zero-config joining.** A new node sweeps Wi-Fi channels 1–13, collects
  every answer, and picks the parent with the best `RSSI − 10 × hops` score.
  The parent and its channel are stored in NVS, so later wake-ups skip
  discovery entirely.
- **Multi-hop routing, up to 5 repeaters deep.** Each repeater appends its MAC
  to the packet's `hop_chain`, so the hub knows the full path of every reading.
- **Loop protection.** A repeater drops any packet that already carries its
  own MAC. If its parent starts sending data *to* it, the repeater treats that
  as a loop and finds a new parent. While searching it ignores its own
  children.
- **Self-healing.** Three failed sends make a node forget its parent and
  rediscover. The counter is kept in RTC memory, so it survives deep sleep.
- **Battery friendly.** Sensors spend almost all their time in deep sleep. A
  door event takes one wake → one packet → one ACK → back to sleep.
- **Downstream control.** The hub can switch relays or ask any node to re-pair.
  Commands are broadcast, and each repeater re-broadcasts only what it heard
  from its own parent, so there are no broadcast storms.
- **Hub interfaces.** It always has a serial console. Give it Wi-Fi
  credentials and it also serves a live web dashboard and a small JSON API.
- **Tested core.** Routing decisions (loop check, parent scoring, duplicate
  filter, MAC parsing) live in a header with no hardware dependency and are
  unit-tested on the host.

## How a reading travels

```mermaid
sequenceDiagram
    autonumber
    participant S as Sensor (asleep)
    participant R as Repeater
    participant H as Hub
    Note over S: wakes on door change
    alt no parent stored
        loop channels 1..13
            S->>R: DISCOVERY (broadcast)
            R-->>S: DISCOVERY_ACK (hops=1, ch)
            S->>H: DISCOVERY (broadcast)
            H-->>S: DISCOVERY_ACK (hops=0, ch)
        end
        Note over S: keep best score, save to NVS
    end
    S->>R: DATA (hop_count=0)
    R-->>S: ACK
    Note over S: back to deep sleep
    R->>H: DATA (hop_chain=[R])
    H-->>R: ACK
    Note over H: update node table, web UI, serial JSON
```

## Hardware

| Role | Board | Wiring |
|------|-------|--------|
| Hub | ESP32 DevKit | – |
| Repeater (+ relays) | ESP32-C3 SuperMini | relays on GPIO 0–3 (active LOW), wall switches on GPIO 4–7 to GND |
| Door sensor | ESP32-C3 SuperMini | reed switch GPIO 2 → GND, battery through a 1:2 divider on GPIO 0 |
| Climate sensor | ESP32-C3 SuperMini | SHT30 SDA GPIO 5, SCL GPIO 6, battery divider on GPIO 0 |

A pure repeater with no relays is just `-D RELAY_COUNT=0`.

## Getting started

Requires [PlatformIO](https://platformio.org/).

```bash
git clone https://github.com/Barlshh/espnow-mesh.git
cd espnow-mesh

pio run -e hub -t upload && pio device monitor
pio run -e repeater -t upload
pio run -e sensor_door -t upload
pio run -e sensor_sht30 -t upload

pio test -e native        # host unit tests, no board needed
```

Power the hub first. Other nodes join on their own, and their readings show
up on the hub's serial port as one JSON line per packet:

```json
{"mac":"58:CF:79:00:00:01","type":"door","online":true,"hops":1,"path":["58:CF:79:00:00:10"],"rssi":-61,"quality":78,"value1":1.00,"value2":0.00,"battery":3.98,"age_s":0,"packets":12}
```

### Hub on Wi-Fi (optional)

```bash
cp src/hub/secrets.example.h src/hub/secrets.h   # then edit, it is git-ignored
```

With credentials, the hub joins your router and the mesh runs on the router's
channel. Nodes find that channel themselves. Set `HUB_WEB_USER` and
`HUB_WEB_PASS` too: the web UI stays off while the password is the example's
`change-me`. The hub then serves, behind HTTP digest auth:

| Endpoint | |
|---|---|
| `GET /` | live dashboard: nodes, path to hub, link quality, battery |
| `GET /api/nodes` | node table as JSON |
| `POST /api/control?mac=…&relay=0..3\|all&on=0\|1` | switch a relay |
| `POST /api/repair?mac=…` | ask a node to forget its parent and re-pair |

Without credentials, the hub stays on channel 1 (`-D MESH_CHANNEL=n` to change
it). The same commands are available on the serial console:
`nodes`, `relay <mac> <idx|all> <0|1>`, `repair <mac>`.

## Project layout

```
lib/EspNowMesh/src/
  mesh_core.h       wire format + routing logic (no hardware deps, unit-tested)
  EspNowMesh.h/.cpp radio, NVS, channel-sweep discovery, sleepy-node send()
src/
  hub/              coordinator, node table, web UI, serial CLI
  repeater/         forwarding state machine + optional relays
  sensor_door/      reed switch, GPIO wake-up
  sensor_sht30/     temperature / humidity, timer wake-up
test/test_core/     Unity tests run with `pio test -e native`
docs/protocol.md    packet layout and per-role rules
```

## Design notes

- **One packet format for everything.** At 67 bytes it is well under
  ESP-NOW's 250-byte limit, and it keeps parsing trivial on every node.
- **No work in radio callbacks.** The hub and repeater only copy incoming
  packets into a FreeRTOS queue. Routing, NVS writes and output all happen in
  `loop()`.
- **ACK the hop, not the origin.** A sensor two hops away is out of the hub's
  radio range, so every node ACKs the neighbour that handed it the packet.
- **Mesh and Wi-Fi share one radio.** When the hub joins a router, the whole
  mesh follows the router's channel. If the router changes channel, nodes miss
  three sends, rediscover, and find the hub on the new channel.

## Related work

There are other good options for meshing ESP32 boards. This project takes a
different set of trade-offs from them:

| Project | Transport | Routing | Notes |
|---|---|---|---|
| [painlessMesh](https://github.com/gmag11/painlessMesh) | Wi-Fi (SoftAP + STA, TCP) | self-organising tree over IP | the most popular Arduino mesh; nodes stay awake |
| [ESP-MESH-LITE](https://github.com/espressif/esp-mesh-lite) | Wi-Fi (SoftAP + STA) | tree, every node has IP access | Espressif's official ESP-IDF solution |
| [EspNowFloodingMesh](https://github.com/arttupii/EspNowFloodingMesh) | ESP-NOW broadcast | managed flooding with a hop limit | Arduino; shared-key encryption and an MQTT gateway |
| [mesh_now](https://components.espressif.com/components/nellowtcs/mesh_now) | ESP-NOW | multi-hop with TTL | ESP-IDF component; optional payload encryption |
| [zh_network](https://github.com/aZholtikov/zh_network) | ESP-NOW | multi-hop | ESP-IDF and ESP8266 RTOS SDK |
| **espnow-mesh** (this repo) | ESP-NOW unicast up, broadcast down | tree: each node picks one parent by `RSSI − 10 × hops` | Arduino / PlatformIO; built around deep-sleeping sensors |

What sets this one apart:

- **Tree routing instead of flooding.** Upstream data travels one unicast hop
  at a time toward the hub, and each hop is acknowledged at the link layer.
  That keeps airtime low, and the hub learns the full path of every reading.
- **Designed for nodes that are asleep almost all the time.** The parent and
  channel are remembered across deep sleep, so a wake-up costs one packet and
  one ACK. Self-healing state is kept in RTC memory.
- **Visible topology.** The hub's dashboard shows each node's path, link
  quality and battery. The routing logic is unit-tested on the host.

Where the others are ahead today: EspNowFloodingMesh and mesh_now offer
encryption, EspNowFloodingMesh ships an MQTT gateway, and zh_network
supports the ESP8266. See the roadmap below.

## Security model

Read this before you wire anything important to the mesh.

- **Mesh traffic is neither encrypted nor authenticated.** Anyone within radio
  range can read the readings, pretend to be a node or the hub, switch relays
  and force nodes to re-pair. Nodes only accept commands and ACKs from their
  own parent, but a MAC address is easy to spoof, so that only keeps out stray
  traffic. Do not use the mesh for locks, heaters, alarms or other
  safety-relevant loads until signed packets land (see the roadmap).
- **The web UI is protected by a password, but runs over plain HTTP.** Digest
  auth keeps the password itself off the wire, while readings and commands
  are still visible to anyone who can watch your LAN traffic. Commands from
  other web pages are refused. Keep the hub on a trusted network, ideally an
  isolated IoT network, and never forward its port to the internet.
- **Report vulnerabilities privately**, see [SECURITY.md](SECURITY.md).

## Limitations and roadmap

- Traffic is **not encrypted or authenticated** (see
  [Security model](#security-model)). ESP-NOW supports per-peer encryption,
  but it does not cover broadcast, which discovery depends on. Signed packets
  (HMAC over the payload, with a counter against replays) are the planned fix.
- The hub keeps its node table in RAM only, so the list is rebuilt after a
  reboot as nodes report in.
- A re-pair request reaches a sleeping sensor only if it talks to the hub
  directly. Sensors behind a repeater re-pair after missing three ACKs.
- This repository is a cleaned-up rewrite of the firmware running in my home.
  It builds with no warnings and the core logic is unit-tested, but it has
  not yet been through the same long-term field test as the original.

## License

[MIT](LICENSE)
