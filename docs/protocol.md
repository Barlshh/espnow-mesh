# Protocol reference

Every message on the mesh is the same 67-byte packed struct, `mesh::Packet`,
defined in [`lib/EspNowMesh/src/mesh_core.h`](../lib/EspNowMesh/src/mesh_core.h).
Receivers drop anything whose length is not 67 or whose first byte is not `0xA5`.

## Packet layout

| Offset | Size | Field            | Meaning |
|-------:|-----:|------------------|---------|
| 0      | 1    | `magic`          | always `0xA5` |
| 1      | 1    | `type`           | see *Message types* |
| 2      | 6    | `origin`         | MAC of the node the packet is about (sender for DATA, target for CONTROL / RESET) |
| 8      | 1    | `node_type`      | `NodeType`, or `Role` inside a DISCOVERY_ACK |
| 9      | 1    | `hop_count`      | repeaters traversed so far |
| 10     | 30   | `hop_chain[5][6]`| MACs of those repeaters, nearest to the origin first |
| 40     | 1    | `rssi_to_parent` | last RSSI (dBm) the origin measured from its parent |
| 41     | 4    | `value1`         | float, meaning depends on `node_type` |
| 45     | 4    | `value2`         | float |
| 49     | 4    | `battery`        | volts (`5.0` = mains) |
| 53     | 4    | `uptime_ms`      | sender's `millis()` |
| 57     | 2    | `seq`            | per-origin sequence number |
| 59     | 1    | `flags`          | bit 0 `FLAG_FRESH_BOOT`, bit 1 `FLAG_REPAIR` |
| 60     | 1    | `channel`        | Wi-Fi channel of the sender (DISCOVERY_ACK) |
| 61     | 6    | `reserved`       | zero |

Floats and integers are little-endian (native on ESP32).

## Message types

| Value | Name                | Direction        | Sent to      |
|------:|---------------------|------------------|--------------|
| 0     | `MSG_DATA`          | node → hub       | parent (unicast) |
| 1     | `MSG_DISCOVERY`     | new node → any   | broadcast, once per channel |
| 2     | `MSG_DISCOVERY_ACK` | hub / repeater → new node | the asker |
| 3     | `MSG_RESET_CMD`     | hub → node       | broadcast, relayed by repeaters |
| 5     | `MSG_ACK`           | parent → child   | the hop that sent the DATA |
| 6     | `MSG_CONTROL`       | hub → node       | broadcast, relayed by repeaters |

`4` (`MSG_PING`) is reserved.

## Node types and payload

| `node_type`        | `value1`                 | `value2`        |
|--------------------|--------------------------|-----------------|
| 10 `NODE_TEMP_HUM` | temperature °C           | humidity %RH    |
| 11 `NODE_DOOR`     | `1` open, `0` closed     | –               |
| 21 `NODE_RELAY`    | relay bitmask            | relay count     |

For `MSG_CONTROL`, `value1` is the relay index (`10` = all) and `value2` is
`1` for on, `0` for off.

## Rules each role follows

**Hub**
- Answers every DISCOVERY with a DISCOVERY_ACK (`hop_count = 0`, its channel).
- Drops DATA whose `value1`, `value2` or `battery` is not a finite number.
- ACKs every DATA it accepted (duplicates included) to the hop that delivered
  it, then drops duplicates (same origin + seq within 5 s). When the node
  table is full it recycles the slot of the node that has been offline
  longest; if every node is online it sends no ACK.
- Keeps at most 16 reply-only ESP-NOW peers and evicts the least recently
  used one, so the 20-peer limit of ESP-NOW is never reached.
- Marks a node offline after a type-specific silence (relay 30 s,
  climate 20 min, door 13 h).

**Repeater**
- Answers DISCOVERY only while it has a parent; advertises its own distance
  to the hub.
- DATA from a child: drop if its own MAC is already in `hop_chain` or the
  chain is full; otherwise append itself, send to its parent and ACK the child.
- DATA *from its parent* means the parent chose it as a parent (a loop): it
  leaves that parent and skips it on the next sweep.
- CONTROL / RESET: accepted only from its own parent. Act on it if addressed
  to itself; otherwise re-broadcast it.
- Leaves its parent after 3 failed link-layer sends, a RESET addressed to it,
  or an ACK carrying `FLAG_REPAIR`.

**Sleepy sensor**
- Recalls parent MAC + channel from NVS; with none, sweeps channels 1–13
  after a random 100–1000 ms back-off and keeps the best-scoring answer.
- Sends one DATA, waits 500 ms for an ACK. Only an ACK or a RESET addressed
  to it that comes from its stored parent counts.

**Discovery (all nodes)**
- A DISCOVERY_ACK is ignored if its `hop_count` is already `kMaxHops` or its
  `channel` is outside 1–13.
- 3 missed ACKs in a row (counted in RTC memory across deep sleep) → forget
  the parent; the next wake runs discovery again.

## Parent score

```
score = rssi_dBm − 10 × hops_to_hub
```

A hub at −70 dBm (score −70) loses to a repeater two hops out at −45 dBm
(score −65), but beats a repeater four hops out at −40 dBm (score −80).
