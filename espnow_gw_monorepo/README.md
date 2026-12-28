# ESP32-S3 USB-to-ESP-NOW Gateway Monorepo

PlatformIO monorepo sharing one binary protocol (`lib/protocol/proto.h`) across the ESP32-S3 USB-CDC gateway and ESP32-C3 endpoint nodes.

## Directory Layout

```text
espnow_gw_monorepo/
├── platformio.ini              # gateway_s3, gateway_s3_lvgl, and node_c3 envs
├── lib/
│   └── protocol/
│       └── proto.h             # Shared packed structs, CRC-16, COBS codec
└── src/
    ├── gateway/
    │   ├── main.cpp            # Core 0 ESP-NOW RX -> Core 1 USB/Router/LVGL tasks
    │   ├── peer_registry.h     # Thread-safe NVS-backed peer table
    │   └── peer_registry.cpp
    └── node_c3/
        └── main.cpp            # Pairing beacon, GPIO/PWM cmds, heartbeat telemetry
```

## Build & Flash

```bash
# Flash ESP32-S3 Gateway (native USB-CDC)
pio run -e gateway_s3 -t upload

# Flash ESP32-S3 Gateway with optional LVGL task enabled
pio run -e gateway_s3_lvgl -t upload

# Flash ESP32-C3 Node
pio run -e node_c3 -t upload
```

## Quick Bring-Up

1. Flash one ESP32-S3 with `gateway_s3` and one or more ESP32-C3 boards with `node_c3`.
2. Send `PROTO_CMD_GW_PAIR_START` over USB-CDC (COBS-framed) to open the pairing window.
3. Unpaired C3 nodes broadcast `PROTO_MSG_PAIR_REQ` every 2 seconds, receive their assigned `node_id` and gateway MAC in `PROTO_MSG_PAIR_ACK`, and persist them to NVS.
4. Send `PROTO_CMD_GW_LIST_PEERS` or `PROTO_CMD_NODE_SET_GPIO` to verify end-to-end control and ACK retries.
