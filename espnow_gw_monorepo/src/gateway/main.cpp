/**
 * @file src/gateway/main.cpp
 * @brief ESP32-S3 USB-CDC to ESP-NOW Gateway with FreeRTOS task separation
 *        and optional LVGL frontend hook.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include "peer_registry.h"
#include "proto.h"

/* -------------------------------------------------------------------------- */
/* Configuration & Firmware Version                                           */
/* -------------------------------------------------------------------------- */

static constexpr uint8_t  kFwMajor           = 1;
static constexpr uint8_t  kFwMinor           = 0;
static constexpr uint8_t  kFwPatch           = 0;
static constexpr uint32_t kPeerOfflineMs     = 12000;
static constexpr uint32_t kAckRetryInterval  = 80;
static constexpr uint8_t  kAckMaxRetries     = 3;
static constexpr size_t   kMaxPendingAcks    = 8;

static const uint8_t kBroadcastMac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

/* -------------------------------------------------------------------------- */
/* Inter-Task Queue Message Types                                             */
/* -------------------------------------------------------------------------- */

struct RawFrameMsg {
    uint16_t len;
    uint8_t  data[PROTO_MAX_FRAME_SIZE];
};

struct EspNowRxMsg {
    uint8_t  mac[6];
    int8_t   rssi;
    uint16_t len;
    uint8_t  data[PROTO_MAX_FRAME_SIZE];
};

struct PendingAck {
    bool     active;
    uint8_t  expected_resp_type;
    uint16_t seq;
    uint8_t  node_id;
    uint8_t  cmd_id;
    uint8_t  mac[6];
    uint8_t  retries_left;
    uint32_t next_retry_ms;
    uint16_t frame_len;
    uint8_t  frame[PROTO_MAX_FRAME_SIZE];
};

/* -------------------------------------------------------------------------- */
/* Globals                                                                    */
/* -------------------------------------------------------------------------- */

static QueueHandle_t g_espnow_rx_q = nullptr;
static QueueHandle_t g_cmd_q       = nullptr; /* Fed by USB-CDC and optional LVGL */
static QueueHandle_t g_usb_tx_q    = nullptr;

static PeerRegistry  g_peers;
static PendingAck    g_pending[kMaxPendingAcks]{};

static uint8_t  g_wifi_channel   = PROTO_DEFAULT_CHANNEL;
static bool     g_pairing_active = false;
static uint32_t g_pair_until_ms  = 0;

/* -------------------------------------------------------------------------- */
/* Helpers                                                                    */
/* -------------------------------------------------------------------------- */

static void getStaMacSafe(uint8_t out_mac[6]) {
    if (esp_wifi_get_mac(WIFI_IF_STA, out_mac) != ESP_OK) {
        memset(out_mac, 0, 6);
    }
}

static bool isChannelAllowed(uint8_t ch) {
    if (ch < 1 || ch > 13) {
        return false;
    }
    wifi_country_t country{};
    if (esp_wifi_get_country(&country) == ESP_OK && country.nchan > 0) {
        const uint8_t max_ch = (uint8_t)(country.schan + country.nchan - 1);
        return (ch >= country.schan && ch <= max_ch);
    }
    return ch <= 11;
}

static bool enqueueUsbFrame(const proto_header_t &hdr, const uint8_t *payload) {
    if (g_usb_tx_q == nullptr) {
        return false;
    }
    RawFrameMsg msg{};
    msg.len = (uint16_t)proto_pack(msg.data, sizeof(msg.data), &hdr, payload);
    if (msg.len == 0) {
        return false;
    }
    return xQueueSend(g_usb_tx_q, &msg, pdMS_TO_TICKS(10)) == pdTRUE;
}

static void sendStatusResp(uint16_t seq,
                           uint8_t node_id,
                           uint8_t cmd_id,
                           proto_status_t status,
                           const uint8_t *detail = nullptr,
                           uint8_t detail_len    = 0) {
    uint8_t buf[PROTO_MAX_PAYLOAD];
    if ((size_t)detail_len + sizeof(proto_resp_header_t) > sizeof(buf)) {
        return;
    }

    proto_resp_header_t rh{};
    rh.status     = (uint8_t)status;
    rh.detail_len = detail_len;
    memcpy(buf, &rh, sizeof(rh));
    if (detail_len > 0 && detail != nullptr) {
        memcpy(buf + sizeof(rh), detail, detail_len);
    }

    proto_header_t hdr{};
    hdr.ver_flags = PROTO_MAKE_VER_FLAGS(PROTO_VERSION, PROTO_FLAG_IS_ACK);
    hdr.msg_type  = PROTO_MSG_RESP;
    hdr.seq       = seq;
    hdr.node_id   = node_id;
    hdr.cmd_id    = cmd_id;
    hdr.len       = (uint8_t)(sizeof(rh) + detail_len);
    (void)enqueueUsbFrame(hdr, buf);
}

static void emitPeerStateEvent(const proto_evt_peer_state_t &evt) {
    proto_header_t hdr{};
    hdr.ver_flags = PROTO_MAKE_VER_FLAGS(PROTO_VERSION, PROTO_FLAG_GW_LOCAL);
    hdr.msg_type  = PROTO_MSG_EVENT;
    hdr.seq       = 0;
    hdr.node_id   = evt.node_id;
    hdr.cmd_id    = PROTO_EVT_PEER_STATE;
    hdr.len       = sizeof(evt);
    (void)enqueueUsbFrame(hdr, reinterpret_cast<const uint8_t *>(&evt));
}

static uint8_t expectedRespType(uint8_t req_msg_type) {
    return (req_msg_type == PROTO_MSG_PING) ? PROTO_MSG_PONG : PROTO_MSG_RESP;
}

static bool hasPendingAck(uint16_t seq, uint8_t node_id, uint8_t resp_type) {
    for (size_t i = 0; i < kMaxPendingAcks; ++i) {
        if (g_pending[i].active &&
            g_pending[i].seq == seq &&
            g_pending[i].node_id == node_id &&
            g_pending[i].expected_resp_type == resp_type) {
            return true;
        }
    }
    return false;
}

static bool hasFreePendingAckSlot() {
    for (size_t i = 0; i < kMaxPendingAcks; ++i) {
        if (!g_pending[i].active) {
            return true;
        }
    }
    return false;
}

static bool trackPendingAck(const proto_header_t &hdr,
                            const uint8_t mac[6],
                            const uint8_t *raw,
                            uint16_t raw_len) {
    for (size_t i = 0; i < kMaxPendingAcks; ++i) {
        if (!g_pending[i].active) {
            g_pending[i].active             = true;
            g_pending[i].expected_resp_type = expectedRespType(hdr.msg_type);
            g_pending[i].seq                = hdr.seq;
            g_pending[i].node_id            = hdr.node_id;
            g_pending[i].cmd_id             = hdr.cmd_id;
            g_pending[i].retries_left       = kAckMaxRetries;
            g_pending[i].next_retry_ms      = millis() + kAckRetryInterval;
            g_pending[i].frame_len          = raw_len;
            memcpy(g_pending[i].mac, mac, 6);
            memcpy(g_pending[i].frame, raw, raw_len);
            return true;
        }
    }
    return false;
}

static void clearPendingAck(uint16_t seq, uint8_t node_id, uint8_t resp_type) {
    for (size_t i = 0; i < kMaxPendingAcks; ++i) {
        if (g_pending[i].active &&
            g_pending[i].seq == seq &&
            g_pending[i].node_id == node_id &&
            g_pending[i].expected_resp_type == resp_type) {
            g_pending[i].active = false;
            return;
        }
    }
}

static void clearPendingAcksForNode(uint8_t node_id) {
    for (size_t i = 0; i < kMaxPendingAcks; ++i) {
        if (g_pending[i].active && g_pending[i].node_id == node_id) {
            g_pending[i].active = false;
        }
    }
}

static esp_err_t sendNodeCmdFrame(const uint8_t mac[6],
                                  uint8_t node_id,
                                  uint8_t cmd_id,
                                  const uint8_t *payload,
                                  uint8_t payload_len) {
    proto_header_t hdr{};
    hdr.ver_flags = PROTO_MAKE_VER_FLAGS(PROTO_VERSION, PROTO_FLAG_NONE);
    hdr.msg_type  = PROTO_MSG_CMD;
    hdr.seq       = 0;
    hdr.node_id   = node_id;
    hdr.cmd_id    = cmd_id;
    hdr.len       = payload_len;

    uint8_t raw[PROTO_MAX_FRAME_SIZE];
    const size_t n = proto_pack(raw, sizeof(raw), &hdr, payload);
    if (n == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    return esp_now_send(mac, raw, n);
}

static void sendPairAck(const uint8_t requester_mac[6],
                        uint16_t seq,
                        uint8_t assigned_id,
                        proto_status_t status) {
    proto_pair_ack_t pack{};
    pack.assigned_node_id = assigned_id;
    pack.channel          = g_wifi_channel;
    getStaMacSafe(pack.gw_mac);
    pack.status           = (uint8_t)status;

    proto_header_t ack_hdr{};
    ack_hdr.ver_flags = PROTO_MAKE_VER_FLAGS(PROTO_VERSION, PROTO_FLAG_IS_ACK);
    ack_hdr.msg_type  = PROTO_MSG_PAIR_ACK;
    ack_hdr.seq       = seq;
    ack_hdr.node_id   = assigned_id;
    ack_hdr.cmd_id    = 0;
    ack_hdr.len       = sizeof(pack);

    uint8_t out_raw[PROTO_MAX_FRAME_SIZE];
    const size_t out_len = proto_pack(
        out_raw, sizeof(out_raw), &ack_hdr, reinterpret_cast<const uint8_t *>(&pack));
    if (out_len == 0) {
        return;
    }

    if (esp_now_is_peer_exist(requester_mac)) {
        (void)esp_now_send(requester_mac, out_raw, out_len);
        return;
    }

    /* Fall back to broadcast when the peer table is full (19 unicast + 1 broadcast = 20 max) */
    (void)esp_now_send(kBroadcastMac, out_raw, out_len);
}

/* -------------------------------------------------------------------------- */
/* ESP-NOW Receive Callback (Core 0 Wi-Fi Task - Keep Minimal)                */
/* -------------------------------------------------------------------------- */

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
static void onEspNowRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    if (g_espnow_rx_q == nullptr || info == nullptr || data == nullptr ||
        len <= 0 || len > (int)PROTO_MAX_FRAME_SIZE) {
        return;
    }
    EspNowRxMsg msg{};
    memcpy(msg.mac, info->src_addr, 6);
    msg.rssi = (info->rx_ctrl != nullptr) ? (int8_t)info->rx_ctrl->rssi : -127;
    msg.len  = (uint16_t)len;
    memcpy(msg.data, data, (size_t)len);
    (void)xQueueSend(g_espnow_rx_q, &msg, 0);
}
#else
static void onEspNowRecv(const uint8_t *mac, const uint8_t *data, int len) {
    if (g_espnow_rx_q == nullptr || mac == nullptr || data == nullptr ||
        len <= 0 || len > (int)PROTO_MAX_FRAME_SIZE) {
        return;
    }
    EspNowRxMsg msg{};
    memcpy(msg.mac, mac, 6);
    /* Arduino-ESP32 < 3.x recv callback does not expose rx_ctrl RSSI */
    msg.rssi = -127;
    msg.len  = (uint16_t)len;
    memcpy(msg.data, data, (size_t)len);
    (void)xQueueSend(g_espnow_rx_q, &msg, 0);
}
#endif

/* -------------------------------------------------------------------------- */
/* Gateway-Local Command Handler                                              */
/* -------------------------------------------------------------------------- */

static void handleGatewayControl(const proto_header_t &hdr, const uint8_t *payload) {
    switch (hdr.cmd_id) {
        case PROTO_CMD_GW_GET_INFO: {
            proto_gw_info_t info{};
            info.fw_major       = kFwMajor;
            info.fw_minor       = kFwMinor;
            info.fw_patch       = kFwPatch;
            info.channel        = g_wifi_channel;
            info.peer_count     = g_peers.count();
            info.pairing_active = g_pairing_active ? 1 : 0;
            info.uptime_ms      = millis();
            getStaMacSafe(info.gw_mac);
            sendStatusResp(hdr.seq, PROTO_NODE_GATEWAY, hdr.cmd_id, PROTO_OK,
                           reinterpret_cast<const uint8_t *>(&info), sizeof(info));
            break;
        }
        case PROTO_CMD_GW_PAIR_START: {
            uint16_t timeout_sec = 30;
            if (hdr.len >= sizeof(proto_gw_pair_start_t) && payload != nullptr) {
                proto_gw_pair_start_t req{};
                memcpy(&req, payload, sizeof(req));
                timeout_sec = req.timeout_sec;
            }
            g_pairing_active = true;
            g_pair_until_ms  = (timeout_sec == 0) ? 0 : (millis() + (uint32_t)timeout_sec * 1000U);
            sendStatusResp(hdr.seq, PROTO_NODE_GATEWAY, hdr.cmd_id, PROTO_OK);
            break;
        }
        case PROTO_CMD_GW_PAIR_STOP: {
            g_pairing_active = false;
            g_pair_until_ms  = 0;
            sendStatusResp(hdr.seq, PROTO_NODE_GATEWAY, hdr.cmd_id, PROTO_OK);
            break;
        }
        case PROTO_CMD_GW_LIST_PEERS: {
            uint8_t start_idx = 0;
            if (hdr.len >= sizeof(proto_gw_list_peers_req_t) && payload != nullptr) {
                start_idx = payload[0];
            }
            uint8_t list_buf[PROTO_MAX_PAYLOAD - sizeof(proto_resp_header_t)];
            const size_t n = g_peers.fillListResponse(start_idx, list_buf, sizeof(list_buf));
            sendStatusResp(hdr.seq, PROTO_NODE_GATEWAY, hdr.cmd_id, PROTO_OK, list_buf, (uint8_t)n);
            break;
        }
        case PROTO_CMD_GW_REMOVE_PEER: {
            proto_peer_entry_t peer{};
            if (!g_peers.findById(hdr.node_id, &peer)) {
                sendStatusResp(hdr.seq, hdr.node_id, hdr.cmd_id, PROTO_ERR_PEER_NOT_FOUND);
                break;
            }
            /* Best-effort notify node to unpair before deleting its ESP-NOW peer entry */
            (void)sendNodeCmdFrame(peer.mac, peer.node_id, PROTO_CMD_NODE_UNPAIR, nullptr, 0);
            vTaskDelay(pdMS_TO_TICKS(15));
            clearPendingAcksForNode(hdr.node_id);
            const bool ok = g_peers.removePeer(hdr.node_id);
            sendStatusResp(hdr.seq, hdr.node_id, hdr.cmd_id,
                           ok ? PROTO_OK : PROTO_ERR_PEER_NOT_FOUND);
            if (ok) {
                proto_evt_peer_state_t evt{hdr.node_id, 0, peer.rssi};
                emitPeerStateEvent(evt);
            }
            break;
        }
        case PROTO_CMD_GW_RENAME_PEER: {
            if (hdr.len < sizeof(proto_gw_rename_peer_t) || payload == nullptr) {
                sendStatusResp(hdr.seq, PROTO_NODE_GATEWAY, hdr.cmd_id, PROTO_ERR_INVALID_ARG);
                break;
            }
            proto_gw_rename_peer_t req{};
            memcpy(&req, payload, sizeof(req));
            if (req.alias[0] == '\0') {
                sendStatusResp(hdr.seq, req.node_id, hdr.cmd_id, PROTO_ERR_INVALID_ARG);
                break;
            }
            const bool ok = g_peers.renamePeer(req.node_id, req.alias);
            sendStatusResp(hdr.seq, req.node_id, hdr.cmd_id,
                           ok ? PROTO_OK : PROTO_ERR_PEER_NOT_FOUND);
            break;
        }
        case PROTO_CMD_GW_SET_CHANNEL: {
            if (hdr.len < sizeof(proto_gw_set_channel_t) || payload == nullptr) {
                sendStatusResp(hdr.seq, PROTO_NODE_GATEWAY, hdr.cmd_id, PROTO_ERR_INVALID_ARG);
                break;
            }
            const uint8_t new_ch = payload[0];
            if (!isChannelAllowed(new_ch)) {
                sendStatusResp(hdr.seq, PROTO_NODE_GATEWAY, hdr.cmd_id, PROTO_ERR_INVALID_ARG);
                break;
            }

            if (new_ch != g_wifi_channel) {
                /* Notify paired nodes before moving the gateway radio off the current channel */
                proto_peer_entry_t snapshot[PROTO_MAX_PEERS]{};
                const size_t n = g_peers.copyAll(snapshot, PROTO_MAX_PEERS);
                if (n > 0) {
                    proto_node_set_config_t cfg{};
                    cfg.channel      = new_ch;
                    cfg.heartbeat_ms = 0;
                    for (size_t i = 0; i < n; ++i) {
                        (void)sendNodeCmdFrame(snapshot[i].mac,
                                               snapshot[i].node_id,
                                               PROTO_CMD_NODE_SET_CONFIG,
                                               reinterpret_cast<const uint8_t *>(&cfg),
                                               sizeof(cfg));
                    }
                    vTaskDelay(pdMS_TO_TICKS(40));
                }

                if (esp_wifi_set_channel(new_ch, WIFI_SECOND_CHAN_NONE) != ESP_OK) {
                    sendStatusResp(hdr.seq, PROTO_NODE_GATEWAY, hdr.cmd_id, PROTO_ERR_INVALID_ARG);
                    break;
                }
                g_wifi_channel = new_ch;
                (void)g_peers.saveChannel(new_ch);
            }

            sendStatusResp(hdr.seq, PROTO_NODE_GATEWAY, hdr.cmd_id, PROTO_OK, &g_wifi_channel, 1);
            break;
        }
        case PROTO_CMD_GW_REBOOT: {
            sendStatusResp(hdr.seq, PROTO_NODE_GATEWAY, hdr.cmd_id, PROTO_OK);
            vTaskDelay(pdMS_TO_TICKS(50));
            ESP.restart();
            break;
        }
        default:
            sendStatusResp(hdr.seq, PROTO_NODE_GATEWAY, hdr.cmd_id, PROTO_ERR_UNKNOWN_CMD);
            break;
    }
}

/* -------------------------------------------------------------------------- */
/* FreeRTOS Tasks (Core 1)                                                    */
/* -------------------------------------------------------------------------- */

static void usbRxTask(void *arg) {
    (void)arg;
    proto_cobs_stream_t stream;
    proto_cobs_stream_init(&stream);
    RawFrameMsg msg{};
    uint8_t rx_chunk[64];

    for (;;) {
        int avail = Serial.available();
        while (avail > 0) {
            const size_t to_read = ((size_t)avail > sizeof(rx_chunk)) ? sizeof(rx_chunk) : (size_t)avail;
            const size_t got     = Serial.readBytes(rx_chunk, to_read);
            if (got == 0) {
                break;
            }
            for (size_t i = 0; i < got; ++i) {
                size_t decoded_len = 0;
                const proto_cobs_result_t res = proto_cobs_stream_feed_ex(
                    &stream, rx_chunk[i], msg.data, sizeof(msg.data), &decoded_len);
                if (res == PROTO_COBS_FRAME) {
                    msg.len = (uint16_t)decoded_len;
                    if (xQueueSend(g_cmd_q, &msg, pdMS_TO_TICKS(10)) != pdTRUE) {
                        sendStatusResp(0, PROTO_NODE_GATEWAY, 0, PROTO_ERR_QUEUE_FULL);
                    }
                } else if (res == PROTO_COBS_ERROR) {
                    sendStatusResp(0, PROTO_NODE_GATEWAY, 0, PROTO_ERR_COBS);
                }
            }
            avail = Serial.available();
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

static void usbTxTask(void *arg) {
    (void)arg;
    RawFrameMsg msg{};
    uint8_t cobs_buf[PROTO_MAX_COBS_SIZE];

    for (;;) {
        if (xQueueReceive(g_usb_tx_q, &msg, portMAX_DELAY) == pdTRUE) {
            const size_t enc_len = proto_cobs_encode(msg.data, msg.len, cobs_buf, sizeof(cobs_buf));
            if (enc_len > 0) {
                Serial.write(cobs_buf, enc_len);
            }
        }
    }
}

static void routerTask(void *arg) {
    (void)arg;
    EspNowRxMsg rf_msg{};
    RawFrameMsg cmd_msg{};
    uint32_t last_housekeeping_ms = 0;

    for (;;) {
        const uint32_t now = millis();

        /* 1. Process incoming ESP-NOW frames */
        while (xQueueReceive(g_espnow_rx_q, &rf_msg, 0) == pdTRUE) {
            proto_header_t hdr{};
            const uint8_t *payload = nullptr;
            if (proto_unpack(rf_msg.data, rf_msg.len, &hdr, &payload) != PROTO_OK) {
                continue;
            }

            /* Handle pairing requests from new C3 nodes */
            if (hdr.msg_type == PROTO_MSG_PAIR_REQ &&
                hdr.len >= sizeof(proto_pair_req_t) && payload != nullptr) {
                if (!g_pairing_active) {
                    continue;
                }
                proto_pair_req_t preq{};
                memcpy(&preq, payload, sizeof(preq));
                if (memcmp(preq.node_mac, rf_msg.mac, 6) != 0) {
                    continue; /* Reject mismatched/spoofed pairing MAC */
                }

                bool state_changed = false;
                const uint8_t assigned_id = g_peers.registerOrUpdatePeer(
                    rf_msg.mac, preq.device_type, rf_msg.rssi, now, &state_changed);

                sendPairAck(rf_msg.mac,
                            hdr.seq,
                            assigned_id,
                            (assigned_id != 0) ? PROTO_OK : PROTO_ERR_BUSY);

                if (assigned_id != 0 && state_changed) {
                    proto_evt_peer_state_t evt{assigned_id, 1, rf_msg.rssi};
                    emitPeerStateEvent(evt);
                }
                continue;
            }

            /* Drop frames from unpaired/unknown MACs and reject spoofed node_id */
            uint8_t known_id = 0;
            bool came_online = false;
            if (!g_peers.updateRxStats(rf_msg.mac, rf_msg.rssi, now, &known_id, &came_online)) {
                continue;
            }
            if (hdr.node_id != known_id) {
                continue;
            }

            if (came_online) {
                proto_evt_peer_state_t evt{known_id, 1, rf_msg.rssi};
                emitPeerStateEvent(evt);
            }

            if (hdr.msg_type == PROTO_MSG_RESP || hdr.msg_type == PROTO_MSG_PONG) {
                clearPendingAck(hdr.seq, hdr.node_id, hdr.msg_type);
            }

            /* Forward raw validated packet straight to USB host */
            RawFrameMsg fwd{};
            fwd.len = rf_msg.len;
            memcpy(fwd.data, rf_msg.data, rf_msg.len);
            (void)xQueueSend(g_usb_tx_q, &fwd, 0);

            /* Keep gateway peer table in sync when a node confirms NODE_UNPAIR */
            if (hdr.msg_type == PROTO_MSG_RESP &&
                hdr.cmd_id == PROTO_CMD_NODE_UNPAIR &&
                hdr.len >= sizeof(proto_resp_header_t) &&
                payload != nullptr &&
                payload[0] == PROTO_OK) {
                clearPendingAcksForNode(known_id);
                if (g_peers.removePeer(known_id)) {
                    proto_evt_peer_state_t evt{known_id, 0, rf_msg.rssi};
                    emitPeerStateEvent(evt);
                }
            }
        }

        /* 2. Process outbound commands from USB-CDC (or LVGL) */
        while (xQueueReceive(g_cmd_q, &cmd_msg, 0) == pdTRUE) {
            proto_header_t hdr{};
            const uint8_t *payload = nullptr;
            const proto_status_t st = proto_unpack(cmd_msg.data, cmd_msg.len, &hdr, &payload);
            if (st != PROTO_OK) {
                sendStatusResp(0, PROTO_NODE_GATEWAY, 0, st);
                continue;
            }

            const bool is_gw_local =
                (hdr.node_id == PROTO_NODE_GATEWAY) ||
                (hdr.msg_type == PROTO_MSG_GW_CTRL) ||
                ((PROTO_GET_FLAGS(hdr.ver_flags) & PROTO_FLAG_GW_LOCAL) != 0);

            if (is_gw_local) {
                handleGatewayControl(hdr, payload);
                continue;
            }

            const uint8_t *target_mac = kBroadcastMac;
            proto_peer_entry_t peer{};
            if (hdr.node_id != PROTO_NODE_BROADCAST) {
                if (!g_peers.findById(hdr.node_id, &peer)) {
                    sendStatusResp(hdr.seq, hdr.node_id, hdr.cmd_id, PROTO_ERR_PEER_NOT_FOUND);
                    continue;
                }
                target_mac = peer.mac;
            }

            const bool wants_ack =
                (hdr.node_id != PROTO_NODE_BROADCAST) &&
                ((PROTO_GET_FLAGS(hdr.ver_flags) & PROTO_FLAG_ACK_REQ) != 0) &&
                (hdr.msg_type == PROTO_MSG_CMD || hdr.msg_type == PROTO_MSG_PING);

            if (wants_ack) {
                const uint8_t exp_resp = expectedRespType(hdr.msg_type);
                if (!hasFreePendingAckSlot() || hasPendingAck(hdr.seq, hdr.node_id, exp_resp)) {
                    sendStatusResp(hdr.seq, hdr.node_id, hdr.cmd_id, PROTO_ERR_BUSY);
                    continue;
                }
            }

            if (esp_now_send(target_mac, cmd_msg.data, cmd_msg.len) != ESP_OK) {
                sendStatusResp(hdr.seq, hdr.node_id, hdr.cmd_id, PROTO_ERR_BUSY);
                continue;
            }

            if (wants_ack) {
                (void)trackPendingAck(hdr, target_mac, cmd_msg.data, cmd_msg.len);
            }
        }

        /* 3. ACK retry & peer timeout housekeeping */
        if ((now - last_housekeeping_ms) >= 20) {
            last_housekeeping_ms = now;

            if (g_pairing_active && g_pair_until_ms != 0 && (int32_t)(now - g_pair_until_ms) >= 0) {
                g_pairing_active = false;
                g_pair_until_ms  = 0;
            }

            for (size_t i = 0; i < kMaxPendingAcks; ++i) {
                if (g_pending[i].active && (int32_t)(now - g_pending[i].next_retry_ms) >= 0) {
                    if (g_pending[i].retries_left > 0) {
                        const esp_err_t tx = esp_now_send(
                            g_pending[i].mac, g_pending[i].frame, g_pending[i].frame_len);
                        if (tx == ESP_OK) {
                            g_pending[i].retries_left--;
                            g_pending[i].next_retry_ms = now + kAckRetryInterval;
                        } else if (tx == ESP_ERR_ESPNOW_NOT_FOUND) {
                            const uint16_t seq     = g_pending[i].seq;
                            const uint8_t  node_id = g_pending[i].node_id;
                            const uint8_t  cmd_id  = g_pending[i].cmd_id;
                            g_pending[i].active    = false;
                            sendStatusResp(seq, node_id, cmd_id, PROTO_ERR_PEER_NOT_FOUND);
                        } else {
                            /* Transient TX buffer full: retry next housekeeping tick */
                            g_pending[i].next_retry_ms = now + 20;
                        }
                    } else {
                        const uint16_t seq     = g_pending[i].seq;
                        const uint8_t  node_id = g_pending[i].node_id;
                        const uint8_t  cmd_id  = g_pending[i].cmd_id;
                        g_pending[i].active    = false;
                        sendStatusResp(seq, node_id, cmd_id, PROTO_ERR_TIMEOUT);
                    }
                }
            }

            g_peers.checkTimeouts(now, kPeerOfflineMs, emitPeerStateEvent);
        }

        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

#if ENABLE_LVGL
static void lvglTask(void *arg) {
    (void)arg;
    /*
     * Mount your LVGL display/touch driver here.
     * Read live node state via g_peers.copyAll(...), and trigger actions
     * by packing a proto_header_t + payload into RawFrameMsg and calling
     * xQueueSend(g_cmd_q, &msg, ...) so USB-CDC and LVGL stay in sync.
     */
    for (;;) {
        /* lv_timer_handler(); */
        vTaskDelay(pdMS_TO_TICKS(16));
    }
}
#endif

/* -------------------------------------------------------------------------- */
/* Arduino Entry Points                                                       */
/* -------------------------------------------------------------------------- */

void setup() {
    /* Configure RX buffer before Serial.begin() */
    Serial.setRxBufferSize(2048);
    Serial.begin(115200);

    g_espnow_rx_q = xQueueCreate(24, sizeof(EspNowRxMsg));
    g_cmd_q       = xQueueCreate(16, sizeof(RawFrameMsg));
    g_usb_tx_q    = xQueueCreate(24, sizeof(RawFrameMsg));
    if (g_espnow_rx_q == nullptr || g_cmd_q == nullptr || g_usb_tx_q == nullptr) {
        ESP.restart();
    }

    if (!g_peers.begin(PROTO_DEFAULT_CHANNEL, &g_wifi_channel)) {
        ESP.restart();
    }

    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    if (!isChannelAllowed(g_wifi_channel) ||
        esp_wifi_set_channel(g_wifi_channel, WIFI_SECOND_CHAN_NONE) != ESP_OK) {
        g_wifi_channel = PROTO_DEFAULT_CHANNEL;
        (void)esp_wifi_set_channel(g_wifi_channel, WIFI_SECOND_CHAN_NONE);
    }

    if (esp_now_init() != ESP_OK) {
        ESP.restart();
    }

    /* Register broadcast peer with channel 0 so it tracks runtime channel changes */
    esp_now_peer_info_t bcast{};
    memcpy(bcast.peer_addr, kBroadcastMac, 6);
    bcast.ifidx   = WIFI_IF_STA;
    bcast.channel = 0;
    bcast.encrypt = false;
    if (esp_now_add_peer(&bcast) != ESP_OK) {
        ESP.restart();
    }

    (void)g_peers.syncEspNowPeers();

    /* Register RX callback only after queues, broadcast peer, and peer registry are ready */
    if (esp_now_register_recv_cb(onEspNowRecv) != ESP_OK) {
        ESP.restart();
    }

    BaseType_t ok = pdPASS;
    ok &= xTaskCreatePinnedToCore(usbRxTask,  "usb_rx",  4096, nullptr, 3, nullptr, 1);
    ok &= xTaskCreatePinnedToCore(usbTxTask,  "usb_tx",  4096, nullptr, 3, nullptr, 1);
    ok &= xTaskCreatePinnedToCore(routerTask, "router",  6144, nullptr, 4, nullptr, 1);

#if ENABLE_LVGL
    ok &= xTaskCreatePinnedToCore(lvglTask,   "lvgl_ui", 8192, nullptr, 2, nullptr, 1);
#endif
    if (ok != pdPASS) {
        ESP.restart();
    }
}

void loop() {
    vTaskDelay(portMAX_DELAY);
}
