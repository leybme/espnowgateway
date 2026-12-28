/**
 * @file src/node_c3/node_core.cpp
 * @brief Shared ESP32-C3 runtime: ESP-NOW transport, pairing with channel scan,
 *        NVS pairing/config persistence, seq deduplication, GPIO/PWM commands,
 *        heartbeat telemetry, and dispatch into the compiled role module.
 */

#include "node_core.h"

#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include "roles/role_interface.h"

/* -------------------------------------------------------------------------- */
/* Configuration                                                              */
/* -------------------------------------------------------------------------- */

static constexpr uint8_t  kFwMajor           = 1;
static constexpr uint8_t  kFwMinor           = 1;
static constexpr uint8_t  kFwPatch           = 0;
static constexpr uint32_t kPairBeaconMs      = 1000;
static constexpr uint32_t kDefaultHeartbeat  = 3000;
static constexpr uint32_t kMinHeartbeatMs    = 500;
static constexpr uint32_t kPwmDefaultFreqHz  = 20000;
static constexpr uint32_t kPwmMaxFreqHz      = 312500;
static constexpr size_t   kPwmChannelCount   = 6;
static constexpr size_t   kCmdCacheSize      = 8;
static constexpr size_t   kCmdCacheDetailCap = 32;
static constexpr const char *kNvsNamespace   = "espnow_c3";

#ifndef NODE_DEVICE_TYPE
#define NODE_DEVICE_TYPE PROTO_DEV_RELAY
#endif

#ifndef NODE_PWM_PIN_CH0
#define NODE_PWM_PIN_CH0 8
#endif
#ifndef NODE_PWM_PIN_CH1
#define NODE_PWM_PIN_CH1 2
#endif
#ifndef NODE_PWM_PIN_CH2
#define NODE_PWM_PIN_CH2 3
#endif
#ifndef NODE_PWM_PIN_CH3
#define NODE_PWM_PIN_CH3 4
#endif
#ifndef NODE_PWM_PIN_CH4
#define NODE_PWM_PIN_CH4 5
#endif
#ifndef NODE_PWM_PIN_CH5
#define NODE_PWM_PIN_CH5 6
#endif

#ifdef SOC_LEDC_TIMER_BIT_WIDTH
static constexpr uint8_t kLedcMaxBits = SOC_LEDC_TIMER_BIT_WIDTH;
#else
static constexpr uint8_t kLedcMaxBits = 14;
#endif

static const uint8_t kBroadcastMac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static const uint8_t kZeroMac[6]      = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
static const uint8_t kPwmPins[kPwmChannelCount] = {
    NODE_PWM_PIN_CH0, NODE_PWM_PIN_CH1, NODE_PWM_PIN_CH2,
    NODE_PWM_PIN_CH3, NODE_PWM_PIN_CH4, NODE_PWM_PIN_CH5
};

struct RxMsg {
    uint8_t  mac[6];
    int8_t   rssi;
    uint16_t len;
    uint8_t  data[PROTO_MAX_FRAME_SIZE];
};

struct CachedResp {
    bool     valid;
    uint16_t seq;
    uint8_t  cmd_id;
    uint8_t  status;
    uint8_t  detail_len;
    uint8_t  detail[kCmdCacheDetailCap];
};

/* -------------------------------------------------------------------------- */
/* Node Core State                                                            */
/* -------------------------------------------------------------------------- */

static QueueHandle_t g_rx_q = nullptr;
static Preferences   g_prefs;
static bool          g_nvs_ready = false;

static bool     g_paired            = false;
static uint8_t  g_node_id           = 0;
static uint8_t  g_channel           = PROTO_DEFAULT_CHANNEL;
static uint32_t g_heartbeat_ms      = kDefaultHeartbeat;
static uint8_t  g_gw_mac[6]{};
static int8_t   g_last_rssi         = -127;
static uint16_t g_tx_seq            = 1;
static uint16_t g_last_pair_seq     = 0;
static bool     g_pair_seq_set      = false;
static bool     g_sent_first_beacon = false;

static bool     g_gpio_out_state[22]{};
static bool     g_pwm_attached[kPwmChannelCount]{};
static uint32_t g_pwm_freq[kPwmChannelCount]{};
static uint8_t  g_pwm_res[kPwmChannelCount]{};

static CachedResp g_cmd_cache[kCmdCacheSize]{};
static size_t     g_cmd_cache_idx = 0;

/* -------------------------------------------------------------------------- */
/* Validation & Hardware Helpers                                              */
/* -------------------------------------------------------------------------- */

bool nodeCoreIsSafeGpio(uint8_t pin) {
    if (pin > 21) {
        return false;
    }
    /* SPI flash / VDD_SPI pins on ESP32-C3 */
    if (pin >= 11 && pin <= 17) {
        return false;
    }
#if defined(ARDUINO_USB_CDC_ON_BOOT) && (ARDUINO_USB_CDC_ON_BOOT == 1)
    /* Native USB D- / D+ */
    if (pin == 18 || pin == 19) {
        return false;
    }
#endif
    return true;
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

static uint8_t nextAllowedChannel(uint8_t current_ch) {
    for (uint8_t step = 1; step <= 13; ++step) {
        const uint8_t cand = (uint8_t)(((current_ch - 1 + step) % 13) + 1);
        if (isChannelAllowed(cand)) {
            return cand;
        }
    }
    return PROTO_DEFAULT_CHANNEL;
}

static uint8_t computeLedcResolution(uint32_t freq_hz) {
    if (freq_hz == 0) {
        return kLedcMaxBits;
    }
    uint8_t bits = kLedcMaxBits;
    while (bits > 1 && (80000000ULL / (1ULL << bits)) < freq_hz) {
        bits--;
    }
    return bits;
}

void nodeCoreDetachPwmIfUsingPin(uint8_t pin) {
    for (size_t ch = 0; ch < kPwmChannelCount; ++ch) {
        if (g_pwm_attached[ch] && kPwmPins[ch] == pin) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
            ledcDetach(pin);
#else
            ledcDetachPin(pin);
#endif
            g_pwm_attached[ch] = false;
        }
    }
}

static bool applyPwm(uint8_t ch, uint16_t duty_u16, uint32_t freq_hz) {
    if (ch >= kPwmChannelCount || freq_hz > kPwmMaxFreqHz) {
        return false;
    }
    const uint8_t pin = kPwmPins[ch];
    if (!nodeCoreIsSafeGpio(pin)) {
        return false;
    }

    uint32_t target_freq = (freq_hz != 0) ? freq_hz : (g_pwm_freq[ch] ? g_pwm_freq[ch] : kPwmDefaultFreqHz);
    const uint8_t res    = computeLedcResolution(target_freq);

    bool ok = true;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    if (!g_pwm_attached[ch]) {
        ok = ledcAttachChannel(pin, target_freq, res, ch);
        if (ok) {
            g_pwm_attached[ch] = true;
            g_pwm_freq[ch]     = target_freq;
            g_pwm_res[ch]      = res;
        }
    } else if (g_pwm_freq[ch] != target_freq || g_pwm_res[ch] != res) {
        ok = ledcChangeFrequency(pin, target_freq, res) > 0;
        if (ok) {
            g_pwm_freq[ch] = target_freq;
            g_pwm_res[ch]  = res;
        }
    }
    if (ok) {
        const uint32_t max_duty = (1UL << g_pwm_res[ch]) - 1UL;
        const uint32_t duty     = (uint32_t)(((uint64_t)duty_u16 * max_duty + 32767ULL) / 65535ULL);
        ok = ledcWriteChannel(ch, duty);
    }
#else
    if (!g_pwm_attached[ch] || g_pwm_freq[ch] != target_freq || g_pwm_res[ch] != res) {
        ok = ledcSetup(ch, target_freq, res) > 0;
        if (ok) {
            if (!g_pwm_attached[ch]) {
                ledcAttachPin(pin, ch);
            }
            g_pwm_attached[ch] = true;
            g_pwm_freq[ch]     = target_freq;
            g_pwm_res[ch]      = res;
        }
    }
    if (ok) {
        const uint32_t max_duty = (1UL << g_pwm_res[ch]) - 1UL;
        const uint32_t duty     = (uint32_t)(((uint64_t)duty_u16 * max_duty + 32767ULL) / 65535ULL);
        ledcWrite(ch, duty);
    }
#endif
    return ok;
}

/* -------------------------------------------------------------------------- */
/* NVS & ESP-NOW Helpers                                                      */
/* -------------------------------------------------------------------------- */

static void loadConfigFromNvs() {
    g_nvs_ready = g_prefs.begin(kNvsNamespace, false);
    if (!g_nvs_ready) {
        return;
    }

    g_paired  = g_prefs.getBool("paired", false);
    g_node_id = g_prefs.getUChar("node_id", 0);
    const uint8_t saved_ch = g_prefs.getUChar("channel", PROTO_DEFAULT_CHANNEL);
    g_channel = (saved_ch >= 1 && saved_ch <= 13) ? saved_ch : PROTO_DEFAULT_CHANNEL;

    const uint32_t saved_hb = g_prefs.getUInt("hb_ms", kDefaultHeartbeat);
    g_heartbeat_ms = (saved_hb >= kMinHeartbeatMs && saved_hb <= 60000U) ? saved_hb : kDefaultHeartbeat;

    if (g_paired && g_node_id != 0 && g_node_id != PROTO_NODE_BROADCAST &&
        g_prefs.getBytesLength("gw_mac") == 6) {
        g_prefs.getBytes("gw_mac", g_gw_mac, 6);
        if (memcmp(g_gw_mac, kZeroMac, 6) == 0 || memcmp(g_gw_mac, kBroadcastMac, 6) == 0) {
            g_paired = false;
        }
    } else {
        g_paired = false;
    }
}

static void saveConfigToNvs() {
    if (!g_nvs_ready) {
        return;
    }
    g_prefs.putBool("paired", g_paired);
    g_prefs.putUChar("node_id", g_node_id);
    g_prefs.putUChar("channel", g_channel);
    g_prefs.putUInt("hb_ms", g_heartbeat_ms);
    if (g_paired) {
        g_prefs.putBytes("gw_mac", g_gw_mac, 6);
    } else {
        g_prefs.remove("gw_mac");
    }
}

static bool addPeerTrackChannel(const uint8_t mac[6]) {
    esp_now_peer_info_t info{};
    memcpy(info.peer_addr, mac, 6);
    info.ifidx   = WIFI_IF_STA;
    info.channel = 0; /* Track active Wi-Fi interface channel */
    info.encrypt = false;

    if (esp_now_is_peer_exist(mac)) {
        return esp_now_mod_peer(&info) == ESP_OK;
    }
    return esp_now_add_peer(&info) == ESP_OK;
}

static void sendFrame(const uint8_t dst_mac[6],
                      const proto_header_t &hdr,
                      const uint8_t *payload) {
    uint8_t raw[PROTO_MAX_FRAME_SIZE];
    const size_t n = proto_pack(raw, sizeof(raw), &hdr, payload);
    if (n > 0) {
        (void)esp_now_send(dst_mac, raw, n);
    }
}

void nodeCoreSendResp(uint16_t seq,
                      uint8_t cmd_id,
                      proto_status_t status,
                      const uint8_t *detail,
                      uint8_t detail_len) {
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
    hdr.node_id   = g_node_id;
    hdr.cmd_id    = cmd_id;
    hdr.len       = (uint8_t)(sizeof(rh) + detail_len);
    sendFrame(g_gw_mac, hdr, buf);
}

void nodeCoreSendEvent(uint8_t evt_cmd_id,
                       const uint8_t *payload,
                       uint8_t payload_len) {
    if (!g_paired) {
        return;
    }
    proto_header_t hdr{};
    hdr.ver_flags = PROTO_MAKE_VER_FLAGS(PROTO_VERSION, PROTO_FLAG_NONE);
    hdr.msg_type  = PROTO_MSG_EVENT;
    hdr.seq       = g_tx_seq++;
    hdr.node_id   = g_node_id;
    hdr.cmd_id    = evt_cmd_id;
    hdr.len       = payload_len;
    sendFrame(g_gw_mac, hdr, payload);
}

static void cacheResp(uint16_t seq,
                      uint8_t cmd_id,
                      proto_status_t status,
                      const uint8_t *detail,
                      uint8_t detail_len) {
    if (seq == 0 || detail_len > kCmdCacheDetailCap) {
        return;
    }
    CachedResp &slot = g_cmd_cache[g_cmd_cache_idx];
    slot.valid      = true;
    slot.seq        = seq;
    slot.cmd_id     = cmd_id;
    slot.status     = (uint8_t)status;
    slot.detail_len = detail_len;
    if (detail_len > 0 && detail != nullptr) {
        memcpy(slot.detail, detail, detail_len);
    }
    g_cmd_cache_idx = (g_cmd_cache_idx + 1) % kCmdCacheSize;
}

static bool replayCachedResp(uint16_t seq, uint8_t cmd_id) {
    if (seq == 0) {
        return false;
    }
    for (size_t i = 0; i < kCmdCacheSize; ++i) {
        if (g_cmd_cache[i].valid &&
            g_cmd_cache[i].seq == seq &&
            g_cmd_cache[i].cmd_id == cmd_id) {
            nodeCoreSendResp(seq,
                             cmd_id,
                             (proto_status_t)g_cmd_cache[i].status,
                             g_cmd_cache[i].detail,
                             g_cmd_cache[i].detail_len);
            return true;
        }
    }
    return false;
}

static void clearCmdCache() {
    memset(g_cmd_cache, 0, sizeof(g_cmd_cache));
    g_cmd_cache_idx = 0;
}

void nodeCoreSendRespAndCache(const proto_header_t &hdr,
                              proto_status_t status,
                              const uint8_t *detail,
                              uint8_t detail_len) {
    const bool cacheable =
        (hdr.node_id == g_node_id) &&
        ((PROTO_GET_FLAGS(hdr.ver_flags) & PROTO_FLAG_ACK_REQ) != 0) &&
        (hdr.seq != 0);
    if (cacheable) {
        cacheResp(hdr.seq, hdr.cmd_id, status, detail, detail_len);
    }
    nodeCoreSendResp(hdr.seq, hdr.cmd_id, status, detail, detail_len);
}

/* -------------------------------------------------------------------------- */
/* ESP-NOW Receive Callback                                                   */
/* -------------------------------------------------------------------------- */

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
static void onEspNowRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    if (g_rx_q == nullptr || info == nullptr || data == nullptr ||
        len <= 0 || len > (int)PROTO_MAX_FRAME_SIZE) {
        return;
    }
    RxMsg msg{};
    memcpy(msg.mac, info->src_addr, 6);
    msg.rssi = (info->rx_ctrl != nullptr) ? (int8_t)info->rx_ctrl->rssi : -127;
    msg.len  = (uint16_t)len;
    memcpy(msg.data, data, (size_t)len);
    (void)xQueueSend(g_rx_q, &msg, 0);
}
#else
static void onEspNowRecv(const uint8_t *mac, const uint8_t *data, int len) {
    if (g_rx_q == nullptr || mac == nullptr || data == nullptr ||
        len <= 0 || len > (int)PROTO_MAX_FRAME_SIZE) {
        return;
    }
    RxMsg msg{};
    memcpy(msg.mac, mac, 6);
    msg.rssi = -127;
    msg.len  = (uint16_t)len;
    memcpy(msg.data, data, (size_t)len);
    (void)xQueueSend(g_rx_q, &msg, 0);
}
#endif

/* -------------------------------------------------------------------------- */
/* Command Dispatcher (Common + Active Role)                                  */
/* -------------------------------------------------------------------------- */

static void handleNodeCmd(const proto_header_t &hdr, const uint8_t *payload) {
    /* Replay cached response on retried unicast ACK_REQ commands */
    if (hdr.node_id == g_node_id &&
        ((PROTO_GET_FLAGS(hdr.ver_flags) & PROTO_FLAG_ACK_REQ) != 0) &&
        replayCachedResp(hdr.seq, hdr.cmd_id)) {
        return;
    }

    switch (hdr.cmd_id) {
        case PROTO_CMD_NODE_GET_INFO: {
            proto_node_info_t info{};
            info.device_type  = NODE_DEVICE_TYPE;
            info.fw_major     = kFwMajor;
            info.fw_minor     = kFwMinor;
            info.fw_patch     = kFwPatch;
            info.node_id      = g_node_id;
            info.channel      = g_channel;
            info.uptime_ms    = millis();
            info.heartbeat_ms = (uint16_t)((g_heartbeat_ms > 65535U) ? 65535U : g_heartbeat_ms);
            info.capabilities = (uint16_t)(kCapGpio | kCapPwm | roleCapabilities());
            nodeCoreSendRespAndCache(hdr, PROTO_OK,
                                     reinterpret_cast<const uint8_t *>(&info), sizeof(info));
            break;
        }
        case PROTO_CMD_NODE_GET_TEL: {
            proto_tel_heartbeat_t hb{};
            hb.uptime_ms = millis();
            hb.vbat_mv   = 0;
            hb.rssi      = g_last_rssi;
            hb.flags     = 0;
            nodeCoreSendRespAndCache(hdr, PROTO_OK,
                                     reinterpret_cast<const uint8_t *>(&hb), sizeof(hb));
            break;
        }
        case PROTO_CMD_NODE_SET_GPIO: {
            if (hdr.len < sizeof(proto_node_set_gpio_t) || payload == nullptr) {
                nodeCoreSendRespAndCache(hdr, PROTO_ERR_INVALID_ARG);
                break;
            }
            proto_node_set_gpio_t req{};
            memcpy(&req, payload, sizeof(req));
            if (!nodeCoreIsSafeGpio(req.pin) || req.value > 2) {
                nodeCoreSendRespAndCache(hdr, PROTO_ERR_INVALID_ARG);
                break;
            }
            nodeCoreDetachPwmIfUsingPin(req.pin);
            pinMode(req.pin, OUTPUT);
            const bool next_level = (req.value == 2) ? !g_gpio_out_state[req.pin] : (req.value == 1);
            g_gpio_out_state[req.pin] = next_level;
            digitalWrite(req.pin, next_level ? HIGH : LOW);
            nodeCoreSendRespAndCache(hdr, PROTO_OK);
            break;
        }
        case PROTO_CMD_NODE_GET_GPIO: {
            if (hdr.len < sizeof(proto_node_get_gpio_req_t) || payload == nullptr) {
                nodeCoreSendRespAndCache(hdr, PROTO_ERR_INVALID_ARG);
                break;
            }
            const uint8_t pin = payload[0];
            if (!nodeCoreIsSafeGpio(pin)) {
                nodeCoreSendRespAndCache(hdr, PROTO_ERR_INVALID_ARG);
                break;
            }
            proto_node_get_gpio_resp_t resp{};
            resp.pin   = pin;
            resp.value = (uint8_t)digitalRead(pin);
            nodeCoreSendRespAndCache(hdr, PROTO_OK,
                                     reinterpret_cast<const uint8_t *>(&resp), sizeof(resp));
            break;
        }
        case PROTO_CMD_NODE_SET_PWM: {
            if (hdr.len < sizeof(proto_node_set_pwm_t) || payload == nullptr) {
                nodeCoreSendRespAndCache(hdr, PROTO_ERR_INVALID_ARG);
                break;
            }
            proto_node_set_pwm_t req{};
            memcpy(&req, payload, sizeof(req));
            const bool ok = applyPwm(req.channel, req.duty_u16, req.freq_hz);
            nodeCoreSendRespAndCache(hdr, ok ? PROTO_OK : PROTO_ERR_INVALID_ARG);
            break;
        }
        case PROTO_CMD_NODE_SET_CONFIG: {
            if (hdr.len < sizeof(proto_node_set_config_t) || payload == nullptr) {
                nodeCoreSendRespAndCache(hdr, PROTO_ERR_INVALID_ARG);
                break;
            }
            proto_node_set_config_t cfg{};
            memcpy(&cfg, payload, sizeof(cfg));
            if (cfg.channel != 0 && !isChannelAllowed(cfg.channel)) {
                nodeCoreSendRespAndCache(hdr, PROTO_ERR_INVALID_ARG);
                break;
            }
            if (cfg.heartbeat_ms != 0 && cfg.heartbeat_ms < kMinHeartbeatMs) {
                nodeCoreSendRespAndCache(hdr, PROTO_ERR_INVALID_ARG);
                break;
            }

            if (cfg.heartbeat_ms != 0) {
                g_heartbeat_ms = cfg.heartbeat_ms;
            }

            const bool switch_ch = (cfg.channel != 0 && cfg.channel != g_channel);
            nodeCoreSendRespAndCache(hdr, PROTO_OK);
            if (switch_ch) {
                vTaskDelay(pdMS_TO_TICKS(20));
                if (esp_wifi_set_channel(cfg.channel, WIFI_SECOND_CHAN_NONE) == ESP_OK) {
                    g_channel = cfg.channel;
                }
            }
            saveConfigToNvs();
            break;
        }
        case PROTO_CMD_NODE_UNPAIR: {
            nodeCoreSendResp(hdr.seq, hdr.cmd_id, PROTO_OK);
            vTaskDelay(pdMS_TO_TICKS(20));
            if (esp_now_is_peer_exist(g_gw_mac)) {
                (void)esp_now_del_peer(g_gw_mac);
            }
            g_paired            = false;
            g_node_id           = 0;
            g_pair_seq_set      = false;
            g_sent_first_beacon = false;
            memset(g_gw_mac, 0, sizeof(g_gw_mac));
            clearCmdCache();
            saveConfigToNvs();
            break;
        }
        case PROTO_CMD_NODE_REBOOT: {
            nodeCoreSendResp(hdr.seq, hdr.cmd_id, PROTO_OK);
            vTaskDelay(pdMS_TO_TICKS(50));
            ESP.restart();
            break;
        }
        default:
            if (!roleHandleCmd(hdr, payload)) {
                nodeCoreSendRespAndCache(hdr, PROTO_ERR_UNKNOWN_CMD);
            }
            break;
    }
}

/* -------------------------------------------------------------------------- */
/* Main Node Task (Single-Core RISC-V)                                        */
/* -------------------------------------------------------------------------- */

static void nodeTask(void *arg) {
    (void)arg;
    RxMsg rx{};
    uint32_t last_beacon_ms = 0;
    uint32_t last_hb_ms     = 0;

    for (;;) {
        const uint32_t now = millis();

        /* Non-blocking role state machine (servo dwell, motion completion events, etc.) */
        roleTick(now);

        while (xQueueReceive(g_rx_q, &rx, 0) == pdTRUE) {
            proto_header_t hdr{};
            const uint8_t *payload = nullptr;
            if (proto_unpack(rx.data, rx.len, &hdr, &payload) != PROTO_OK) {
                continue;
            }

            if (!g_paired) {
                if (hdr.msg_type == PROTO_MSG_PAIR_ACK &&
                    hdr.len >= sizeof(proto_pair_ack_t) &&
                    payload != nullptr &&
                    g_pair_seq_set &&
                    hdr.seq == g_last_pair_seq) {
                    proto_pair_ack_t ack{};
                    memcpy(&ack, payload, sizeof(ack));
                    if (ack.status == PROTO_OK &&
                        ack.assigned_node_id != 0 &&
                        ack.assigned_node_id != PROTO_NODE_BROADCAST &&
                        isChannelAllowed(ack.channel) &&
                        memcmp(ack.gw_mac, kZeroMac, 6) != 0 &&
                        memcmp(ack.gw_mac, kBroadcastMac, 6) != 0 &&
                        memcmp(ack.gw_mac, rx.mac, 6) == 0 &&
                        esp_wifi_set_channel(ack.channel, WIFI_SECOND_CHAN_NONE) == ESP_OK) {
                        g_node_id      = ack.assigned_node_id;
                        g_channel      = ack.channel;
                        memcpy(g_gw_mac, ack.gw_mac, 6);
                        g_last_rssi    = rx.rssi;
                        g_paired       = true;
                        g_pair_seq_set = false;
                        (void)addPeerTrackChannel(g_gw_mac);
                        clearCmdCache();
                        saveConfigToNvs();
                    }
                }
                continue;
            }

            /* Reject packets not originating from the paired gateway MAC */
            if (memcmp(rx.mac, g_gw_mac, 6) != 0) {
                continue;
            }

            /* Ignore frames not addressed to us or broadcast */
            if (hdr.node_id != g_node_id && hdr.node_id != PROTO_NODE_BROADCAST) {
                continue;
            }

            g_last_rssi = rx.rssi;

            if (hdr.msg_type == PROTO_MSG_PING &&
                hdr.len >= sizeof(proto_ping_t) && payload != nullptr) {
                proto_ping_t ping{};
                memcpy(&ping, payload, sizeof(ping));
                proto_pong_t pong{ping.timestamp_ms, g_last_rssi};

                proto_header_t out_hdr{};
                out_hdr.ver_flags = PROTO_MAKE_VER_FLAGS(PROTO_VERSION, PROTO_FLAG_IS_ACK);
                out_hdr.msg_type  = PROTO_MSG_PONG;
                out_hdr.seq       = hdr.seq;
                out_hdr.node_id   = g_node_id;
                out_hdr.cmd_id    = 0;
                out_hdr.len       = sizeof(pong);
                sendFrame(g_gw_mac, out_hdr, reinterpret_cast<const uint8_t *>(&pong));
            } else if (hdr.msg_type == PROTO_MSG_CMD) {
                handleNodeCmd(hdr, payload);
            }
        }

        /* Unpaired: cycle across allowed Wi-Fi channels and broadcast PAIR_REQ */
        if (!g_paired && (!g_sent_first_beacon || (now - last_beacon_ms) >= kPairBeaconMs)) {
            if (g_sent_first_beacon) {
                const uint8_t next_ch = nextAllowedChannel(g_channel);
                if (esp_wifi_set_channel(next_ch, WIFI_SECOND_CHAN_NONE) == ESP_OK) {
                    g_channel = next_ch;
                }
            }
            g_sent_first_beacon = true;
            last_beacon_ms      = now;

            proto_pair_req_t req{};
            req.device_type  = NODE_DEVICE_TYPE;
            req.fw_major     = kFwMajor;
            req.fw_minor     = kFwMinor;
            req.fw_patch     = kFwPatch;
            req.capabilities = (uint16_t)(kCapGpio | kCapPwm | roleCapabilities());
            if (esp_wifi_get_mac(WIFI_IF_STA, req.node_mac) != ESP_OK) {
                continue;
            }

            if (g_tx_seq == 0) {
                g_tx_seq = 1;
            }
            g_last_pair_seq = g_tx_seq++;
            g_pair_seq_set  = true;

            proto_header_t hdr{};
            hdr.ver_flags = PROTO_MAKE_VER_FLAGS(PROTO_VERSION, PROTO_FLAG_NONE);
            hdr.msg_type  = PROTO_MSG_PAIR_REQ;
            hdr.seq       = g_last_pair_seq;
            hdr.node_id   = PROTO_NODE_BROADCAST;
            hdr.cmd_id    = 0;
            hdr.len       = sizeof(req);
            sendFrame(kBroadcastMac, hdr, reinterpret_cast<const uint8_t *>(&req));
        }

        /* Paired: send periodic heartbeat telemetry */
        if (g_paired && (now - last_hb_ms) >= g_heartbeat_ms) {
            last_hb_ms = now;
            proto_tel_heartbeat_t hb{};
            hb.uptime_ms = now;
            hb.vbat_mv   = 0;
            hb.rssi      = g_last_rssi;
            hb.flags     = 0;

            proto_header_t hdr{};
            hdr.ver_flags = PROTO_MAKE_VER_FLAGS(PROTO_VERSION, PROTO_FLAG_NONE);
            hdr.msg_type  = PROTO_MSG_TELEMETRY;
            hdr.seq       = g_tx_seq++;
            hdr.node_id   = g_node_id;
            hdr.cmd_id    = PROTO_TEL_HEARTBEAT;
            hdr.len       = sizeof(hb);
            sendFrame(g_gw_mac, hdr, reinterpret_cast<const uint8_t *>(&hb));
        }

        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

/* -------------------------------------------------------------------------- */
/* Core Entry Point                                                           */
/* -------------------------------------------------------------------------- */

void nodeCoreSetup() {
    Serial.begin(115200);
    loadConfigFromNvs();
    roleInit();

    g_rx_q = xQueueCreate(16, sizeof(RxMsg));
    if (g_rx_q == nullptr) {
        ESP.restart();
    }

    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    if (!isChannelAllowed(g_channel) ||
        esp_wifi_set_channel(g_channel, WIFI_SECOND_CHAN_NONE) != ESP_OK) {
        g_channel = PROTO_DEFAULT_CHANNEL;
        (void)esp_wifi_set_channel(g_channel, WIFI_SECOND_CHAN_NONE);
    }

    if (esp_now_init() != ESP_OK) {
        ESP.restart();
    }

    if (!addPeerTrackChannel(kBroadcastMac)) {
        ESP.restart();
    }
    if (g_paired) {
        (void)addPeerTrackChannel(g_gw_mac);
    }

    /* Register RX callback only after queue, role, and peers are ready */
    if (esp_now_register_recv_cb(onEspNowRecv) != ESP_OK) {
        ESP.restart();
    }

    if (xTaskCreate(nodeTask, "node_c3", 4096, nullptr, 3, nullptr) != pdPASS) {
        ESP.restart();
    }
}
