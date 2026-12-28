/**
 * @file src/node_c3/roles/role_ding_trigger.cpp
 * @brief DingTrigger role: non-blocking RC servo actuator using 50 Hz LEDC PWM.
 *        Supports both degree (0..180) and microsecond pulse (min_us..max_us) units,
 *        storing canonical microsecond values in NVS ("role_ding").
 */

#include "role_interface.h"

#include <Arduino.h>
#include <Preferences.h>
#include <cstring>

#include "../node_core.h"
#include "proto_roles.h"

#ifndef DING_SERVO_PIN
#define DING_SERVO_PIN 4
#endif
#ifndef DING_LEDC_CH
#define DING_LEDC_CH 0
#endif
#ifndef DING_DEFAULT_MIN_US
#define DING_DEFAULT_MIN_US 500
#endif
#ifndef DING_DEFAULT_MAX_US
#define DING_DEFAULT_MAX_US 2500
#endif
#ifndef DING_DEFAULT_ZERO_US
#define DING_DEFAULT_ZERO_US 500
#endif
#ifndef DING_DEFAULT_DING_US
#define DING_DEFAULT_DING_US 1500
#endif
#ifndef DING_DEFAULT_DWELL_MS
#define DING_DEFAULT_DWELL_MS 250
#endif

static constexpr uint32_t kServoFreqHz    = 50;
static constexpr uint32_t kServoPeriodUs  = 20000;
static constexpr uint8_t  kServoResBits   = 14; /* ESP32-C3 LEDC max = 14-bit (1.22 us/step) */
static constexpr uint32_t kServoMaxDuty   = (1UL << kServoResBits) - 1UL;
static constexpr uint16_t kAbsMinUs       = 400;
static constexpr uint16_t kAbsMaxUs       = 3000;
static constexpr uint16_t kMinDwellMs     = 20;
static constexpr uint16_t kMaxDwellMs     = 10000;
static constexpr const char *kRoleNvsNs   = "role_ding";

enum DingState : uint8_t {
    DING_IDLE     = 0,
    DING_DWELLING = 1
};

static Preferences g_prefs;
static bool        g_nvs_ready  = false;
static bool        g_attached   = false;
static uint8_t     g_pin        = DING_SERVO_PIN;
static uint8_t     g_unit_mode  = PROTO_DING_UNIT_DEG;
static uint16_t    g_min_us     = DING_DEFAULT_MIN_US;
static uint16_t    g_max_us     = DING_DEFAULT_MAX_US;
static uint16_t    g_zero_us    = DING_DEFAULT_ZERO_US;
static uint16_t    g_ding_us    = DING_DEFAULT_DING_US;
static uint16_t    g_dwell_ms   = DING_DEFAULT_DWELL_MS;
static uint16_t    g_current_us = DING_DEFAULT_ZERO_US;
static DingState   g_state      = DING_IDLE;
static uint32_t    g_return_ms  = 0;

static uint16_t clampUs(uint16_t us) {
    if (us < g_min_us) return g_min_us;
    if (us > g_max_us) return g_max_us;
    return us;
}

static bool convertToUs(uint8_t unit, uint16_t val, uint16_t *out_us) {
    if (unit == PROTO_DING_UNIT_DEG) {
        if (val > 180) return false;
        const uint32_t span = (uint32_t)(g_max_us - g_min_us);
        *out_us = (uint16_t)(g_min_us + (span * val + 90U) / 180U);
        return true;
    }
    if (unit == PROTO_DING_UNIT_US) {
        if (val < g_min_us || val > g_max_us) return false;
        *out_us = val;
        return true;
    }
    return false;
}

static void detachServo() {
    if (!g_attached) {
        return;
    }
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcDetach(g_pin);
#else
    ledcDetachPin(g_pin);
#endif
    g_attached = false;
}

static bool attachServo() {
    if (!nodeCoreIsSafeGpio(g_pin)) {
        return false;
    }
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    g_attached = ledcAttachChannel(g_pin, kServoFreqHz, kServoResBits, DING_LEDC_CH);
#else
    if (ledcSetup(DING_LEDC_CH, kServoFreqHz, kServoResBits) > 0) {
        ledcAttachPin(g_pin, DING_LEDC_CH);
        g_attached = true;
    }
#endif
    return g_attached;
}

static void writePulseUs(uint16_t us) {
    const uint16_t clamped = clampUs(us);
    g_current_us = clamped;
    if (!g_attached && !attachServo()) {
        return;
    }
    const uint32_t duty = (uint32_t)(((uint32_t)clamped * kServoMaxDuty + (kServoPeriodUs / 2U)) / kServoPeriodUs);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    (void)ledcWriteChannel(DING_LEDC_CH, duty);
#else
    ledcWrite(DING_LEDC_CH, duty);
#endif
}

static void fillState(proto_ding_state_t &st) {
    st.pin        = g_pin;
    st.unit_mode  = g_unit_mode;
    st.zero_us    = g_zero_us;
    st.ding_us    = g_ding_us;
    st.dwell_ms   = g_dwell_ms;
    st.min_us     = g_min_us;
    st.max_us     = g_max_us;
    st.state      = (uint8_t)g_state;
    st.current_us = g_current_us;
}

static void saveCfgToNvs() {
    if (!g_nvs_ready) {
        return;
    }
    g_prefs.putUChar("pin", g_pin);
    g_prefs.putUChar("unit", g_unit_mode);
    g_prefs.putUShort("min_us", g_min_us);
    g_prefs.putUShort("max_us", g_max_us);
    g_prefs.putUShort("zero_us", g_zero_us);
    g_prefs.putUShort("ding_us", g_ding_us);
    g_prefs.putUShort("dwell", g_dwell_ms);
}

void roleInit() {
    g_nvs_ready = g_prefs.begin(kRoleNvsNs, false);
    if (g_nvs_ready) {
        const uint8_t p  = g_prefs.getUChar("pin", DING_SERVO_PIN);
        g_pin            = nodeCoreIsSafeGpio(p) ? p : DING_SERVO_PIN;
        const uint8_t u  = g_prefs.getUChar("unit", PROTO_DING_UNIT_DEG);
        g_unit_mode      = (u <= (uint8_t)PROTO_DING_UNIT_US) ? u : (uint8_t)PROTO_DING_UNIT_DEG;
        const uint16_t mn = g_prefs.getUShort("min_us", DING_DEFAULT_MIN_US);
        const uint16_t mx = g_prefs.getUShort("max_us", DING_DEFAULT_MAX_US);
        if (mn >= kAbsMinUs && mx <= kAbsMaxUs && mn < mx) {
            g_min_us = mn;
            g_max_us = mx;
        }
        g_zero_us = clampUs(g_prefs.getUShort("zero_us", DING_DEFAULT_ZERO_US));
        g_ding_us = clampUs(g_prefs.getUShort("ding_us", DING_DEFAULT_DING_US));
        const uint16_t dw = g_prefs.getUShort("dwell", DING_DEFAULT_DWELL_MS);
        g_dwell_ms = (dw >= kMinDwellMs && dw <= kMaxDwellMs) ? dw : DING_DEFAULT_DWELL_MS;
    }

    (void)attachServo();
    writePulseUs(g_zero_us);
}

void roleTick(uint32_t now_ms) {
    if (g_state == DING_DWELLING && (int32_t)(now_ms - g_return_ms) >= 0) {
        g_state = DING_IDLE;
        writePulseUs(g_zero_us);
        proto_evt_ding_done_t evt{g_zero_us};
        nodeCoreSendEvent(PROTO_EVT_DING_DONE,
                          reinterpret_cast<const uint8_t *>(&evt), sizeof(evt));
    }
}

bool roleHandleCmd(const proto_header_t &hdr, const uint8_t *payload) {
    switch (hdr.cmd_id) {
        case PROTO_CMD_DING_FIRE: {
            uint16_t dwell = g_dwell_ms;
            if (hdr.len >= sizeof(proto_ding_fire_t) && payload != nullptr) {
                proto_ding_fire_t req{};
                memcpy(&req, payload, sizeof(req));
                if (req.dwell_ms != 0) {
                    if (req.dwell_ms < kMinDwellMs || req.dwell_ms > kMaxDwellMs) {
                        nodeCoreSendRespAndCache(hdr, PROTO_ERR_INVALID_ARG);
                        return true;
                    }
                    dwell = req.dwell_ms;
                }
            }
            writePulseUs(g_ding_us);
            g_state     = DING_DWELLING;
            g_return_ms = millis() + dwell;

            proto_ding_state_t st{};
            fillState(st);
            nodeCoreSendRespAndCache(hdr, PROTO_OK,
                                     reinterpret_cast<const uint8_t *>(&st), sizeof(st));
            return true;
        }
        case PROTO_CMD_DING_MOVE_TO: {
            if (hdr.len < sizeof(proto_ding_move_to_t) || payload == nullptr) {
                nodeCoreSendRespAndCache(hdr, PROTO_ERR_INVALID_ARG);
                return true;
            }
            proto_ding_move_to_t req{};
            memcpy(&req, payload, sizeof(req));
            uint16_t target_us = 0;
            if (!convertToUs(req.unit, req.value, &target_us)) {
                nodeCoreSendRespAndCache(hdr, PROTO_ERR_INVALID_ARG);
                return true;
            }
            g_state = DING_IDLE;
            writePulseUs(target_us);

            proto_ding_state_t st{};
            fillState(st);
            nodeCoreSendRespAndCache(hdr, PROTO_OK,
                                     reinterpret_cast<const uint8_t *>(&st), sizeof(st));
            return true;
        }
        case PROTO_CMD_DING_SET_CFG: {
            if (hdr.len < sizeof(proto_ding_set_cfg_t) || payload == nullptr) {
                nodeCoreSendRespAndCache(hdr, PROTO_ERR_INVALID_ARG);
                return true;
            }
            proto_ding_set_cfg_t cfg{};
            memcpy(&cfg, payload, sizeof(cfg));
            if (!nodeCoreIsSafeGpio(cfg.pin) ||
                cfg.unit_mode > PROTO_DING_UNIT_US ||
                cfg.min_us < kAbsMinUs || cfg.max_us > kAbsMaxUs || cfg.min_us >= cfg.max_us ||
                cfg.dwell_ms < kMinDwellMs || cfg.dwell_ms > kMaxDwellMs) {
                nodeCoreSendRespAndCache(hdr, PROTO_ERR_INVALID_ARG);
                return true;
            }

            /* Validate using candidate min_us/max_us before mutating globals */
            const uint16_t old_min = g_min_us;
            const uint16_t old_max = g_max_us;
            g_min_us = cfg.min_us;
            g_max_us = cfg.max_us;
            uint16_t new_zero_us = 0;
            uint16_t new_ding_us = 0;
            if (!convertToUs(cfg.unit_mode, cfg.zero_val, &new_zero_us) ||
                !convertToUs(cfg.unit_mode, cfg.ding_val, &new_ding_us)) {
                g_min_us = old_min;
                g_max_us = old_max;
                nodeCoreSendRespAndCache(hdr, PROTO_ERR_INVALID_ARG);
                return true;
            }

            if (cfg.pin != g_pin) {
                detachServo();
                g_pin = cfg.pin;
                (void)attachServo();
            }
            g_unit_mode = cfg.unit_mode;
            g_zero_us   = new_zero_us;
            g_ding_us   = new_ding_us;
            g_dwell_ms  = cfg.dwell_ms;
            if (g_state == DING_IDLE) {
                writePulseUs(g_zero_us);
            }
            saveCfgToNvs();

            proto_ding_state_t st{};
            fillState(st);
            nodeCoreSendRespAndCache(hdr, PROTO_OK,
                                     reinterpret_cast<const uint8_t *>(&st), sizeof(st));
            return true;
        }
        case PROTO_CMD_DING_GET_CFG: {
            proto_ding_state_t st{};
            fillState(st);
            nodeCoreSendRespAndCache(hdr, PROTO_OK,
                                     reinterpret_cast<const uint8_t *>(&st), sizeof(st));
            return true;
        }
        default:
            return false;
    }
}

uint16_t roleCapabilities() {
    return kCapDing;
}
