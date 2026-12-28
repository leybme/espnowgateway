/**
 * @file src/node_c3/roles/role_light_switch.cpp
 * @brief LightSwitch role: digital output with configurable polarity invert
 *        (active-HIGH / active-LOW) and boot state persisted in NVS.
 */

#include "role_interface.h"

#include <Arduino.h>
#include <Preferences.h>
#include <cstring>

#include "../node_core.h"
#include "proto_roles.h"

#ifndef LIGHT_OUT_PIN
#define LIGHT_OUT_PIN 8
#endif
#ifndef LIGHT_DEFAULT_INVERTED
#define LIGHT_DEFAULT_INVERTED 0
#endif
#ifndef LIGHT_DEFAULT_BOOT_STATE
#define LIGHT_DEFAULT_BOOT_STATE PROTO_LIGHT_BOOT_OFF
#endif

static constexpr const char *kRoleNvsNs = "role_light";

static Preferences g_prefs;
static bool        g_nvs_ready    = false;
static uint8_t     g_pin          = LIGHT_OUT_PIN;
static bool        g_inverted     = (LIGHT_DEFAULT_INVERTED != 0);
static uint8_t     g_boot_state   = LIGHT_DEFAULT_BOOT_STATE;
static bool        g_logical_on   = false;

static bool physicalLevel() {
    return g_inverted ? !g_logical_on : g_logical_on;
}

static void applyOutput() {
    if (!nodeCoreIsSafeGpio(g_pin)) {
        return;
    }
    nodeCoreDetachPwmIfUsingPin(g_pin);
    pinMode(g_pin, OUTPUT);
    digitalWrite(g_pin, physicalLevel() ? HIGH : LOW);
}

static void fillState(proto_light_state_t &st) {
    st.logical_state  = g_logical_on ? 1 : 0;
    st.physical_level = physicalLevel() ? 1 : 0;
    st.pin            = g_pin;
    st.inverted       = g_inverted ? 1 : 0;
    st.boot_state     = g_boot_state;
}

static void saveCfgToNvs() {
    if (!g_nvs_ready) {
        return;
    }
    g_prefs.putUChar("pin", g_pin);
    g_prefs.putBool("inv", g_inverted);
    g_prefs.putUChar("boot", g_boot_state);
}

static void saveLastStateToNvs() {
    if (!g_nvs_ready || g_boot_state != PROTO_LIGHT_BOOT_RESTORE) {
        return;
    }
    g_prefs.putBool("last", g_logical_on);
}

void roleInit() {
    g_nvs_ready = g_prefs.begin(kRoleNvsNs, false);
    if (g_nvs_ready) {
        const uint8_t p = g_prefs.getUChar("pin", LIGHT_OUT_PIN);
        g_pin           = nodeCoreIsSafeGpio(p) ? p : LIGHT_OUT_PIN;
        g_inverted      = g_prefs.getBool("inv", LIGHT_DEFAULT_INVERTED != 0);
        const uint8_t b = g_prefs.getUChar("boot", LIGHT_DEFAULT_BOOT_STATE);
        g_boot_state    = (b <= (uint8_t)PROTO_LIGHT_BOOT_RESTORE) ? b : (uint8_t)PROTO_LIGHT_BOOT_OFF;
    }

    if (g_boot_state == PROTO_LIGHT_BOOT_ON) {
        g_logical_on = true;
    } else if (g_boot_state == PROTO_LIGHT_BOOT_RESTORE && g_nvs_ready) {
        g_logical_on = g_prefs.getBool("last", false);
    } else {
        g_logical_on = false;
    }

    applyOutput();
}

void roleTick(uint32_t now_ms) {
    (void)now_ms;
}

bool roleHandleCmd(const proto_header_t &hdr, const uint8_t *payload) {
    switch (hdr.cmd_id) {
        case PROTO_CMD_LIGHT_SET: {
            if (hdr.len < sizeof(proto_light_set_t) || payload == nullptr) {
                nodeCoreSendRespAndCache(hdr, PROTO_ERR_INVALID_ARG);
                return true;
            }
            const uint8_t val = payload[0];
            if (val > 2) {
                nodeCoreSendRespAndCache(hdr, PROTO_ERR_INVALID_ARG);
                return true;
            }
            const bool next = (val == 2) ? !g_logical_on : (val == 1);
            const bool changed = (next != g_logical_on);
            g_logical_on = next;
            applyOutput();
            if (changed) {
                saveLastStateToNvs();
                proto_evt_light_state_t evt{g_logical_on ? (uint8_t)1 : (uint8_t)0,
                                            physicalLevel() ? (uint8_t)1 : (uint8_t)0};
                nodeCoreSendEvent(PROTO_EVT_LIGHT_STATE,
                                  reinterpret_cast<const uint8_t *>(&evt), sizeof(evt));
            }
            proto_light_state_t st{};
            fillState(st);
            nodeCoreSendRespAndCache(hdr, PROTO_OK,
                                     reinterpret_cast<const uint8_t *>(&st), sizeof(st));
            return true;
        }
        case PROTO_CMD_LIGHT_GET_STATE:
        case PROTO_CMD_LIGHT_GET_CFG: {
            proto_light_state_t st{};
            fillState(st);
            nodeCoreSendRespAndCache(hdr, PROTO_OK,
                                     reinterpret_cast<const uint8_t *>(&st), sizeof(st));
            return true;
        }
        case PROTO_CMD_LIGHT_SET_CFG: {
            if (hdr.len < sizeof(proto_light_cfg_t) || payload == nullptr) {
                nodeCoreSendRespAndCache(hdr, PROTO_ERR_INVALID_ARG);
                return true;
            }
            proto_light_cfg_t cfg{};
            memcpy(&cfg, payload, sizeof(cfg));
            if (!nodeCoreIsSafeGpio(cfg.pin) || cfg.inverted > 1 ||
                cfg.boot_state > PROTO_LIGHT_BOOT_RESTORE) {
                nodeCoreSendRespAndCache(hdr, PROTO_ERR_INVALID_ARG);
                return true;
            }
            g_pin        = cfg.pin;
            g_inverted   = (cfg.inverted != 0);
            g_boot_state = cfg.boot_state;
            applyOutput();
            saveCfgToNvs();
            saveLastStateToNvs();

            proto_light_state_t st{};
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
    return kCapLight;
}
