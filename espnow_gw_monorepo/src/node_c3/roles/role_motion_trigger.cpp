/**
 * @file src/node_c3/roles/role_motion_trigger.cpp
 * @brief MotionTrigger role: hardware-timed STEP/DIR stepper controller (A4988 / TMC2209).
 *        Uses a fixed 20 kHz hw_timer_t DDS ISR with integer trapezoidal accel/decel
 *        (zero float math or flash calls in ISR) and persists tuning in NVS ("role_motion").
 */

#include "role_interface.h"

#include <Arduino.h>
#include <Preferences.h>
#include <cstring>
#include <soc/gpio_struct.h>

#include "../node_core.h"
#include "proto_roles.h"

#ifndef MOTION_STEP_PIN
#define MOTION_STEP_PIN 4
#endif
#ifndef MOTION_DIR_PIN
#define MOTION_DIR_PIN 5
#endif
#ifndef MOTION_EN_PIN
#define MOTION_EN_PIN 6
#endif
#ifndef MOTION_HOME_PIN
#define MOTION_HOME_PIN -1
#endif
#ifndef MOTION_DEFAULT_SPEED_SPS
#define MOTION_DEFAULT_SPEED_SPS 1200
#endif
#ifndef MOTION_DEFAULT_ACCEL_SPS2
#define MOTION_DEFAULT_ACCEL_SPS2 2400
#endif
#ifndef MOTION_DEFAULT_MAX_STEPS
#define MOTION_DEFAULT_MAX_STEPS 0
#endif

static constexpr uint32_t kTimerFreqHz     = 1000000U; /* 1 MHz timer base */
static constexpr uint32_t kTickPeriodUs    = 50U;      /* 20 kHz fixed ISR rate */
static constexpr uint32_t kTickHz          = 20000U;
static constexpr uint32_t kAccelDivTicks   = 20U;      /* 1 kHz ramp update */
static constexpr uint32_t kSpeedScale      = 1024U;    /* Q10 fixed-point */
static constexpr uint32_t kAccumThreshold  = kTickHz * kSpeedScale; /* 20,480,000 */
static constexpr uint32_t kMaxSpeedSps     = 8000U;
static constexpr uint32_t kMaxAccelSps2    = 100000U;
static constexpr uint32_t kHomeMaxSpeedSps = 800U;
static constexpr const char *kRoleNvsNs    = "role_motion";

static Preferences  g_prefs;
static bool         g_nvs_ready  = false;
static hw_timer_t  *g_timer      = nullptr;
static bool         g_timer_on   = false;
static portMUX_TYPE g_mux        = portMUX_INITIALIZER_UNLOCKED;

/* Hardware pin config (fixed at compile time per env in platformio.ini) */
static constexpr int8_t kStepPin = MOTION_STEP_PIN;
static constexpr int8_t kDirPin  = MOTION_DIR_PIN;
static constexpr int8_t kEnPin   = MOTION_EN_PIN;
static constexpr int8_t kHomePin = MOTION_HOME_PIN;

/* Persisted motion configuration */
static uint32_t g_speed_sps       = MOTION_DEFAULT_SPEED_SPS;
static uint32_t g_accel_sps2      = MOTION_DEFAULT_ACCEL_SPS2;
static bool     g_dir_invert      = false;
static bool     g_en_invert       = false; /* false = active-LOW (A4988/TMC2209) */
static bool     g_auto_disable    = false;
static bool     g_home_active_low = true;
static int32_t  g_max_steps       = MOTION_DEFAULT_MAX_STEPS;

/* ISR-shared motion state (32-bit aligned, no floats) */
static volatile int32_t  g_cur_pos        = 0;
static volatile int32_t  g_target_pos     = 0;
static volatile int8_t   g_step_dir       = 1;
static volatile bool     g_moving         = false;
static volatile bool     g_stopping       = false;
static volatile bool     g_homing         = false;
static volatile bool     g_homed          = false;
static volatile bool     g_step_high      = false;
static volatile bool     g_done_pending   = false;
static volatile uint8_t  g_done_reason    = PROTO_MOTION_DONE_REACHED;
static volatile uint32_t g_step_accum     = 0;
static volatile uint32_t g_accel_tick_cnt = 0;
static volatile uint32_t g_cur_speed_q10  = 0;
static volatile uint32_t g_tgt_speed_q10  = 0;
static volatile uint32_t g_dv_q10         = 0;
static volatile uint32_t g_accel_rt       = MOTION_DEFAULT_ACCEL_SPS2;
static volatile uint32_t g_step_mask      = 0;
static volatile uint32_t g_home_mask      = 0;
static volatile bool     g_home_act_low_r = true;

static void setDriverEnabled(bool enabled) {
    if (kEnPin < 0 || !nodeCoreIsSafeGpio((uint8_t)kEnPin)) {
        return;
    }
    const bool level = g_en_invert ? enabled : !enabled;
    digitalWrite((uint8_t)kEnPin, level ? HIGH : LOW);
}

static void setDirPin(int8_t dir) {
    const bool physical_high = g_dir_invert ? (dir < 0) : (dir > 0);
    digitalWrite((uint8_t)kDirPin, physical_high ? HIGH : LOW);
    /* Short setup time before rising STEP edge (A4988/TMC2209 require >= 200 ns) */
    delayMicroseconds(2);
}

static void ensureTimerRunning() {
    if (g_timer != nullptr && !g_timer_on) {
        g_timer_on = true;
        timerStart(g_timer);
    }
}

static void stopTimerIfRunning() {
    if (g_timer != nullptr && g_timer_on) {
        timerStop(g_timer);
        g_timer_on = false;
    }
}

static void IRAM_ATTR onStepTimer() {
    if (g_step_high) {
        GPIO.out_w1tc.val = g_step_mask;
        g_step_high = false;
    }

    if (!g_moving) {
        return;
    }

    /* Check home limit switch while homing */
    if (g_homing && g_home_mask != 0) {
        const bool pin_high = (GPIO.in.val & g_home_mask) != 0;
        const bool triggered = g_home_act_low_r ? !pin_high : pin_high;
        if (triggered) {
            g_cur_pos      = 0;
            g_target_pos   = 0;
            g_cur_speed_q10 = 0;
            g_step_accum   = 0;
            g_homing       = false;
            g_homed        = true;
            g_stopping     = false;
            g_moving       = false;
            g_done_reason  = PROTO_MOTION_DONE_HOMED;
            g_done_pending = true;
            return;
        }
    }

    int32_t diff = g_target_pos - g_cur_pos;
    if (!g_homing && !g_stopping && diff == 0) {
        g_cur_speed_q10 = 0;
        g_step_accum    = 0;
        g_moving        = false;
        g_done_reason   = PROTO_MOTION_DONE_REACHED;
        g_done_pending  = true;
        return;
    }

    /* 1 kHz trapezoidal speed ramp update */
    const uint32_t accel_ticks = g_accel_tick_cnt + 1U;
    g_accel_tick_cnt = accel_ticks;
    if (accel_ticks >= kAccelDivTicks) {
        g_accel_tick_cnt = 0;
        const uint32_t dv = g_dv_q10;
        uint32_t cur = g_cur_speed_q10;
        const uint32_t tgt = g_tgt_speed_q10;

        if (g_stopping) {
            cur = (cur > dv) ? (cur - dv) : 0;
            g_cur_speed_q10 = cur;
            if (cur == 0) {
                g_target_pos   = g_cur_pos;
                g_step_accum   = 0;
                g_homing       = false;
                g_stopping     = false;
                g_moving       = false;
                g_done_reason  = PROTO_MOTION_DONE_STOPPED;
                g_done_pending = true;
                return;
            }
        } else if (g_homing) {
            cur = (cur + dv < tgt) ? (cur + dv) : tgt;
            g_cur_speed_q10 = cur;
        } else {
            const uint32_t remaining = (uint32_t)((diff < 0) ? -diff : diff);
            const uint32_t v = cur >> 10;
            const uint32_t two_a = g_accel_rt * 2U;
            const uint32_t d_stop = (two_a > 0) ? ((v * v + two_a - 1U) / two_a) : 0U;

            if (remaining <= d_stop) {
                const uint32_t floor_q10 = (dv < tgt) ? dv : tgt;
                cur = (cur > dv + floor_q10) ? (cur - dv) : floor_q10;
            } else if (cur < tgt) {
                cur = (cur + dv < tgt) ? (cur + dv) : tgt;
            } else if (cur > tgt) {
                cur = (cur > tgt + dv) ? (cur - dv) : tgt;
            }
            g_cur_speed_q10 = cur;
        }
    }

    /* Fixed-point DDS step accumulator */
    g_step_accum += g_cur_speed_q10;
    if (g_step_accum >= kAccumThreshold && !g_step_high) {
        g_step_accum -= kAccumThreshold;
        GPIO.out_w1ts.val = g_step_mask;
        g_step_high = true;
        g_cur_pos += g_step_dir;

        if (!g_homing && !g_stopping && g_cur_pos == g_target_pos) {
            g_cur_speed_q10 = 0;
            g_step_accum    = 0;
            g_moving        = false;
            g_done_reason   = PROTO_MOTION_DONE_REACHED;
            g_done_pending  = true;
        }
    }
}

static void startMoveLocked(int32_t target, uint32_t speed_sps, bool homing) {
    const uint32_t clamped_speed = (speed_sps < 1) ? 1 : ((speed_sps > kMaxSpeedSps) ? kMaxSpeedSps : speed_sps);
    const uint32_t dv_raw = (g_accel_sps2 * kSpeedScale) / 1000U;
    const uint32_t dv = (dv_raw < 1) ? 1 : dv_raw;

    g_target_pos     = target;
    g_step_dir       = homing ? -1 : ((target >= g_cur_pos) ? 1 : -1);
    g_tgt_speed_q10  = clamped_speed * kSpeedScale;
    g_accel_rt       = g_accel_sps2;
    g_dv_q10         = dv;
    g_home_act_low_r = g_home_active_low;
    if (!g_moving) {
        g_cur_speed_q10  = (dv < g_tgt_speed_q10) ? dv : g_tgt_speed_q10;
        g_step_accum     = 0;
        g_accel_tick_cnt = 0;
    }
    g_homing       = homing;
    g_stopping     = false;
    g_done_pending = false;
    g_moving       = true;
}

static void beginMove(int32_t target, uint32_t speed_sps, bool homing) {
    stopTimerIfRunning();
    if (g_step_high && g_step_mask != 0) {
        GPIO.out_w1tc.val = g_step_mask;
        g_step_high = false;
    }
    setDriverEnabled(true);
    const int8_t dir = homing ? -1 : ((target >= g_cur_pos) ? 1 : -1);
    setDirPin(dir);
    portENTER_CRITICAL(&g_mux);
    startMoveLocked(target, speed_sps, homing);
    portEXIT_CRITICAL(&g_mux);
    ensureTimerRunning();
}

static void fillState(proto_motion_state_t &st) {
    portENTER_CRITICAL(&g_mux);
    st.cur_pos    = g_cur_pos;
    st.target_pos = g_target_pos;
    st.moving     = g_moving ? 1 : 0;
    st.homed      = g_homed ? 1 : 0;
    portEXIT_CRITICAL(&g_mux);

    st.speed_sps       = g_speed_sps;
    st.accel_sps2      = g_accel_sps2;
    st.dir_invert      = g_dir_invert ? 1 : 0;
    st.en_invert       = g_en_invert ? 1 : 0;
    st.auto_disable    = g_auto_disable ? 1 : 0;
    st.home_active_low = g_home_active_low ? 1 : 0;
    st.step_pin        = kStepPin;
    st.dir_pin         = kDirPin;
    st.en_pin          = kEnPin;
    st.home_pin        = kHomePin;
    st.max_steps       = g_max_steps;
}

static void saveCfgToNvs() {
    if (!g_nvs_ready) {
        return;
    }
    g_prefs.putUInt("speed", g_speed_sps);
    g_prefs.putUInt("accel", g_accel_sps2);
    g_prefs.putBool("dir_inv", g_dir_invert);
    g_prefs.putBool("en_inv", g_en_invert);
    g_prefs.putBool("auto_dis", g_auto_disable);
    g_prefs.putBool("hm_alow", g_home_active_low);
    g_prefs.putInt("max_stp", g_max_steps);
}

static bool isWithinSoftLimit(int32_t target) {
    if (g_max_steps <= 0) {
        return true;
    }
    return target >= 0 && target <= g_max_steps;
}

void roleInit() {
    g_nvs_ready = g_prefs.begin(kRoleNvsNs, false);
    if (g_nvs_ready) {
        const uint32_t spd = g_prefs.getUInt("speed", MOTION_DEFAULT_SPEED_SPS);
        const uint32_t acc = g_prefs.getUInt("accel", MOTION_DEFAULT_ACCEL_SPS2);
        g_speed_sps       = (spd >= 1 && spd <= kMaxSpeedSps) ? spd : MOTION_DEFAULT_SPEED_SPS;
        g_accel_sps2      = (acc >= 1 && acc <= kMaxAccelSps2) ? acc : MOTION_DEFAULT_ACCEL_SPS2;
        g_dir_invert      = g_prefs.getBool("dir_inv", false);
        g_en_invert       = g_prefs.getBool("en_inv", false);
        g_auto_disable    = g_prefs.getBool("auto_dis", false);
        g_home_active_low = g_prefs.getBool("hm_alow", true);
        const int32_t mx  = g_prefs.getInt("max_stp", MOTION_DEFAULT_MAX_STEPS);
        g_max_steps       = (mx >= 0) ? mx : 0;
    }

#if (MOTION_STEP_PIN >= 0)
    if (nodeCoreIsSafeGpio((uint8_t)MOTION_STEP_PIN)) {
        nodeCoreDetachPwmIfUsingPin((uint8_t)MOTION_STEP_PIN);
        pinMode((uint8_t)MOTION_STEP_PIN, OUTPUT);
        digitalWrite((uint8_t)MOTION_STEP_PIN, LOW);
        g_step_mask = (1UL << (uint8_t)MOTION_STEP_PIN);
    }
#endif
#if (MOTION_DIR_PIN >= 0)
    if (nodeCoreIsSafeGpio((uint8_t)MOTION_DIR_PIN)) {
        nodeCoreDetachPwmIfUsingPin((uint8_t)MOTION_DIR_PIN);
        pinMode((uint8_t)MOTION_DIR_PIN, OUTPUT);
        digitalWrite((uint8_t)MOTION_DIR_PIN, LOW);
    }
#endif
#if (MOTION_EN_PIN >= 0)
    if (nodeCoreIsSafeGpio((uint8_t)MOTION_EN_PIN)) {
        nodeCoreDetachPwmIfUsingPin((uint8_t)MOTION_EN_PIN);
        pinMode((uint8_t)MOTION_EN_PIN, OUTPUT);
        setDriverEnabled(!g_auto_disable);
    }
#endif
#if (MOTION_HOME_PIN >= 0)
    if (nodeCoreIsSafeGpio((uint8_t)MOTION_HOME_PIN)) {
        pinMode((uint8_t)MOTION_HOME_PIN, g_home_active_low ? INPUT_PULLUP : INPUT_PULLDOWN);
        g_home_mask = (1UL << (uint8_t)MOTION_HOME_PIN);
    }
#endif
    g_home_act_low_r = g_home_active_low;

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    g_timer = timerBegin(kTimerFreqHz);
    if (g_timer != nullptr) {
        timerAttachInterrupt(g_timer, onStepTimer);
        timerAlarm(g_timer, kTickPeriodUs, true, 0);
        timerStop(g_timer);
        g_timer_on = false;
    }
#else
    g_timer = timerBegin(0, 80, true);
    if (g_timer != nullptr) {
        timerAttachInterrupt(g_timer, onStepTimer, true);
        timerAlarmWrite(g_timer, kTickPeriodUs, true);
        timerStop(g_timer);
        g_timer_on = false;
    }
#endif
}

void roleTick(uint32_t now_ms) {
    (void)now_ms;
    bool    fire = false;
    int32_t pos  = 0;
    uint8_t rsn  = 0;

    portENTER_CRITICAL(&g_mux);
    if (g_done_pending) {
        g_done_pending = false;
        fire = true;
        pos  = g_cur_pos;
        rsn  = g_done_reason;
    }
    portEXIT_CRITICAL(&g_mux);

    if (fire) {
        stopTimerIfRunning();
        if (g_auto_disable) {
            setDriverEnabled(false);
        }
        proto_evt_motion_done_t evt{pos, rsn};
        nodeCoreSendEvent(PROTO_EVT_MOTION_DONE,
                          reinterpret_cast<const uint8_t *>(&evt), sizeof(evt));
    }
}

bool roleHandleCmd(const proto_header_t &hdr, const uint8_t *payload) {
    switch (hdr.cmd_id) {
        case PROTO_CMD_MOTION_MOVE_ABS: {
            if (hdr.len < sizeof(proto_motion_move_abs_t) || payload == nullptr ||
                g_timer == nullptr || g_step_mask == 0) {
                nodeCoreSendRespAndCache(hdr, PROTO_ERR_INVALID_ARG);
                return true;
            }
            proto_motion_move_abs_t req{};
            memcpy(&req, payload, sizeof(req));
            if (!isWithinSoftLimit(req.target_pos)) {
                nodeCoreSendRespAndCache(hdr, PROTO_ERR_INVALID_ARG);
                return true;
            }
            if (req.target_pos != g_cur_pos) {
                beginMove(req.target_pos, g_speed_sps, false);
            }
            proto_motion_state_t st{};
            fillState(st);
            nodeCoreSendRespAndCache(hdr, PROTO_OK,
                                     reinterpret_cast<const uint8_t *>(&st), sizeof(st));
            return true;
        }
        case PROTO_CMD_MOTION_MOVE_REL: {
            if (hdr.len < sizeof(proto_motion_move_rel_t) || payload == nullptr ||
                g_timer == nullptr || g_step_mask == 0) {
                nodeCoreSendRespAndCache(hdr, PROTO_ERR_INVALID_ARG);
                return true;
            }
            proto_motion_move_rel_t req{};
            memcpy(&req, payload, sizeof(req));
            const int64_t next64 = (int64_t)g_target_pos + (int64_t)req.delta_steps;
            if (next64 < INT32_MIN || next64 > INT32_MAX || !isWithinSoftLimit((int32_t)next64)) {
                nodeCoreSendRespAndCache(hdr, PROTO_ERR_INVALID_ARG);
                return true;
            }
            const int32_t target = (int32_t)next64;
            if (target != g_cur_pos) {
                beginMove(target, g_speed_sps, false);
            }
            proto_motion_state_t st{};
            fillState(st);
            nodeCoreSendRespAndCache(hdr, PROTO_OK,
                                     reinterpret_cast<const uint8_t *>(&st), sizeof(st));
            return true;
        }
        case PROTO_CMD_MOTION_SET_HOME: {
            uint8_t mode = 0;
            if (hdr.len >= sizeof(proto_motion_set_home_t) && payload != nullptr) {
                mode = payload[0];
            }
            if (mode > 1) {
                nodeCoreSendRespAndCache(hdr, PROTO_ERR_INVALID_ARG);
                return true;
            }
            if (mode == 1 && g_home_mask != 0 && g_timer != nullptr) {
                const uint32_t home_spd = (g_speed_sps < kHomeMaxSpeedSps) ? g_speed_sps : kHomeMaxSpeedSps;
                beginMove(0, home_spd, true);
            } else {
                stopTimerIfRunning();
                portENTER_CRITICAL(&g_mux);
                g_moving        = false;
                g_homing        = false;
                g_stopping      = false;
                g_cur_speed_q10 = 0;
                g_step_accum    = 0;
                g_cur_pos       = 0;
                g_target_pos    = 0;
                g_homed         = true;
                g_done_pending  = false;
                portEXIT_CRITICAL(&g_mux);
                proto_evt_motion_done_t evt{0, PROTO_MOTION_DONE_HOMED};
                nodeCoreSendEvent(PROTO_EVT_MOTION_DONE,
                                  reinterpret_cast<const uint8_t *>(&evt), sizeof(evt));
            }
            proto_motion_state_t st{};
            fillState(st);
            nodeCoreSendRespAndCache(hdr, PROTO_OK,
                                     reinterpret_cast<const uint8_t *>(&st), sizeof(st));
            return true;
        }
        case PROTO_CMD_MOTION_STOP: {
            const uint8_t emergency = (hdr.len >= sizeof(proto_motion_stop_t) && payload != nullptr) ? payload[0] : 0;
            if (emergency) {
                stopTimerIfRunning();
                portENTER_CRITICAL(&g_mux);
                g_moving        = false;
                g_homing        = false;
                g_stopping      = false;
                g_cur_speed_q10 = 0;
                g_step_accum    = 0;
                g_target_pos    = g_cur_pos;
                g_done_pending  = false;
                portEXIT_CRITICAL(&g_mux);
                if (g_auto_disable) {
                    setDriverEnabled(false);
                }
                proto_evt_motion_done_t evt{g_cur_pos, PROTO_MOTION_DONE_STOPPED};
                nodeCoreSendEvent(PROTO_EVT_MOTION_DONE,
                                  reinterpret_cast<const uint8_t *>(&evt), sizeof(evt));
            } else {
                portENTER_CRITICAL(&g_mux);
                if (g_moving) {
                    g_stopping = true;
                }
                portEXIT_CRITICAL(&g_mux);
            }
            proto_motion_state_t st{};
            fillState(st);
            nodeCoreSendRespAndCache(hdr, PROTO_OK,
                                     reinterpret_cast<const uint8_t *>(&st), sizeof(st));
            return true;
        }
        case PROTO_CMD_MOTION_SET_CFG: {
            if (hdr.len < sizeof(proto_motion_set_cfg_t) || payload == nullptr) {
                nodeCoreSendRespAndCache(hdr, PROTO_ERR_INVALID_ARG);
                return true;
            }
            proto_motion_set_cfg_t cfg{};
            memcpy(&cfg, payload, sizeof(cfg));
            if (cfg.speed_sps < 1 || cfg.speed_sps > kMaxSpeedSps ||
                cfg.accel_sps2 < 1 || cfg.accel_sps2 > kMaxAccelSps2 ||
                cfg.dir_invert > 1 || cfg.en_invert > 1 ||
                cfg.auto_disable > 1 || cfg.home_active_low > 1 ||
                cfg.max_steps < 0) {
                nodeCoreSendRespAndCache(hdr, PROTO_ERR_INVALID_ARG);
                return true;
            }

            g_speed_sps       = cfg.speed_sps;
            g_accel_sps2      = cfg.accel_sps2;
            g_dir_invert      = (cfg.dir_invert != 0);
            g_en_invert       = (cfg.en_invert != 0);
            g_auto_disable    = (cfg.auto_disable != 0);
            g_home_active_low = (cfg.home_active_low != 0);
            g_max_steps       = cfg.max_steps;

            if (kHomePin >= 0 && nodeCoreIsSafeGpio((uint8_t)kHomePin)) {
                pinMode((uint8_t)kHomePin, g_home_active_low ? INPUT_PULLUP : INPUT_PULLDOWN);
            }
            portENTER_CRITICAL(&g_mux);
            g_accel_rt       = g_accel_sps2;
            const uint32_t dv_raw = (g_accel_sps2 * kSpeedScale) / 1000U;
            g_dv_q10         = (dv_raw < 1) ? 1 : dv_raw;
            if (!g_homing) {
                g_tgt_speed_q10 = g_speed_sps * kSpeedScale;
            }
            g_home_act_low_r = g_home_active_low;
            const bool busy  = g_moving;
            portEXIT_CRITICAL(&g_mux);

            if (!busy) {
                setDriverEnabled(!g_auto_disable);
            }
            saveCfgToNvs();

            proto_motion_state_t st{};
            fillState(st);
            nodeCoreSendRespAndCache(hdr, PROTO_OK,
                                     reinterpret_cast<const uint8_t *>(&st), sizeof(st));
            return true;
        }
        case PROTO_CMD_MOTION_GET_STATE: {
            proto_motion_state_t st{};
            fillState(st);
            nodeCoreSendRespAndCache(hdr, PROTO_OK,
                                     reinterpret_cast<const uint8_t *>(&st), sizeof(st));
            return true;
        }
        case PROTO_CMD_MOTION_SET_ENABLE: {
            if (hdr.len < sizeof(proto_motion_enable_t) || payload == nullptr) {
                nodeCoreSendRespAndCache(hdr, PROTO_ERR_INVALID_ARG);
                return true;
            }
            setDriverEnabled(payload[0] != 0);
            nodeCoreSendRespAndCache(hdr, PROTO_OK);
            return true;
        }
        default:
            return false;
    }
}

uint16_t roleCapabilities() {
    return kCapMotion;
}
