/**
 * @file proto_roles.h
 * @brief Node-role command IDs, event IDs, and packed payload structs for:
 *        - LightSwitch   (0x30..0x3F, event 0x93)
 *        - DingTrigger   (0x40..0x4F, event 0x94)
 *        - MotionTrigger (0x50..0x5F, event 0x95)
 */

#ifndef ESPNOW_GW_PROTO_ROLES_H
#define ESPNOW_GW_PROTO_ROLES_H

#include "proto.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    /* LightSwitch role commands (0x30..0x3F) */
    PROTO_CMD_LIGHT_SET        = 0x30,
    PROTO_CMD_LIGHT_GET_STATE  = 0x31,
    PROTO_CMD_LIGHT_SET_CFG    = 0x32,
    PROTO_CMD_LIGHT_GET_CFG    = 0x33,

    /* DingTrigger (servo) role commands (0x40..0x4F) */
    PROTO_CMD_DING_FIRE        = 0x40,
    PROTO_CMD_DING_MOVE_TO     = 0x41,
    PROTO_CMD_DING_SET_CFG     = 0x42,
    PROTO_CMD_DING_GET_CFG     = 0x43,

    /* MotionTrigger (STEP/DIR stepper) role commands (0x50..0x5F) */
    PROTO_CMD_MOTION_MOVE_ABS   = 0x50,
    PROTO_CMD_MOTION_MOVE_REL   = 0x51,
    PROTO_CMD_MOTION_SET_HOME   = 0x52,
    PROTO_CMD_MOTION_STOP       = 0x53,
    PROTO_CMD_MOTION_SET_CFG    = 0x54,
    PROTO_CMD_MOTION_GET_STATE  = 0x55,
    PROTO_CMD_MOTION_SET_ENABLE = 0x56,

    /* Role async event IDs (0x93..0x9F) */
    PROTO_EVT_LIGHT_STATE      = 0x93,
    PROTO_EVT_DING_DONE        = 0x94,
    PROTO_EVT_MOTION_DONE      = 0x95
} proto_role_cmd_id_t;

typedef enum {
    PROTO_DING_UNIT_DEG = 0,
    PROTO_DING_UNIT_US  = 1
} proto_ding_unit_t;

typedef enum {
    PROTO_LIGHT_BOOT_OFF     = 0,
    PROTO_LIGHT_BOOT_ON      = 1,
    PROTO_LIGHT_BOOT_RESTORE = 2
} proto_light_boot_t;

typedef enum {
    PROTO_MOTION_DONE_REACHED = 0,
    PROTO_MOTION_DONE_STOPPED = 1,
    PROTO_MOTION_DONE_HOMED   = 2
} proto_motion_done_reason_t;

PROTO_PACK_BEGIN

/* ---------- LightSwitch ---------- */

typedef struct PROTO_PACKED {
    uint8_t value;          /* 0 = OFF, 1 = ON, 2 = TOGGLE */
} proto_light_set_t;

typedef struct PROTO_PACKED {
    uint8_t pin;
    uint8_t inverted;       /* 0 = active-HIGH, 1 = active-LOW (reverse) */
    uint8_t boot_state;     /* proto_light_boot_t */
} proto_light_cfg_t;

typedef struct PROTO_PACKED {
    uint8_t logical_state;  /* 0 = OFF, 1 = ON */
    uint8_t physical_level; /* 0 = LOW, 1 = HIGH */
    uint8_t pin;
    uint8_t inverted;
    uint8_t boot_state;
} proto_light_state_t;

typedef struct PROTO_PACKED {
    uint8_t logical_state;
    uint8_t physical_level;
} proto_evt_light_state_t;

/* ---------- DingTrigger (Servo) ---------- */

typedef struct PROTO_PACKED {
    uint16_t dwell_ms;      /* 0 = use saved dwell_ms */
} proto_ding_fire_t;

typedef struct PROTO_PACKED {
    uint8_t  unit;          /* proto_ding_unit_t: 0 = deg (0..180), 1 = us */
    uint16_t value;
} proto_ding_move_to_t;

typedef struct PROTO_PACKED {
    uint8_t  pin;
    uint8_t  unit_mode;     /* Preferred UI unit: 0 = deg, 1 = us */
    uint16_t zero_val;      /* Interpreted in unit_mode */
    uint16_t ding_val;      /* Interpreted in unit_mode */
    uint16_t dwell_ms;      /* Hold time at ding_pos before returning to zero_pos */
    uint16_t min_us;        /* Pulse width mapped to 0 deg (e.g. 500) */
    uint16_t max_us;        /* Pulse width mapped to 180 deg (e.g. 2500) */
} proto_ding_set_cfg_t;

typedef struct PROTO_PACKED {
    uint8_t  pin;
    uint8_t  unit_mode;
    uint16_t zero_us;       /* Canonical rest pulse in microseconds */
    uint16_t ding_us;       /* Canonical strike pulse in microseconds */
    uint16_t dwell_ms;
    uint16_t min_us;
    uint16_t max_us;
    uint8_t  state;         /* 0 = IDLE, 1 = DWELLING */
    uint16_t current_us;
} proto_ding_state_t;

typedef struct PROTO_PACKED {
    uint16_t final_us;
} proto_evt_ding_done_t;

/* ---------- MotionTrigger (STEP/DIR Stepper) ---------- */

typedef struct PROTO_PACKED {
    int32_t target_pos;
} proto_motion_move_abs_t;

typedef struct PROTO_PACKED {
    int32_t delta_steps;
} proto_motion_move_rel_t;

typedef struct PROTO_PACKED {
    uint8_t mode;           /* 0 = zero current pos, 1 = seek home switch (or zero if none) */
} proto_motion_set_home_t;

typedef struct PROTO_PACKED {
    uint8_t emergency;      /* 0 = decelerate to stop, 1 = stop immediately */
} proto_motion_stop_t;

typedef struct PROTO_PACKED {
    uint8_t enabled;        /* 0 = disable driver, 1 = enable driver */
} proto_motion_enable_t;

typedef struct PROTO_PACKED {
    uint32_t speed_sps;     /* Cruise speed in steps/s (1..8000) */
    uint32_t accel_sps2;    /* Acceleration in steps/s^2 (1..100000) */
    uint8_t  dir_invert;    /* 0 = normal, 1 = invert DIR pin */
    uint8_t  en_invert;     /* 0 = EN active-LOW (A4988/TMC2209), 1 = EN active-HIGH */
    uint8_t  auto_disable;  /* 0 = keep holding torque, 1 = disable EN when idle */
    uint8_t  home_active_low; /* 1 = active-LOW limit switch (INPUT_PULLUP) */
    int32_t  max_steps;     /* Soft upper limit when > 0 (0 = disabled) */
} proto_motion_set_cfg_t;

typedef struct PROTO_PACKED {
    int32_t  cur_pos;
    int32_t  target_pos;
    uint32_t speed_sps;
    uint32_t accel_sps2;
    uint8_t  moving;
    uint8_t  homed;
    uint8_t  dir_invert;
    uint8_t  en_invert;
    uint8_t  auto_disable;
    uint8_t  home_active_low;
    int8_t   step_pin;
    int8_t   dir_pin;
    int8_t   en_pin;
    int8_t   home_pin;
    int32_t  max_steps;
} proto_motion_state_t;

typedef struct PROTO_PACKED {
    int32_t final_pos;
    uint8_t reason;         /* proto_motion_done_reason_t */
} proto_evt_motion_done_t;

PROTO_PACK_END

PROTO_STATIC_ASSERT(sizeof(proto_light_state_t) == 5U, "proto_light_state_t must be 5 bytes");
PROTO_STATIC_ASSERT(sizeof(proto_ding_set_cfg_t) == 12U, "proto_ding_set_cfg_t must be 12 bytes");
PROTO_STATIC_ASSERT(sizeof(proto_ding_state_t) == 15U, "proto_ding_state_t must be 15 bytes");
PROTO_STATIC_ASSERT(sizeof(proto_motion_set_cfg_t) == 16U, "proto_motion_set_cfg_t must be 16 bytes");
PROTO_STATIC_ASSERT(sizeof(proto_motion_state_t) == 30U, "proto_motion_state_t must be 30 bytes");

#ifdef __cplusplus
}
#endif

#endif /* ESPNOW_GW_PROTO_ROLES_H */
