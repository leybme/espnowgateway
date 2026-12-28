#pragma once

#include <stdint.h>
#include "proto.h"

/**
 * Uniform interface implemented by each ESP32-C3 role module
 * (role_none.cpp, role_light_switch.cpp, role_ding_trigger.cpp, role_motion_trigger.cpp).
 * Exactly one role translation unit is compiled per PlatformIO environment.
 */

/* Capability bitmask reported in PAIR_REQ and NODE_GET_INFO */
static constexpr uint16_t kCapGpio   = (1U << 0);
static constexpr uint16_t kCapPwm    = (1U << 1);
static constexpr uint16_t kCapLight  = (1U << 2);
static constexpr uint16_t kCapDing   = (1U << 3);
static constexpr uint16_t kCapMotion = (1U << 4);

void     roleInit();
void     roleTick(uint32_t now_ms);
/* Returns true if the command ID belongs to this role and was handled. */
bool     roleHandleCmd(const proto_header_t &hdr, const uint8_t *payload);
uint16_t roleCapabilities();
