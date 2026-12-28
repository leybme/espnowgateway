#pragma once

#include <stdint.h>
#include "proto.h"

/* Core lifecycle (called from src/node_c3/main.cpp) */
void nodeCoreSetup();

/* Helpers exposed to role implementations */
bool nodeCoreIsSafeGpio(uint8_t pin);
void nodeCoreDetachPwmIfUsingPin(uint8_t pin);

void nodeCoreSendResp(uint16_t seq,
                      uint8_t cmd_id,
                      proto_status_t status,
                      const uint8_t *detail = nullptr,
                      uint8_t detail_len    = 0);

void nodeCoreSendRespAndCache(const proto_header_t &hdr,
                              proto_status_t status,
                              const uint8_t *detail = nullptr,
                              uint8_t detail_len    = 0);

void nodeCoreSendEvent(uint8_t evt_cmd_id,
                       const uint8_t *payload,
                       uint8_t payload_len);
