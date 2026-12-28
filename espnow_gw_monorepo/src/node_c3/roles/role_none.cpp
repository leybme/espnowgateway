/**
 * @file src/node_c3/roles/role_none.cpp
 * @brief Default no-op role used by the generic [env:node_c3] target.
 */

#include "role_interface.h"

void roleInit() {}

void roleTick(uint32_t now_ms) {
    (void)now_ms;
}

bool roleHandleCmd(const proto_header_t &hdr, const uint8_t *payload) {
    (void)hdr;
    (void)payload;
    return false;
}

uint16_t roleCapabilities() {
    return 0;
}
