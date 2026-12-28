/**
 * @file proto.h
 * @brief Unified binary protocol for ESP32 USB-to-ESP-NOW Gateway and ESP32-C3 Nodes.
 *
 * Transport framing:
 *   - ESP-NOW : Raw binary frame [Header (7 B) | Payload (0..239 B) | CRC-16 (2 B)]
 *               Max raw frame = 248 bytes (fits safely within ESP-NOW v1 250-byte limit).
 *   - USB-CDC : COBS-encoded raw frame terminated by a single 0x00 delimiter byte.
 *
 * Endianness: All multi-byte integers are little-endian (native on Xtensa, RISC-V, x86).
 * Standard  : C11 / C++17 header-only (static inline helpers, zero external dependencies).
 */

#ifndef ESPNOW_GW_PROTO_H
#define ESPNOW_GW_PROTO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* -------------------------------------------------------------------------- */
/* Compiler Packing & Static Assert Helpers                                   */
/* -------------------------------------------------------------------------- */

#if defined(_MSC_VER)
#define PROTO_PACK_BEGIN __pragma(pack(push, 1))
#define PROTO_PACK_END   __pragma(pack(pop))
#define PROTO_PACKED
#else
#define PROTO_PACK_BEGIN
#define PROTO_PACK_END
#define PROTO_PACKED __attribute__((packed))
#endif

#if defined(__cplusplus)
#define PROTO_STATIC_ASSERT(cond, msg) static_assert(cond, msg)
#elif defined(__STDC_VERSION__) && (__STDC_VERSION__ >= 201112L)
#define PROTO_STATIC_ASSERT(cond, msg) _Static_assert(cond, msg)
#else
#define PROTO_STATIC_ASSERT(cond, msg)
#endif

/* -------------------------------------------------------------------------- */
/* Protocol Constants & Limits                                                */
/* -------------------------------------------------------------------------- */

#define PROTO_VERSION           1U
#define PROTO_ESPNOW_MAX_BYTES  250U
#define PROTO_HEADER_SIZE       7U
#define PROTO_CRC_SIZE          2U
#define PROTO_MAX_PAYLOAD       239U /* 7 + 239 + 2 = 248 <= 250 B ESP-NOW v1 */
#define PROTO_MAX_FRAME_SIZE    (PROTO_HEADER_SIZE + PROTO_MAX_PAYLOAD + PROTO_CRC_SIZE)

/* Worst-case COBS length including trailing 0x00 delimiter */
#define PROTO_COBS_MAX_SIZE(n)  ((n) + ((n) / 254U) + 2U)
#define PROTO_MAX_COBS_SIZE     PROTO_COBS_MAX_SIZE(PROTO_MAX_FRAME_SIZE)

#define PROTO_NODE_GATEWAY      0x00U
#define PROTO_NODE_BROADCAST    0xFFU
/* ESP-NOW supports 20 total unencrypted peers; 1 slot is reserved for broadcast */
#define PROTO_MAX_PEERS         19U
#define PROTO_ALIAS_MAX_LEN     16U

/* ver_flags bit layout: [7:4] = version, [3:0] = flags */
#define PROTO_FLAG_NONE         0x00U
#define PROTO_FLAG_ACK_REQ      0x01U /* Sender expects a RESP/PONG with matching seq */
#define PROTO_FLAG_IS_ACK       0x02U /* Packet is an acknowledgment / response       */
#define PROTO_FLAG_ENCRYPTED    0x04U /* Reserved: future app-layer encryption        */
#define PROTO_FLAG_GW_LOCAL     0x08U /* Handled by gateway, not forwarded RF         */

#define PROTO_MAKE_VER_FLAGS(ver, flags) \
    ((uint8_t)((((uint8_t)(ver) & 0x0FU) << 4) | ((uint8_t)(flags) & 0x0FU)))
#define PROTO_GET_VERSION(vf)   ((uint8_t)(((uint8_t)(vf) >> 4) & 0x0FU))
#define PROTO_GET_FLAGS(vf)     ((uint8_t)((uint8_t)(vf) & 0x0FU))

/* -------------------------------------------------------------------------- */
/* Wire Enumerations (uint8_t)                                                */
/* -------------------------------------------------------------------------- */

typedef enum {
    PROTO_MSG_PING      = 0x01,
    PROTO_MSG_PONG      = 0x02,
    PROTO_MSG_PAIR_REQ  = 0x03,
    PROTO_MSG_PAIR_ACK  = 0x04,
    PROTO_MSG_CMD       = 0x05,
    PROTO_MSG_RESP      = 0x06,
    PROTO_MSG_TELEMETRY = 0x07,
    PROTO_MSG_EVENT     = 0x08,
    PROTO_MSG_GW_CTRL   = 0x09
} proto_msg_type_t;

typedef enum {
    PROTO_OK                 = 0x00,
    PROTO_ERR_CRC            = 0x01,
    PROTO_ERR_VERSION        = 0x02,
    PROTO_ERR_LEN            = 0x03,
    PROTO_ERR_UNKNOWN_CMD    = 0x04,
    PROTO_ERR_INVALID_ARG    = 0x05,
    PROTO_ERR_PEER_NOT_FOUND = 0x06,
    PROTO_ERR_TIMEOUT        = 0x07,
    PROTO_ERR_BUSY           = 0x08,
    PROTO_ERR_QUEUE_FULL     = 0x09,
    PROTO_ERR_PAIR_CLOSED    = 0x0A,
    PROTO_ERR_COBS           = 0x0B
} proto_status_t;

typedef enum {
    PROTO_DEV_UNKNOWN        = 0x00,
    PROTO_DEV_GATEWAY        = 0x01,
    PROTO_DEV_RELAY          = 0x02,
    PROTO_DEV_SENSOR         = 0x03,
    PROTO_DEV_PWM_LED        = 0x04,
    PROTO_DEV_MOTOR          = 0x05,
    PROTO_DEV_DING_TRIGGER   = 0x06,
    PROTO_DEV_MOTION_TRIGGER = 0x07,
    PROTO_DEV_LIGHT_SWITCH   = 0x08,
    PROTO_DEV_CUSTOM         = 0xFF
} proto_device_type_t;

typedef enum {
    /* Gateway-local control commands (0x01..0x1F) */
    PROTO_CMD_GW_GET_INFO     = 0x01,
    PROTO_CMD_GW_SET_CHANNEL  = 0x02,
    PROTO_CMD_GW_PAIR_START   = 0x03,
    PROTO_CMD_GW_PAIR_STOP    = 0x04,
    PROTO_CMD_GW_LIST_PEERS   = 0x05,
    PROTO_CMD_GW_REMOVE_PEER  = 0x06, /* Target node carried in hdr.node_id      */
    PROTO_CMD_GW_RENAME_PEER  = 0x07, /* Target node carried in payload.node_id  */
    PROTO_CMD_GW_REBOOT       = 0x08,

    /* ESP32-C3 node commands (0x20..0x7F) */
    PROTO_CMD_NODE_GET_INFO   = 0x20,
    PROTO_CMD_NODE_SET_GPIO   = 0x21,
    PROTO_CMD_NODE_GET_GPIO   = 0x22,
    PROTO_CMD_NODE_SET_PWM    = 0x23,
    PROTO_CMD_NODE_GET_TEL    = 0x24,
    PROTO_CMD_NODE_SET_CONFIG = 0x25,
    PROTO_CMD_NODE_REBOOT     = 0x26,
    PROTO_CMD_NODE_UNPAIR     = 0x27,

    /* Telemetry & async event IDs (0x80..0xEF) */
    PROTO_TEL_HEARTBEAT       = 0x80,
    PROTO_TEL_SENSOR_ENV      = 0x81,
    PROTO_EVT_BUTTON          = 0x90,
    PROTO_EVT_FAULT           = 0x91,
    PROTO_EVT_PEER_STATE      = 0x92,

    /* Application-defined custom commands (0xF0..0xFE) */
    PROTO_CMD_CUSTOM_BASE     = 0xF0
} proto_cmd_id_t;

/* -------------------------------------------------------------------------- */
/* Packed Wire Structures                                                     */
/* -------------------------------------------------------------------------- */

PROTO_PACK_BEGIN

typedef struct PROTO_PACKED {
    uint8_t  ver_flags;
    uint8_t  msg_type;
    uint16_t seq;
    uint8_t  node_id;
    uint8_t  cmd_id;
    uint8_t  len;
} proto_header_t;

/* Generic status response prefix (optional command-specific bytes follow) */
typedef struct PROTO_PACKED {
    uint8_t status;      /* proto_status_t */
    uint8_t detail_len;  /* Bytes following this header in payload */
} proto_resp_header_t;

/* PING / PONG */
typedef struct PROTO_PACKED {
    uint32_t timestamp_ms;
} proto_ping_t;

typedef struct PROTO_PACKED {
    uint32_t echo_timestamp_ms;
    int8_t   rssi;
} proto_pong_t;

/* Pairing: Node -> Gateway (broadcast) */
typedef struct PROTO_PACKED {
    uint8_t  device_type;   /* proto_device_type_t */
    uint8_t  fw_major;
    uint8_t  fw_minor;
    uint8_t  fw_patch;
    uint8_t  node_mac[6];
    uint16_t capabilities;  /* Bitmask for node-specific features */
} proto_pair_req_t;

/* Pairing: Gateway -> Node */
typedef struct PROTO_PACKED {
    uint8_t assigned_node_id;
    uint8_t channel;
    uint8_t gw_mac[6];
    uint8_t status;         /* proto_status_t */
} proto_pair_ack_t;

/* Gateway Info (response to PROTO_CMD_GW_GET_INFO) */
typedef struct PROTO_PACKED {
    uint8_t  fw_major;
    uint8_t  fw_minor;
    uint8_t  fw_patch;
    uint8_t  channel;
    uint8_t  peer_count;
    uint8_t  pairing_active;
    uint32_t uptime_ms;
    uint8_t  gw_mac[6];
} proto_gw_info_t;

typedef struct PROTO_PACKED {
    uint8_t channel;        /* Wi-Fi channel 1..13 */
} proto_gw_set_channel_t;

typedef struct PROTO_PACKED {
    uint16_t timeout_sec;   /* 0 = open until PAIR_STOP */
} proto_gw_pair_start_t;

typedef struct PROTO_PACKED {
    uint8_t  node_id;
    uint8_t  device_type;
    uint8_t  online;        /* 0 = offline, 1 = online */
    int8_t   rssi;
    uint8_t  mac[6];
    uint32_t last_seen_ms;  /* Gateway uptime_ms of last RX */
    char     alias[PROTO_ALIAS_MAX_LEN];
} proto_peer_entry_t;

/* Paginated peer listing (up to 7 entries per 239-byte payload) */
typedef struct PROTO_PACKED {
    uint8_t start_index;
} proto_gw_list_peers_req_t;

typedef struct PROTO_PACKED {
    uint8_t total_peers;
    uint8_t start_index;
    uint8_t count;          /* Followed by `count` proto_peer_entry_t records */
} proto_gw_list_peers_resp_t;

typedef struct PROTO_PACKED {
    uint8_t node_id;
    char    alias[PROTO_ALIAS_MAX_LEN];
} proto_gw_rename_peer_t;

/* Node GPIO & PWM control */
typedef struct PROTO_PACKED {
    uint8_t pin;
    uint8_t value;          /* 0 = LOW, 1 = HIGH, 2 = TOGGLE */
} proto_node_set_gpio_t;

typedef struct PROTO_PACKED {
    uint8_t pin;
} proto_node_get_gpio_req_t;

typedef struct PROTO_PACKED {
    uint8_t pin;
    uint8_t value;
} proto_node_get_gpio_resp_t;

typedef struct PROTO_PACKED {
    uint8_t  channel;
    uint16_t duty_u16;      /* 0..65535 normalized duty cycle */
    uint32_t freq_hz;       /* 0 = keep current frequency */
} proto_node_set_pwm_t;

typedef struct PROTO_PACKED {
    uint8_t  device_type;   /* proto_device_type_t */
    uint8_t  fw_major;
    uint8_t  fw_minor;
    uint8_t  fw_patch;
    uint8_t  node_id;
    uint8_t  channel;
    uint32_t uptime_ms;
    uint16_t heartbeat_ms;
    uint16_t capabilities;
} proto_node_info_t;

typedef struct PROTO_PACKED {
    uint8_t  channel;       /* 0 = keep current, 1..13 = switch Wi-Fi channel */
    uint16_t heartbeat_ms;  /* 0 = keep current, >= 500 = heartbeat period ms */
} proto_node_set_config_t;

/* Telemetry & Async Events */
typedef struct PROTO_PACKED {
    uint32_t uptime_ms;
    uint16_t vbat_mv;       /* 0 if mains/USB powered */
    int8_t   rssi;          /* Last measured gateway RSSI */
    uint8_t  flags;         /* Bit 0: POLL_PENDING (sleepy node ready for queued CMD) */
} proto_tel_heartbeat_t;

typedef struct PROTO_PACKED {
    int16_t  temp_c_x100;   /* e.g., 2543 = 25.43 C */
    uint16_t rh_x100;       /* e.g., 6120 = 61.20 % */
    uint32_t pressure_pa;
} proto_tel_sensor_env_t;

typedef struct PROTO_PACKED {
    uint8_t node_id;
    uint8_t online;
    int8_t  rssi;
} proto_evt_peer_state_t;

PROTO_PACK_END

PROTO_STATIC_ASSERT(sizeof(proto_header_t) == PROTO_HEADER_SIZE,
                    "proto_header_t must be exactly 7 bytes");
PROTO_STATIC_ASSERT(sizeof(proto_peer_entry_t) == 30U,
                    "proto_peer_entry_t must be 30 bytes");
PROTO_STATIC_ASSERT(PROTO_MAX_FRAME_SIZE <= PROTO_ESPNOW_MAX_BYTES,
                    "Max raw frame must fit inside ESP-NOW v1 250-byte MTU");

/* Convenience in-memory packet container */
typedef struct {
    proto_header_t hdr;
    uint8_t        payload[PROTO_MAX_PAYLOAD];
    uint16_t       crc16;
} proto_packet_t;

/* -------------------------------------------------------------------------- */
/* CRC-16/CCITT-FALSE (Poly 0x1021, Init 0xFFFF, Check "123456789" == 0x29B1) */
/* -------------------------------------------------------------------------- */

static inline uint16_t proto_crc16_ccitt(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (uint8_t bit = 0; bit < 8U; ++bit) {
            if ((crc & 0x8000U) != 0U) {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

/* -------------------------------------------------------------------------- */
/* Raw Frame Pack / Unpack (Used Directly Over ESP-NOW & Inside COBS on USB)  */
/* -------------------------------------------------------------------------- */

/**
 * @brief Serialize header + payload + little-endian CRC-16 into `out_buf`.
 * @return Total serialized byte count, or 0 on invalid length / insufficient capacity.
 */
static inline size_t proto_pack(uint8_t *out_buf,
                                size_t out_cap,
                                const proto_header_t *hdr,
                                const uint8_t *payload) {
    if (out_buf == NULL || hdr == NULL) {
        return 0U;
    }
    if (hdr->len > PROTO_MAX_PAYLOAD) {
        return 0U;
    }
    if (hdr->len > 0U && payload == NULL) {
        return 0U;
    }

    const size_t body_len  = PROTO_HEADER_SIZE + (size_t)hdr->len;
    const size_t total_len = body_len + PROTO_CRC_SIZE;
    if (out_cap < total_len) {
        return 0U;
    }

    memcpy(out_buf, hdr, PROTO_HEADER_SIZE);
    if (hdr->len > 0U) {
        memcpy(out_buf + PROTO_HEADER_SIZE, payload, hdr->len);
    }

    const uint16_t crc = proto_crc16_ccitt(out_buf, body_len);
    out_buf[body_len]     = (uint8_t)(crc & 0xFFU);
    out_buf[body_len + 1] = (uint8_t)((crc >> 8) & 0xFFU);
    return total_len;
}

/**
 * @brief Validate and unpack a raw binary frame.
 * @param out_payload Optional pointer set to payload slice inside `raw` (NULL if len == 0).
 * @return PROTO_OK on success, or an error code from proto_status_t.
 */
static inline proto_status_t proto_unpack(const uint8_t *raw,
                                          size_t raw_len,
                                          proto_header_t *out_hdr,
                                          const uint8_t **out_payload) {
    if (raw == NULL || out_hdr == NULL) {
        return PROTO_ERR_INVALID_ARG;
    }
    if (raw_len < (PROTO_HEADER_SIZE + PROTO_CRC_SIZE)) {
        return PROTO_ERR_LEN;
    }

    proto_header_t hdr;
    memcpy(&hdr, raw, PROTO_HEADER_SIZE);

    if (PROTO_GET_VERSION(hdr.ver_flags) != PROTO_VERSION) {
        return PROTO_ERR_VERSION;
    }
    if (hdr.len > PROTO_MAX_PAYLOAD) {
        return PROTO_ERR_LEN;
    }

    const size_t body_len     = PROTO_HEADER_SIZE + (size_t)hdr.len;
    const size_t expected_len = body_len + PROTO_CRC_SIZE;
    if (raw_len != expected_len) {
        return PROTO_ERR_LEN;
    }

    const uint16_t rx_crc = (uint16_t)raw[body_len] |
                            (uint16_t)((uint16_t)raw[body_len + 1] << 8);
    const uint16_t calc_crc = proto_crc16_ccitt(raw, body_len);
    if (rx_crc != calc_crc) {
        return PROTO_ERR_CRC;
    }

    *out_hdr = hdr;
    if (out_payload != NULL) {
        *out_payload = (hdr.len > 0U) ? (raw + PROTO_HEADER_SIZE) : NULL;
    }
    return PROTO_OK;
}

/* -------------------------------------------------------------------------- */
/* COBS Encoding / Decoding (USB-CDC Framing with 0x00 Delimiter)             */
/* -------------------------------------------------------------------------- */

/**
 * @brief COBS-encode `src` into `dst` and append a trailing 0x00 delimiter byte.
 * @return Encoded length including trailing 0x00, or 0 on overflow / invalid args.
 */
static inline size_t proto_cobs_encode(const uint8_t *src,
                                       size_t src_len,
                                       uint8_t *dst,
                                       size_t dst_cap) {
    if (dst == NULL || (src == NULL && src_len > 0U)) {
        return 0U;
    }
    if (dst_cap < PROTO_COBS_MAX_SIZE(src_len)) {
        return 0U;
    }

    size_t  read_idx  = 0U;
    size_t  write_idx = 1U;
    size_t  code_idx  = 0U;
    uint8_t code      = 1U;

    while (read_idx < src_len) {
        if (src[read_idx] == 0x00U) {
            dst[code_idx] = code;
            code          = 1U;
            code_idx      = write_idx++;
            read_idx++;
        } else {
            dst[write_idx++] = src[read_idx++];
            code++;
            if (code == 0xFFU) {
                dst[code_idx] = code;
                code          = 1U;
                code_idx      = write_idx++;
            }
        }
    }

    dst[code_idx]    = code;
    dst[write_idx++] = 0x00U; /* Frame delimiter */
    return write_idx;
}

/**
 * @brief Decode a COBS-encoded buffer (with or without trailing 0x00 delimiter).
 * @return Decoded raw byte count, or 0 on malformed COBS / insufficient capacity.
 */
static inline size_t proto_cobs_decode(const uint8_t *src,
                                       size_t src_len,
                                       uint8_t *dst,
                                       size_t dst_cap) {
    if (src == NULL || dst == NULL || src_len == 0U) {
        return 0U;
    }

    /* Strip optional trailing 0x00 delimiter */
    if (src[src_len - 1U] == 0x00U) {
        src_len--;
    }
    if (src_len == 0U) {
        return 0U;
    }

    size_t read_idx  = 0U;
    size_t write_idx = 0U;

    while (read_idx < src_len) {
        const uint8_t code = src[read_idx];
        if (code == 0x00U) {
            return 0U; /* Unexpected zero inside COBS block */
        }
        read_idx++;

        const size_t copy_len = (size_t)(code - 1U);
        if (read_idx + copy_len > src_len) {
            return 0U; /* Truncated COBS block */
        }
        if (write_idx + copy_len > dst_cap) {
            return 0U; /* Output buffer overflow */
        }

        for (size_t i = 0; i < copy_len; ++i) {
            if (src[read_idx] == 0x00U) {
                return 0U;
            }
            dst[write_idx++] = src[read_idx++];
        }

        if (code < 0xFFU && read_idx < src_len) {
            if (write_idx >= dst_cap) {
                return 0U;
            }
            dst[write_idx++] = 0x00U;
        }
    }

    return write_idx;
}

/* -------------------------------------------------------------------------- */
/* Stateful USB-CDC COBS Stream Receiver                                      */
/* -------------------------------------------------------------------------- */

typedef struct {
    uint8_t buf[PROTO_MAX_COBS_SIZE];
    size_t  len;
    bool    overflow;
} proto_cobs_stream_t;

typedef enum {
    PROTO_COBS_NONE  = 0,
    PROTO_COBS_FRAME = 1,
    PROTO_COBS_ERROR = 2
} proto_cobs_result_t;

static inline void proto_cobs_stream_init(proto_cobs_stream_t *s) {
    if (s != NULL) {
        s->len      = 0U;
        s->overflow = false;
    }
}

/**
 * @brief Feed one received USB-CDC byte into the COBS stream decoder.
 * @return PROTO_COBS_FRAME on valid decoded frame, PROTO_COBS_ERROR on malformed
 *         or overflowed frame terminated by 0x00, else PROTO_COBS_NONE.
 */
static inline proto_cobs_result_t proto_cobs_stream_feed_ex(proto_cobs_stream_t *s,
                                                            uint8_t byte,
                                                            uint8_t *out_raw,
                                                            size_t out_raw_cap,
                                                            size_t *out_raw_len) {
    if (s == NULL || out_raw == NULL || out_raw_len == NULL) {
        return PROTO_COBS_NONE;
    }

    if (byte == 0x00U) {
        const bool   had_overflow = s->overflow;
        const size_t frame_len    = s->len;
        s->len      = 0U;
        s->overflow = false;

        if (had_overflow) {
            return PROTO_COBS_ERROR;
        }
        if (frame_len == 0U) {
            return PROTO_COBS_NONE;
        }

        const size_t decoded = proto_cobs_decode(s->buf, frame_len, out_raw, out_raw_cap);
        if (decoded > 0U) {
            *out_raw_len = decoded;
            return PROTO_COBS_FRAME;
        }
        return PROTO_COBS_ERROR;
    }

    if (s->len < sizeof(s->buf)) {
        s->buf[s->len++] = byte;
    } else {
        s->overflow = true;
    }
    return PROTO_COBS_NONE;
}

/**
 * @brief Compatibility wrapper returning true only when a complete valid frame arrives.
 */
static inline bool proto_cobs_stream_feed(proto_cobs_stream_t *s,
                                          uint8_t byte,
                                          uint8_t *out_raw,
                                          size_t out_raw_cap,
                                          size_t *out_raw_len) {
    return proto_cobs_stream_feed_ex(s, byte, out_raw, out_raw_cap, out_raw_len) ==
           PROTO_COBS_FRAME;
}

#ifdef __cplusplus
}
#endif

#endif /* ESPNOW_GW_PROTO_H */
