#pragma once

#include <Arduino.h>
#include <Preferences.h>
#include <esp_now.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include "proto.h"

class PeerRegistry {
public:
    /* Initializes mutex & NVS, loads persisted channel and peer records (call before esp_now_register_recv_cb). */
    bool begin(uint8_t default_channel, uint8_t *out_active_channel = nullptr);

    /* Registers all loaded peers with ESP-NOW using channel 0 (tracks current Wi-Fi channel). */
    bool syncEspNowPeers();

    uint8_t channel() const;
    bool saveChannel(uint8_t wifi_channel);

    uint8_t count() const;
    bool findById(uint8_t node_id, proto_peer_entry_t *out) const;
    bool findByMac(const uint8_t mac[6], proto_peer_entry_t *out) const;

    /* Returns assigned node_id (1..254), or 0 if registry is full / ESP-NOW add failed. */
    uint8_t registerOrUpdatePeer(const uint8_t mac[6],
                                 uint8_t device_type,
                                 int8_t rssi,
                                 uint32_t now_ms,
                                 bool *out_state_changed = nullptr);

    bool removePeer(uint8_t node_id, proto_peer_entry_t *out_removed = nullptr);
    bool renamePeer(uint8_t node_id, const char alias[PROTO_ALIAS_MAX_LEN]);

    /* Returns true iff mac belongs to a registered peer; sets out_came_online on offline->online transition. */
    bool updateRxStats(const uint8_t mac[6],
                       int8_t rssi,
                       uint32_t now_ms,
                       uint8_t *out_node_id,
                       bool *out_came_online = nullptr);

    /* Marks peers offline if silent longer than timeout_ms; invokes cb on transition. */
    void checkTimeouts(uint32_t now_ms,
                       uint32_t timeout_ms,
                       void (*on_state_change)(const proto_evt_peer_state_t &evt));

    /* Fills PROTO_CMD_GW_LIST_PEERS response payload; returns total payload bytes. */
    size_t fillListResponse(uint8_t start_index, uint8_t *out_buf, size_t out_cap) const;

    /* Snapshot for LVGL UI, channel broadcasts, or diagnostics. */
    size_t copyAll(proto_peer_entry_t *out_arr, size_t max_entries) const;

private:
    bool addEspNowPeerLocked(const uint8_t mac[6]);
    void saveToNvsLocked();
    void loadFromNvsLocked(uint8_t default_channel);
    uint8_t nextFreeNodeIdLocked() const;

    mutable SemaphoreHandle_t mutex_   = nullptr;
    Preferences               prefs_;
    uint8_t                   channel_ = 1;
    uint8_t                   count_   = 0;
    proto_peer_entry_t        peers_[PROTO_MAX_PEERS]{};
};
