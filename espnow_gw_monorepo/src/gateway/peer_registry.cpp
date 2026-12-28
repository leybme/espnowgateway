#include "peer_registry.h"
#include <cstdio>
#include <cstring>

static constexpr const char *kNvsNamespace = "espnow_gw";
static constexpr const char *kNvsKeyCount  = "peer_cnt";
static constexpr const char *kNvsKeyBlob   = "peer_cfg";
static constexpr const char *kNvsKeyChan   = "wifi_ch";

/* Persist only non-volatile fields to avoid saving stale RSSI / online / timestamps */
struct __attribute__((packed)) PersistedPeer {
    uint8_t node_id;
    uint8_t device_type;
    uint8_t mac[6];
    char    alias[PROTO_ALIAS_MAX_LEN];
};

bool PeerRegistry::begin(uint8_t default_channel, uint8_t *out_active_channel) {
    if (mutex_ == nullptr) {
        mutex_ = xSemaphoreCreateMutex();
        if (mutex_ == nullptr) {
            return false;
        }
    }

    xSemaphoreTake(mutex_, portMAX_DELAY);
    const bool ok = prefs_.begin(kNvsNamespace, false);
    if (!ok) {
        channel_ = default_channel;
        count_   = 0;
        if (out_active_channel != nullptr) {
            *out_active_channel = channel_;
        }
        xSemaphoreGive(mutex_);
        return false;
    }

    loadFromNvsLocked(default_channel);
    if (out_active_channel != nullptr) {
        *out_active_channel = channel_;
    }
    xSemaphoreGive(mutex_);
    return true;
}

bool PeerRegistry::syncEspNowPeers() {
    if (mutex_ == nullptr) {
        return false;
    }

    bool all_ok = true;
    xSemaphoreTake(mutex_, portMAX_DELAY);
    for (uint8_t i = 0; i < count_; ++i) {
        peers_[i].online = 0;
        if (!addEspNowPeerLocked(peers_[i].mac)) {
            all_ok = false;
        }
    }
    xSemaphoreGive(mutex_);
    return all_ok;
}

uint8_t PeerRegistry::channel() const {
    if (mutex_ == nullptr) {
        return 1;
    }
    xSemaphoreTake(mutex_, portMAX_DELAY);
    const uint8_t ch = channel_;
    xSemaphoreGive(mutex_);
    return ch;
}

bool PeerRegistry::saveChannel(uint8_t wifi_channel) {
    if (mutex_ == nullptr || wifi_channel < 1 || wifi_channel > 13) {
        return false;
    }
    xSemaphoreTake(mutex_, portMAX_DELAY);
    const bool changed = (channel_ != wifi_channel);
    channel_ = wifi_channel;
    if (changed) {
        prefs_.putUChar(kNvsKeyChan, channel_);
    }
    xSemaphoreGive(mutex_);
    return true;
}

uint8_t PeerRegistry::count() const {
    if (mutex_ == nullptr) {
        return 0;
    }
    xSemaphoreTake(mutex_, portMAX_DELAY);
    const uint8_t c = count_;
    xSemaphoreGive(mutex_);
    return c;
}

bool PeerRegistry::findById(uint8_t node_id, proto_peer_entry_t *out) const {
    if (mutex_ == nullptr) {
        return false;
    }
    bool found = false;
    xSemaphoreTake(mutex_, portMAX_DELAY);
    for (uint8_t i = 0; i < count_; ++i) {
        if (peers_[i].node_id == node_id) {
            if (out != nullptr) {
                *out = peers_[i];
            }
            found = true;
            break;
        }
    }
    xSemaphoreGive(mutex_);
    return found;
}

bool PeerRegistry::findByMac(const uint8_t mac[6], proto_peer_entry_t *out) const {
    if (mutex_ == nullptr || mac == nullptr) {
        return false;
    }
    bool found = false;
    xSemaphoreTake(mutex_, portMAX_DELAY);
    for (uint8_t i = 0; i < count_; ++i) {
        if (memcmp(peers_[i].mac, mac, 6) == 0) {
            if (out != nullptr) {
                *out = peers_[i];
            }
            found = true;
            break;
        }
    }
    xSemaphoreGive(mutex_);
    return found;
}

uint8_t PeerRegistry::registerOrUpdatePeer(const uint8_t mac[6],
                                           uint8_t device_type,
                                           int8_t rssi,
                                           uint32_t now_ms,
                                           bool *out_state_changed) {
    if (out_state_changed != nullptr) {
        *out_state_changed = false;
    }
    if (mutex_ == nullptr || mac == nullptr) {
        return 0;
    }

    xSemaphoreTake(mutex_, portMAX_DELAY);

    /* Update existing peer if already paired; only hit NVS if non-volatile metadata changed */
    for (uint8_t i = 0; i < count_; ++i) {
        if (memcmp(peers_[i].mac, mac, 6) == 0) {
            const bool meta_changed = (peers_[i].device_type != device_type);
            const bool came_online  = (peers_[i].online == 0);
            peers_[i].device_type   = device_type;
            peers_[i].rssi          = rssi;
            peers_[i].last_seen_ms  = now_ms;
            peers_[i].online        = 1;

            if (!addEspNowPeerLocked(mac)) {
                xSemaphoreGive(mutex_);
                return 0;
            }
            if (meta_changed) {
                saveToNvsLocked();
            }
            if (out_state_changed != nullptr) {
                *out_state_changed = came_online;
            }
            const uint8_t id = peers_[i].node_id;
            xSemaphoreGive(mutex_);
            return id;
        }
    }

    if (count_ >= PROTO_MAX_PEERS) {
        xSemaphoreGive(mutex_);
        return 0;
    }

    const uint8_t new_id = nextFreeNodeIdLocked();
    if (new_id == 0) {
        xSemaphoreGive(mutex_);
        return 0;
    }

    if (!addEspNowPeerLocked(mac)) {
        xSemaphoreGive(mutex_);
        return 0;
    }

    proto_peer_entry_t &slot = peers_[count_];
    memset(&slot, 0, sizeof(slot));
    slot.node_id      = new_id;
    slot.device_type  = device_type;
    slot.online       = 1;
    slot.rssi         = rssi;
    slot.last_seen_ms = now_ms;
    memcpy(slot.mac, mac, 6);
    snprintf(slot.alias, sizeof(slot.alias), "node-%u", new_id);

    count_++;
    saveToNvsLocked();
    if (out_state_changed != nullptr) {
        *out_state_changed = true;
    }
    xSemaphoreGive(mutex_);
    return new_id;
}

bool PeerRegistry::removePeer(uint8_t node_id, proto_peer_entry_t *out_removed) {
    if (mutex_ == nullptr) {
        return false;
    }
    bool removed = false;
    xSemaphoreTake(mutex_, portMAX_DELAY);
    for (uint8_t i = 0; i < count_; ++i) {
        if (peers_[i].node_id == node_id) {
            if (out_removed != nullptr) {
                *out_removed = peers_[i];
            }
            if (esp_now_is_peer_exist(peers_[i].mac)) {
                esp_now_del_peer(peers_[i].mac);
            }
            for (uint8_t j = i; j + 1 < count_; ++j) {
                peers_[j] = peers_[j + 1];
            }
            count_--;
            memset(&peers_[count_], 0, sizeof(peers_[count_]));
            saveToNvsLocked();
            removed = true;
            break;
        }
    }
    xSemaphoreGive(mutex_);
    return removed;
}

bool PeerRegistry::renamePeer(uint8_t node_id, const char alias[PROTO_ALIAS_MAX_LEN]) {
    if (mutex_ == nullptr || alias == nullptr || alias[0] == '\0') {
        return false;
    }
    bool updated = false;
    xSemaphoreTake(mutex_, portMAX_DELAY);
    for (uint8_t i = 0; i < count_; ++i) {
        if (peers_[i].node_id == node_id) {
            char next_alias[PROTO_ALIAS_MAX_LEN]{};
            strncpy(next_alias, alias, PROTO_ALIAS_MAX_LEN - 1);
            if (memcmp(peers_[i].alias, next_alias, PROTO_ALIAS_MAX_LEN) != 0) {
                memcpy(peers_[i].alias, next_alias, PROTO_ALIAS_MAX_LEN);
                saveToNvsLocked();
            }
            updated = true;
            break;
        }
    }
    xSemaphoreGive(mutex_);
    return updated;
}

bool PeerRegistry::updateRxStats(const uint8_t mac[6],
                                 int8_t rssi,
                                 uint32_t now_ms,
                                 uint8_t *out_node_id,
                                 bool *out_came_online) {
    if (out_came_online != nullptr) {
        *out_came_online = false;
    }
    if (mutex_ == nullptr || mac == nullptr) {
        return false;
    }

    bool known = false;
    xSemaphoreTake(mutex_, portMAX_DELAY);
    for (uint8_t i = 0; i < count_; ++i) {
        if (memcmp(peers_[i].mac, mac, 6) == 0) {
            const bool came_online = (peers_[i].online == 0);
            peers_[i].online       = 1;
            peers_[i].rssi         = rssi;
            peers_[i].last_seen_ms = now_ms;
            if (out_node_id != nullptr) {
                *out_node_id = peers_[i].node_id;
            }
            if (out_came_online != nullptr) {
                *out_came_online = came_online;
            }
            known = true;
            break;
        }
    }
    xSemaphoreGive(mutex_);
    return known;
}

void PeerRegistry::checkTimeouts(uint32_t now_ms,
                                 uint32_t timeout_ms,
                                 void (*on_state_change)(const proto_evt_peer_state_t &evt)) {
    if (mutex_ == nullptr) {
        return;
    }

    proto_evt_peer_state_t events[PROTO_MAX_PEERS];
    uint8_t evt_count = 0;

    xSemaphoreTake(mutex_, portMAX_DELAY);
    for (uint8_t i = 0; i < count_; ++i) {
        if (peers_[i].online && (now_ms - peers_[i].last_seen_ms) > timeout_ms) {
            peers_[i].online          = 0;
            events[evt_count].node_id = peers_[i].node_id;
            events[evt_count].online  = 0;
            events[evt_count].rssi    = peers_[i].rssi;
            evt_count++;
        }
    }
    xSemaphoreGive(mutex_);

    if (on_state_change != nullptr) {
        for (uint8_t i = 0; i < evt_count; ++i) {
            on_state_change(events[i]);
        }
    }
}

size_t PeerRegistry::fillListResponse(uint8_t start_index,
                                      uint8_t *out_buf,
                                      size_t out_cap) const {
    if (mutex_ == nullptr || out_buf == nullptr || out_cap < sizeof(proto_gw_list_peers_resp_t)) {
        return 0;
    }

    xSemaphoreTake(mutex_, portMAX_DELAY);
    const size_t max_items = (out_cap - sizeof(proto_gw_list_peers_resp_t)) /
                             sizeof(proto_peer_entry_t);
    uint8_t emit_count = 0;
    if (start_index < count_) {
        const uint8_t remaining = count_ - start_index;
        emit_count = (remaining < max_items) ? remaining : (uint8_t)max_items;
    }

    proto_gw_list_peers_resp_t resp{};
    resp.total_peers = count_;
    resp.start_index = start_index;
    resp.count       = emit_count;
    memcpy(out_buf, &resp, sizeof(resp));

    if (emit_count > 0) {
        memcpy(out_buf + sizeof(resp),
               &peers_[start_index],
               emit_count * sizeof(proto_peer_entry_t));
    }
    xSemaphoreGive(mutex_);
    return sizeof(resp) + (emit_count * sizeof(proto_peer_entry_t));
}

size_t PeerRegistry::copyAll(proto_peer_entry_t *out_arr, size_t max_entries) const {
    if (mutex_ == nullptr || out_arr == nullptr) {
        return 0;
    }
    xSemaphoreTake(mutex_, portMAX_DELAY);
    const size_t n = (count_ < max_entries) ? count_ : max_entries;
    if (n > 0) {
        memcpy(out_arr, peers_, n * sizeof(proto_peer_entry_t));
    }
    xSemaphoreGive(mutex_);
    return n;
}

bool PeerRegistry::addEspNowPeerLocked(const uint8_t mac[6]) {
    esp_now_peer_info_t info{};
    memcpy(info.peer_addr, mac, 6);
    info.ifidx   = WIFI_IF_STA;
    info.channel = 0; /* Always track active Wi-Fi interface channel */
    info.encrypt = false;

    if (esp_now_is_peer_exist(mac)) {
        return esp_now_mod_peer(&info) == ESP_OK;
    }
    return esp_now_add_peer(&info) == ESP_OK;
}

void PeerRegistry::saveToNvsLocked() {
    prefs_.putUChar(kNvsKeyCount, count_);
    if (count_ == 0) {
        prefs_.remove(kNvsKeyBlob);
        return;
    }

    PersistedPeer buf[PROTO_MAX_PEERS]{};
    for (uint8_t i = 0; i < count_; ++i) {
        buf[i].node_id     = peers_[i].node_id;
        buf[i].device_type = peers_[i].device_type;
        memcpy(buf[i].mac, peers_[i].mac, 6);
        memcpy(buf[i].alias, peers_[i].alias, PROTO_ALIAS_MAX_LEN);
    }
    prefs_.putBytes(kNvsKeyBlob, buf, count_ * sizeof(PersistedPeer));
}

void PeerRegistry::loadFromNvsLocked(uint8_t default_channel) {
    const uint8_t saved_ch = prefs_.getUChar(kNvsKeyChan, default_channel);
    channel_ = (saved_ch >= 1 && saved_ch <= 13) ? saved_ch : default_channel;

    const uint8_t saved = prefs_.getUChar(kNvsKeyCount, 0);
    if (saved == 0 || saved > PROTO_MAX_PEERS) {
        count_ = 0;
        return;
    }

    const size_t expected = saved * sizeof(PersistedPeer);
    if (prefs_.getBytesLength(kNvsKeyBlob) != expected) {
        count_ = 0;
        return;
    }

    PersistedPeer buf[PROTO_MAX_PEERS]{};
    prefs_.getBytes(kNvsKeyBlob, buf, expected);
    for (uint8_t i = 0; i < saved; ++i) {
        memset(&peers_[i], 0, sizeof(peers_[i]));
        peers_[i].node_id     = buf[i].node_id;
        peers_[i].device_type = buf[i].device_type;
        peers_[i].online      = 0;
        peers_[i].rssi        = -127;
        peers_[i].last_seen_ms = 0;
        memcpy(peers_[i].mac, buf[i].mac, 6);
        memcpy(peers_[i].alias, buf[i].alias, PROTO_ALIAS_MAX_LEN);
        peers_[i].alias[PROTO_ALIAS_MAX_LEN - 1] = '\0';
    }
    count_ = saved;
}

uint8_t PeerRegistry::nextFreeNodeIdLocked() const {
    for (uint8_t candidate = 1; candidate < PROTO_NODE_BROADCAST; ++candidate) {
        bool used = false;
        for (uint8_t i = 0; i < count_; ++i) {
            if (peers_[i].node_id == candidate) {
                used = true;
                break;
            }
        }
        if (!used) {
            return candidate;
        }
    }
    return 0;
}
