#include "smart_wifi.h"

#include <atomic>
#include <cstring>
#include <iterator>
#include <mutex>
#include <esp_log.h>
#include <esp_netif.h>
#include <esp_timer.h>
#include <esp_wifi.h>
#include <ping/ping_sock.h>

namespace smart_wifi {
namespace {
constexpr char kTag[] = "SmartWiFi";
struct Ap {
    uint8_t id[6];
    uint8_t channel;
    int8_t rssi;
    bool matches(const uint8_t* other) const { return memcmp(id, other, 6) == 0; }
};
Ap Identify(const wifi_ap_record_t& record) {
    Ap ap{};
    memcpy(ap.id, record.bssid, 6);
    ap.channel = record.primary;
    ap.rssi = record.rssi;
    return ap;
}
struct Neighbour {
    Ap ap;
    uint8_t ssid[33];
    wifi_auth_mode_t auth;
};
// Share the station's existing scan. Never trigger a background scan or retain passwords.
Neighbour neighbours[24];
unsigned count;
unsigned cursor;
std::mutex mutex;
int64_t Seconds() { return esp_timer_get_time() / 1000000; }

// WifiStation owns every connect call. A temporary pin applies to one attempt only.
// On failure first try the previous AP once, then resume normal unpinned retries.
enum class Action { Normal, Trial, Return };
Action pending;
Ap original, requested, pinned;
bool testing;
int64_t deadline, next_probe;
Evidence evidence;
int64_t idle_since;
bool eligible;

// The ping task owns sample until done publishes it to the application task.
Window sample;
std::atomic<bool> done{false};
esp_ping_handle_t ping;
bool discard;
uint32_t gateway;

void ResetLink() {
    discard = true;
    idle_since = 0;
    eligible = true;
    if (!testing) evidence = {};
}

bool StartProbe(uint32_t gw) {
    esp_ping_config_t cfg = ESP_PING_DEFAULT_CONFIG();
    ip_addr_set_ip4_u32(&cfg.target_addr, gw);
    cfg.count = kPackets;
    cfg.interval_ms = 500;
    cfg.timeout_ms = 400;
    cfg.task_prio = 1;
    esp_ping_callbacks_t cb{};
    cb.on_ping_success = [](esp_ping_handle_t h, void*) {
        uint32_t ms = 0;
        if (esp_ping_get_profile(h, ESP_PING_PROF_TIMEGAP, &ms, sizeof(ms)) == ESP_OK) {
            ++sample.replies;
            sample.total_ms += ms;
        }
    };
    cb.on_ping_end = [](esp_ping_handle_t, void*) { done.store(true); };
    gateway = gw;
    sample = {};
    discard = false;
    done = false;
    if (esp_ping_new_session(&cfg, &cb, &ping) != ESP_OK) {
        ping = nullptr;
        return false;
    }
    if (esp_ping_start(ping) == ESP_OK) return true;
    esp_ping_delete_session(ping);
    ping = nullptr;
    return false;
}

bool Select(const wifi_ap_record_t& current, Ap& target) {
    for (unsigned i = 0; i < count; ++i) {
        unsigned index = (cursor + i) % count;
        auto& n = neighbours[index];
        if (!n.ap.matches(current.bssid) && n.ap.rssi >= -80 && n.auth == current.authmode &&
            strncmp((const char*)n.ssid, (const char*)current.ssid, sizeof(n.ssid)) == 0) {
            target = n.ap;
            cursor = index;
            return true;
        }
    }
    return false;
}

void Switch(Action action, Ap target, int64_t now) {
    next_probe = now + kCooldownSeconds;
    if (esp_wifi_disconnect() != ESP_OK) {
        testing = false;
        evidence = {};
        return;
    }
    // The station's event-loop reconnect cannot consume this request until we unlock.
    pending = action;
    requested = target;
    deadline = now + 15;
    ESP_LOGI(kTag, "%s channel=%u scan_rssi=%d", action == Action::Trial ? "trial" : "return",
             target.channel, target.rssi);
}
}  // namespace

extern "C" esp_err_t robot_station_scan_records(uint16_t* number, wifi_ap_record_t* records) {
    auto err = esp_wifi_scan_get_ap_records(number, records);
    std::lock_guard lock(mutex);
    // A fresh station scan starts a new connection plan. Never carry a pending
    // target or ownership of a pin into a new SSID or user-fixed configuration.
    count = cursor = 0;
    pending = Action::Normal;
    pinned = {};
    testing = false;
    deadline = 0;
    ResetLink();
    if (err == ESP_OK) {
        for (unsigned i = 0; i < *number && count < std::size(neighbours); ++i) {
            auto& n = neighbours[count++];
            n.ap = Identify(records[i]);
            memcpy(n.ssid, records[i].ssid, sizeof(n.ssid));
            n.auth = records[i].authmode;
        }
    }
    return err;
}

extern "C" esp_err_t robot_station_connect() {
    std::lock_guard lock(mutex);
    wifi_config_t cfg{};
    const bool have_config = esp_wifi_get_config(WIFI_IF_STA, &cfg) == ESP_OK;
    auto& sta = cfg.sta;
    const auto action = pending;
    pending = Action::Normal;
    // New station config, including remember_bssid, always takes precedence.
    const bool ours = have_config && sta.bssid_set && pinned.channel && pinned.matches(sta.bssid);
    bool attempt = action != Action::Normal && have_config && (!sta.bssid_set || ours);
    if (attempt) pinned = requested;
    if (testing && action == Action::Normal && ours) {
        ESP_LOGW(kTag, "trial failed, restoring previous AP");
        pinned = original;
        attempt = true;
    }
    testing = attempt && action == Action::Trial;
    deadline = 0;
    ResetLink();
    if (!have_config || (sta.bssid_set && !ours)) {
        eligible = false;
        pinned = {};
        return esp_wifi_connect();
    }
    if (attempt) {
        sta.bssid_set = true;
        memcpy(sta.bssid, pinned.id, 6);
        sta.channel = pinned.channel;
        if (esp_wifi_set_config(WIFI_IF_STA, &cfg) == ESP_OK && esp_wifi_connect() == ESP_OK) {
            deadline = Seconds() + 15;
            return ESP_OK;
        }
        testing = false;
    }
    if (ours || attempt) {
        sta.bssid_set = false;
        memset(sta.bssid, 0, 6);
        sta.channel = 0;
        ESP_LOGI(kTag, "resume automatic AP selection");
        if (esp_wifi_set_config(WIFI_IF_STA, &cfg) != ESP_OK) eligible = false;
    }
    pinned = {};
    return esp_wifi_connect();
}

void Tick(bool idle, bool connected) {
    std::lock_guard lock(mutex);
    const auto now = Seconds();
    if (deadline && pending == Action::Normal) {
        if (connected) deadline = 0;
        else if (now >= deadline) {
            ESP_LOGW(kTag, "AP connection timed out");
            esp_wifi_disconnect();  // WifiStation will consume the failure and reconnect.
            deadline = now + 15;
        }
    }
    if (!idle || !connected || pending != Action::Normal) {
        idle_since = 0;
        if (!testing) evidence = {};
        if (ping && !discard) {
            discard = true;
            esp_ping_stop(ping);
        }
    }
    bool result = false;
    if (ping) {
        if (!done.load()) return;
        esp_ping_delete_session(ping);
        ping = nullptr;
        result = !discard;
    }
    if (!idle || !connected || pending != Action::Normal || !eligible || count < 2) return;
    if (!idle_since) idle_since = now;
    if (now - idle_since < 5 || (!testing && now < next_probe)) return;
    wifi_ap_record_t current{};
    if (esp_wifi_sta_get_ap_info(&current) != ESP_OK) return;
    Ap target{};
    if (!testing && !Select(current, target)) {
        eligible = false;
        return;
    }
    auto* netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    esp_netif_ip_info_t ip{};
    const bool have_gateway = netif && esp_netif_get_ip_info(netif, &ip) == ESP_OK && ip.gw.addr;
    if (!have_gateway || !result || ip.gw.addr != gateway) {
        if (have_gateway && StartProbe(ip.gw.addr)) return;
        // A lease without a router or a failed probe allocation cannot validate a trial.
        if (testing) Switch(Action::Return, original, now);
        else next_probe = now + 60;
        testing = false;
        evidence = {};
        return;
    }
    ESP_LOGI(kTag, "channel=%u rssi=%d replies=%d/%d mean=%dms trial=%d", current.primary,
             current.rssi, sample.replies, kPackets, sample.mean(), testing);
    if (testing) {
        testing = false;
        if (!evidence.improved(sample, current.rssi)) Switch(Action::Return, original, now);
        else ESP_LOGI(kTag, "keep channel=%u", current.primary);
        evidence = {};
        next_probe = now + kCooldownSeconds;
    } else if (evidence.add(sample, current.rssi)) {
        original = Identify(current);
        ++cursor;
        Switch(Action::Trial, target, now);
    } else {
        next_probe = now + (evidence.count ? 2 : (sample.replies ? 25 : kCooldownSeconds));
    }
}
}  // namespace smart_wifi
