#pragma once

namespace smart_wifi {
constexpr int kPackets = 16;
constexpr int kCooldownSeconds = 300;

struct Window {
    int replies = 0;
    int total_ms = 0;
    int mean() const { return replies ? total_ms / replies : 0; }
    bool poor(int rssi) const {
        // Silence alone cannot distinguish a blocked gateway from loss.
        return replies && (kPackets - replies >= 3 || mean() >= 120 ||
                           (rssi <= -75 && (kPackets - replies >= 2 || mean() >= 80)));
    }
    int cost(int rssi) const {
        // One missed echo costs 50 ms. Weak neighbours need a larger win.
        return (kPackets - replies) * 50 + mean() + (rssi < -70 ? (-70 - rssi) * 3 : 0);
    }
};

struct Evidence {
    int count = 0;
    int sum = 0;
    bool add(Window w, int rssi) {
        if (!w.poor(rssi)) {
            *this = {};
            return false;
        }
        sum += w.cost(rssi);
        return ++count >= 2;
    }
    bool improved(Window trial, int rssi) const {
        return trial.replies && trial.cost(rssi) + 45 <= sum / 2;
    }
};

// Called by the board's 1 Hz application task, even while waiting for DHCP.
void Tick(bool idle, bool connected);
}  // namespace smart_wifi
