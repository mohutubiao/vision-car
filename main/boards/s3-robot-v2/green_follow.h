#pragma once

#include "green_tracker.h"
#include "motor_controller.h"

#include <esp_camera.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <new>
#include <string>

// Native RGB565 local tracking. Camera initialization/lifetime and application
// idle/performance policy belong to the board. Never starts itself at boot.
class GreenFollow {
public:
    static constexpr uint32_t kDefaultDurationMs = 120000;
    static constexpr uint32_t kMaxDurationMs = 120000;

    static GreenFollow& Instance() {
        static GreenFollow instance;
        return instance;
    }

    // Must be allocation-free, nonblocking, thread-safe, and must not call back
    // into GreenFollow/Motor2WD. Called also by the motor safety timer under its
    // command mutex. Missing callback fails closed; observe_only needs none.
    void SetSafetyCheck(bool (*check)()) {
        std::lock_guard<std::mutex> lock(mutex_);
        StopLocked("safety_changed");
        safe_ = check;
    }

    bool Start(Motor2WD* motor, uint32_t duration_ms, bool observe_only = false) {
        std::lock_guard<std::mutex> lock(mutex_);
        const uint32_t expected = motor ? motor->CommandGeneration() : 0;
        if (!motor && !observe_only) {
            StopLocked("no_motor");
            return false;
        }
        if (!workspace_) {
            void* storage = heap_caps_malloc(sizeof(green_follow::DetectorWorkspace),
                                             MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
            if (!storage) {
                StopLocked("workspace_unavailable");
                return false;
            }
            // Retain across Stop/Start: Detect may still be using it outside the lock.
            workspace_ = new (storage) green_follow::DetectorWorkspace;
        }
        if (!EnsureWorkerLocked()) {
            StopLocked("worker_unavailable");
            return false;
        }
        const uint32_t previous = active_ && motor_ == motor ? owner_ : 0;
        const bool transfer_previous =
            !observe_only && previous != 0 && motor && motor->FollowOwned(previous);
        if (observe_only && previous != 0 && motor && motor->FollowOwned(previous))
            motor->EndFollow(previous);
        uint32_t owner = 0;
        if (!observe_only) {
            owner = motor->BeginFollow(expected, safe_, previous);
            if (owner == 0) {
                StopLocked("unsafe_or_busy");
                return false;
            }
        }
        // Same-motor BeginFollow atomically transfers the lease, so ending the old
        // token now would either stop the new lease or leave it ownerless.
        if (transfer_previous) {
            ++generation_;
            active_ = false;
            owner_ = 0;
        } else {
            StopLocked("replaced");
        }
        motor_ = motor;
        owner_ = owner;
        observe_ = observe_only;
        start_us_ = esp_timer_get_time();
        if (duration_ms == 0)
            duration_ms = kDefaultDurationMs;
        if (duration_ms > kMaxDurationMs)
            duration_ms = kMaxDurationMs;
        until_us_ = start_us_ + int64_t(duration_ms) * 1000;
        last_frame_us_ = 0;
        last_seen_us_ = 0;
        frames_ = 0;
        target_ = {};
        plan_ = {};
        active_ = true;
        reason_ = "acquiring";
        ++generation_;
        xTaskNotifyGive(worker_);
        ESP_LOGI("GreenFollow", "start observe=%d duration=%lu", int(observe_),
                 static_cast<unsigned long>(duration_ms));
        return true;
    }

    void Stop() {
        std::lock_guard<std::mutex> lock(mutex_);
        StopLocked("stopped");
    }

    bool running() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return RunningLocked();
    }

    std::string StatusJson() const {
        std::lock_guard<std::mutex> lock(mutex_);
        const int64_t now = esp_timer_get_time();
        const bool running = RunningLocked();
        const bool fresh = running && last_seen_us_ > 0 && now - last_seen_us_ <= 250000;
        const long age = last_frame_us_ > 0 ? static_cast<long>((now - last_frame_us_) / 1000) : -1;
        const long remaining = running ? static_cast<long>((until_us_ - now) / 1000) : 0;
        const char* state = active_ && !running ? "expired_or_taken_over" : reason_;
        char json[640];
        snprintf(json, sizeof(json),
                 "{\"running\":%s,\"observe_only\":%s,\"state\":\"%s\",\"remaining_ms\":%ld,"
                 "\"frame_age_ms\":%ld,\"frames\":%lu,\"found\":%s,\"acquired\":%s,\"near\":%s,"
                 "\"cx\":%d,\"cy\":%d,\"area\":%d,\"bbox\":{\"x\":%d,\"y\":%d,\"w\":%d,\"h\":%d},"
                 "\"steer\":%d,\"throttle\":%d,\"grid_w\":80,\"grid_h\":60}",
                 running ? "true" : "false", observe_ ? "true" : "false", state, remaining, age,
                 static_cast<unsigned long>(frames_), fresh && target_.found ? "true" : "false",
                 fresh && plan_.acquired ? "true" : "false", fresh && plan_.near ? "true" : "false",
                 target_.cx, target_.cy, target_.area, target_.x, target_.y, target_.width,
                 target_.height, fresh ? plan_.steer : 0, fresh ? plan_.throttle : 0);
        return std::string(json);
    }

private:
    GreenFollow() = default;
    GreenFollow(const GreenFollow&) = delete;
    GreenFollow& operator=(const GreenFollow&) = delete;

    bool RunningLocked() const {
        return active_ && esp_timer_get_time() < until_us_ &&
               (observe_ || (motor_ && motor_->FollowOwned(owner_)));
    }

    void StopLocked(const char* reason) {
        ++generation_;
        active_ = false;
        if (motor_ && owner_)
            motor_->EndFollow(owner_);
        owner_ = 0;
        plan_ = {};
        reason_ = reason;
    }

    static void WatchdogEntry(void* arg) {
        auto& self = *static_cast<GreenFollow*>(arg);
        // Timer task must never wait behind the worker; motor pulse expiry has
        // its own independent timer and never takes this lifecycle mutex.
        std::unique_lock<std::mutex> lock(self.mutex_, std::try_to_lock);
        if (!lock.owns_lock() || !self.active_)
            return;
        if (esp_timer_get_time() >= self.until_us_)
            self.StopLocked("duration");
        else if (!self.observe_ && !self.motor_->FollowOwned(self.owner_))
            self.StopLocked("taken_over");
    }

    bool EnsureWorkerLocked() {
        if (!watchdog_) {
            esp_timer_create_args_t args = {};
            args.callback = WatchdogEntry;
            args.arg = this;
            args.dispatch_method = ESP_TIMER_TASK;
            args.name = "green_watch";
            args.skip_unhandled_events = true;
            if (esp_timer_create(&args, &watchdog_) != ESP_OK)
                return false;
        }
        if (!esp_timer_is_active(watchdog_) && esp_timer_start_periodic(watchdog_, 50000) != ESP_OK)
            return false;
        if (!worker_ &&
            xTaskCreate(WorkerEntry, "green_follow", 4096, this, 3, &worker_) != pdPASS) {
            worker_ = nullptr;
            return false;
        }
        return true;
    }

    static void WorkerEntry(void* arg) { static_cast<GreenFollow*>(arg)->Loop(); }

    void Loop() {
        uint64_t worker_generation = 0;
        int64_t previous_frame_us = 0;
        for (;;) {
            uint64_t generation;
            bool active;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                active = active_;
                generation = generation_;
            }
            if (!active) {
                ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
                continue;
            }
            if (worker_generation != generation) {
                tracker_.Reset();
                previous_frame_us = 0;
                worker_generation = generation;
            }

            // May block for seconds. Never hold the lifecycle/command lock here.
            // The native capture timestamp is monotonic since boot (esp-camera).
            camera_fb_t* fb = esp_camera_fb_get();
            int64_t frame_us = 0;
            green_follow::Target target;
            bool valid = false;
            if (fb) {
                if (fb->timestamp.tv_sec >= 0 && fb->timestamp.tv_usec >= 0 &&
                    fb->timestamp.tv_usec < 1000000)
                    frame_us = int64_t(fb->timestamp.tv_sec) * 1000000 + fb->timestamp.tv_usec;
                const int64_t now = esp_timer_get_time();
                valid = fb->format == PIXFORMAT_RGB565 && frame_us > 0 && frame_us <= now &&
                        now - frame_us <= 250000 && frame_us > previous_frame_us && fb->buf &&
                        fb->width >= 80 && fb->height >= 60 && fb->width <= 4096 &&
                        fb->height <= 4096 && fb->len >= size_t(fb->width) * size_t(fb->height) * 2;
                if (valid)
                    target = workspace_->Detect(fb->buf, fb->len, fb->width, fb->height);
                esp_camera_fb_return(fb);
            }
            {
                std::lock_guard<std::mutex> lock(mutex_);
                // Start/Stop can run while fb_get/Detect is in flight. Neither
                // its detection nor a rejected old frame may affect a new run.
                if (!active_ || generation_ != generation)
                    continue;
                const int64_t now = esp_timer_get_time();
                if (!RunningLocked()) {
                    StopLocked(now >= until_us_ ? "duration" : "taken_over");
                    continue;
                }
                valid = valid && frame_us >= start_us_ && now - frame_us <= 250000;
                const bool safe = observe_ || (safe_ && safe_());
                const bool gap = previous_frame_us != 0 && frame_us - previous_frame_us > 250000;
                if (gap)
                    tracker_.Reset();
                if (valid) {
                    previous_frame_us = frame_us;
                    last_frame_us_ = frame_us;
                    ++frames_;
                }
                target_ = valid ? target : green_follow::Target{};
                if (valid && target_.found)
                    last_seen_us_ = now;
                plan_ = tracker_.Update(target_, valid && safe);
                reason_ = !valid            ? "stale_or_invalid_frame"
                          : !safe           ? "safety_blocked"
                          : !target_.found  ? "lost"
                          : !plan_.acquired ? "acquiring"
                          : plan_.near      ? "near"
                          : observe_        ? "observing"
                                            : "tracking";
                if (!observe_) {
                    if (!valid || !safe || !plan_.acquired || plan_.near)
                        motor_->PauseFollow(owner_);
                    else if (!motor_->FollowPulse(owner_, plan_.steer, plan_.throttle, frame_us,
                                                  until_us_)) {
                        tracker_.Reset();
                        plan_ = {};
                        reason_ = "safety_blocked";
                    }
                }
            }
            // Bounded ~12Hz camera demand; lower priority than audio tasks.
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(80));
        }
    }

    mutable std::mutex mutex_;
    TaskHandle_t worker_ = nullptr;
    esp_timer_handle_t watchdog_ = nullptr;
    Motor2WD* motor_ = nullptr;
    bool (*safe_)() = nullptr;
    bool active_ = false, observe_ = false;
    uint64_t generation_ = 0;
    uint32_t owner_ = 0, frames_ = 0;
    int64_t start_us_ = 0, until_us_ = 0, last_frame_us_ = 0, last_seen_us_ = 0;
    const char* reason_ = "stopped";
    green_follow::DetectorWorkspace* workspace_ = nullptr;
    green_follow::Tracker tracker_;
    green_follow::Target target_;
    green_follow::Plan plan_;
};
