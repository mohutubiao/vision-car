#include "application.h"
#include "assets.h"
#include "assets/lang_config.h"
#include "audio_codec.h"
#include "board.h"
#include "display.h"
#include "mcp_server.h"
#include "mqtt_protocol.h"
#include "settings.h"
#include "system_info.h"
#include "text_glyph_payload.h"
#include "websocket_protocol.h"
#include "web_server/web_server.h"
#include <esp_wifi.h>   // esp_wifi_set_ps：遥控低延迟需要关 modem sleep

#include <driver/gpio.h>
#include <esp_log.h>
#include <esp_heap_caps.h>
#include <esp_tls_errors.h>
#include <arpa/inet.h>
#include <cJSON.h>
#include <algorithm>
#include <cstring>

#define TAG "Application"

// 表情 → 电机装饰动作（实现在板级 s3_robot_v2_board.cc）
extern "C" void HandleMotorActionForEmotion(const char* emotion) __attribute__((weak));
#ifdef CONFIG_BOARD_TYPE_S3_ROBOT_V2
extern "C" void OnRobotSpeechState(bool speaking);
extern "C" void OnRobotSpeechAbort();
extern "C" void OnRobotAutoEmotion(const char* emotion);
extern "C" void OnRobotPerformanceMode(bool active);
#endif
// 网页配置桥接（NVS 存取 + 接线修正即时应用，实现在板级）
extern "C" void RobotGetMotorConfig(WebServer::MotorActionConfig* out) __attribute__((weak));
extern "C" void RobotSetMotorConfig(const WebServer::MotorActionConfig* c) __attribute__((weak));
#ifdef CONFIG_BOARD_TYPE_ZHENGCHEN_TOY
extern "C" void FeedBoardLightPlaybackPcm(const int16_t* pcm, size_t count, int sample_rate);
#endif

Application::Application() {
    event_group_ = xEventGroupCreate();

#if CONFIG_USE_DEVICE_AEC && CONFIG_USE_SERVER_AEC
#error "CONFIG_USE_DEVICE_AEC and CONFIG_USE_SERVER_AEC cannot be enabled at the same time"
#elif CONFIG_USE_DEVICE_AEC
    aec_mode_ = kAecOnDeviceSide;
#elif CONFIG_USE_SERVER_AEC
    aec_mode_ = kAecOnServerSide;
#else
    aec_mode_ = kAecOff;
#endif

    esp_timer_create_args_t clock_timer_args = {.callback =
                                                    [](void* arg) {
                                                        Application* app = (Application*)arg;
                                                        xEventGroupSetBits(app->event_group_,
                                                                           MAIN_EVENT_CLOCK_TICK);
                                                    },
                                                .arg = this,
                                                .dispatch_method = ESP_TIMER_TASK,
                                                .name = "clock_timer",
                                                .skip_unhandled_events = true};
    esp_timer_create(&clock_timer_args, &clock_timer_handle_);
}

Application::~Application() {
    if (clock_timer_handle_ != nullptr) {
        esp_timer_stop(clock_timer_handle_);
        esp_timer_delete(clock_timer_handle_);
    }
    vEventGroupDelete(event_group_);
}

bool Application::SetDeviceState(DeviceState state) { return state_machine_.TransitionTo(state); }

void Application::Initialize() {
    auto& board = Board::GetInstance();
    SetDeviceState(kDeviceStateStarting);

    // Setup the display
    auto display = board.GetDisplay();
    display->SetupUI();
    // Print board name/version info
    display->SetChatMessage("system", SystemInfo::GetUserAgent().c_str());

    // Setup the audio service
    auto codec = board.GetAudioCodec();
    audio_service_.Initialize(codec);
#ifdef CONFIG_BOARD_TYPE_S3_ROBOT_V2
    audio_service_.SetPlaybackPcmSink([display](const int16_t* pcm, size_t count, int sample_rate) {
        display->FeedPlaybackPcm(pcm, count, sample_rate);
    });
#elif defined(CONFIG_BOARD_TYPE_ZHENGCHEN_TOY)
    audio_service_.SetPlaybackPcmSink([](const int16_t* pcm, size_t count, int sample_rate) {
        FeedBoardLightPlaybackPcm(pcm, count, sample_rate);
    });
#endif
    audio_service_.Start();
    // ⚠️ 删掉了开机自检音（当时为排查"没声音"加的）：喇叭已确认正常，
    //   这里播一声 + Start 完成后 406 行又播一声 = 开机两声"叮咚"（用户反馈
    //   "开机不对"即此）。保留 406 行原有的设备就绪音，与 C3 一致。
    // ── 开机动画 · 阶段 0：扫描 WiFi ──
    //   （后续 阶段1 连接WiFi 在 HandleNetworkConnectedEvent、
    //     阶段2 检查更新在 CheckNewVersion、阶段3 同步时间在激活完成处）
    display->SetBootStage(0, "扫描WiFi", "scanning...");

    AudioServiceCallbacks callbacks;
    callbacks.on_send_queue_available = [this]() {
        xEventGroupSetBits(event_group_, MAIN_EVENT_SEND_AUDIO);
    };
    callbacks.on_wake_word_detected = [this](const std::string& wake_word) {
        xEventGroupSetBits(event_group_, MAIN_EVENT_WAKE_WORD_DETECTED);
    };
    callbacks.on_vad_change = [this](bool speaking) {
        xEventGroupSetBits(event_group_, MAIN_EVENT_VAD_CHANGE);
    };
    callbacks.on_playback_drained = [this]() {
        xEventGroupSetBits(event_group_, MAIN_EVENT_PLAYBACK_DRAINED);
    };
    audio_service_.SetCallbacks(callbacks);

    // Add state change listeners
    state_machine_.AddStateChangeListener([this](DeviceState old_state, DeviceState new_state) {
        xEventGroupSetBits(event_group_, MAIN_EVENT_STATE_CHANGED);
#ifdef CONFIG_BOARD_TYPE_S3_ROBOT_V2
        OnRobotSpeechState(new_state == kDeviceStateSpeaking && !music_playing_);
#endif

        // ── C3 小车移植：状态 → 屏幕（时钟/眼睛）联动 + 网页会话窗口 ──
        auto display = Board::GetInstance().GetDisplay();
        switch (new_state) {
            case kDeviceStateIdle:
                display->ExitBootAnim();   // ── 开机动画收尾 → 待机时钟 ──
                display->SetAnimatedEmotionMode(false);
                display->SetSpeaking(false);
                display->ShowClock(true);
                break;
            case kDeviceStateListening:
                if (web_server_) web_server_->StartSession();   // 唤醒开 5 分钟控制窗口
                display->ShowClock(false);
                display->SetAnimatedEmotionMode(true);
                display->SetSpeaking(false);
                break;
            case kDeviceStateSpeaking:
                // ⚠️ 之前漏接：speaking_ 永远 false → 嘴永远静止（用户反馈"嘴说话不动"）
                if (web_server_) web_server_->StartSession();
                display->ShowClock(false);
                display->SetAnimatedEmotionMode(true);
                display->SetSpeaking(true);
                break;
            default:
                break;
        }
    });

    // Start the clock timer to update the status bar
    esp_timer_start_periodic(clock_timer_handle_, 1000000);

    // Add MCP common tools (only once during initialization)
    auto& mcp_server = McpServer::GetInstance();
    mcp_server.AddCommonTools();
    mcp_server.AddUserOnlyTools();

    // Set network event callback for UI updates and network state handling
    board.SetNetworkEventCallback([this](NetworkEvent event, const std::string& data) {
        auto display = Board::GetInstance().GetDisplay();

        switch (event) {
            case NetworkEvent::Scanning:
                display->ShowNotification(Lang::Strings::SCANNING_WIFI, 30000);
                // ── 开机动画 · 阶段 0：扫描中（事件驱动）──
                display->SetBootStage(0, "扫描WiFi", "scanning...");
                xEventGroupSetBits(event_group_, MAIN_EVENT_NETWORK_DISCONNECTED);
                break;
            case NetworkEvent::Connecting: {
                if (data.empty()) {
                    // Cellular network - registering without carrier info yet
                    display->SetStatus(Lang::Strings::REGISTERING_NETWORK);
                } else {
                    // WiFi or cellular with carrier info
                    std::string msg = Lang::Strings::CONNECT_TO;
                    msg += data;
                    msg += "...";
                    display->ShowNotification(msg.c_str(), 30000);
                    // ── 开机动画 · 阶段 1：连接中（显示 SSID）──
                    display->SetBootStage(1, "连接WiFi", data.c_str());
                }
                break;
            }
            case NetworkEvent::Connected: {
                std::string msg = Lang::Strings::CONNECTED_TO;
                msg += data;
                display->ShowNotification(msg.c_str(), 30000);
                // ── 开机动画 · 阶段 1 确认：已连上（SSID 保留显示）──
                display->SetBootStage(1, "连接WiFi", data.c_str());
                xEventGroupSetBits(event_group_, MAIN_EVENT_NETWORK_CONNECTED);
                break;
            }
            case NetworkEvent::Disconnected:
                xEventGroupSetBits(event_group_, MAIN_EVENT_NETWORK_DISCONNECTED);
                break;
            case NetworkEvent::WifiConfigModeEnter:
                // WiFi config mode enter is handled by WifiBoard internally
                break;
            case NetworkEvent::WifiConfigModeExit:
                // WiFi config mode exit is handled by WifiBoard internally
                break;
            // Cellular modem specific events
            case NetworkEvent::ModemDetecting:
                display->SetStatus(Lang::Strings::DETECTING_MODULE);
                break;
            case NetworkEvent::ModemErrorNoSim:
                Alert(Lang::Strings::ERROR, Lang::Strings::PIN_ERROR, "warning",
                      Lang::Sounds::OGG_ERR_PIN);
                break;
            case NetworkEvent::ModemErrorRegDenied:
                Alert(Lang::Strings::ERROR, Lang::Strings::REG_ERROR, "warning",
                      Lang::Sounds::OGG_ERR_REG);
                break;
            case NetworkEvent::ModemErrorInitFailed:
                Alert(Lang::Strings::ERROR, Lang::Strings::MODEM_INIT_ERROR, "warning",
                      Lang::Sounds::OGG_EXCLAMATION);
                break;
            case NetworkEvent::ModemErrorTimeout:
                display->SetStatus(Lang::Strings::REGISTERING_NETWORK);
                break;
        }
    });

    // Start network asynchronously
    board.StartNetwork();

    // Update the status bar immediately to show the network state
    display->UpdateStatusBar(true);
}

void Application::Run() {
    // Set the priority of the main task to 10
    vTaskPrioritySet(nullptr, 10);

    const EventBits_t ALL_EVENTS =
        MAIN_EVENT_SCHEDULE | MAIN_EVENT_SEND_AUDIO | MAIN_EVENT_WAKE_WORD_DETECTED |
        MAIN_EVENT_VAD_CHANGE | MAIN_EVENT_CLOCK_TICK | MAIN_EVENT_ERROR |
        MAIN_EVENT_NETWORK_CONNECTED | MAIN_EVENT_NETWORK_DISCONNECTED | MAIN_EVENT_TOGGLE_CHAT |
        MAIN_EVENT_START_LISTENING | MAIN_EVENT_STOP_LISTENING | MAIN_EVENT_ACTIVATION_DONE |
        MAIN_EVENT_STATE_CHANGED | MAIN_EVENT_PLAYBACK_DRAINED;

    while (true) {
        auto bits = xEventGroupWaitBits(event_group_, ALL_EVENTS, pdTRUE, pdFALSE, portMAX_DELAY);

        if (bits & MAIN_EVENT_ERROR) {
            SetMusicPlayback(false);
            SetDeviceState(kDeviceStateIdle);
            Alert(Lang::Strings::ERROR, last_error_message_.c_str(), "cancel",
                  Lang::Sounds::OGG_EXCLAMATION);
        }

        if (bits & MAIN_EVENT_NETWORK_CONNECTED) {
            HandleNetworkConnectedEvent();
        }

        if (bits & MAIN_EVENT_NETWORK_DISCONNECTED) {
            HandleNetworkDisconnectedEvent();
        }

        if (bits & MAIN_EVENT_ACTIVATION_DONE) {
            HandleActivationDoneEvent();
        }

        if (bits & MAIN_EVENT_STATE_CHANGED) {
            HandleStateChangedEvent();
        }

        if (bits & MAIN_EVENT_PLAYBACK_DRAINED) {
            if (idle_sound_active_ && audio_service_.IsPlaybackIdle()) {
                idle_sound_drained_ms_ = esp_timer_get_time() / 1000;
            }
            if (music_end_pending_ && audio_service_.IsPlaybackIdle()) {
                SetMusicPlayback(false);
            }
            if (pending_audio_channel_open_ && GetDeviceState() == kDeviceStateConnecting &&
                audio_service_.IsPlaybackIdle()) {
                pending_audio_channel_open_ = false;
                ESP_LOGI(TAG, "Local wake feedback finished; opening audio channel");
                ContinueOpenAudioChannel(pending_audio_channel_mode_);
            }
            // Deferred listening start (auto mode): the playback queue has
            // drained, so it is now safe to enable voice processing.
            if (pending_listening_start_ && GetDeviceState() == kDeviceStateListening &&
                audio_service_.IsPlaybackIdle()) {
                pending_listening_start_ = false;
                StartListeningAudio();
            }
        }

        if (bits & MAIN_EVENT_TOGGLE_CHAT) {
            HandleToggleChatEvent();
        }

        if (bits & MAIN_EVENT_START_LISTENING) {
            HandleStartListeningEvent();
        }

        if (bits & MAIN_EVENT_STOP_LISTENING) {
            HandleStopListeningEvent();
        }

        if (bits & MAIN_EVENT_SEND_AUDIO) {
            while (auto packet = audio_service_.PopPacketFromSendQueue()) {
                if (protocol_ && !protocol_->SendAudio(std::move(packet))) {
                    // Drop the remaining packets. Leaving them in the queue would
                    // stall the Opus codec task (it waits for queue space), which in
                    // turn deadlocks the whole audio input pipeline, as no new
                    // MAIN_EVENT_SEND_AUDIO event would ever be triggered again.
                    while (audio_service_.PopPacketFromSendQueue())
                        ;
                    break;
                }
            }
        }

        if (bits & MAIN_EVENT_WAKE_WORD_DETECTED) {
            HandleWakeWordDetectedEvent();
        }

        if (bits & MAIN_EVENT_VAD_CHANGE) {
            if (GetDeviceState() == kDeviceStateListening) {
                auto led = Board::GetInstance().GetLed();
                led->OnStateChanged();
            }
        }

        if (bits & MAIN_EVENT_SCHEDULE) {
            std::unique_lock<std::mutex> lock(mutex_);
            auto tasks = std::move(main_tasks_);
            lock.unlock();
            for (auto& task : tasks) {
                task();
            }
        }

        if (bits & MAIN_EVENT_CLOCK_TICK) {
            if (idle_sound_active_) {
                const int64_t now_ms = esp_timer_get_time() / 1000;
                if (!audio_service_.IsPlaybackIdle()) {
                    idle_sound_drained_ms_ = -1;
                } else if (idle_sound_drained_ms_ < 0) {
                    idle_sound_drained_ms_ = now_ms;
                } else if (now_ms - idle_sound_drained_ms_ >= 300) {
                    idle_sound_active_ = false;
                    if (GetDeviceState() == kDeviceStateIdle && !perf_active_.load()) {
                        audio_service_.EnableWakeWordDetection(true);
                    }
                }
            }
            clock_ticks_++;
            auto display = Board::GetInstance().GetDisplay();
            display->UpdateStatusBar();

            // Print debug info every 10 seconds
            if (clock_ticks_ % 10 == 0) {
                SystemInfo::PrintHeapStats();
                // SystemInfo::PrintTaskList();
                // SystemInfo::PrintTaskCpuUsage(pdMS_TO_TICKS(1000));
            }

            // 内部 SRAM 低压告警（图传 + WS + MQTT 同时在线时曾低到 1531 字节）
            //   10 秒最多报一次，带当前状态，便于定位是哪条路径吃掉的
            {
                int free_internal = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
                if (free_internal < 8192) {
                    static int64_t last_warn_us = 0;
                    int64_t now_us = esp_timer_get_time();
                    if (now_us - last_warn_us > 10 * 1000 * 1000) {
                        last_warn_us = now_us;
                        ESP_LOGW(TAG, "LOW INTERNAL SRAM: %d bytes (largest %d), state=%d",
                                 free_internal,
                                 heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
                                 (int)GetDeviceState());
                    }
                }
            }
        }
    }
}

void Application::HandleNetworkConnectedEvent() {
    ESP_LOGI(TAG, "Network connected");
    auto display = Board::GetInstance().GetDisplay();
    display->OnWifiState(true);
    display->SetWifiConfigInfo(nullptr, nullptr);
    auto state = GetDeviceState();

    // ── 开机动画 · 阶段 1：连接 WiFi（显示 SSID）──
    {
        wifi_config_t wcfg;
        if (esp_wifi_get_config(WIFI_IF_STA, &wcfg) == ESP_OK && wcfg.sta.ssid[0]) {
            char ssid[33];
            memcpy(ssid, wcfg.sta.ssid, 32);
            ssid[32] = 0;
            Board::GetInstance().GetDisplay()->SetBootStage(1, "连接WiFi", ssid);
        } else {
            Board::GetInstance().GetDisplay()->SetBootStage(1, "连接WiFi", "connected");
        }
    }

    // ── C3 小车移植：网络就绪后启动网页控制 + 图传（只启动一次）────
    // WiFi 关掉省电（modem sleep）：省电模式下 STA 周期性睡 100ms+，
    //   网页摇杆 WS 消息延迟会明显抖动。小车插电/大电池，不在乎这点功耗。
    esp_wifi_set_ps(WIFI_PS_NONE);
    if (!web_server_) {
        web_server_ = std::make_unique<WebServer>();
        web_server_->SetEmotionCallback([](const char* emotion) {
            Board::GetInstance().GetDisplay()->SetEmotion(emotion);
        });
        // C3 小车移植：网页"动作配置/接线修正"面板（保存 → NVS + 即时应用）
        if (RobotGetMotorConfig && RobotSetMotorConfig) {
            web_server_->SetMotorActionConfigCallback(
                []() -> WebServer::MotorActionConfig {
                    WebServer::MotorActionConfig c;
                    RobotGetMotorConfig(&c);
                    return c;
                },
                [](const WebServer::MotorActionConfig& c) {
                    RobotSetMotorConfig(&c);
                });
        }
        if (web_server_->Start(80)) {
            ESP_LOGI(TAG, "Web server + camera stream started on port 80");
        } else {
            ESP_LOGE(TAG, "Failed to start web server");
        }
    }

    if (state == kDeviceStateStarting || state == kDeviceStateWifiConfiguring) {
        // Network is ready, start activation
        SetDeviceState(kDeviceStateActivating);
        if (activation_task_handle_ != nullptr) {
            ESP_LOGW(TAG, "Activation task already running");
            return;
        }

        xTaskCreate(
            [](void* arg) {
                Application* app = static_cast<Application*>(arg);
                app->ActivationTask();
                app->activation_task_handle_ = nullptr;
                vTaskDelete(NULL);
            },
            "activation", 4096 * 2, this, 2, &activation_task_handle_);
    }

    // Update the status bar immediately to show the network state
    display->UpdateStatusBar(true);
}

void Application::HandleNetworkDisconnectedEvent() {
    SetMusicPlayback(false);
    // Close current conversation when network disconnected
    auto state = GetDeviceState();
    if (state == kDeviceStateConnecting || state == kDeviceStateListening ||
        state == kDeviceStateSpeaking) {
        ESP_LOGI(TAG, "Closing audio channel due to network disconnection");
        if (protocol_) {
            protocol_->CloseAudioChannel();
        }
        if (state == kDeviceStateConnecting) {
            pending_audio_channel_open_ = false;
            SetDeviceState(kDeviceStateIdle);
        }
    }
    Board::GetInstance().GetDisplay()->OnWifiState(false);

    // Update the status bar immediately to show the network state
    auto display = Board::GetInstance().GetDisplay();
    display->UpdateStatusBar(true);
}

void Application::HandleActivationDoneEvent() {
    ESP_LOGI(TAG, "Activation done");

    SystemInfo::PrintHeapStats();
    has_server_time_ = ota_->HasServerTime();

    auto display = Board::GetInstance().GetDisplay();
    // ── 开机动画 · 阶段 3：同步时间（NTP）──
    display->SetBootStage(3, "同步时间", has_server_time_ ? "time synced" : "waiting...");
    // C3 小车移植：通知屏幕 WiFi 已连 + NTP 是否对时（否则 RenderClock 永远卡在 "WiFi..."）
    display->OnClockSynced(has_server_time_);
    display->SetActivationCode(nullptr);
    SetDeviceState(kDeviceStateIdle);
    std::string message = std::string(Lang::Strings::VERSION) + ota_->GetCurrentVersion();
    display->ShowNotification(message.c_str());
    display->SetChatMessage("system", "");

    // Release OTA object after activation is complete
    ota_.reset();
    auto& board = Board::GetInstance();
    board.SetPowerSaveLevel(PowerSaveLevel::LOW_POWER);

    Schedule([this]() {
        // Play the success sound to indicate the device is ready
        audio_service_.PlaySound(Lang::Sounds::OGG_SUCCESS);
    });
}

void Application::ActivationTask() {
    // Create OTA object for activation process
    ota_ = std::make_unique<Ota>();

    // Check for new assets version
    CheckAssetsVersion();

    // Check for new firmware version
    bool allow_cached_protocol = false;
    CheckNewVersion(allow_cached_protocol);

    // Initialize the protocol
    InitializeProtocol(allow_cached_protocol);

    // Signal completion to main loop
    xEventGroupSetBits(event_group_, MAIN_EVENT_ACTIVATION_DONE);
}

void Application::CheckAssetsVersion() {
    // Only allow CheckAssetsVersion to be called once
    if (assets_version_checked_) {
        return;
    }
    assets_version_checked_ = true;

    auto& board = Board::GetInstance();
    auto display = board.GetDisplay();
    auto& assets = Assets::GetInstance();

    if (!assets.partition_valid()) {
        ESP_LOGW(TAG, "Assets partition is disabled for board %s", BOARD_NAME);
        return;
    }

    Settings settings("assets", true);
    // Check if there is a new assets need to be downloaded
    std::string download_url = settings.GetString("download_url");

    if (!download_url.empty()) {
        settings.EraseKey("download_url");

        char message[256];
        snprintf(message, sizeof(message), Lang::Strings::FOUND_NEW_ASSETS, download_url.c_str());
        Alert(Lang::Strings::LOADING_ASSETS, message, "cloud_download", Lang::Sounds::OGG_UPGRADE);

        // Wait for the audio service to be idle for 3 seconds
        vTaskDelay(pdMS_TO_TICKS(3000));
        SetDeviceState(kDeviceStateUpgrading);
        board.SetPowerSaveLevel(PowerSaveLevel::PERFORMANCE);
        display->SetChatMessage("system", Lang::Strings::PLEASE_WAIT);

        bool success =
            assets.Download(download_url, [this, display](int progress, size_t speed) -> void {
                char buffer[32];
                snprintf(buffer, sizeof(buffer), "%d%% %uKB/s", progress, speed / 1024);
                Schedule([display, message = std::string(buffer)]() {
                    display->SetChatMessage("system", message.c_str());
                });
            });

        board.SetPowerSaveLevel(PowerSaveLevel::LOW_POWER);
        vTaskDelay(pdMS_TO_TICKS(1000));

        if (!success) {
            Alert(Lang::Strings::ERROR, Lang::Strings::DOWNLOAD_ASSETS_FAILED, "cancel",
                  Lang::Sounds::OGG_EXCLAMATION);
            vTaskDelay(pdMS_TO_TICKS(2000));
            SetDeviceState(kDeviceStateActivating);
            return;
        }
    }

    // Apply assets
    assets.Apply();
    display->SetChatMessage("system", "");
    display->SetEmotion("robot_2");
}

void Application::CheckNewVersion(bool& allow_cached_protocol) {
    allow_cached_protocol = false;
    bool transient_errors_only = true;
    const int MAX_RETRY = 5;
    int retry_count = 0;
    int retry_delay = 2;  // Initial retry delay in seconds

    auto& board = Board::GetInstance();
    while (true) {
        auto display = board.GetDisplay();
        display->SetStatus(Lang::Strings::CHECKING_NEW_VERSION);
        // ── 开机动画 · 阶段 2：检查更新（显示当前版本号）──
        std::string cur_ver = ota_->GetCurrentVersion();
        display->SetBootStage(2, "检查更新", cur_ver.c_str());

        esp_err_t err = ota_->CheckVersion();
        if (err != ESP_OK) {
            // Do not use stale credentials after an auth, certificate or response error.
            const bool transient_error = err == 408 || err == 429 || (err >= 500 && err <= 599) ||
                                         err == ESP_ERR_ESP_TLS_CANNOT_RESOLVE_HOSTNAME ||
                                         err == ESP_ERR_ESP_TLS_FAILED_CONNECT_TO_HOST ||
                                         err == ESP_ERR_ESP_TLS_CONNECTION_TIMEOUT ||
                                         err == ESP_ERR_ESP_TLS_TCP_CLOSED_FIN ||
                                         err == ESP_ERR_ESP_TLS_SERVER_HANDSHAKE_TIMEOUT;
            transient_errors_only = transient_errors_only && transient_error;
            retry_count++;
            if (retry_count >= MAX_RETRY) {
                allow_cached_protocol = transient_errors_only;
                ESP_LOGE(TAG, "Too many retries, exit version check (cached protocol %s)",
                         allow_cached_protocol ? "allowed" : "disabled");
                return;
            }

            char error_message[128];
            snprintf(error_message, sizeof(error_message), "code=%d, url=%s", err,
                     ota_->GetCheckVersionUrl().c_str());
            char buffer[256];
            snprintf(buffer, sizeof(buffer), Lang::Strings::CHECK_NEW_VERSION_FAILED, retry_delay,
                     error_message);
            Alert(Lang::Strings::ERROR, buffer, "cloud_off", Lang::Sounds::OGG_EXCLAMATION);

            ESP_LOGW(TAG, "Check new version failed, retry in %d seconds (%d/%d)", retry_delay,
                     retry_count, MAX_RETRY);
            for (int i = 0; i < retry_delay; i++) {
                vTaskDelay(pdMS_TO_TICKS(1000));
                if (GetDeviceState() == kDeviceStateIdle) {
                    break;
                }
            }
            retry_delay = std::min(retry_delay * 2, 10);
            continue;
        }
        retry_count = 0;
        retry_delay = 2;  // Reset retry delay

        if (ota_->HasNewVersion()) {
            if (UpgradeFirmware(ota_->GetFirmwareUrl(), ota_->GetFirmwareVersion())) {
                return;  // This line will never be reached after reboot
            }
            // If upgrade failed, continue to normal operation
        }

        // No new version, mark the current version as valid
        ota_->MarkCurrentVersionValid();
        if (!ota_->HasActivationCode() && !ota_->HasActivationChallenge()) {
            // Exit the loop if done checking new version
            break;
        }

        display->SetStatus(Lang::Strings::ACTIVATION);
        // Activation code is shown to the user and waiting for the user to input
        if (ota_->HasActivationCode()) {
            ShowActivationCode(ota_->GetActivationCode(), ota_->GetActivationMessage());
        }

        // This will block the loop until the activation is done or timeout
        for (int i = 0; i < 10; ++i) {
            ESP_LOGI(TAG, "Activating... %d/%d", i + 1, 10);
            esp_err_t err = ota_->Activate();
            if (err == ESP_OK) {
                break;
            } else if (err == ESP_ERR_TIMEOUT) {
                vTaskDelay(pdMS_TO_TICKS(3000));
            } else {
                vTaskDelay(pdMS_TO_TICKS(10000));
            }
            if (GetDeviceState() == kDeviceStateIdle) {
                break;
            }
        }
    }
}

void Application::InitializeProtocol(bool allow_cached_protocol) {
    auto& board = Board::GetInstance();
    auto display = board.GetDisplay();
    auto codec = board.GetAudioCodec();

    display->SetStatus(Lang::Strings::LOADING_PROTOCOL);
    WebsocketProtocol* websocket_protocol = nullptr;

    // 协议优先级：WebSocket(v1) > MQTT —— 对齐《大肥鱼 音频卡顿结案笔记》
    //   MQTT+UDP 通道服务器丢包率实测约 53%，且 UDP 无重传；
    //   WS 走 TCP，卡顿明显改善。OTA 同时下发两种配置时优先 WS。
    if (ota_->HasWebsocketConfig()) {
        auto websocket = std::make_unique<WebsocketProtocol>();
        websocket_protocol = websocket.get();
        protocol_ = std::move(websocket);
        ESP_LOGI(TAG, "Protocol: WebSocket (preferred)");
    } else if (ota_->HasMqttConfig()) {
        protocol_ = std::make_unique<MqttProtocol>();
        ESP_LOGI(TAG, "Protocol: MQTT");
    } else {
        Settings settings("websocket", false);
        const auto url = settings.GetString("url");
        const bool has_cached_websocket = (url.compare(0, 5, "ws://") == 0 && url.size() > 5) ||
                                          (url.compare(0, 6, "wss://") == 0 && url.size() > 6);
        if (allow_cached_protocol && !ota_->HasActivationCode() &&
            !ota_->HasActivationChallenge() && has_cached_websocket) {
            ESP_LOGW(TAG, "No OTA protocol config, using cached WebSocket configuration");
            auto websocket = std::make_unique<WebsocketProtocol>();
            websocket_protocol = websocket.get();
            protocol_ = std::move(websocket);
        } else {
            ESP_LOGW(TAG, "No protocol specified in the OTA config, using MQTT");
            protocol_ = std::make_unique<MqttProtocol>();
        }
    }

    protocol_->OnConnected([this]() { DismissAlert(); });

    protocol_->OnNetworkError([this](const std::string& message) {
        last_error_message_ = message;
        xEventGroupSetBits(event_group_, MAIN_EVENT_ERROR);
    });

    protocol_->OnIncomingAudio([this](std::unique_ptr<AudioStreamPacket> packet) {
        if (GetDeviceState() == kDeviceStateSpeaking) {
            if (!audio_service_.PushPacketToDecodeQueue(std::move(packet))) {
                static std::atomic<unsigned> rejected_packets{0};
                static std::atomic<TickType_t> last_warning_tick{0};
                const unsigned total = rejected_packets.fetch_add(1, std::memory_order_relaxed) + 1;
                const TickType_t now = xTaskGetTickCount();
                auto last = last_warning_tick.load(std::memory_order_relaxed);
                if ((last == 0 || now - last >= pdMS_TO_TICKS(1000)) &&
                    last_warning_tick.compare_exchange_strong(last, now,
                                                              std::memory_order_relaxed)) {
                    ESP_LOGW(TAG, "Decode queue rejected audio packets: total=%u", total);
                }
            }
        }
    });

    protocol_->OnAudioChannelOpened([this, codec, &board]() {
        board.SetPowerSaveLevel(PowerSaveLevel::PERFORMANCE);
        if (protocol_->server_sample_rate() != codec->output_sample_rate()) {
            ESP_LOGW(TAG,
                     "Server sample rate %d does not match device output sample rate %d, "
                     "resampling may cause distortion",
                     protocol_->server_sample_rate(), codec->output_sample_rate());
        }
    });

    auto on_audio_channel_closed = [this]() {
        Board::GetInstance().SetPowerSaveLevel(PowerSaveLevel::LOW_POWER);
        SetMusicPlayback(false);
        auto display = Board::GetInstance().GetDisplay();
        display->SetChatMessage("system", "");
        SetDeviceState(kDeviceStateIdle);
    };
    if (websocket_protocol != nullptr) {
        websocket_protocol->OnAudioChannelClosedWithToken(
            [this, on_audio_channel_closed](std::weak_ptr<void> channel_token) {
                Schedule([channel_token, on_audio_channel_closed]() {
                    // A new attempt or protocol teardown invalidates this close.
                    if (!channel_token.expired()) {
                        on_audio_channel_closed();
                    }
                });
            });
    } else {
        protocol_->OnAudioChannelClosed([this, on_audio_channel_closed]() {
            Schedule(std::function<void()>(on_audio_channel_closed));
        });
    }

    protocol_->OnIncomingJson([this, display](const cJSON* root) {
        // Parse JSON data
        auto type = cJSON_GetObjectItem(root, "type");
        if (!cJSON_IsString(type)) {
            ESP_LOGW(TAG, "Incoming JSON message has no type");
            return;
        }
        if (strcmp(type->valuestring, "tts") == 0) {
            auto state = cJSON_GetObjectItem(root, "state");
            if (!cJSON_IsString(state)) {
                return;
            }
            if (strcmp(state->valuestring, "start") == 0) {
                Schedule([this]() {
                    if (music_end_pending_) {
                        SetMusicPlayback(false);
                    }
                    aborted_ = false;
                    if (GetDeviceState() != kDeviceStateSpeaking) {
                        // Clear old playback before speaking starts accepting new packets.
                        audio_service_.ResetDecoder();
                        SetDeviceState(kDeviceStateSpeaking);
                    }
                });
            } else if (strcmp(state->valuestring, "stop") == 0) {
                Schedule([this]() {
                    if (music_playing_) {
                        music_end_pending_ = true;
                        if (audio_service_.IsPlaybackIdle()) {
                            SetMusicPlayback(false);
                        }
                    }
                    if (GetDeviceState() == kDeviceStateSpeaking) {
                        if (listening_mode_ == kListeningModeManualStop) {
                            SetDeviceState(kDeviceStateIdle);
                        } else {
                            SetDeviceState(kDeviceStateListening);
                        }
                    }
                });
            } else if (strcmp(state->valuestring, "sentence_start") == 0) {
                auto text = cJSON_GetObjectItem(root, "text");
                if (cJSON_IsString(text)) {
                    std::vector<TextGlyph> glyphs;
                    uint8_t bpp = 0;
                    if (!TextGlyphPayload::Parse(root, glyphs, bpp)) {
                        glyphs.clear();
                    }
                    ESP_LOGI(TAG, "<< %s", text->valuestring);
                    Schedule([this, display, message = std::string(text->valuestring),
                              glyphs = std::move(glyphs), bpp]() {
                        if (HandleMusicText(message)) {
                            return;
                        }
                        display->AddTextGlyphs(glyphs, bpp);
                        display->SetChatMessage("assistant", message.c_str());
                    });
                }
            }
        } else if (strcmp(type->valuestring, "stt") == 0) {
            auto text = cJSON_GetObjectItem(root, "text");
            if (cJSON_IsString(text)) {
                std::vector<TextGlyph> glyphs;
                uint8_t bpp = 0;
                if (!TextGlyphPayload::Parse(root, glyphs, bpp)) {
                    glyphs.clear();
                }
                ESP_LOGI(TAG, ">> %s", text->valuestring);
                Schedule([display, message = std::string(text->valuestring),
                          glyphs = std::move(glyphs), bpp]() {
                    display->AddTextGlyphs(glyphs, bpp);
                    display->SetChatMessage("user", message.c_str());
                });
            }
        } else if (strcmp(type->valuestring, "llm") == 0) {
            auto emotion = cJSON_GetObjectItem(root, "emotion");
            if (cJSON_IsString(emotion)) {
                Schedule([this, display, emotion_str = std::string(emotion->valuestring)]() {
                    display->SetEmotion(emotion_str.c_str());
                    // C3 小车移植：AI 表情 → 装饰电机动作（happy 小跑/sad 后撤/angry 后撤前冲）
                    //   ⚠️ 必须让位给语音/MCP 下发的动作：HandleMotorActionForEmotion
                    //      对 neutral/speaking 等是 motor.Stop()、对 angry 是覆盖式
                    //      PlaySequence，会和"前进 4 秒"抢电机，表现就是只动一下。
                    if (IsExternalMotorBusy()) {
                        ESP_LOGW(TAG, "跳过装饰电机动作 '%s'：语音/MCP 指令执行中",
                                 emotion_str.c_str());
                        return;
                    }
#ifdef CONFIG_BOARD_TYPE_S3_ROBOT_V2
                    OnRobotAutoEmotion(emotion_str.c_str());
#else
                    if (HandleMotorActionForEmotion) {
                        HandleMotorActionForEmotion(emotion_str.c_str());
                    }
#endif
                });
            }
        } else if (strcmp(type->valuestring, "mcp") == 0) {
            auto payload = cJSON_GetObjectItem(root, "payload");
            if (cJSON_IsObject(payload)) {
                McpServer::GetInstance().ParseMessage(payload);
            }
        } else if (strcmp(type->valuestring, "system") == 0) {
            auto command = cJSON_GetObjectItem(root, "command");
            if (cJSON_IsString(command)) {
                ESP_LOGI(TAG, "System command: %s", command->valuestring);
                if (strcmp(command->valuestring, "reboot") == 0) {
                    // Do a reboot if user requests a OTA update
                    Schedule([this]() { Reboot(); });
                } else {
                    ESP_LOGW(TAG, "Unknown system command: %s", command->valuestring);
                }
            }
        } else if (strcmp(type->valuestring, "alert") == 0) {
            auto status = cJSON_GetObjectItem(root, "status");
            auto message = cJSON_GetObjectItem(root, "message");
            auto emotion = cJSON_GetObjectItem(root, "emotion");
            if (cJSON_IsString(status) && cJSON_IsString(message) && cJSON_IsString(emotion)) {
                Alert(status->valuestring, message->valuestring, emotion->valuestring,
                      Lang::Sounds::OGG_VIBRATION);
            } else {
                ESP_LOGW(TAG, "Alert command requires status, message and emotion");
            }
#if CONFIG_RECEIVE_CUSTOM_MESSAGE
        } else if (strcmp(type->valuestring, "custom") == 0) {
            auto payload = cJSON_GetObjectItem(root, "payload");
            ESP_LOGI(TAG, "Received custom message: %s", cJSON_PrintUnformatted(root));
            if (cJSON_IsObject(payload)) {
                Schedule(
                    [this, display, payload_str = std::string(cJSON_PrintUnformatted(payload))]() {
                        display->SetChatMessage("system", payload_str.c_str());
                    });
            } else {
                ESP_LOGW(TAG, "Invalid custom message format: missing payload");
            }
#endif
        } else {
            ESP_LOGW(TAG, "Unknown message type: %s", type->valuestring);
        }
    });

    if (!protocol_->Start()) {
        ESP_LOGW(TAG, "Protocol start failed; server connection is not ready");
    }
}

void Application::ShowActivationCode(const std::string& code, const std::string& message) {
    struct digit_sound {
        char digit;
        const std::string_view& sound;
    };
    static const std::array<digit_sound, 10> digit_sounds{
        {digit_sound{'0', Lang::Sounds::OGG_0}, digit_sound{'1', Lang::Sounds::OGG_1},
         digit_sound{'2', Lang::Sounds::OGG_2}, digit_sound{'3', Lang::Sounds::OGG_3},
         digit_sound{'4', Lang::Sounds::OGG_4}, digit_sound{'5', Lang::Sounds::OGG_5},
         digit_sound{'6', Lang::Sounds::OGG_6}, digit_sound{'7', Lang::Sounds::OGG_7},
         digit_sound{'8', Lang::Sounds::OGG_8}, digit_sound{'9', Lang::Sounds::OGG_9}}};

    // This sentence uses 9KB of SRAM, so we need to wait for it to finish
    Board::GetInstance().GetDisplay()->SetActivationCode(code.c_str());
    Alert(Lang::Strings::ACTIVATION, message.c_str(), "link", Lang::Sounds::OGG_ACTIVATION);

    for (const auto& digit : code) {
        auto it = std::find_if(digit_sounds.begin(), digit_sounds.end(),
                               [digit](const digit_sound& ds) { return ds.digit == digit; });
        if (it != digit_sounds.end()) {
            audio_service_.PlaySound(it->sound);
        }
    }
}

void Application::Alert(const char* status, const char* message, const char* emotion,
                        const std::string_view& sound) {
    ESP_LOGW(TAG, "Alert [%s] %s: %s", emotion, status, message);
    auto display = Board::GetInstance().GetDisplay();
    display->SetStatus(status);
    display->SetEmotion(emotion);
    display->SetChatMessage("system", message);
    if (!sound.empty()) {
        audio_service_.PlaySound(sound);
    }
}

void Application::DismissAlert() {
    if (GetDeviceState() == kDeviceStateIdle) {
        auto display = Board::GetInstance().GetDisplay();
        display->SetStatus(Lang::Strings::STANDBY);
        display->SetEmotion("neutral");
        display->SetChatMessage("system", "");
    }
}

void Application::ToggleChatState() { xEventGroupSetBits(event_group_, MAIN_EVENT_TOGGLE_CHAT); }

void Application::StartListening() { xEventGroupSetBits(event_group_, MAIN_EVENT_START_LISTENING); }

void Application::StopListening() { xEventGroupSetBits(event_group_, MAIN_EVENT_STOP_LISTENING); }

void Application::HandleToggleChatEvent() {
    auto state = GetDeviceState();

    if (state == kDeviceStateActivating) {
        SetDeviceState(kDeviceStateIdle);
        return;
    } else if (state == kDeviceStateWifiConfiguring) {
        audio_service_.EnableAudioTesting(true);
        SetDeviceState(kDeviceStateAudioTesting);
        return;
    } else if (state == kDeviceStateAudioTesting) {
        audio_service_.EnableAudioTesting(false);
        SetDeviceState(kDeviceStateWifiConfiguring);
        return;
    }

#if defined(CONFIG_BOARD_TYPE_S3_ROBOT_V2) || defined(CONFIG_BOARD_TYPE_ZHENGCHEN_TOY)
    if (state == kDeviceStateIdle) {
        // Acknowledge locally before any network work or voice-processing reset.
        pending_audio_channel_open_ = false;
        SetDeviceState(kDeviceStateConnecting);
        auto display = Board::GetInstance().GetDisplay();
        display->SetAnimatedEmotionMode(true);
        display->SetSpeaking(false);
        display->SetEmotion("listening");
        play_popup_on_listening_ = false;
        audio_service_.PlaySound(Lang::Sounds::OGG_POPUP);
        ESP_LOGI(TAG, "Local wake feedback queued before connection");
        const auto mode = GetDefaultListeningMode();
        Schedule([this, mode]() { ContinueOpenAudioChannel(mode); });
        return;
    }
#endif

    if (!protocol_) {
        ESP_LOGE(TAG, "Protocol not initialized");
        return;
    }

    if (state == kDeviceStateIdle) {
        ListeningMode mode = GetDefaultListeningMode();
        if (!protocol_->IsAudioChannelOpened()) {
            SetDeviceState(kDeviceStateConnecting);
            // Schedule to let the state change be processed first (UI update)
            Schedule([this, mode]() { ContinueOpenAudioChannel(mode); });
            return;
        }
        SetListeningMode(mode);
    } else if (state == kDeviceStateSpeaking) {
        AbortSpeaking(kAbortReasonNone);
    } else if (state == kDeviceStateListening) {
        protocol_->CloseAudioChannel();
    }
}

void Application::ContinueOpenAudioChannel(ListeningMode mode) {
    // Check state again in case it was changed during scheduling
    if (GetDeviceState() != kDeviceStateConnecting) {
        pending_audio_channel_open_ = false;
        return;
    }

#if defined(CONFIG_BOARD_TYPE_S3_ROBOT_V2) || defined(CONFIG_BOARD_TYPE_ZHENGCHEN_TOY)
    if (!audio_service_.IsPlaybackIdle()) {
        pending_audio_channel_mode_ = mode;
        pending_audio_channel_open_ = true;
        return;
    }
#endif
    pending_audio_channel_open_ = false;
    if (!protocol_) {
        ESP_LOGE(TAG, "Protocol not initialized after local wake feedback");
        SetDeviceState(kDeviceStateIdle);
        return;
    }

    // Switch to performance mode before connecting to reduce latency
    auto& board = Board::GetInstance();
    board.SetPowerSaveLevel(PowerSaveLevel::PERFORMANCE);

    if (!protocol_->IsAudioChannelOpened()) {
        if (!protocol_->OpenAudioChannel()) {
            // Return to idle so the device is not stuck in the connecting
            // state (not every failure path reports a network error)
            SetDeviceState(kDeviceStateIdle);
            return;
        }
    }

    SetListeningMode(mode);
}

void Application::HandleStartListeningEvent() {
    auto state = GetDeviceState();

    if (state == kDeviceStateActivating) {
        SetDeviceState(kDeviceStateIdle);
        return;
    } else if (state == kDeviceStateWifiConfiguring) {
        audio_service_.EnableAudioTesting(true);
        SetDeviceState(kDeviceStateAudioTesting);
        return;
    }

    if (!protocol_) {
        ESP_LOGE(TAG, "Protocol not initialized");
        return;
    }

    if (state == kDeviceStateIdle) {
        if (!protocol_->IsAudioChannelOpened()) {
            SetDeviceState(kDeviceStateConnecting);
            // Schedule to let the state change be processed first (UI update)
            Schedule([this]() { ContinueOpenAudioChannel(kListeningModeManualStop); });
            return;
        }
        SetListeningMode(kListeningModeManualStop);
    } else if (state == kDeviceStateSpeaking) {
        AbortSpeaking(kAbortReasonNone);
        SetListeningMode(kListeningModeManualStop);
    }
}

void Application::HandleStopListeningEvent() {
    auto state = GetDeviceState();

    if (state == kDeviceStateAudioTesting) {
        audio_service_.EnableAudioTesting(false);
        SetDeviceState(kDeviceStateWifiConfiguring);
        return;
    } else if (state == kDeviceStateListening) {
        if (protocol_) {
            protocol_->SendStopListening();
        }
        SetDeviceState(kDeviceStateIdle);
    }
}

void Application::HandleWakeWordDetectedEvent() {
    if (idle_sound_active_) return;
    if (!protocol_) {
        return;
    }

    auto state = GetDeviceState();
    auto wake_word = audio_service_.GetLastWakeWord();
    ESP_LOGI(TAG, "Wake word detected: %s (state: %d)", wake_word.c_str(), (int)state);

    if (state == kDeviceStateIdle) {
        BeginWakeWordInvoke(wake_word);
    } else if (state == kDeviceStateSpeaking || state == kDeviceStateListening) {
        AbortSpeaking(kAbortReasonWakeWordDetected);
        // Clear send queue to avoid sending residues to server
        while (audio_service_.PopPacketFromSendQueue())
            ;

        if (state == kDeviceStateListening) {
            protocol_->SendStartListening(GetDefaultListeningMode());
            audio_service_.ResetDecoder();
            audio_service_.PlaySound(Lang::Sounds::OGG_POPUP);
            // Re-enable wake word detection as it was stopped by the detection itself
            audio_service_.EnableWakeWordDetection(true);
        } else {
            // Play popup sound and start listening again
            play_popup_on_listening_ = true;
            SetListeningMode(GetDefaultListeningMode());
        }
    } else if (state == kDeviceStateActivating) {
        // Restart the activation check if the wake word is detected during activation
        SetDeviceState(kDeviceStateIdle);
    }
}

void Application::BeginWakeWordInvoke(const std::string& wake_word) {
    // Must run in the main task with the device in idle state
    audio_service_.EncodeWakeWord();

    // Always pass through the connecting state, even if the audio channel is
    // already opened. ContinueWakeWordInvoke() rejects any other state, so
    // skipping this transition would silently drop the wake word invocation.
    if (!SetDeviceState(kDeviceStateConnecting)) {
        // Wake word detection was stopped by the detection itself; restore it
        // so the device does not become unresponsive to wake words.
        audio_service_.EnableWakeWordDetection(true);
        return;
    }

    if (!protocol_->IsAudioChannelOpened()) {
        // Schedule to let the state change be processed first (UI update),
        // then continue with OpenAudioChannel which may block for ~1 second
        Schedule([this, wake_word]() { ContinueWakeWordInvoke(wake_word); });
        return;
    }
    // Channel already opened, continue directly
    ContinueWakeWordInvoke(wake_word);
}

void Application::ContinueWakeWordInvoke(const std::string& wake_word) {
    // Check state again in case it was changed during scheduling
    if (GetDeviceState() != kDeviceStateConnecting) {
        return;
    }

    // Switch to performance mode before connecting to reduce latency
    auto& board = Board::GetInstance();
    board.SetPowerSaveLevel(PowerSaveLevel::PERFORMANCE);

    if (!protocol_->IsAudioChannelOpened()) {
        if (!protocol_->OpenAudioChannel()) {
            // Return to idle so the device is not stuck in the connecting
            // state (not every failure path reports a network error), and
            // wake word detection is re-enabled by the idle state handler.
            SetDeviceState(kDeviceStateIdle);
            return;
        }
    }

    ESP_LOGI(TAG, "Wake word detected: %s", wake_word.c_str());
#if CONFIG_SEND_WAKE_WORD_DATA
    // Encode and send the wake word data to the server
    while (auto packet = audio_service_.PopWakeWordPacket()) {
        protocol_->SendAudio(std::move(packet));
    }
    // Set the chat state to wake word detected
    protocol_->SendWakeWordDetected(wake_word);
    SetListeningMode(GetDefaultListeningMode());
#else
    // Set flag to play popup sound after state changes to listening
    // (PlaySound here would be cleared by ResetDecoder in EnableVoiceProcessing)
    play_popup_on_listening_ = true;
    SetListeningMode(GetDefaultListeningMode());
#endif
}

void Application::HandleStateChangedEvent() {
    DeviceState new_state = state_machine_.GetState();
    if (new_state != kDeviceStateIdle) idle_sound_active_ = false;
    clock_ticks_ = 0;
    // Any state change invalidates a pending deferred listening start;
    // the Listening case below re-arms it when needed.
    pending_listening_start_ = false;
    if (new_state != kDeviceStateConnecting) {
        pending_audio_channel_open_ = false;
    }

    auto& board = Board::GetInstance();
    auto display = board.GetDisplay();
    auto led = board.GetLed();
    led->OnStateChanged();
    if (new_state != kDeviceStateSpeaking && new_state != kDeviceStateListening &&
        !(new_state == kDeviceStateIdle && music_end_pending_)) {
        SetMusicPlayback(false);
    }

    switch (new_state) {
        case kDeviceStateUnknown:
        case kDeviceStateIdle:
            display->SetStatus(Lang::Strings::STANDBY);
            display->ClearChatMessages();    // Clear messages first
            display->SetEmotion("neutral");  // Then set emotion (wechat mode checks child count)
            audio_service_.EnableVoiceProcessing(false);
            audio_service_.EnableWakeWordDetection(!perf_active_.load() && !idle_sound_active_);
            break;
        case kDeviceStateConnecting:
            display->SetStatus(Lang::Strings::CONNECTING);
#ifdef CONFIG_BOARD_TYPE_S3_ROBOT_V2
            display->SetAnimatedEmotionMode(true);
            display->SetSpeaking(false);
            display->SetEmotion("listening");
#else
            display->SetEmotion("neutral");
#endif
            display->SetChatMessage("system", "");
            break;
        case kDeviceStateListening:
            display->SetStatus(Lang::Strings::LISTENING);
            display->SetEmotion("neutral");

            // Make sure the audio processor is running
            if (play_popup_on_listening_ || !audio_service_.IsAudioProcessorRunning()) {
                // For auto mode, wait for the playback queue to drain before enabling
                // voice processing. This prevents audio truncation when STOP arrives
                // late due to network jitter. Instead of blocking the main loop here,
                // defer the start until MAIN_EVENT_PLAYBACK_DRAINED arrives.
                if (listening_mode_ == kListeningModeAutoStop && !audio_service_.IsPlaybackIdle()) {
                    pending_listening_start_ = true;
                } else {
                    StartListeningAudio();
                }
            } else {
                ConfigureWakeWordForListening();
            }
            break;
        case kDeviceStateSpeaking:
            display->SetStatus(Lang::Strings::SPEAKING);

            if (listening_mode_ != kListeningModeRealtime) {
                audio_service_.EnableVoiceProcessing(false);
                // Only AFE wake word can be detected in speaking mode
                audio_service_.EnableWakeWordDetection(audio_service_.IsAfeWakeWord());
            }
            break;
        case kDeviceStateWifiConfiguring:
            audio_service_.EnableVoiceProcessing(false);
            audio_service_.EnableWakeWordDetection(false);
            break;
        default:
            // Do nothing
            break;
    }
}

void Application::StartListeningAudio() {
    // Runs in the main loop, either directly from HandleStateChangedEvent or
    // deferred via MAIN_EVENT_PLAYBACK_DRAINED once the playback queue drains.
    if (GetDeviceState() != kDeviceStateListening) {
        return;
    }

    // Send the start listening command
    protocol_->SendStartListening(listening_mode_);
    audio_service_.EnableVoiceProcessing(true);

    ConfigureWakeWordForListening();

    // Play popup sound after ResetDecoder (in EnableVoiceProcessing) has been called
    if (play_popup_on_listening_) {
        play_popup_on_listening_ = false;
        audio_service_.PlaySound(Lang::Sounds::OGG_POPUP);
    }
}

void Application::ConfigureWakeWordForListening() {
#ifdef CONFIG_WAKE_WORD_DETECTION_IN_LISTENING
    // Enable wake word detection in listening mode (configured via Kconfig)
    audio_service_.EnableWakeWordDetection(audio_service_.IsAfeWakeWord());
#else
    // Disable wake word detection in listening mode
    audio_service_.EnableWakeWordDetection(false);
#endif
}

void Application::Schedule(std::function<void()>&& callback) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        main_tasks_.push_back(std::move(callback));
    }
    xEventGroupSetBits(event_group_, MAIN_EVENT_SCHEDULE);
}

void Application::AbortSpeaking(AbortReason reason) {
    SetMusicPlayback(false);
#ifdef CONFIG_BOARD_TYPE_S3_ROBOT_V2
    OnRobotSpeechAbort();
#endif
    ESP_LOGI(TAG, "Abort speaking");
    aborted_ = true;
    if (protocol_) {
        protocol_->SendAbortSpeaking(reason);
    }
}

void Application::SetMusicPlayback(bool playing) {
    if (music_playing_ == playing) {
        return;
    }
    music_name_pending_ = false;
    music_end_pending_ = false;
    music_playing_ = playing;
    Board::GetInstance().GetDisplay()->SetMusicMode(playing);
#ifdef CONFIG_BOARD_TYPE_S3_ROBOT_V2
    OnRobotSpeechState(!playing && GetDeviceState() == kDeviceStateSpeaking && !aborted_);
#endif
}

bool Application::HandleMusicText(const std::string& text) {
#ifdef CONFIG_BOARD_TYPE_S3_ROBOT_V2
    const auto first = text.find_first_not_of(" \t\r\n");
    const bool command = first != std::string::npos && text[first] == '%';
    if (command) {
        // The existing music service sends % play_music, then title, then lyrics.
        if (!aborted_ && text.find("play_music", first) != std::string::npos) {
            SetMusicPlayback(false);
            SetMusicPlayback(true);
            music_name_pending_ = true;
        }
        return true;
    }
    if (!music_playing_ || aborted_ || music_end_pending_) {
        return false;
    }
    if (first == std::string::npos) {
        return true;
    }
    auto display = Board::GetInstance().GetDisplay();
    if (music_name_pending_) {
        display->SetSongName(text.c_str());
        music_name_pending_ = false;
    } else {
        display->SetMusicLyrics(text.c_str());
    }
    return true;
#else
    return false;
#endif
}

void Application::UpdateMusicInfo(const std::string& title, bool playing,
                                  const std::string& lyric) {
    Schedule([this, title, playing, lyric]() {
        SetMusicPlayback(playing);
        if (!playing) {
            return;
        }
        auto display = Board::GetInstance().GetDisplay();
        if (!title.empty()) {
            display->SetSongName(title.c_str());
            music_name_pending_ = false;
        }
        if (!lyric.empty()) {
            display->SetMusicLyrics(lyric.c_str());
        }
    });
}

// ── 外部动作忙窗口（C3 小车同款机制，S3 移植时漏掉了）────────────────────
//   多给 150ms 余量：duration 到点后电机还要 ramp 下来，
//   立刻解除会被下一条装饰性 emotion 动作插队。
void Application::MarkExternalMotorBusy(uint32_t duration_ms) {
    uint32_t until = xTaskGetTickCount() + pdMS_TO_TICKS(duration_ms + 150);
    external_motor_busy_until_.store(until);
    ESP_LOGI(TAG, "外部电机动作占用 %ums（期间装饰性动作跳过）", (unsigned)duration_ms);
}

bool Application::IsExternalMotorBusy() const {
    // 用有符号差值比较，避免 tick 计数回绕导致的误判
    return (int32_t)(external_motor_busy_until_.load() - xTaskGetTickCount()) > 0;
}

// 板级 MCP 工具 / web_server 用的 C 接口（不 include application.h）
extern "C" void MarkMotorBusyForApp(uint32_t duration_ms) {
    Application::GetInstance().MarkExternalMotorBusy(duration_ms);
}

// ── 图传/遥控性能模式（2026-11-09）────────────────────────────────────
//   用户反馈："图传模式下还在保持可唤醒状态，应该关闭所有占用、优先图传流畅。"
//   两路来源：网页控制模式(control_enter/exit) + MJPEG 流客户端上下线。
void Application::NotifyControlMode(bool on) {
    perf_control_.store(on);
    UpdatePerformanceMode();
}

void Application::NotifyVideoStream(bool on) {
    perf_stream_.store(on);
    UpdatePerformanceMode();
}

void Application::UpdatePerformanceMode() {
    const bool want = perf_control_.load() || perf_stream_.load();
    if (want == perf_active_.load()) return;
    perf_active_.store(want);
#ifdef CONFIG_BOARD_TYPE_S3_ROBOT_V2
    OnRobotPerformanceMode(want);
#endif

    if (want) {
        ESP_LOGW(TAG, "进入图传/遥控模式：关唤醒词 + 关语音处理，CPU/I2S 全让给图传");
        // 音频引擎的两路开关注释见 AudioService：idle 只需要唤醒词，
        //   voice processing 与唤醒词同时开会抢麦克风、共用重采样器。
        audio_service_.EnableVoiceProcessing(false);
        audio_service_.EnableWakeWordDetection(false);
        // 关通道/回 idle 必须在主循环做（protocol_ 不是线程安全的），
        //   httpd 任务里只能 Schedule 排队。
        Schedule([this]() {
            if (GetDeviceState() != kDeviceStateIdle) {
                AbortSpeaking(kAbortReasonNone);
                if (protocol_ != nullptr && protocol_->IsAudioChannelOpened()) {
                    protocol_->CloseAudioChannel();
                }
                SetDeviceState(kDeviceStateIdle);
            }
            // 屏幕切表情（2026-11-10 用户要求：进图传/控制页显示表情，退出回时钟）
            //   ⚠️ 必须放在 SetDeviceState(idle) **之后**：idle 的状态监听器会把
            //      animated_mode_ 置回 false（→ 时钟），写在前面会被它盖掉。
            //   ⚠️ CarOledDisplay 的 ShowClock() 是空实现，唯一开关就是这个函数。
            auto display = Board::GetInstance().GetDisplay();
            if (display != nullptr) {
                display->SetAnimatedEmotionMode(true);
            }
        });
    } else {
        ESP_LOGW(TAG, "退出图传/遥控模式：恢复唤醒词");
        // 退出 → 回待机时钟（同样走主循环，避免和状态机抢）
        Schedule([this]() {
            if (GetDeviceState() != kDeviceStateIdle || perf_active_.load()) return;
            if (!idle_sound_active_) audio_service_.EnableWakeWordDetection(true);
            auto display = Board::GetInstance().GetDisplay();
            if (display != nullptr) {
                display->SetAnimatedEmotionMode(false);
            }
        });
    }
}

// web_server.cc 里的同名前向声明是 weak，这里提供强符号实现
extern "C" void OnControlModeChange(bool enable) {
    Application::GetInstance().NotifyControlMode(enable);
}

// cam_stream.cc 调用：MJPEG 流客户端 0→1 / 1→0
extern "C" void OnVideoStreamActive(bool active) {
    Application::GetInstance().NotifyVideoStream(active);
}

// 图传页音频
void Application::SetAudioMonitorSink(std::function<void(std::vector<int16_t>&&)> sink) {
    audio_service_.SetAudioMonitorSink(std::move(sink));
}

void Application::EnableAudioMonitor(bool enable) {
    audio_service_.EnableAudioMonitor(enable);
}

void Application::SetListeningMode(ListeningMode mode) {
    listening_mode_ = mode;
    SetDeviceState(kDeviceStateListening);
}

ListeningMode Application::GetDefaultListeningMode() const {
    return aec_mode_ == kAecOff ? kListeningModeAutoStop : kListeningModeRealtime;
}

void Application::Reboot() {
    SetMusicPlayback(false);
    ESP_LOGI(TAG, "Rebooting...");
    // Disconnect the audio channel
    if (protocol_ && protocol_->IsAudioChannelOpened()) {
        protocol_->CloseAudioChannel();
    }
    protocol_.reset();
    audio_service_.Stop();

    vTaskDelay(pdMS_TO_TICKS(1000));
    esp_restart();
}

bool Application::UpgradeFirmware(const std::string& url, const std::string& version) {
    auto& board = Board::GetInstance();
    auto display = board.GetDisplay();

    std::string upgrade_url = url;
    std::string version_info = version.empty() ? "(Manual upgrade)" : version;

    // Close audio channel if it's open
    if (protocol_ && protocol_->IsAudioChannelOpened()) {
        ESP_LOGI(TAG, "Closing audio channel before firmware upgrade");
        protocol_->CloseAudioChannel();
    }
    ESP_LOGI(TAG, "Starting firmware upgrade from URL: %s", upgrade_url.c_str());

    Alert(Lang::Strings::OTA_UPGRADE, Lang::Strings::UPGRADING, "download",
          Lang::Sounds::OGG_UPGRADE);
    vTaskDelay(pdMS_TO_TICKS(3000));

    SetDeviceState(kDeviceStateUpgrading);

    std::string message = std::string(Lang::Strings::NEW_VERSION) + version_info;
    display->SetChatMessage("system", message.c_str());

    board.SetPowerSaveLevel(PowerSaveLevel::PERFORMANCE);
    audio_service_.Stop();
    vTaskDelay(pdMS_TO_TICKS(1000));

    bool upgrade_success = Ota::Upgrade(upgrade_url, [this, display](int progress, size_t speed) {
        char buffer[32];
        snprintf(buffer, sizeof(buffer), "%d%% %uKB/s", progress, speed / 1024);
        Schedule([display, message = std::string(buffer)]() {
            display->SetChatMessage("system", message.c_str());
        });
    });

    if (!upgrade_success) {
        // Upgrade failed, restart audio service and continue running
        ESP_LOGE(TAG,
                 "Firmware upgrade failed, restarting audio service and continuing operation...");
        audio_service_.Start();                              // Restart audio service
        board.SetPowerSaveLevel(PowerSaveLevel::LOW_POWER);  // Restore power save level
        Alert(Lang::Strings::ERROR, Lang::Strings::UPGRADE_FAILED, "cancel",
              Lang::Sounds::OGG_EXCLAMATION);
        vTaskDelay(pdMS_TO_TICKS(3000));
        return false;
    } else {
        // Upgrade success, reboot immediately
        ESP_LOGI(TAG, "Firmware upgrade successful, rebooting...");
        display->SetChatMessage("system", "Upgrade successful, rebooting...");
        vTaskDelay(pdMS_TO_TICKS(1000));  // Brief pause to show message
        Reboot();
        return true;
    }
}

void Application::WakeWordInvoke(const std::string& wake_word) {
    if (!protocol_) {
        return;
    }

    auto state = GetDeviceState();

    if (state == kDeviceStateIdle) {
        // May be called from outside the main task (e.g. board button
        // callbacks), so schedule the invocation instead of running it here
        Schedule([this, wake_word]() {
            if (GetDeviceState() == kDeviceStateIdle) {
                BeginWakeWordInvoke(wake_word);
            }
        });
    } else if (state == kDeviceStateSpeaking) {
        Schedule([this]() { AbortSpeaking(kAbortReasonNone); });
    } else if (state == kDeviceStateListening) {
        Schedule([this]() {
            if (protocol_) {
                protocol_->CloseAudioChannel();
            }
        });
    }
}

bool Application::CanEnterSleepMode() {
    if (GetDeviceState() != kDeviceStateIdle) {
        return false;
    }

    if (protocol_ && protocol_->IsAudioChannelOpened()) {
        return false;
    }

    if (!audio_service_.IsIdle()) {
        return false;
    }

    // Now it is safe to enter sleep mode
    return true;
}

void Application::RegisterMcpBroadcastCallback(std::function<void(const std::string&)> callback) {
    mcp_broadcast_callback_ = std::move(callback);
}

void Application::SendMcpMessage(const std::string& payload) {
    // Always schedule to run in main task for thread safety
    Schedule([this, payload]() {
        if (protocol_) {
            protocol_->SendMcpMessage(payload);
        }
        if (mcp_broadcast_callback_) {
            mcp_broadcast_callback_(payload);
        }
    });
}

void Application::SetAecMode(AecMode mode) {
    aec_mode_ = mode;
    Schedule([this]() {
        auto& board = Board::GetInstance();
        auto display = board.GetDisplay();
        switch (aec_mode_) {
            case kAecOff:
                audio_service_.EnableDeviceAec(false);
                display->ShowNotification(Lang::Strings::RTC_MODE_OFF);
                break;
            case kAecOnServerSide:
                audio_service_.EnableDeviceAec(false);
                display->ShowNotification(Lang::Strings::RTC_MODE_ON);
                break;
            case kAecOnDeviceSide:
                audio_service_.EnableDeviceAec(true);
                display->ShowNotification(Lang::Strings::RTC_MODE_ON);
                break;
        }

        // If the AEC mode is changed, close the audio channel
        if (protocol_ && protocol_->IsAudioChannelOpened()) {
            protocol_->CloseAudioChannel();
        }
    });
}

void Application::PlaySound(const std::string_view& sound) { audio_service_.PlaySound(sound); }

void Application::PlayIdleSound(const std::string_view& sound) {
    if (GetDeviceState() != kDeviceStateIdle || music_playing_ || perf_active_.load() ||
        idle_sound_active_ || !audio_service_.IsPlaybackIdle()) {
        return;
    }
    idle_sound_active_ = true;
    idle_sound_drained_ms_ = -1;
    audio_service_.EnableWakeWordDetection(false);
    xEventGroupClearBits(event_group_, MAIN_EVENT_WAKE_WORD_DETECTED);
    audio_service_.PlaySound(sound);
}

void Application::ResetProtocol() {
    Schedule([this]() {
        SetMusicPlayback(false);
        // Close audio channel if opened
        if (protocol_ && protocol_->IsAudioChannelOpened()) {
            protocol_->CloseAudioChannel();
        }
        // Reset protocol
        protocol_.reset();
    });
}
