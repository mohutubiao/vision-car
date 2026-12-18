#ifndef _APPLICATION_H_
#define _APPLICATION_H_

#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>
#include <freertos/task.h>
#include <esp_timer.h>

#include <string>
#include <string_view>
#include <mutex>
#include <deque>
#include <memory>
#include <functional>
#include <atomic>

#include "protocol.h"
#include "ota.h"
#include "audio_service.h"
#include "device_state.h"
#include "device_state_machine.h"

class WebServer;  // 前置声明：web_server_ 成员

// Main event bits
#define MAIN_EVENT_SCHEDULE             (1 << 0)
#define MAIN_EVENT_SEND_AUDIO           (1 << 1)
#define MAIN_EVENT_WAKE_WORD_DETECTED   (1 << 2)
#define MAIN_EVENT_VAD_CHANGE           (1 << 3)
#define MAIN_EVENT_ERROR                (1 << 4)
#define MAIN_EVENT_ACTIVATION_DONE      (1 << 5)
#define MAIN_EVENT_CLOCK_TICK           (1 << 6)
#define MAIN_EVENT_NETWORK_CONNECTED    (1 << 7)
#define MAIN_EVENT_NETWORK_DISCONNECTED (1 << 8)
#define MAIN_EVENT_TOGGLE_CHAT          (1 << 9)
#define MAIN_EVENT_START_LISTENING      (1 << 10)
#define MAIN_EVENT_STOP_LISTENING       (1 << 11)
#define MAIN_EVENT_STATE_CHANGED        (1 << 12)
#define MAIN_EVENT_PLAYBACK_DRAINED     (1 << 13)
#define MAIN_EVENT_WY_DONE              (1 << 15)
#define MAIN_EVENT_PERFORMANCE_CHANGED  (1 << 14)


enum AecMode {
    kAecOff,
    kAecOnDeviceSide,
    kAecOnServerSide,
};

class Application {
public:
    static Application& GetInstance() {
        static Application instance;
        return instance;
    }
    // Delete copy constructor and assignment operator
    Application(const Application&) = delete;
    Application& operator=(const Application&) = delete;

    /**
     * Initialize the application
     * This sets up display, audio, network callbacks, etc.
     * Network connection starts asynchronously.
     */
    void Initialize();

    /**
     * Run the main event loop
     * This function runs in the main task and never returns.
     * It handles all events including network, state changes, and user interactions.
     */
    void Run();

    DeviceState GetDeviceState() const { return state_machine_.GetState(); }
    bool IsVoiceDetected() const { return audio_service_.IsVoiceDetected(); }
    
    /**
     * Request state transition
     * Returns true if transition was successful
     */
    bool SetDeviceState(DeviceState state);

    /**
     * Schedule a callback to be executed in the main task
     */
    void Schedule(std::function<void()>&& callback);

    /**
     * Alert with status, message, emotion and optional sound
     */
    void Alert(const char* status, const char* message, const char* emotion = "", const std::string_view& sound = "");
    void DismissAlert();

    void AbortSpeaking(AbortReason reason);
    void UpdateMusicInfo(const std::string& title, bool playing, const std::string& lyric);
    // Thread-safe FIFO updates. Nonempty sound borrows immutable embedded flash;
    // its storage must remain valid for the audio service lifetime. Empty stops.
    void SetExplorationMusic(std::string_view sound);

    // ── 外部（语音 MCP / 网页）电机动作忙窗口 ──────────────────────────
    //   Why：服务端每条 llm 消息都会带 emotion，收到后本类会调
    //        HandleMotorActionForEmotion()——它内部对 "neutral/speaking/..." 是
    //        motor.Stop()、对 happy 是前冲 200ms、对 angry 是覆盖式 PlaySequence。
    //        于是"前进 4 秒"常被执行到 0.3 秒就被 emotion 掐死，用户感知就是
    //        "只动一下 / 转圈只转一点点 / 时间完全不对"。
    //   How：MCP 工具下发动作时先 MarkExternalMotorBusy(时长)，窗口内丢弃装饰动作。
    void MarkExternalMotorBusy(uint32_t duration_ms);
    bool IsExternalMotorBusy() const;

    // ── 图传/遥控性能模式 ─────────────────────────────────────────────
    //   进入：强制回 idle、关唤醒词、关语音处理，把 CPU / I2S / I2C 全让给图传；
    //   退出：恢复唤醒词。两路来源（网页控制模式 / MJPEG 流客户端）任一为真即进入，
    //   避免"关画面但没退出控制模式"就提前恢复，或反过来。
    void NotifyControlMode(bool on);
    void NotifyVideoStream(bool on);
    bool IsPerformanceMode() const { return perf_active_.load(); }

    // Thread-safe request; application changes run on the main task.
    void SetGreenFollowActive(bool active);
    // Main-task-only synchronous preparation, to be called before starting the runner.
    bool BeginGreenFollow();
    bool GreenFollowReady() const { return green_follow_ready_.load(); }

    // 图传页音频（车→手机监听 / 手机→车对讲）
    void SetAudioMonitorSink(std::function<void(std::vector<int16_t>&&)> sink);
    void EnableAudioMonitor(bool enable);

    /**
     * Toggle chat state (event-based, thread-safe)
     * Sends MAIN_EVENT_TOGGLE_CHAT to be handled in Run()
     */
    void ToggleChatState();
#ifdef CONFIG_BOARD_TYPE_S3_ROBOT_V2
    // Main task only. Preserve the press intent across a blocking channel open.
    void HandleConversationKey(DeviceState pressed_state);
    bool StartWyMusic(const std::string& query);
    bool StopWyMusic();
#endif

    /**
     * Start listening (event-based, thread-safe)
     * Sends MAIN_EVENT_START_LISTENING to be handled in Run()
     */
    void StartListening();

    /**
     * Stop listening (event-based, thread-safe)
     * Sends MAIN_EVENT_STOP_LISTENING to be handled in Run()
     */
    void StopListening();

    void Reboot();
    void WakeWordInvoke(const std::string& wake_word);
    bool UpgradeFirmware(const std::string& url, const std::string& version = "");
    bool CanEnterSleepMode();
    // Main task only: includes local playback and robot/video activity.
    bool CanEnterIdlePowerSave();
    void SendMcpMessage(const std::string& payload);
    void RegisterMcpBroadcastCallback(std::function<void(const std::string&)> callback);
    void SetAecMode(AecMode mode);
    AecMode GetAecMode() const { return aec_mode_; }
    void PlaySound(const std::string_view& sound);
    // Main-task-only local feedback; never interrupts speech or music.
    void PlayIdleSound(const std::string_view& sound);
    AudioService& GetAudioService() { return audio_service_; }
    
    /**
     * Reset protocol resources (thread-safe)
     * Can be called from any task to release resources allocated after network connected
     * This includes closing audio channel, resetting protocol and ota objects
     */
    void ResetProtocol();

private:
    Application();
    ~Application();

    std::mutex mutex_;
    std::deque<std::function<void()>> main_tasks_;
    std::unique_ptr<Protocol> protocol_;
    EventGroupHandle_t event_group_ = nullptr;
    esp_timer_handle_t clock_timer_handle_ = nullptr;
    DeviceStateMachine state_machine_;
    ListeningMode listening_mode_ = kListeningModeAutoStop;
    AecMode aec_mode_ = kAecOff;
    std::string last_error_message_;
    AudioService audio_service_;
    std::unique_ptr<Ota> ota_;
    std::unique_ptr<WebServer> web_server_;   // 网页控制 + 图传遥控（实现见 web_server/）

    std::function<void(const std::string&)> mcp_broadcast_callback_;

    bool has_server_time_ = false;
    bool aborted_ = false;
    bool music_playing_ = false;
    bool music_name_pending_ = false;
    bool music_end_pending_ = false;
    bool assets_version_checked_ = false;
    bool play_popup_on_listening_ =
        false;  // Flag to play popup sound after state changes to listening
    bool pending_listening_start_ =
        false;  // Waiting for playback to drain before starting listening (auto mode)
    bool pending_audio_channel_open_ =
        false;  // Local button feedback must finish before connecting
    ListeningMode pending_audio_channel_mode_ = kListeningModeAutoStop;
    bool idle_sound_active_ = false;
    int64_t idle_sound_drained_ms_ = -1;
    int clock_ticks_ = 0;
    TaskHandle_t activation_task_handle_ = nullptr;
    // 外部电机动作忙窗口的截止 tick（0 = 空闲）。被 httpd / main task 并发读写
    std::atomic<uint32_t> external_motor_busy_until_{0};

    // 图传/遥控性能模式：两路来源 + 已生效状态
    void UpdatePerformanceMode();
    std::atomic<bool> perf_control_{false};
    std::atomic<bool> perf_stream_{false};
    std::atomic<bool> perf_active_{false};

    std::atomic<bool> green_follow_desired_{false};
    std::atomic<bool> green_follow_active_{false};
    std::atomic<bool> green_follow_ready_{false};
    std::atomic<uint32_t> green_follow_generation_{0};
    bool BeginGreenFollowOnMainTask(uint32_t generation);
    void EndGreenFollowOnMainTask();

    std::atomic<bool> exploration_music_active_{false};
    // Suspends late server events until an explicit new voice session starts.
    std::atomic<bool> voice_session_suspended_{false};
    std::atomic<uint32_t> audio_session_generation_{0};
    std::atomic<bool> wy_busy_{false};
#ifdef CONFIG_BOARD_TYPE_S3_ROBOT_V2
    std::atomic<bool> wy_active_{false};
    std::string wy_query_;
    std::function<void()> wy_after_stop_;
    void RunWyMusic();
    void FinishWyMusic();
#endif
    bool IsVoiceInputBlocked() const {
        return wy_busy_.load() || exploration_music_active_.load() || perf_active_.load() ||
               green_follow_desired_.load() || green_follow_active_.load();
    }
    void ScheduleExplorationAudioClose(uint32_t generation);
    void ApplyExplorationMusic(std::string_view sound);
    std::atomic<uint32_t> exploration_wake_generation_{0};


    // Event handlers
    void HandleStateChangedEvent();
    void HandleToggleChatEvent();
    void HandleStartListeningEvent();
    void HandleStopListeningEvent();
    void HandleNetworkConnectedEvent();
    void HandleNetworkDisconnectedEvent();
    void HandleActivationDoneEvent();
    void HandleWakeWordDetectedEvent();
    void ContinueOpenAudioChannel(ListeningMode mode);
    void BeginWakeWordInvoke(const std::string& wake_word);
    void ContinueWakeWordInvoke(const std::string& wake_word);
    void StartListeningAudio();
    void ConfigureWakeWordForListening();

    // Activation task (runs in background)
    void ActivationTask();

    // Helper methods
    void CheckAssetsVersion();
    void CheckNewVersion(bool& allow_cached_protocol);
    void InitializeProtocol(bool allow_cached_protocol);
    void ShowActivationCode(const std::string& code, const std::string& message);
    void SetListeningMode(ListeningMode mode);
    ListeningMode GetDefaultListeningMode() const;
    void SetMusicPlayback(bool playing);
    bool HandleMusicText(const std::string& text);
    
    // State change handler called by state machine
    void OnStateChanged(DeviceState old_state, DeviceState new_state);
};


class TaskPriorityReset {
public:
    TaskPriorityReset(BaseType_t priority) {
        original_priority_ = uxTaskPriorityGet(NULL);
        vTaskPrioritySet(NULL, priority);
    }
    ~TaskPriorityReset() {
        vTaskPrioritySet(NULL, original_priority_);
    }

private:
    BaseType_t original_priority_;
};

#endif // _APPLICATION_H_
