#ifndef WEB_SERVER_H
#define WEB_SERVER_H

#include <esp_http_server.h>
#include <atomic>
#include <string>
#include <functional>
#include <vector>
#include <mutex>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

class WebServer {
public:
    WebServer();
    ~WebServer();

    // httpd 自身始终运行（这样页面随时可访问、显示时间和状态文字）
    bool Start(int port = 80);
    void Stop();

    // ───────────────────────────────────────────────────────────────
    // 5 分钟控制窗口
    //   - 由 Application::HandleStateChangedEvent 在 state→listening
    //     （即"唤醒词触发"）时调用 StartSession()，开 5 分钟窗口
    //   - 窗口内 WebSocket 推状态、/api/control /api/motor/action 可用
    //   - 窗口外这些 API 返回 503、页面 UI 灰显
    //   - 5 分钟到点后由 session_timer_task 自动 EndSession()
    //   - 重复 StartSession() 会续期到新的 5 分钟
    // ───────────────────────────────────────────────────────────────
    void StartSession();
    void EndSession();
    bool IsSessionActive() const;
    int64_t GetSessionEndMs() const;  // esp_timer 毫秒；0 表示未激活

    // ───────────────────────────────────────────────────────────────
    // 控制模式（按用户要求：进入控制页面后彻底禁用对话）
    //   - 绕过 IsSessionActive() 检查，让 act/joy/stop 消息全部直达电机
    //   - 5 分钟无活动自动退出（由 control_mode_timer_task 触发 EndControlMode）
    //   - EndSession() 也会顺手 EndControlMode
    //   - 通过 {t:"control_enter"} / {t:"control_exit"} WS 消息切换
    // ───────────────────────────────────────────────────────────────
    void StartControlMode();
    void EndControlMode();
    bool IsControlMode() const { return control_mode_; }
    int64_t GetControlModeEndMs() const { return control_mode_end_ms_; }
    // 控制模式期间每次收到有效消息调用 → 续期 idle 倒计时
    void TouchControlMode();

    // 遥控时自动表情：前进 excited / 后退 confused / 左转 loving / 右转 surprised
    //   状态没变不刷屏（防摇杆边界抖动），停车保持当前表情
    void AutoEmotionForDrive(int steer, int throttle);

    // 推送 state JSON 给所有 WebSocket 客户端
    //   json_str 必须以 '\0' 结尾；此函数内部异步发送、不阻塞调用者
    void BroadcastStateJson(const char* json_str);

    // 缓存最近一次 state JSON，用于页面首次加载时（避免白屏）
    const char* GetLastStateJson() const;

    // 注册电机控制回调函数 - 使用 std::function 支持 lambda
    void SetMotorControlCallback(std::function<void(int direction, int speed)> callback);
    // 由外部调用以触发电机控制（封装私有回调）
    void InvokeMotorControl(int direction, int speed);

    // 差速转向回调（C3 等双电机板专用；与 SetMotorControlCallback 共存）
    //   steer:    -100..+100（左/右；+100 = 原地右转，-100 = 原地左转）
    //   throttle: -100..+100（前/后；+100 = 前进满速，-100 = 后退满速）
    void SetSteerCallback(std::function<void(int steer, int throttle)> callback);
    // 由 web handler 调用以触发差速控制
    void InvokeSteer(int steer, int throttle);

    // ───────────────────────────────────────────────────────────────
    // 舵机回调（二驴子双摇杆：右摇杆同时控制转头 + 抬头）
    //   pan:  -100..+100（左 / 右，摇杆 X 轴）
    //   tilt: -100..+100（下 / 上，摇杆 Y 轴）
    //   角度映射与行程限制放在板级回调里做（因为中位和限位是机械参数）
    // ───────────────────────────────────────────────────────────────
    void SetServoCallback(std::function<void(int pan, int tilt)> callback);
    void InvokeServo(int pan, int tilt);

    // 切换对话（与板载 BOOT 键同语义）：
    //   空闲/待机 → 唤醒进入聆听；说话中 → 打断（AbortSpeaking）；
    //   聆听中 → 关闭聆听回 idle。由 web handler 调用，封装弱符号。
    void InvokeToggleChat();

    // 注册表情设置回调函数
    void SetEmotionCallback(std::function<void(const char* emotion)> callback);
    // 设置表情（封装私有回调）
    void SetEmotion(const char* emotion);

    // 电机动作配置回调
    struct MotorActionConfig {
        int forward_duration_ms = 5000;
        int backward_duration_ms = 5000;
        int left_turn_duration_ms = 600;
        int right_turn_duration_ms = 600;
        int spin_duration_ms = 2500;
        int wiggle_duration_ms = 600;
        int dance_duration_ms = 1500;
        int quick_forward_duration_ms = 5000;
        int quick_backward_duration_ms = 5000;
        int default_speed_percent = 100;
        bool swap_lr = false;       // 左右电机对调
        bool invert_left = false;   // 左电机反向
        bool invert_right = false;  // 右电机反向
    };

    void SetMotorActionConfigCallback(std::function<MotorActionConfig()> get_callback,
                                     std::function<void(const MotorActionConfig&)> set_callback);

    // Debug handler 注册（/api/debug/motor_test）
    static esp_err_t debug_motor_test_handler(httpd_req_t *req);

    // 全局速度上限（/api/max_speed）：GET 读 / POST 写，写 NVS 断电保持
    static esp_err_t api_max_speed_handler(httpd_req_t *req);

    // 屏幕显示模式（/api/chat_mode）：GET 读 / POST 写
    //   {"text":1} = OLED 显示对话文字（滚动播放），{"text":0} = 显示表情/时钟
    //   写入 NVS，重启保持。锁定时也放行（不碰电机）。
    static esp_err_t api_chat_mode_handler(httpd_req_t *req);

    // 自定义唤醒词（/api/wakeword）：GET 读当前值 / POST 写 NVS
    //   POST 只收拼音（cmd）+ 中文显示（display），**重启后生效**
    static esp_err_t api_wakeword_handler(httpd_req_t *req);

    // Independent bounded green-follow command/status bridge (V2 capability only).
    static esp_err_t api_follow_handler(httpd_req_t *req);
    // 开机时把 NVS 里的显示模式应用到屏幕（别的板子没有 OledDisplay → 走基类空实现）
    static void ApplySavedChatDisplayMode();

    // 5 分钟会话时长（毫秒）—— 公开便于测试或菜单调整
    static constexpr uint32_t kSessionDurationMs = 5 * 60 * 1000;

private:
    httpd_handle_t server_handle_;
    httpd_handle_t intercom_server_handle_ = nullptr;
    std::function<void(int direction, int speed)> motor_control_callback_;
    std::function<void(int steer, int throttle)> steer_callback_;
    std::function<void(int pan, int tilt)> servo_callback_;
    std::function<void(const char* emotion)> emotion_callback_;
    std::function<MotorActionConfig()> get_motor_config_callback_;
    std::function<void(const MotorActionConfig&)> set_motor_config_callback_;

    // HTTP请求处理函数
    static esp_err_t index_get_handler(httpd_req_t *req);
    static esp_err_t control_post_handler(httpd_req_t *req);
    static esp_err_t api_control_handler(httpd_req_t *req);
    static esp_err_t api_motor_action_handler(httpd_req_t *req);
    static esp_err_t api_motor_calib_get_handler(httpd_req_t *req);
    static esp_err_t config_get_handler(httpd_req_t *req);
    static esp_err_t config_post_handler(httpd_req_t *req);
    static esp_err_t api_config_get_handler(httpd_req_t *req);
    static esp_err_t api_config_post_handler(httpd_req_t *req);

    // WebSocket 处理器
    static esp_err_t ws_handler(httpd_req_t *req);

    // 获取HTML页面内容
    static const char* get_html_page();

    // 解析控制命令
    //   注：原 parse_json_control_command() 无任何调用点（表单走 parse_config_form_data、
    //   控制指令走 parse_simple_control_command / WS 极简解析），已删除。
    bool parse_simple_control_command(const char* data, int& direction, int& speed,
                                     int* steer_out = nullptr, int* throttle_out = nullptr);

    // 配置相关方法
    void parse_config_form_data(const char* data, MotorActionConfig& config);
    static const char* get_config_html_page();

    // ─── 会话状态 ───
    std::atomic<bool> session_active_{false};
    std::atomic<int64_t> session_end_ms_{0};  // esp_timer 毫秒；用于广播真实结束时间
    std::mutex session_timer_mutex_;
    TaskHandle_t session_timer_handle_ = nullptr;
    bool session_timer_stop_requested_ = false;
    unsigned session_timer_joiners_ = 0;
    SemaphoreHandle_t session_mutex_ = nullptr;  // 保护 session_active_ + 续期

    // ─── 控制模式状态（独立于 session，但 EndSession 会一并清掉）───
    std::atomic<bool> control_mode_{false};
    std::atomic<int64_t> control_mode_end_ms_{0};
    std::atomic<int64_t> control_mode_last_msg_ms_{0};
    std::atomic<bool> stopping_{false};
    SemaphoreHandle_t ws_lifecycle_mutex_ = nullptr;
    // Timer mutex never spans lifecycle/session locking, I/O, or the join wait.
    std::mutex control_mode_timer_mutex_;
    TaskHandle_t control_mode_timer_handle_ = nullptr;
    bool control_mode_timer_stop_requested_ = false;
    unsigned control_mode_timer_joiners_ = 0;

    // ─── 遥控自动表情 ───
    char last_auto_emotion_[16] = {0};
    int64_t last_auto_emotion_ms_ = 0;   // 真正的时间节流（原来只有 strcmp 去重）

    // ─── WebSocket 客户端列表 ───
    struct WsClient {
        int fd;
        httpd_handle_t owner;
        uint64_t generation = 0;
        bool send_failed = false;
        bool control_on = false;
        bool audio_on = false;  // 该客户端订阅了下行音频（车→手机）
    };
    std::vector<WsClient> ws_clients_;
    uint64_t ws_client_generation_ = 0;
    // Serialized with motor dispatch and session teardown by ws_lifecycle_mutex_.
    uint64_t drive_generation_ = 0;
    bool AcceptWsDrive(httpd_req_t* req, bool moving, const char* command);
    void StopWsDrive(uint64_t generation);
    SemaphoreHandle_t ws_clients_mutex_ = nullptr;

    struct SecureWsJob {
        WebServer* server;
        WsClient client;
        bool binary;
        std::vector<uint8_t> data;
    };
    std::mutex secure_ws_mutex_;
    std::vector<SecureWsJob*> secure_ws_jobs_;
    unsigned secure_ws_enqueuing_ = 0;
    void QueueSecureWsSend(const WsClient& client, const uint8_t* data, size_t len, bool binary);
    static void SecureWsSendWork(void* arg);
    void FinishSecureWsJob(SecureWsJob* job);
    // 保护"往 WS socket 写数据"这件事本身：
    //   httpd 任务（状态帧/初始帧）和音频下行发送任务会**并发**往同一批
    //   fd 写，不加锁时两路数据会在 TCP 流里交错 → 客户端解析出错 →
    //   服务端判帧非法断开连接、httpd 任务卡死（整站打不开）。
    SemaphoreHandle_t ws_send_mutex_ = nullptr;

    // 最近一次状态 JSON 缓存（页面打开时用最新值渲染）
    mutable SemaphoreHandle_t state_cache_mutex_ = nullptr;
    char last_state_json_[384] = {0};

    // 内部：会话控制
    static void session_timer_task(void* arg);
    void CancelSessionTimer();
    void StartSessionTimerLocked();

    // 内部：控制模式
    static void control_mode_timer_task(void* arg);
    void CancelControlModeTimer();
    bool StartControlModeTimerLocked();
    void SetControlModeEnabled(bool enabled);  // 状态变更 + 通知应用层（通过弱符号）

    // 内部：WebSocket 客户端
    struct WsSessionContext {
        WebServer* server;
        WsClient client;
        bool stamped_drive = false;
        uint32_t last_action_seq = 0;
        uint32_t last_action_stamp = 0;
    };
    bool AddWsClient(httpd_req_t* req);
    static void FreeWsSessionContext(void* ctx);
    void RemoveFailedWsClients();
    bool IsWsClientAudio(int fd);
    void SetWsClientControl(int fd, bool on);
    void RemoveWsClient(const WsClient& client);
    void SendToAllWsClients(const char* json, size_t len);
    // 二进制广播（图传页下行音频 PCM），只有 audio_on 的客户端会收到
    void SendBinaryToWsClients(const uint8_t* data, size_t len);
    // 标记某客户端的音频订阅状态，并同步 AudioBridge 的全局开关
    void SetWsClientAudio(int fd, bool on);
    // 是否存在订阅了下行音频的客户端（仅需统计总数时用）
    bool AnyWsAudioClient();

    // 内部：辅助 handler（检查会话是否激活，不在就 503）
    static esp_err_t check_session_active(httpd_req_t *req, bool* is_active);
};

#endif // WEB_SERVER_H
