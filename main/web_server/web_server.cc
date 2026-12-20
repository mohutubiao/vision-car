#include "web_server.h"
#include "application.h"
#include "board.h"
#include "display.h"
#include "settings.h"
#include "wake_word_models.h"   // 自定义唤醒词（NVS）
#include "cam_stream.h"
#include "audio_bridge.h"
#include "gzip_html.h"

#include <esp_https_server.h>

// 自签证书（CMakeLists 里 EMBED_TXTFILES 嵌入）
//   Why: iOS Safari 不存在"把内网地址列为安全来源"的开关，唯一能让
//        getUserMedia 工作的办法就是走 HTTPS（secure context）。
extern const char servercert_pem_start[] asm("_binary_servercert_pem_start");
extern const char servercert_pem_end[]   asm("_binary_servercert_pem_end");
extern const char prvtkey_pem_start[]    asm("_binary_prvtkey_pem_start");
extern const char prvtkey_pem_end[]      asm("_binary_prvtkey_pem_end");

// ⚠️ TCP_NODELAY：httpd 默认不开，小包（WS 摇杆、TLS 握手、4KB 分块）会被
//   Nagle + delayed ACK 拖成几百毫秒级延迟，叠在几十个包上就是"整个流程都很卡"。
//   在 accept 回调里对每个连接关掉 Nagle。
static esp_err_t WebSocketNoDelay(httpd_handle_t /*hd*/, int sockfd) {
    int nodelay = 1;
    setsockopt(sockfd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
    return ESP_OK;
}

// 日志 tag：放在文件最前面，因为下面紧跟着的 /api/chat_mode handler 就要用它
static const char *TAG = "WebServer";
#include <esp_log.h>
#include <cstring>
#include <string_view>
#include <cJSON.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <algorithm>
#include <new>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2
#include <esp_heap_caps.h>
#include <freertos/idf_additions.h>
#endif
#include <lwip/sockets.h>
#include <stdlib.h>

namespace {
class WsLifecycleLock {
public:
    explicit WsLifecycleLock(SemaphoreHandle_t mutex) : mutex_(mutex) {
        xSemaphoreTakeRecursive(mutex_, portMAX_DELAY);
    }
    ~WsLifecycleLock() { xSemaphoreGiveRecursive(mutex_); }

private:
    SemaphoreHandle_t mutex_;
};
}  // namespace

// Forward declarations for motor control functions
extern "C" void HandleMotorActionForApplication(int direction, int speed, int duration_ms, int priority) __attribute__((weak));
extern "C" void HandleMotorActionForEmotion(const char* emotion) __attribute__((weak));
extern "C" void HandleMotorActionForDance(uint8_t speed_percent) __attribute__((weak));
// 全局速度上限（网页「🐢 速度」滑条）：NVS 持久化，断电保持；作用于语音 / MCP 动作
extern "C" void SetGlobalMaxSpeedPct(int pct) __attribute__((weak));
extern "C" int  GetGlobalMaxSpeedPct() __attribute__((weak));
extern "C" int GetDecorationSpeedPct() __attribute__((weak));
extern "C" bool SetDecorationSpeedPct(int pct) __attribute__((weak));

namespace {
#if CONFIG_BOARD_TYPE_ZHENGCHEN_TOY
constexpr bool kHasMotors = false;
#else
constexpr bool kHasMotors = true;
#endif

esp_err_t SendUnsupported(httpd_req_t* req, const char* feature) {
    httpd_resp_set_status(req, "501 Not Implemented");
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    char response[128];
    snprintf(response, sizeof(response),
             "{\"status\":\"unsupported\",\"error\":\"%s unsupported on this board\"}", feature);
    return httpd_resp_sendstr(req, response);
}
}  // namespace


// Optional board bridge. Weak references keep unsupported boards linkable.
extern "C" bool StartBoardGreenFollow(int duration_s, bool observe_only) __attribute__((weak));
extern "C" void StopBoardGreenFollow() __attribute__((weak));
extern "C" const char* GetBoardGreenFollowState() __attribute__((weak));

namespace {
std::mutex green_follow_admission_mutex;

void StopBoardGreenFollowIfSupported() {
    if (StopBoardGreenFollow) StopBoardGreenFollow();
}
}  // namespace

namespace {
esp_err_t FollowError(httpd_req_t* req, const char* status, const char* body,
                      bool close_connection = false) {
    httpd_resp_set_status(req, status);
    if (close_connection) httpd_resp_set_hdr(req, "Connection", "close");
    const esp_err_t result = httpd_resp_sendstr(req, body);
    // A rejected/incomplete body must never become the next keep-alive request.
    return close_connection ? ESP_FAIL : result;
}

// cJSON accepts some non-JSON number forms and raw control characters. Reject
// these before schema validation; the command has no string values or NUL keys.
bool FollowJsonLexemes(const char* text) {
    const char* p = text;
    while (*p) {
        if (*p == '"') {
            ++p;
            while (*p && *p != '"') {
                if (static_cast<unsigned char>(*p) < 0x20) return false;
                if (*p == '\\') {
                    ++p;
                    if (!*p || strncmp(p, "u0000", 5) == 0) return false;
                }
                ++p;
            }
            if (!*p) return false;
            ++p;
        } else if (*p == '-' || (*p >= '0' && *p <= '9')) {
            if (*p == '-') ++p;
            if (*p == '0') ++p;
            else {
                if (*p < '1' || *p > '9') return false;
                while (*p >= '0' && *p <= '9') ++p;
            }
            if (*p == '.') {
                ++p;
                if (*p < '0' || *p > '9') return false;
                while (*p >= '0' && *p <= '9') ++p;
            }
            if (*p == 'e' || *p == 'E') {
                ++p;
                if (*p == '+' || *p == '-') ++p;
                if (*p < '0' || *p > '9') return false;
                while (*p >= '0' && *p <= '9') ++p;
            }
            if (*p && *p != ',' && *p != '}' && *p != ' ' && *p != '\t' &&
                *p != '\r' && *p != '\n') return false;
        } else {
            if (static_cast<unsigned char>(*p) < 0x20 && *p != '\t' &&
                *p != '\r' && *p != '\n') return false;
            ++p;
        }
    }
    return true;
}
}  // namespace

esp_err_t WebServer::api_follow_handler(httpd_req_t* req) {
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2
    const bool supported = StartBoardGreenFollow && StopBoardGreenFollow && GetBoardGreenFollowState;
#else
    const bool supported = false;
#endif
    if (!supported) {
        return FollowError(req, "501 Not Implemented",
                           "{\"available\":false,\"error\":\"当前主板不支持绿色跟随\"}",
                           req->method != HTTP_GET && req->content_len != 0);
    }
    bool failed_start = false;
    if (req->method == HTTP_POST) {
        constexpr size_t kMaxBody = 256;
        if (req->content_len == 0 || req->content_len > kMaxBody) {
            return FollowError(req, "400 Bad Request", "{\"error\":\"请求长度须为 1 至 256 字节\"}", true);
        }
        char body[kMaxBody + 1];
        size_t received = 0;
        const int64_t deadline = esp_timer_get_time() + 2000000;
        while (received < req->content_len) {
            const int n = httpd_req_recv(req, body + received, req->content_len - received);
            if (n <= 0 || esp_timer_get_time() > deadline) {
                return FollowError(req, "408 Request Timeout", "{\"error\":\"请求接收未完成\"}", true);
            }
            received += static_cast<size_t>(n);
        }
        body[received] = '\0';
        cJSON* command = nullptr;
        if (!memchr(body, '\0', received) && FollowJsonLexemes(body))
            command = cJSON_ParseWithLengthOpts(body, received + 1, nullptr, true);
        bool valid = cJSON_IsObject(command);
        unsigned seen = 0;
        int duration_s = 60;
        bool on = false;
        bool observe_only = false;
        if (valid) {
            const cJSON* item = nullptr;
            cJSON_ArrayForEach(item, command) {
                unsigned field = 0;
                if (strcmp(item->string, "on") == 0) {
                    field = 1;
                    valid = valid && cJSON_IsBool(item);
                    on = cJSON_IsTrue(item);
                } else if (strcmp(item->string, "duration_s") == 0) {
                    field = 2;
                    valid = valid && cJSON_IsNumber(item) && item->valuedouble >= 30 &&
                            item->valuedouble <= 120 && item->valuedouble == item->valueint;
                    duration_s = item->valueint;
                } else if (strcmp(item->string, "observe_only") == 0) {
                    field = 4;
                    valid = valid && cJSON_IsBool(item);
                    observe_only = cJSON_IsTrue(item);
                }
                if (!field || (seen & field)) valid = false;
                seen |= field;
            }
        }
        valid = valid && (seen & 1);
        cJSON_Delete(command);
        if (!valid) return FollowError(req, "400 Bad Request", "{\"error\":\"跟随参数无效\"}");
        {
            std::lock_guard<std::mutex> lock(green_follow_admission_mutex);
            WebServer* server = static_cast<WebServer*>(req->user_ctx);
            if (on && server->IsControlMode())
                return FollowError(req, "409 Conflict",
                                   "{\"error\":\"图传或控制模式运行中，不能启动绿色跟随\"}");
            if (on) failed_start = !StartBoardGreenFollow(duration_s, observe_only);
            else StopBoardGreenFollowIfSupported();
        }
    }
    // Snapshot immediately: the board owns the returned string and may refresh it.
    const char* state = GetBoardGreenFollowState();
    if (!state) return FollowError(req, "500 Internal Server Error", "{\"error\":\"跟随状态不可用\"}");
    const std::string snapshot(state);
    if (failed_start) {
        cJSON* result = cJSON_Parse(snapshot.c_str());
        if (!cJSON_IsObject(result)) {
            cJSON_Delete(result);
            return FollowError(req, "409 Conflict", "{\"error\":\"跟随启动失败\"}");
        }
        const cJSON* error = cJSON_GetObjectItemCaseSensitive(result, "error");
        if (!cJSON_IsString(error) || !error->valuestring[0]) {
            cJSON_DeleteItemFromObjectCaseSensitive(result, "error");
            cJSON_AddStringToObject(result, "error", "跟随启动失败");
        }
        char* response = cJSON_PrintUnformatted(result);
        cJSON_Delete(result);
        if (!response) return FollowError(req, "500 Internal Server Error", "{\"error\":\"内存不足\"}");
        httpd_resp_set_status(req, "409 Conflict");
        const esp_err_t sent = httpd_resp_sendstr(req, response);
        cJSON_free(response);
        return sent;
    }
    return httpd_resp_sendstr(req, snapshot.c_str());
}

// ──────────────────────────────────────────────────────────────────────
//  /api/max_speed
//    GET  → 返回当前全局速度上限 {"pct":80}
//    POST → 设置（body: {"pct":80} 或纯数字），写入 NVS，断电保持
//   原来「🐢 速度」滑条的值只存在浏览器 localStorage（纯前端乘数），
//   既不下发给设备、也管不到语音动作；现在设备端也存一份，
//   MCP / 语音动作下发前会乘这个系数。
// ──────────────────────────────────────────────────────────────────────
static esp_err_t DecorationSpeedHandler(httpd_req_t* req) {
    if (!kHasMotors || !GetDecorationSpeedPct || !SetDecorationSpeedPct)
        return SendUnsupported(req, "decoration speed");
    if (req->method == HTTP_POST) {
        char body[64];
        if (!req->content_len || req->content_len >= sizeof(body))
            return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "invalid body length");
        size_t used = 0;
        while (used < req->content_len) {
            int n = httpd_req_recv(req, body + used, req->content_len - used);
            if (n <= 0) return ESP_FAIL;
            used += n;
        }
        body[used] = '\0';
        const char* end = nullptr;
        cJSON* root = cJSON_ParseWithOpts(body, &end, true);
        const cJSON* item = cJSON_GetObjectItemCaseSensitive(root, "pct");
        const int pct = cJSON_IsNumber(item) ? item->valueint : -1;
        const bool valid = end == body + used && cJSON_IsObject(root) &&
                           cJSON_GetArraySize(root) == 1 && pct >= 30 && pct <= 55 &&
                           pct % 5 == 0 && item->valuedouble == pct;
        cJSON_Delete(root);
        if (!valid) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "invalid pct");
        if (!SetDecorationSpeedPct(pct))
            return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "save failed");
    }
    char buf[32];
    snprintf(buf, sizeof(buf), "{\"pct\":%d}", GetDecorationSpeedPct());
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, buf);
}

esp_err_t WebServer::api_max_speed_handler(httpd_req_t *req) {
    if (!kHasMotors || !GetGlobalMaxSpeedPct || !SetGlobalMaxSpeedPct)
        return SendUnsupported(req, "motor speed");
    if (req->method == HTTP_GET) {
        char buf[48];
        snprintf(buf, sizeof(buf), "{\"pct\":%d}", GetGlobalMaxSpeedPct());
        httpd_resp_set_type(req, "application/json");
        httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
    }

    char content[128];
    int ret = httpd_req_recv(req, content, sizeof(content) - 1);
    if (ret <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "empty body");
        return ESP_FAIL;
    }
    content[ret] = '\0';

    int pct = -1;
    cJSON* root = cJSON_Parse(content);
    if (root) {
        cJSON* item = cJSON_GetObjectItem(root, "pct");
        if (cJSON_IsNumber(item)) pct = item->valueint;
        cJSON_Delete(root);
    }
    if (pct < 0) pct = atoi(content);      // 兼容纯数字 body
    if (pct < 30)  pct = 30;
    if (pct > 100) pct = 100;

    SetGlobalMaxSpeedPct(pct);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, "{\"status\":\"ok\"}", HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

// ──────────────────────────────────────────────────────────────────────
//  /api/chat_mode —— 屏幕显示模式
//    GET  → {"text":0|1}（0=表情/时钟，1=对话文字滚动播放）
//    POST → {"text":0|1}，立即生效 + 写 NVS 断电保持
//   ⚠️ 这里直接调 Board::GetInstance().GetDisplay()：Display 基类给了默认空实现，
//      所以换任意板型（没有 OledDisplay）都只是"点了没反应"，不会链接失败。
//   ⚠️ 不做会话校验：这个开关不碰电机，锁屏状态下也能切（用户可能正对着屏幕）。
// ──────────────────────────────────────────────────────────────────────
esp_err_t WebServer::api_chat_mode_handler(httpd_req_t *req) {
    if (!kHasMotors) return SendUnsupported(req, "display mode");
    if (req->method == HTTP_GET) {
        Settings s("ui", false);
        int text = s.GetInt("chat_text", 0) ? 1 : 0;
        char buf[48];
        snprintf(buf, sizeof(buf), "{\"text\":%d}", text);
        httpd_resp_set_type(req, "application/json");
        httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
    }

    char content[128];
    int ret = httpd_req_recv(req, content, sizeof(content) - 1);
    if (ret <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "empty body");
        return ESP_FAIL;
    }
    content[ret] = '\0';

    int text = 0;
    bool parsed = false;
    cJSON* root = cJSON_Parse(content);
    if (root) {
        cJSON* item = cJSON_GetObjectItem(root, "text");
        if (cJSON_IsNumber(item)) { text = item->valueint ? 1 : 0; parsed = true; }
        cJSON_Delete(root);
    }
    if (!parsed) text = atoi(content) ? 1 : 0;      // 兼容纯数字 body

    // 二驴子是 TFT（LcdDisplay），没有 C3 那套 OLED 文字模式 SetChatTextMode。
    // 这里只把开关写进 NVS，不碰 Display —— 接口保留，TFT 日后要做再说。
    Settings s("ui", true);      // dirty=true：立刻落 NVS
    s.SetInt("chat_text", text);

    ESP_LOGI(TAG, "display mode -> %s", text ? "chat text" : "emotion/clock");
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, "{\"status\":\"ok\"}", HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

// ──────────────────────────────────────────────────────────────────────
//  /api/wakeword —— 自定义唤醒词（2026-11-10，控制页里填）
//    GET  → {"multinet":true,"cmd":"ni hao xiao zhi","display":"你好小智","threshold":8}
//    POST → {"cmd":"ni hao xiao che","display":"你好小车"}  写 NVS，**重启生效**
//   ⚠️ cmd 只接受拼音：esp_mn_commands_add() 传中文会在 phrase_init_from_phoneme_cn
//      里空指针 → 开机无限重启（s3-board 实测过）。中文只能放 display。
//   ⚠️ 不做热生效：AFE/MultiNet 引擎起来后 AudioService::SetModelsList 会拒绝换模型。
// ──────────────────────────────────────────────────────────────────────
esp_err_t WebServer::api_wakeword_handler(httpd_req_t *req) {
    if (req->method == HTTP_GET) {
        std::string disp = wakeword::GetCustomDisplay();
#ifdef CONFIG_CUSTOM_WAKE_WORD
        if (disp.empty()) {             // 没设过 → 回显编译期默认值
            disp = CONFIG_CUSTOM_WAKE_WORD_DISPLAY;
        }
#endif
        char json[256];
        snprintf(json, sizeof(json),
                 "{\"multinet\":%s,\"display\":\"%s\",\"threshold\":%d}",
                 wakeword::HasMultinet() ? "true" : "false",
                 disp.c_str(), wakeword::GetThreshold());
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
    }

    char content[320];
    int ret = httpd_req_recv(req, content, sizeof(content) - 1);
    if (ret <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "empty body");
        return ESP_FAIL;
    }
    content[ret] = '\0';

    std::string disp, cmd;
    int th = 0;
    cJSON* root = cJSON_Parse(content);
    if (root) {
        cJSON* d = cJSON_GetObjectItem(root, "display");    // 中文，页面只填这个
        cJSON* c = cJSON_GetObjectItem(root, "cmd");        // 兼容旧接口：直接给拼音
        cJSON* t = cJSON_GetObjectItem(root, "threshold");
        if (cJSON_IsString(d)) disp = d->valuestring;
        if (cJSON_IsString(c)) cmd  = c->valuestring;
        if (cJSON_IsNumber(t)) th   = t->valueint;
        cJSON_Delete(root);
    }

    // 中文 → 拼音（设备端离线查表）。esp_mn_commands_add() 只吃拼音，
    // 传中文会在 phrase_init_from_phoneme_cn 里空指针 → 开机无限重启。
    if (cmd.empty() && !disp.empty()) {
        cmd = wakeword::ToPinyin(disp);
    }
    if (!wakeword::IsValidCommand(cmd)) {
        httpd_resp_set_status(req, "400 Bad Request");
        httpd_resp_set_type(req, "text/plain; charset=utf-8");
        return httpd_resp_sendstr(req, "唤醒词至少要包含汉字（标点/英文请去掉）");
    }
    wakeword::SetCustomText(cmd);
    wakeword::SetCustomDisplay(disp.empty() ? cmd : disp);
    if (th >= 1 && th <= 99) {
        wakeword::SetThreshold(th);
    }

    ESP_LOGI(TAG, "wake word saved: display=%s -> pinyin=%s th=%d (reboot to apply)",
             disp.c_str(), cmd.c_str(), wakeword::GetThreshold());
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    return httpd_resp_sendstr(req, "已保存，重启后生效");
}

// 开机恢复：web server 起来时把 NVS 里的模式贴回屏幕
void WebServer::ApplySavedChatDisplayMode() {
    Settings s("ui", false);
    const bool text = s.GetInt("chat_text", 0) != 0;
    // 同上：TFT 没有 SetChatTextMode，恢复模式这一步在二驴子上跳过
    if (text) ESP_LOGI(TAG, "display mode restored: chat text (TFT: no-op)");
}

// 弱符号（板子实现，web 层调用）—— 必须 extern "C" 且放在命名空间作用域：
//   board (compact_wifi_board.cc) 里的定义都是 extern "C"，
//   函数体内写 extern "C" 不符合 C++ 标准，且不带 extern "C" 的声明
//   会因 C++ name mangling 对不上链接符号 → 弱符号永远解析为 null → 功能失效
extern "C" {
void HandleBoardSteerControl(int steer, int throttle) __attribute__((weak));
bool GetMotorSwapLr() __attribute__((weak));
bool GetMotorInvertLeft() __attribute__((weak));
bool GetMotorInvertRight() __attribute__((weak));
void OnControlModeChange(bool enable) __attribute__((weak));
void SetMotorInvertLeft(bool v) __attribute__((weak));
void SetMotorInvertRight(bool v) __attribute__((weak));
void SetMotorSwapLr(bool v) __attribute__((weak));
void OnMotorCalibChanged(bool swap_lr, bool inv_l, bool inv_r) __attribute__((weak));
void HandleMotorExecuteByEnum(int motor_action, int speed, int duration_ms) __attribute__((weak));
// 切换对话（与板载 BOOT 键同语义：唤醒/打断/退出聆听）
//   由 web 端 {t:"interrupt"} 消息触发，封装到 Application::ToggleChatState()
//   走 MAIN_EVENT_TOGGLE_CHAT 事件组异步处理，不阻塞 httpd 任务
void HandleBoardToggleChat() __attribute__((weak));
// 图传画面旋转切换（纠正摄像头颠倒）：toggle 180° + 断电保持，板级实现
void HandleCameraRotate() __attribute__((weak));
// 距离保护（防碰撞/防跌落，VL53L0X）阈值读写：板级实现，其它板型没有 → 弱符号为空
//   OnDistanceGuardConfig(obstacle_mm, fall_mm)  ← 网页"距离保护"面板保存时调用
//   GetDistanceGuardStatusJson()                 ← 返回当前阈值 + 实时读数（JSON）
void OnDistanceGuardConfig(int obstacle_mm, int fall_mm) __attribute__((weak));
const char* GetDistanceGuardStatusJson() __attribute__((weak));
// Optional manual lamp; returned JSON belongs to the caller.
cJSON* GetBoardLightState() __attribute__((weak));
bool SetBoardLight(bool on, int red, int green, int blue, int brightness) __attribute__((weak));
bool SetBoardLightAnimation(bool on, int red, int green, int blue, int brightness,
                            const char* mode, int speed) __attribute__((weak));
bool SetBoardLightEffect(bool on, int red, int green, int blue, int brightness,
                         const char* mode) __attribute__((weak));
}

WebServer::WebServer()
    : server_handle_(nullptr),
      session_mutex_(xSemaphoreCreateMutex()),
      ws_clients_mutex_(xSemaphoreCreateMutex()),
      ws_send_mutex_(xSemaphoreCreateMutex()),
      state_cache_mutex_(xSemaphoreCreateMutex()) {
    ws_lifecycle_mutex_ = xSemaphoreCreateRecursiveMutex();
    ESP_ERROR_CHECK(ws_lifecycle_mutex_ ? ESP_OK : ESP_ERR_NO_MEM);
}

WebServer::~WebServer() {
    Stop();
    if (session_mutex_)     vSemaphoreDelete(session_mutex_);
    if (ws_clients_mutex_)  vSemaphoreDelete(ws_clients_mutex_);
    if (ws_send_mutex_)     vSemaphoreDelete(ws_send_mutex_);
    if (state_cache_mutex_) vSemaphoreDelete(state_cache_mutex_);
    vSemaphoreDelete(ws_lifecycle_mutex_);
}

bool WebServer::Start(int port) {
    stopping_.store(false);
    // Control/video stay on HTTP; microphone capture uses a separate HTTPS page.
    ESP_LOGI(TAG, "Starting web server on port %d", port);

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = port;
    config.max_uri_handlers = 28;  // Includes GET/POST for decoration speed.
    // 增加超时设置以更好地处理频繁请求
    config.recv_wait_timeout = 5;  // 接收超时5秒
    config.send_wait_timeout = 5;  // 发送超时5秒
    config.max_resp_headers = 8;   // 减少响应头数量
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2
    // V2 serves MJPEG on a separate server; this task handles HTTP and WS.
    config.stack_size = 8192;
#else
    config.stack_size = 12288;
#endif
    // TLS 连接的内存走 PSRAM（CONFIG_MBEDTLS_EXTERNAL_MEM_ALLOC=y），不再受内部 RAM 限制。
    //   ⚠️ 之前设 4，手机打开页面时（页面+WS+favicon+预连接）立刻打满 →
    //      httpd_accept_conn 直接拒绝新连接 = "手机压根进不去"。
    config.max_open_sockets = 7;
    config.lru_purge_enable = true;   // 空闲连接自动回收，防止刷新页面后旧连接占坑
    config.open_fn = WebSocketNoDelay;   // 关 Nagle，见函数上方注释
    // TLS 握手很贵（~1s），必须复用连接，否则每次 /api 请求都重新握手
    config.keep_alive_enable = true;
    config.keep_alive_idle = 10;
    config.keep_alive_interval = 1;
    config.keep_alive_count = 3;
    // ⚠️ 2026-11-08：httpd 任务绑核 1。核 0 被 esp-sr 唤醒词 + 音频三任务占满，
    //   httpd（默认核 0）的 WS 摇杆消息被压到秒级延迟、松手 stop 消息晚到
    //   → "延迟特别高 + 摇杆松开不停"。核 1 专给网络/显示，立竿见影。
    config.core_id = 1;

    if (httpd_start(&server_handle_, &config) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start HTTP server");
        return false;
    }

    // Camera-only test mode keeps the video and motor path, with both audio directions disabled.
    if constexpr (AudioBridge::kCameraAudioEnabled) {
        AudioBridge::Start();
        AudioBridge::SetSender([this](const int16_t* pcm, size_t samples) {
            this->SendBinaryToWsClients(reinterpret_cast<const uint8_t*>(pcm),
                                        samples * sizeof(int16_t));
        });
        Application::GetInstance().SetAudioMonitorSink([](std::vector<int16_t>&& pcm) {
            AudioBridge::OnMicFrame(std::move(pcm));
        });
    }

    // 抑制 httpd 的"客户端断连"警告日志（防止刷屏饿死唤醒任务）
    //   ─── 为什么要这么做 ──────────────────────────────────────
    //   ESP-IDF 内部 httpd_txrx 在客户端断开时会打 W 级日志：
    //     httpd_sock_err: error in recv : 104   (ECONNRESET)
    //     httpd_sock_err: error in recv : 128   (ENOTCONN)
    //   客户端关标签页、手机锁屏、WiFi 抖动都会触发，实测能刷到每秒几十条。
    //   这些断连本身无害（httpd 会自行清理 fd），但每条都要格式化字符串
    //   + 走 115200 波特率串口（很慢）→ 单核 C3 上 httpd 任务会占满 CPU，
    //   唤醒词检测任务抢不到时间片、音频采样丢帧 →
    //   最终表现就是"待机一会后喊小智没反应"这种偶发失效。
    //   只压到 E 级：真实的 httpd 故障（如 httpd_start 失败）仍会打出来。
    esp_log_level_set("httpd_txrx", ESP_LOG_ERROR);

    // 注册URI处理器
    httpd_uri_t index_uri = {
        .uri       = "/",
        .method    = HTTP_GET,
        .handler   = index_get_handler,
        .user_ctx  = this
    };
    httpd_register_uri_handler(server_handle_, &index_uri);

    httpd_uri_t control_uri = {
        .uri       = "/control",
        .method    = HTTP_POST,
        .handler   = control_post_handler,
        .user_ctx  = this
    };
    httpd_register_uri_handler(server_handle_, &control_uri);

    httpd_uri_t api_control_uri = {
        .uri       = "/api/control",
        .method    = HTTP_POST,
        .handler   = api_control_handler,
        .user_ctx  = this
    };
    httpd_register_uri_handler(server_handle_, &api_control_uri);

    httpd_uri_t api_motor_action_uri = {
        .uri       = "/api/motor/action",
        .method    = HTTP_POST,
        .handler   = api_motor_action_handler,
        .user_ctx  = this
    };
    httpd_register_uri_handler(server_handle_, &api_motor_action_uri);

    httpd_uri_t api_motor_calib_uri = {
        .uri       = "/api/motor_calib",
        .method    = HTTP_GET,
        .handler   = api_motor_calib_get_handler,
        .user_ctx  = this
    };
    httpd_register_uri_handler(server_handle_, &api_motor_calib_uri);

    httpd_uri_t debug_uri = {
        .uri       = "/api/debug/motor_test",
        .method    = HTTP_POST,
        .handler   = debug_motor_test_handler,
        .user_ctx  = this
    };
    httpd_register_uri_handler(server_handle_, &debug_uri);

    // 全局速度上限（网页「🐢 速度」滑条）：GET 读当前值 / POST 写入 NVS
    httpd_uri_t api_max_speed_get_uri = {
        .uri       = "/api/max_speed",
        .method    = HTTP_GET,
        .handler   = api_max_speed_handler,
        .user_ctx  = this
    };
    httpd_register_uri_handler(server_handle_, &api_max_speed_get_uri);

    httpd_uri_t api_max_speed_post_uri = {
        .uri       = "/api/max_speed",
        .method    = HTTP_POST,
        .handler   = api_max_speed_handler,
        .user_ctx  = this
    };
    httpd_register_uri_handler(server_handle_, &api_max_speed_post_uri);

    if (kHasMotors && GetDecorationSpeedPct && SetDecorationSpeedPct) {
        httpd_uri_t decoration_uri = {
            .uri = "/api/decoration_speed",
            .method = HTTP_GET,
            .handler = DecorationSpeedHandler,
        };
        httpd_register_uri_handler(server_handle_, &decoration_uri);
        decoration_uri.method = HTTP_POST;
        httpd_register_uri_handler(server_handle_, &decoration_uri);
    }

    // 屏幕显示模式（控制页「🖥 屏幕」）：GET 读当前值 / POST 写入 NVS
    httpd_uri_t api_chat_mode_get_uri = {
        .uri       = "/api/chat_mode",
        .method    = HTTP_GET,
        .handler   = api_chat_mode_handler,
        .user_ctx  = this
    };
    httpd_register_uri_handler(server_handle_, &api_chat_mode_get_uri);

    httpd_uri_t api_chat_mode_post_uri = {
        .uri       = "/api/chat_mode",
        .method    = HTTP_POST,
        .handler   = api_chat_mode_handler,
        .user_ctx  = this
    };
    httpd_register_uri_handler(server_handle_, &api_chat_mode_post_uri);

    // 自定义唤醒词（控制页「💾 保存唤醒词」）：GET 读当前值 / POST 写 NVS
    httpd_uri_t api_wakeword_get_uri = {
        .uri       = "/api/wakeword",
        .method    = HTTP_GET,
        .handler   = api_wakeword_handler,
        .user_ctx  = this
    };
    httpd_register_uri_handler(server_handle_, &api_wakeword_get_uri);

    httpd_uri_t api_wakeword_post_uri = {
        .uri       = "/api/wakeword",
        .method    = HTTP_POST,
        .handler   = api_wakeword_handler,
        .user_ctx  = this
    };
    httpd_register_uri_handler(server_handle_, &api_wakeword_post_uri);

    httpd_uri_t follow_get_uri = {
        .uri = "/api/follow",
        .method = HTTP_GET,
        .handler = api_follow_handler,
        .user_ctx = this
    };
    httpd_uri_t follow_post_uri = {
        .uri = "/api/follow",
        .method = HTTP_POST,
        .handler = api_follow_handler,
        .user_ctx = this
    };
    if (httpd_register_uri_handler(server_handle_, &follow_get_uri) != ESP_OK ||
        httpd_register_uri_handler(server_handle_, &follow_post_uri) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register green-follow routes");
        Stop();
        return false;
    }

    // 把上次保存的显示模式贴回屏幕（断电保持）
    ApplySavedChatDisplayMode();

    // 注册配置页面处理器
    httpd_uri_t config_uri = {
        .uri       = "/config",
        .method    = HTTP_GET,
        .handler   = config_get_handler,
        .user_ctx  = this
    };
    httpd_register_uri_handler(server_handle_, &config_uri);

    httpd_uri_t config_post_uri = {
        .uri       = "/config",
        .method    = HTTP_POST,
        .handler   = config_post_handler,
        .user_ctx  = this
    };
    httpd_register_uri_handler(server_handle_, &config_post_uri);

    httpd_uri_t api_config_get_uri = {
        .uri       = "/api/config",
        .method    = HTTP_GET,
        .handler   = api_config_get_handler,
        .user_ctx  = this
    };
    httpd_register_uri_handler(server_handle_, &api_config_get_uri);

    httpd_uri_t api_config_post_uri = {
        .uri       = "/api/config",
        .method    = HTTP_POST,
        .handler   = api_config_post_handler,
        .user_ctx  = this
    };
    httpd_register_uri_handler(server_handle_, &api_config_post_uri);

    // 壁纸/待机界面 API 已移除（控制页 UI 删了，对应 API 没人调了）

    // ── WebSocket 端点 ──
    //   浏览器长连接这里，服务器主动推 state。
    //   替代旧的 100ms 轮询 /api/status，把 httpd 任务负载从 10 req/s 降到 0（无变化时不收发任何东西）
    httpd_uri_t ws_uri = {
        .uri       = "/ws",
        .method    = HTTP_GET,
        .handler   = ws_handler,
        .user_ctx  = this,
        .is_websocket = true,  // 关键：开启 httpd 内置 WebSocket 握手和帧解析
    };
    httpd_register_uri_handler(server_handle_, &ws_uri);

    // 图传遥控端点（/cam /stream /cam_mode）
    RegisterCameraHandlers(server_handle_, this);
    ESP_LOGI(TAG, "Web server started (http + ws + cam)");

#if CONFIG_BOARD_TYPE_S3_ROBOT_V2
    // The optional HTTPS server and its frame worker are only needed for intercom.
    if constexpr (!AudioBridge::kCameraAudioEnabled)
        return true;
#endif
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2 || CONFIG_BOARD_TYPE_ZHENGCHEN_TOY
    httpd_ssl_config_t secure = HTTPD_SSL_CONFIG_DEFAULT();
    secure.httpd.ctrl_port = 32770;     // HTTP uses 32768, video uses 32769.
    secure.httpd.max_open_sockets = 3;  // Page keep-alive, WSS, and browser icon request.
    secure.httpd.max_uri_handlers = 4;
    secure.httpd.stack_size = 8192;
    secure.httpd.core_id = 1;
    secure.httpd.open_fn = WebSocketNoDelay;
    secure.httpd.lru_purge_enable = true;
    secure.httpd.recv_wait_timeout = 3;
    secure.httpd.send_wait_timeout = 2;
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2
    extern bool ConfigureRobotIntercomIdentity(httpd_ssl_config_t&);
    esp_err_t secure_result = ConfigureRobotIntercomIdentity(secure)
        ? httpd_ssl_start(&intercom_server_handle_, &secure) : ESP_FAIL;
#else
    secure.servercert = reinterpret_cast<const uint8_t*>(servercert_pem_start);
    secure.servercert_len = servercert_pem_end - servercert_pem_start;
    secure.prvtkey_pem = reinterpret_cast<const uint8_t*>(prvtkey_pem_start);
    secure.prvtkey_len = prvtkey_pem_end - prvtkey_pem_start;
    esp_err_t secure_result = httpd_ssl_start(&intercom_server_handle_, &secure);
#endif
    if (secure_result == ESP_OK) {
        httpd_register_uri_handler(intercom_server_handle_, &ws_uri);
        RegisterCameraHandlers(intercom_server_handle_, this, true);
        ESP_LOGI(TAG, "HTTPS intercom ready on :443/cam");
    } else {
        intercom_server_handle_ = nullptr;
        ESP_LOGE(TAG, "HTTPS intercom start failed: %s", esp_err_to_name(secure_result));
    }
#endif
    return true;
}

void WebServer::Stop() {
    {
        WsLifecycleLock lifecycle(ws_lifecycle_mutex_);
        stopping_.store(true);
        StopWsDrive(drive_generation_);
        control_mode_.store(false);
        control_mode_end_ms_.store(0);
        AudioBridge::SetDownlinkEnabled(false);
        AudioBridge::Flush();
        Application::GetInstance().EnableAudioMonitor(false);
        if (ws_clients_mutex_) {
            xSemaphoreTake(ws_clients_mutex_, portMAX_DELAY);
            ws_clients_.clear();
            xSemaphoreGive(ws_clients_mutex_);
        }
        session_active_ = false;
    }
    // Join outside lifecycle: the monitor and httpd handlers may still be finishing.
    CancelSessionTimer();
    CancelControlModeTimer();
    if (ws_send_mutex_) {
        xSemaphoreTake(ws_send_mutex_, portMAX_DELAY);
        xSemaphoreGive(ws_send_mutex_);
    }

#if CONFIG_BOARD_TYPE_S3_ROBOT_V2 || CONFIG_BOARD_TYPE_ZHENGCHEN_TOY
    if (intercom_server_handle_) {
        StopSecureCameraFrames();
        const int64_t drain_deadline_us = esp_timer_get_time() + 2000000;
        for (;;) {
            bool drained;
            {
                std::lock_guard<std::mutex> lock(secure_ws_mutex_);
                // Producers admitted before stopping must finish enqueueing before stop.
                // Bound the optional drain of both text and audio; httpd_ssl_stop joins
                // the owner task before any remaining owned contexts are reclaimed.
                drained = secure_ws_enqueuing_ == 0 &&
                          (secure_ws_jobs_.empty() || esp_timer_get_time() >= drain_deadline_us);
            }
            if (drained)
                break;
            vTaskDelay(1);
        }
        httpd_ssl_stop(intercom_server_handle_);
        intercom_server_handle_ = nullptr;
        std::lock_guard<std::mutex> lock(secure_ws_mutex_);
        // A lost UDP queue notification must not leak its owned payload on shutdown.
        for (auto* job : secure_ws_jobs_)
            delete job;
        secure_ws_jobs_.clear();
    }
#endif
    if (server_handle_) {
        httpd_stop(server_handle_);
        server_handle_ = nullptr;
        ESP_LOGI(TAG, "Web server stopped");
    }
}

void WebServer::SetMotorControlCallback(std::function<void(int direction, int speed)> callback) {
    motor_control_callback_ = callback;
}

void WebServer::InvokeMotorControl(int direction, int speed) {
    if (motor_control_callback_) {
        motor_control_callback_(direction, speed);
    }
}

// ── 舵机回调（右摇杆）：角度映射与行程限制由板级回调负责 ──
void WebServer::SetServoCallback(std::function<void(int pan, int tilt)> callback) {
    servo_callback_ = callback;
}

void WebServer::InvokeServo(int pan, int tilt) {
    if (servo_callback_) {
        servo_callback_(pan, tilt);
    }
}

void WebServer::SetSteerCallback(std::function<void(int steer, int throttle)> callback) {
    steer_callback_ = callback;
}

void WebServer::InvokeSteer(int steer, int throttle) {
    if (steer_callback_) {
        steer_callback_(steer, throttle);
    } else {
        // Fallback: 调 weak 符号，让板子自己实现
        // 弱符号：板子实现这两个参数（steer, throttle）的差速逻辑
        // 不强制 board 实现，由 IDF 默认 weak 0 容忍
        if (HandleBoardSteerControl) {
            HandleBoardSteerControl(steer, throttle);
        }
    }
}

void WebServer::InvokeToggleChat() {
    // 与板载 BOOT 键同路径。弱符号在 compact_wifi_board.cc 实现，
    // 调 Application::GetInstance().ToggleChatState() → MAIN_EVENT_TOGGLE_CHAT
    // （事件组异步派发，不阻塞 httpd 任务，唤醒/打断零延迟感知）
    if (HandleBoardToggleChat) {
        HandleBoardToggleChat();
    } else {
        ESP_LOGW(TAG, "HandleBoardToggleChat weak symbol not implemented on this board");
    }
}

void WebServer::SetMotorActionConfigCallback(std::function<MotorActionConfig()> get_callback,
                                           std::function<void(const MotorActionConfig&)> set_callback) {
    get_motor_config_callback_ = get_callback;
    set_motor_config_callback_ = set_callback;
}

void WebServer::SetEmotionCallback(std::function<void(const char* emotion)> callback) {
    emotion_callback_ = callback;
}

void WebServer::SetEmotion(const char* emotion) {
    if (emotion_callback_) {
        emotion_callback_(emotion);
    }
}

// 发送 HTML：客户端支持 gzip 时发预压缩数据（主页 50KB→16.7KB，加载快约 3 倍），
// 否则回退原始 HTML。gzip 数据由 _gen_gzip.py 预生成，零运行时压缩开销。
// ⚠️ 必须分块发：TLS 下一次 httpd_resp_send 写 50KB 主页会**一个字节都发不出去**
//   （实测：HEAD 200 但 body size=0，客户端一直挂到超时；而 16.7KB 的 gzip 正常）。
//   4KB 一块既躲开 mbedtls 记录层/发送缓冲的边界，又能让出时间片给其它请求。
static esp_err_t SendHtmlChunked(httpd_req_t* req, const void* data, size_t len) {
    const size_t kChunk = 4096;
    const uint8_t* p = (const uint8_t*)data;
    for (size_t off = 0; off < len; off += kChunk) {
        size_t n = (len - off < kChunk) ? (len - off) : kChunk;
        if (httpd_resp_send_chunk(req, (const char*)(p + off), n) != ESP_OK) return ESP_FAIL;
    }
    return httpd_resp_send_chunk(req, nullptr, 0);
}

static esp_err_t SendHtmlGzip(httpd_req_t* req, const char* raw, size_t raw_len,
                              const uint8_t* gz, size_t gz_len) {
    bool want_gzip = false;
    char accept[128] = {0};
    if (httpd_req_get_hdr_value_str(req, "Accept-Encoding", accept, sizeof(accept)) == ESP_OK) {
        want_gzip = (strstr(accept, "gzip") != nullptr);
    }
    httpd_resp_set_type(req, "text/html");
    if (want_gzip) {
        httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
        return SendHtmlChunked(req, gz, gz_len);
    }
    return SendHtmlChunked(req, raw, raw_len);
}

esp_err_t WebServer::index_get_handler(httpd_req_t *req) {
    WebServer* server = (WebServer*)req->user_ctx;

    // 设置CORS头
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Methods", "GET, POST, OPTIONS");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Headers", "Content-Type");
    // 固件升级后浏览器必须拿新页面（否则旧 JS 缓存导致"控制不了"）
    httpd_resp_set_hdr(req, "Cache-Control", "no-store, max-age=0");

    const char* html = server->get_html_page();
#if CONFIG_BOARD_TYPE_ZHENGCHEN_TOY
    // The precompressed index belongs to the motor-equipped boards.
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return SendHtmlChunked(req, html, strlen(html));
#else
    SendHtmlGzip(req, html, strlen(html), kIndexHtmlGz, kIndexHtmlGzLen);
#endif

    return ESP_OK;
}

esp_err_t WebServer::control_post_handler(httpd_req_t *req) {
    if (!kHasMotors) return SendUnsupported(req, "motor control");
    WebServer* server = (WebServer*)req->user_ctx;

    // 设置CORS头
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Methods", "GET, POST, OPTIONS");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Headers", "Content-Type");

    // 会话检查：5 分钟窗口外禁用控制
    bool active = false;
    if (check_session_active(req, &active) != ESP_OK) return ESP_FAIL;
    if (!active) {
        // 已经在 check_session_active 里发过 503
        return ESP_FAIL;
    }

    char content[100];
    // ⚠️ 留 1 字节给终止符（-1），收完手动补 '\0'：
    //    httpd_req_recv 不保证以 '\0' 结尾，而下游 parse_simple_control_command()
    //    会对数据做 strdup()；未终止的缓冲区会让 strdup 一路向后读，直到偶然
    //    碰到 0 字节 —— 越界读到栈上其他内容，解析出垃圾字段值。
    int ret = httpd_req_recv(req, content, sizeof(content) - 1);
    if (ret <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "No content");
        return ESP_FAIL;
    }
    content[ret] = '\0';

    int direction, speed, steer = 0, throttle = 0;
    bool has_steer = server->parse_simple_control_command(content, direction, speed, &steer, &throttle);

    // 如果有 steer/throttle 字段，优先走差速回调（双电机 C3 板用）
    if (has_steer) {
        server->InvokeSteer(steer, throttle);
    } else {
        // 否则走旧 0~4 离散方向回调（4 电机/3 电机/单电机板用）
        server->InvokeMotorControl(direction, speed);
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, "{\"status\":\"ok\"}", HTTPD_RESP_USE_STRLEN);

    return ESP_OK;
}

esp_err_t WebServer::api_control_handler(httpd_req_t *req) {
    if (!kHasMotors) return SendUnsupported(req, "motor control");
    WebServer* server = (WebServer*)req->user_ctx;

    // 设置CORS头
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Methods", "GET, POST, OPTIONS");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Headers", "Content-Type");

    // 会话检查
    bool active = false;
    if (check_session_active(req, &active) != ESP_OK) return ESP_FAIL;
    if (!active) return ESP_FAIL;

    char content[200];
    // 同上：留 1 字节 + 手动补终止符，下游 cJSON_Parse 依赖 C 字符串
    int ret = httpd_req_recv(req, content, sizeof(content) - 1);
    if (ret <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "No content");
        return ESP_FAIL;
    }
    content[ret] = '\0';

    // 解析JSON数据
    cJSON *root = cJSON_Parse(content);
    if (root == NULL) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON* jdir = cJSON_GetObjectItem(root, "direction");
    cJSON* jspd = cJSON_GetObjectItem(root, "speed");
    int direction = cJSON_IsNumber(jdir) ? jdir->valueint : 0;
    int speed = cJSON_IsNumber(jspd) ? jspd->valueint : 0;

    cJSON_Delete(root);

    // 调用电机控制回调（通过公共封装）
    server->InvokeMotorControl(direction, speed);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, "{\"status\":\"ok\"}", HTTPD_RESP_USE_STRLEN);

    return ESP_OK;
}

// Simple struct passed to the stop task
struct debug_stop_param_t {
    WebServer* server;
    int duration_ms;
};

static void debug_stop_task(void* arg) {
    debug_stop_param_t* p = static_cast<debug_stop_param_t*>(arg);
    if (!p) vTaskDelete(NULL);
    vTaskDelay(pdMS_TO_TICKS(p->duration_ms));
    if (p->server) {
        p->server->InvokeMotorControl(0, 0); // stop via public wrapper
    }
    free(p);
    vTaskDelete(NULL);
}

esp_err_t WebServer::debug_motor_test_handler(httpd_req_t *req) {
    if (!kHasMotors) return SendUnsupported(req, "motor test");
    WebServer* server = (WebServer*)req->user_ctx;

    // 设置CORS头
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Methods", "GET, POST, OPTIONS");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Headers", "Content-Type");

    // debug 接口忽略 session（开发用）
    char content[256];
    // 同上：留 1 字节 + 手动补终止符，下游 cJSON_Parse 依赖 C 字符串
    int ret = httpd_req_recv(req, content, sizeof(content) - 1);
    if (ret <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "No content");
        return ESP_FAIL;
    }
    content[ret] = '\0';

    cJSON *root = cJSON_Parse(content);
    int direction = 4;
    int speed = 80;
    int duration = 1000;
    if (root) {
        cJSON* jdir = cJSON_GetObjectItem(root, "direction");
        cJSON* jspd = cJSON_GetObjectItem(root, "speed");
        cJSON* jdur = cJSON_GetObjectItem(root, "duration");
        if (cJSON_IsNumber(jdir)) direction = jdir->valueint;
        if (cJSON_IsNumber(jspd)) speed = jspd->valueint;
        if (cJSON_IsNumber(jdur)) duration = jdur->valueint;
        cJSON_Delete(root);
    }

    if (server) {
        server->InvokeMotorControl(direction, speed);
        // spawn a short-lived task to stop after duration ms
        debug_stop_param_t* p = (debug_stop_param_t*)malloc(sizeof(debug_stop_param_t));
        if (p) {
            p->server = server;
            p->duration_ms = duration;
            BaseType_t rc = xTaskCreate(debug_stop_task, "dbg_stop", 2048, p, tskIDLE_PRIORITY + 1, NULL);
            if (rc != pdPASS) {
                free(p);
            }
        }
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, "{\"status\":\"ok\"}", HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

esp_err_t WebServer::api_motor_action_handler(httpd_req_t *req) {
    if (!kHasMotors || !HandleMotorActionForApplication || !HandleMotorActionForEmotion ||
        !HandleMotorActionForDance)
        return SendUnsupported(req, "motor actions");
    WebServer* server = (WebServer*)req->user_ctx;

    // 设置CORS头
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Methods", "GET, POST, OPTIONS");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Headers", "Content-Type");

    // 会话检查
    bool active = false;
    if (check_session_active(req, &active) != ESP_OK) return ESP_FAIL;
    if (!active) return ESP_FAIL;

    char content[256];
    // 同上：留 1 字节 + 手动补终止符，下游 cJSON_Parse 依赖 C 字符串
    int ret = httpd_req_recv(req, content, sizeof(content) - 1);
    if (ret <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "No content");
        return ESP_FAIL;
    }
    content[ret] = '\0';

    cJSON *root = cJSON_Parse(content);
    if (root == NULL) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON* action_json = cJSON_GetObjectItem(root, "action");
    if (!cJSON_IsString(action_json)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing or invalid action parameter");
        return ESP_FAIL;
    }

    std::string action = action_json->valuestring;

    // Get motor configuration for durations
    MotorActionConfig config;
    if (server->get_motor_config_callback_) {
        config = server->get_motor_config_callback_();
    }

    // Call motor action functions directly (simulating MCP tool calls) with configured durations
    try {
        ESP_LOGI(TAG, "网页动作请求: %s", action.c_str());

        if (action == "move_forward") {
            ESP_LOGI(TAG, "执行前进动作 - 速度:%d%%, 持续时间:%d ms", config.default_speed_percent, config.forward_duration_ms);
            HandleMotorActionForApplication(4, config.default_speed_percent, config.forward_duration_ms, 1);
        } else if (action == "move_backward") {
            ESP_LOGI(TAG, "执行后退动作 - 速度:%d%%, 持续时间:%d ms", config.default_speed_percent, config.backward_duration_ms);
            HandleMotorActionForApplication(2, config.default_speed_percent, config.backward_duration_ms, 1);
        } else if (action == "spin_around") {
            ESP_LOGI(TAG, "执行转圈动作 - 速度:%d%%, 持续时间:%d ms", config.default_speed_percent, config.spin_duration_ms);
            HandleMotorActionForApplication(3, config.default_speed_percent, config.spin_duration_ms, 1);
        } else if (action == "turn_left") {
            ESP_LOGI(TAG, "执行左转动作 - 速度:%d%%, 持续时间:%d ms", config.default_speed_percent, config.left_turn_duration_ms);
            HandleMotorActionForApplication(3, config.default_speed_percent, config.left_turn_duration_ms, 1);
        } else if (action == "turn_right") {
            ESP_LOGI(TAG, "执行右转动作 - 速度:%d%%, 持续时间:%d ms", config.default_speed_percent, config.right_turn_duration_ms);
            HandleMotorActionForApplication(1, config.default_speed_percent, config.right_turn_duration_ms, 1);
        } else if (action == "quick_forward") {
            ESP_LOGI(TAG, "执行快速前进动作 - 速度:%d%%, 持续时间:%d ms", config.default_speed_percent, config.quick_forward_duration_ms);
            HandleMotorActionForApplication(4, config.default_speed_percent, config.quick_forward_duration_ms, 1);
        } else if (action == "quick_backward") {
            ESP_LOGI(TAG, "执行快速后退动作 - 速度:%d%%, 持续时间:%d ms", config.default_speed_percent, config.quick_backward_duration_ms);
            HandleMotorActionForApplication(2, config.default_speed_percent, config.quick_backward_duration_ms, 1);
        } else if (action == "wiggle") {
            ESP_LOGI(TAG, "执行摆动动作 (情感:困惑)");
            server->SetEmotion("confused");
            HandleMotorActionForEmotion("confused");
        } else if (action == "dance") {
            ESP_LOGI(TAG, "执行跳舞动作 - 速度:%d%%", config.default_speed_percent);
            server->SetEmotion("excited");
            HandleMotorActionForDance(config.default_speed_percent);
        } else if (action == "stop") {
            ESP_LOGI(TAG, "执行停止动作");
            HandleMotorActionForApplication(0, 0, 0, 2); // stop, high priority
        } else if (action == "wake_up") {
            ESP_LOGI(TAG, "执行唤醒情感动作");
            server->SetEmotion("sleepy");  // 原版特殊动画：困倦效果
            HandleMotorActionForEmotion("wake");
        } else if (action == "happy") {
            ESP_LOGI(TAG, "执行开心情感动作");
            server->SetEmotion("laughing");  // 原版特殊动画：大笑动画
            HandleMotorActionForEmotion("happy");
        } else if (action == "sad") {
            ESP_LOGI(TAG, "执行悲伤情感动作");
            server->SetEmotion("crying");  // 原版特殊动画：哭泣动画
            HandleMotorActionForEmotion("sad");
        } else if (action == "thinking") {
            ESP_LOGI(TAG, "执行思考情感动作");
            server->SetEmotion("thinking");  // 原版特殊动画：思考动画
            HandleMotorActionForEmotion("thinking");
        } else if (action == "listening") {
            ESP_LOGI(TAG, "执行倾听情感动作");
            server->SetEmotion("wink");  // 原版特殊动画：眨眼动画
            HandleMotorActionForEmotion("listening");
        } else if (action == "speaking") {
            ESP_LOGI(TAG, "执行说话情感动作");
            server->SetEmotion("funny");  // 原版特殊动画：搞笑动画
            HandleMotorActionForEmotion("speaking");
        } else if (action == "excited") {
            ESP_LOGI(TAG, "执行兴奋情感动作");
            server->SetEmotion("shocked");  // 原版特殊动画：震惊动画
            HandleMotorActionForEmotion("excited");
        } else if (action == "loving") {
            ESP_LOGI(TAG, "执行爱慕情感动作");
            server->SetEmotion("kissy");  // 原版特殊动画：亲吻动画
            HandleMotorActionForEmotion("loving");
        } else if (action == "angry") {
            ESP_LOGI(TAG, "执行生气情感动作");
            server->SetEmotion("angry");  // 基础表情（生气）
            HandleMotorActionForEmotion("angry");
        } else if (action == "surprised") {
            ESP_LOGI(TAG, "执行惊讶情感动作");
            server->SetEmotion("surprised");  // 基础表情（惊讶）
            HandleMotorActionForEmotion("surprised");
        } else if (action == "confused") {
            ESP_LOGI(TAG, "执行困惑情感动作");
            server->SetEmotion("confused");  // 原版特殊动画：困惑动画
            HandleMotorActionForEmotion("confused");
        } else {
            cJSON_Delete(root);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Unknown action");
            return ESP_FAIL;
        }
    } catch (const std::exception& e) {
        ESP_LOGE(TAG, "Failed to execute motor action %s: %s", action.c_str(), e.what());
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to execute action");
        return ESP_FAIL;
    }

    cJSON_Delete(root);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, "{\"status\":\"ok\"}", HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

// GET /api/motor_calib → 返回当前 motor 自身的 swap_lr/inv_l/inv_r
//   不需要解锁（任何时候都能读，包括用于排查接线问题）
esp_err_t WebServer::api_motor_calib_get_handler(httpd_req_t *req) {
    if (!kHasMotors) return SendUnsupported(req, "motor calibration");
    bool swap = GetMotorSwapLr     ? GetMotorSwapLr()     : false;
    bool invL = GetMotorInvertLeft ? GetMotorInvertLeft() : false;
    bool invR = GetMotorInvertRight? GetMotorInvertRight(): false;
    char json[128];
    snprintf(json, sizeof(json),
        "{\"swap_lr\":%s,\"inv_l\":%s,\"inv_r\":%s}",
        swap ? "true" : "false", invL ? "true" : "false", invR ? "true" : "false");
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

// ---------------------------------------------------------------- 控制命令解析

bool WebServer::parse_simple_control_command(const char* data, int& direction, int& speed, int* steer_out, int* throttle_out) {
    // 简单解析格式：direction=X,speed=Y[,steer=A,throttle=B]
    // 后两个参数可选：差速转向模式（用于双电机 C3 板）
    char* str = strdup(data);
    char* token = strtok(str, ",");

    direction = 0;
    speed = 0;
    if (steer_out)    *steer_out    = 0;
    if (throttle_out) *throttle_out = 0;
    bool has_steer_mode = false;

    while (token != NULL) {
        if (strstr(token, "direction=")) {
            direction = atoi(token + 10);
        } else if (strstr(token, "speed=")) {
            speed = atoi(token + 6);
        } else if (strstr(token, "steer=") && steer_out) {
            *steer_out = atoi(token + 6);
            has_steer_mode = true;
        } else if (strstr(token, "throttle=") && throttle_out) {
            *throttle_out = atoi(token + 9);
        }
        token = strtok(NULL, ",");
    }

    free(str);

    // 如果发了 steer/throttle 字段，方向自动由符号决定（前进/后退不再由 direction 表示）
    if (has_steer_mode && throttle_out) {
        // 旧 direction 字段被忽略
        direction = 0;
    }
    return has_steer_mode;
}

const char* WebServer::get_html_page() {
    static const char html_page[] = R"html(
<!DOCTYPE html>
<html lang="zh-CN">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0, user-scalable=no">
    <title>视觉小车遥控</title>
    <style>
        * { box-sizing: border-box; -webkit-tap-highlight-color: transparent; }

        /* 禁双击放大 / 长按复制选择（遥控页面专用） */
        html, body { touch-action: manipulation; }          /* 双击缩放关 */
        * {
            user-select: none; -webkit-user-select: none;   /* 长按不选中文字 */
            -webkit-touch-callout: none;                    /* iOS 长按不出 菜单 */
        }
        .btn, .face { touch-action: none; } /* 控件上完全吃掉手势 */
        body {
            font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
            background: linear-gradient(135deg, #1a1a2e 0%, #16213e 100%);
            color: #e0e0e0;
            margin: 0; padding: 8px 6px;        /* 原 16px：手机上省出纵向空间 */
            min-height: 100vh;
            display: flex; flex-direction: column; align-items: center; justify-content: center;
            overflow-x: hidden;                 /* 摇杆/差速条缩放时不横向溢出 */
        }
        h1 { color: #fff; font-size: 1.05em; margin: 0 0 3px 0; }   /* 原 1.4em */
        .state-bar {
            display: flex; gap: 8px; align-items: center;
            padding: 6px 6px 6px 14px; border-radius: 20px;
            font-size: 0.9em; margin-bottom: 10px;
            background: rgba(255,255,255,0.05);
            border: 1px solid rgba(255,255,255,0.1);
        }
        .state-bar > #stateText { flex: 1; }   /* 占满剩余空间，把"切换"按钮挤到最右 */
        /* 状态栏右侧的小按钮（🎙 切换）—— 紧凑、醒目、不抢状态文字的位置 */
        .btn-mini {
            background: linear-gradient(135deg, #f59e0b, #d97706);
            color: #fff; border: none;
            padding: 6px 12px; border-radius: 14px;
            font-size: 0.82em; font-weight: 600;
            cursor: pointer; line-height: 1.2;
            box-shadow: 0 1px 4px rgba(0,0,0,0.25);
            white-space: nowrap;
        }
        .btn-mini:active { transform: scale(0.94); }
        .btn-mini:disabled { opacity: 0.4; cursor: not-allowed; }
        .dot { width: 10px; height: 10px; border-radius: 50%; background: #888; transition: background .2s; }
        .dot.idle        { background: #4ade80; }
        .dot.listening   { background: #60a5fa; animation: pulse 1s infinite; }
        .dot.speaking    { background: #facc15; animation: pulse 0.6s infinite; }
        .dot.connecting  { background: #f97316; }
        .dot.error       { background: #ef4444; }
        @keyframes pulse { 0%,100% { opacity: 1; } 50% { opacity: 0.4; } }

        .actions { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; width: 100%; max-width: 320px; }
        .btn {
            background: linear-gradient(135deg, #3b82f6, #2563eb);
            color: white; border: none; padding: 11px 8px;      /* 原 14px：3 行按钮更紧凑 */
            border-radius: 12px; font-size: 0.95em; font-weight: 600;
            cursor: pointer; transition: all 0.15s;
            box-shadow: 0 2px 6px rgba(0,0,0,0.2);
        }
        .btn:active { transform: scale(0.96); }
        .btn.stop { background: linear-gradient(135deg, #ef4444, #dc2626); grid-column: span 2; }
        .btn.action { background: linear-gradient(135deg, #8b5cf6, #7c3aed); }
        .btn[disabled] { opacity: 0.35; cursor: not-allowed; }
        .btn[disabled]:active { transform: none; }

        .session-timer {
            font-size: 0.85em; color: #94a3b8; margin-top: 8px;
            min-height: 1.2em;
        }
        .session-timer.warn { color: #facc15; }
        .session-timer.expired { color: #ef4444; }

        .lock-msg {
            background: rgba(239,68,68,0.1); border: 1px solid rgba(239,68,68,0.3);
            padding: 10px 14px; border-radius: 10px; margin-bottom: 12px;
            text-align: center; font-size: 0.9em;
        }

        /* ── 大表情脸（参考 YYXC：跟随动作实时变脸）── */
        .face {
            font-size: clamp(44px, 8vh, 64px); line-height: 1;   /* 跟随屏高，手机上自动缩小 */
            margin: 4px 0 2px 0;
            filter: drop-shadow(0 4px 10px rgba(0,0,0,0.4));
            user-select: none;
        }
        .face.pop { animation: facePop .35s ease; }
        @keyframes facePop {
            0% { transform: scale(1); }
            40% { transform: scale(1.25) rotate(-6deg); }
            70% { transform: scale(0.95) rotate(4deg); }
            100% { transform: scale(1); }
        }

        /* ── 左右轮差速实时条 ── */
        .drive-row { display: flex; align-items: center; gap: 8px; margin: 6px 0; }
        .wheelcol { display: flex; flex-direction: column; align-items: center; gap: 4px; }
        .wheelbar {
            width: 22px; height: clamp(140px, 24vh, 200px); border-radius: 12px;   /* 跟随摇杆一起缩 */
            background: rgba(255,255,255,0.06);
            border: 1px solid rgba(255,255,255,0.1);
            position: relative; overflow: hidden;
        }
        .wheelbar .midline {
            position: absolute; left: 0; right: 0; top: 50%;
            height: 1px; background: rgba(255,255,255,0.25);
        }
        /* ⚠️ 用 transform:scaleY 而不是每帧改 top/height：
           后者是布局属性，40Hz 写入 + transition:all 会每帧触发
           style recalc + layout + paint（和摇杆的 transform 抢同一帧预算）。
           top 只在"前进/后退"切换时变一次，不参与每帧更新。 */
        .wheelbar .fill {
            position: absolute; left: 2px; right: 2px;
            top: 0; height: 50%;
            background: linear-gradient(180deg, #4ade80, #22c55e);
            border-radius: 10px;
            transform: scaleY(0); transform-origin: 50% 100%;
            /* ⚠️ 不要给 transform 加 transition：这个值 25ms 更新一次，
               任何 ≥25ms 的过渡都会让条子永远处在"过渡中"（白耗合成器 + 视觉滞后）。 */
        }
        .wheelbar .fill.rev {
            top: 50%; transform-origin: 50% 0%;
            background: linear-gradient(180deg, #f97316, #ea580c);
        }
        .wheelval { font-size: 11px; color: #94a3b8; min-width: 34px; text-align: center; }
        .wheeltag { font-size: 11px; color: #64748b; font-weight: 700; }

        /* ⚠️ hidden 必须 !important：
           #lockedView 用了 display:flex，而 [hidden] 默认样式只是 display:none，
           显式 display:flex 优先级更高 → 会把 hidden 覆盖掉 →
           $lockedView.hidden = true 形同虚设，锁定页永远藏不掉，
           控制 UI 就堆在大按钮下面（"点完又出来一堆"）。 */
        /* 触摸期间不让浏览器接管滚动/缩放，否则 pointerup 可能被吞掉 → 车不停 */
        .btn.action, #btnStop { touch-action: none; }

        [hidden] { display: none !important; }

        /* ── 锁定态（默认）：居中单个大按钮 ── */
        #lockedView {
            display: flex; flex-direction: column; align-items: center;
            justify-content: center; min-height: 60vh; gap: 14px;
        }
        .btn-big {
            background: linear-gradient(135deg, #3b82f6, #1d4ed8);
            color: white; border: none; padding: 28px 36px;
            border-radius: 18px; font-size: 22px; font-weight: 700;
            cursor: pointer; line-height: 1.3; text-align: center;
            box-shadow: 0 6px 20px rgba(59,130,246,0.4);
            min-width: 280px; max-width: 340px;
            transition: transform 0.1s;
        }
        .btn-big:active { transform: scale(0.96); }
        /* 次要大按钮：锁定态第二个按钮（切换对话，不进控制）—— 比主按钮小/暗一档 */
        .btn-big-secondary {
            background: linear-gradient(135deg, #f59e0b, #d97706);
            box-shadow: 0 4px 14px rgba(245,158,11,0.35);
            padding: 20px 28px; font-size: 18px; min-width: 240px; max-width: 320px;
        }
        .lock-hint { color: #94a3b8; font-size: 13px; opacity: 0.7; }

        /* ── 调速滑条 ── */
        .speed-row {
            display: flex; align-items: center; gap: 10px;
            margin: 5px 0; padding: 5px 12px;       /* 更紧凑 */
            background: rgba(255,255,255,0.04);
            border: 1px solid rgba(255,255,255,0.1);
            border-radius: 10px; max-width: 320px;
        }
        .speed-label { font-size: 13px; color: #94a3b8; min-width: 56px; }
        .speed-val { font-size: 13px; color: #4ade80; font-weight: 700; min-width: 44px; text-align: right; }
        input[type="range"] {
            flex: 1; -webkit-appearance: none; appearance: none;
            height: 6px; border-radius: 3px;
            background: linear-gradient(90deg, #4ade80, #facc15, #ef4444);
            outline: none; touch-action: none;
        }
        input[type="range"]::-webkit-slider-thumb {
            -webkit-appearance: none; appearance: none;
            width: 22px; height: 22px; border-radius: 50%;
            background: #fff; border: 2px solid #3b82f6;
            cursor: pointer; box-shadow: 0 2px 6px rgba(0,0,0,0.3);
        }
        input[type="range"]::-moz-range-thumb {
            width: 22px; height: 22px; border-radius: 50%;
            background: #fff; border: 2px solid #3b82f6;
            cursor: pointer; box-shadow: 0 2px 6px rgba(0,0,0,0.3);
        }
        .light-panel { width: 100%; max-width: 320px; margin-top: 12px; padding-top: 12px;
            border-top: 1px solid rgba(255,255,255,0.18); font-size: 14px; }
        .light-controls { margin: 0; padding: 0; min-width: 0; border: 0; }
        .light-row { display: flex; align-items: center; gap: 12px; min-height: 40px; }
        .light-row label { display: flex; align-items: center; gap: 8px; }
        .light-row input[type="color"] { width: 44px; height: 32px; padding: 2px;
            border: 1px solid #a3a3a3; border-radius: 4px; background: transparent; }
        .light-row input[type="range"] { min-width: 0; }
        .light-row select { min-width: 0; flex: 1; padding: 6px; border-radius: 4px;
            background: #262626; color: #fff; border: 1px solid #a3a3a3; }
        #lightPanel [hidden] { display: none; }
        #lightPanel :focus-visible { outline: 2px solid #8de9ff; outline-offset: 3px; }
        #lightPanel input { accent-color: #85d9ef; }
        #lightPanel input[type=range] { width: 0; flex: 1; height: 42px; }
        #lightPanel select { font-size: 16px; min-height: 40px; }
        #lightPanel label { min-height: 44px; }
        #lightOn { width: 22px; height: 22px; margin: 0; }
        #lightColor { width: 58px; height: 38px; }
        #lightBrightnessVal, #lightSpeedVal { width: 40px; text-align: right; font-variant-numeric: tabular-nums; }
        #lightStatus { min-height: 20px; font-size: 12px; color: #bdbdbd; overflow-wrap: anywhere; }
    </style>
</head>
<body>
    <h1 style="font-size:1.2em;margin:0 0 16px 0;color:#fff;">🚗 视觉小车</h1>

    <!-- ═══════ 锁定态（默认）：两个按钮 ═══════ -->
    <!--
        设计原则：打断/唤醒是个"轻量语音动作"，不强制进控制模式。
        控制模式会停用语音协议 5 分钟（5 分钟里语音全静），
        如果用户只是想打断/唤醒，进控制模式反而是过度的——白白关掉语音、
        还得 5 分钟后再手动退出。
        所以"🎙 切换对话"独立放在锁定态，进不进控制页都能用。
        控制态里如果想打断，可以用板载 BOOT 键（GPIO0，按下接地）。
    -->
    <div id="lockedView">
        <button class="btn-big" id="btnEnterCtrl">
            🎮 进入控制页面<br>
            <span style="font-size:13px;opacity:0.85;font-weight:400">（语音停用，屏幕显示表情）</span>
        </button>
        <button class="btn-big btn-big-secondary" onclick="location.href='/cam'">
            📷 图传遥控<br>
            <span style="font-size:13px;opacity:0.85;font-weight:400">（实时摄像头画面 + 方向遥控）</span>
        </button>
        <div class="lock-hint" id="lockHint" style="display:none">
            当前已连接，可点击上方按钮进入控制
        </div>
    </div>

    <!-- ═══════ 控制态（点击进入后）：完整遥控 UI ═══════ -->
    <div id="controlView" hidden>

        <div class="state-bar">
            <div class="dot" id="dot"></div>
            <span id="stateText">连接中...</span>
        </div>

        <!-- 大表情脸：跟随动作/状态实时变脸（参考 YYXC） -->
        <div class="face" id="faceEmoji">🛰️</div>

        <!-- 调速滑条：限最大占空比（防止 300mAh 电池顶不住 + 给孩子低速档） -->
        <div class="speed-row">
            <span class="speed-label">🐢 速度</span>
            <input type="range" id="speedSlider" min="30" max="100" value="100" step="5">
            <span class="speed-val" id="speedVal">100%</span>
        </div>
        <div class="speed-row" style="flex-wrap:wrap;row-gap:0">
            <label class="speed-label" for="decorSpeed">装饰动作</label>
            <input type="range" id="decorSpeed" min="30" max="55" step="5" value="30" disabled
                   style="min-width:0;padding:17px 0;background-clip:content-box;box-sizing:content-box" aria-describedby="decorStatus">
            <output class="speed-val" id="decorVal" for="decorSpeed">--</output>
            <small id="decorStatus" role="status" style="flex-basis:100%;color:#94a3b8">读取中</small>
        </div>

        <!-- 屏幕显示模式（NVS 断电保持）：
             表情 = 原来的 RoboEyes/时钟；对话文字 = OLED 滚动播放对话内容 -->
        <div class="speed-row">
            <span class="speed-label">🖥 屏幕</span>
            <button class="btn" id="btnModeEmotion" style="flex:1;padding:6px 0;">表情</button>
            <button class="btn" id="btnModeText" style="flex:1;padding:6px 0;">对话文字</button>
        </div>

        <!-- 自定义唤醒词（MultiNet）：
             页面只填中文，拼音由设备端用内置拼音表自动生成（esp_mn 只吃拼音，
             传中文会在 phrase_init_from_phoneme_cn 里空指针 → 开机无限重启）。 -->
        <details id="wakePanel" style="margin-top:6px;background:rgba(255,255,255,0.04);border:1px solid rgba(255,255,255,0.1);border-radius:10px;padding:8px 12px;">
            <summary style="cursor:pointer;font-size:14px;opacity:0.85;">🗣 自定义唤醒词</summary>
            <div style="margin-top:10px;">
                <label style="display:flex;flex-direction:column;gap:4px;font-size:12px;opacity:0.75;">
                    唤醒词（中文）
                    <input type="text" id="inpWake" maxlength="10" placeholder="例如 你好小车"
                           style="width:100%;box-sizing:border-box;padding:9px 10px;border-radius:8px;border:1px solid rgba(255,255,255,0.18);background:rgba(0,0,0,0.35);color:#fff;font-size:15px;">
                </label>
                <label style="display:flex;flex-direction:column;gap:4px;font-size:12px;opacity:0.75;margin-top:10px;">
                    <span>灵敏度 <span id="wakeThVal" style="opacity:0.95;font-weight:600;">8</span>（越小越敏感）</span>
                    <input type="range" id="wakeTh" min="1" max="99" step="1" value="8">
                </label>
                <button class="btn" id="btnWakeSave" style="width:100%;padding:10px 18px;font-size:14px;margin-top:10px;border-radius:8px;">保存唤醒词</button>
                <div id="wakeStatus" style="margin-top:8px;font-size:12px;opacity:0.7;line-height:1.6;min-height:18px;"></div>
            </div>
        </details>

        <!-- 接线修正（折叠面板，方向反了就勾选对应项） -->
        <details id="calibPanel" style="margin-top:6px;background:rgba(255,255,255,0.04);border:1px solid rgba(255,255,255,0.1);border-radius:8px;padding:6px 12px;">
            <summary style="cursor:pointer;font-size:14px;opacity:0.85;">🔧 接线修正（方向反了就勾选）</summary>
            <div style="margin-top:8px;font-size:13px;line-height:1.9;">
                <label style="display:block;cursor:pointer;"><input type="checkbox" id="cbSwapLr"> 左右电机对调（物理位置反了）</label>
                <label style="display:block;cursor:pointer;"><input type="checkbox" id="cbInvL"> 左电机正反转反（inv_l）</label>
                <label style="display:block;cursor:pointer;"><input type="checkbox" id="cbInvR"> 右电机正反转反（inv_r）</label>
                <div id="calibStatus" style="margin-top:6px;font-size:12px;opacity:0.7;"></div>
                <div style="font-size:11px;opacity:0.55;margin-top:4px;">勾选即生效（无需保存按钮），自动写入 NVS，重启后保留</div>
            </div>
        </details>

        <!-- 距离保护（VL53L0X 防碰撞/防跌落）：阈值单位 mm，用户自己填 -->
        <details id="distPanel" style="margin-top:6px;background:rgba(255,255,255,0.04);border:1px solid rgba(255,255,255,0.1);border-radius:10px;padding:8px 12px;">
            <summary style="cursor:pointer;font-size:14px;opacity:0.85;">📏 距离保护（单位 mm）</summary>
            <div style="margin-top:10px;">
                <div style="display:grid;grid-template-columns:1fr 1fr;gap:8px;">
                    <label style="display:flex;flex-direction:column;gap:4px;font-size:12px;opacity:0.75;">
                        碰撞阈值 ≤
                        <input type="number" id="inpObstacle" min="20" max="2000" step="10" value="90" inputmode="numeric"
                               style="width:100%;box-sizing:border-box;padding:9px 10px;border-radius:8px;border:1px solid rgba(255,255,255,0.18);background:rgba(0,0,0,0.35);color:#fff;font-size:15px;">
                    </label>
                    <label style="display:flex;flex-direction:column;gap:4px;font-size:12px;opacity:0.75;">
                        跌落阈值 ≥
                        <input type="number" id="inpFall" min="30" max="8000" step="10" value="450" inputmode="numeric"
                               style="width:100%;box-sizing:border-box;padding:9px 10px;border-radius:8px;border:1px solid rgba(255,255,255,0.18);background:rgba(0,0,0,0.35);color:#fff;font-size:15px;">
                    </label>
                </div>
                <button class="btn" id="btnDistSave" style="width:100%;padding:10px 18px;font-size:14px;margin-top:10px;border-radius:8px;">保存阈值</button>
                <!-- ⚠️ 固定高度 + 每行 nowrap：读数/状态文字变长时只在该行末尾省略，
                     绝不能把面板撑高 —— 否则页面会一抽一抽地变长、甚至被顶宽 -->
                <!-- ⚠️ 拆成三行 + max-width:100%：原来第二行一整条
                     "进≤X / 出>Y ｜ 跌落≥Z ｜ st=N ｜ 9ms前 ｜ 22fps"，
                     读数每 0.25s 刷新一次，长度随位数变化（9ms→1234ms、30fps→9fps）
                     会把面板顶宽、页面跟着横向抖。拆开后每行都短且都有 max-width 兜底。 -->
                <div id="distStatus" style="margin-top:10px;padding:8px 10px;border-radius:8px;background:rgba(0,0,0,0.28);font-size:12px;line-height:1.6;height:78px;box-sizing:border-box;overflow:hidden;max-width:100%;">
                    <div style="white-space:nowrap;overflow:hidden;text-overflow:ellipsis;max-width:100%;">
                        <span id="distState" style="font-weight:600;">● --</span>
                        <span> ｜ </span><span id="distMm">--</span>
                        <span> ｜ 前进 </span><span id="distBlock">--</span>
                    </div>
                    <div style="white-space:nowrap;overflow:hidden;text-overflow:ellipsis;opacity:0.65;max-width:100%;">
                        <span>进≤</span><span id="distObs">--</span><span> / 出></span><span id="distExit">--</span><span> ｜跌落≥</span><span id="distFall">--</span>
                    </div>
                    <div style="white-space:nowrap;overflow:hidden;text-overflow:ellipsis;opacity:0.65;max-width:100%;">
                        <span id="distMeta">—</span>
                    </div>
                </div>
                <div style="font-size:11px;opacity:0.5;margin-top:6px;line-height:1.6;">保存立即生效并写入 NVS，重启保留；读数每 0.25s 刷新</div>
            </div>
        </details>

        <!-- 差速实时可视化：左条=左轮 右条=右轮（绿=前进 橙=后退，和固件同款 mixer） -->
        <div class="drive-row">
            <div class="wheelcol">
                <div class="wheeltag">L</div>
                <div class="wheelbar"><div class="midline"></div><div class="fill" id="fillL"></div></div>
                <div class="wheelval" id="valL">0</div>
            </div>
            <div class="wheelcol">
                <div class="wheeltag">R</div>
                <div class="wheelbar"><div class="midline"></div><div class="fill" id="fillR"></div></div>
                <div class="wheelval" id="valR">0</div>
            </div>
        </div>

        <!-- 舵机右摇杆已删除：本板无舵机（图传看画面） -->

        <div class="actions">
            <!-- ⚠️ 不要同时绑 touch* 和 mouse*：移动端 touchend 之后浏览器还会补发
                 mousedown/mouseup，序列变成 touchstart→down、touchend→up(停车)、
                 mousedown→又起步 → 用户看到"松手后又窜一下"。统一走 Pointer Events。 -->
            <button class="btn action" id="btnFwd">⬆️ 前进</button>
            <button class="btn action" id="btnBwd">⬇️ 后退</button>
            <button class="btn action" id="btnL">⬅️ 左转</button>
            <button class="btn action" id="btnR">➡️ 右转</button>
            <button class="btn stop"  id="btnStop" onclick="stopCar()">🛑 立即停止</button>
        </div>

        <div class="session-timer" id="sessionTimer"></div>

        <!-- 退出控制模式按钮（仅控制模式激活时显示）：恢复语音 + 屏幕恢复待机时钟 -->
        <button class="btn" id="btnExitCtrl" style="display:none;background:linear-gradient(135deg,#ef4444,#b91c1c);margin-top:6px;padding:10px 22px;width:auto;font-size:14px;">
            ⏏️ 退出控制（恢复语音 + 待机时钟）
        </button>

    </div><!-- /controlView -->

    <section id="followPanel" class="light-panel" aria-label="绿色跟随" hidden>
        <div class="light-row"><strong>绿色跟随</strong></div>
        <div class="light-row">
            <label>运行时长 <input type="number" id="followDuration" min="30" max="120" step="1" value="60" style="width:70px"> 秒</label>
            <label><input type="checkbox" id="followObserve"> 只检测不动车</label>
        </div>
        <div class="light-row">
            <button class="btn" id="followStart" disabled>开始跟随</button>
            <button class="btn" id="followStop" disabled>停止跟随</button>
        </div>
        <div id="followStatus" role="status" aria-live="polite">正在读取状态...</div>
    </section>

    <section id="lightPanel" class="light-panel" aria-label="彩灯" hidden>
        <fieldset id="lightControls" class="light-controls" disabled>
            <div class="light-row">
                <label><input type="checkbox" id="lightOn" role="switch"> 彩灯</label>
                <label style="margin-left:auto;">颜色 <input type="color" id="lightColor" value="#ffffff"></label>
            </div>
            <div id="lightModeRow" class="light-row" hidden>
                <label for="lightMode">灯效</label>
                <select id="lightMode" disabled>
                    <option value="steady">常亮</option>
                    <option value="breathe">呼吸</option>
                    <option value="chase">追逐</option>
                    <option value="rainbow">彩虹渐变</option>
                    <option value="candle">烛光</option>
                    <option value="rhythm">音频律动</option>
                </select>
            </div>
            <div class="light-row">
                <label for="lightBrightness">亮度</label>
                <input type="range" id="lightBrightness" min="0" max="100" step="1" value="20">
                <output id="lightBrightnessVal" for="lightBrightness">20%</output>
            </div>
            <div id="lightSpeedRow" class="light-row" hidden>
                <label for="lightSpeed" id="lightSpeedLabel">速度</label>
                <input type="range" id="lightSpeed" min="0" max="100" value="50">
                <output id="lightSpeedVal" for="lightSpeed">50%</output>
            </div>
        </fieldset>
        <div id="lightStatus" role="status" aria-live="polite">连接中...</div>
    </section>

<script>
(function(){
    'use strict';
    const hasMotors = document.body?.dataset.motors !== 'false';

    // 禁长按菜单 / 双指缩放（iOS Safari）
    document.addEventListener('contextmenu', e => e.preventDefault());
    document.addEventListener('selectstart', e => e.preventDefault());
    document.addEventListener('gesturestart', e => e.preventDefault());
    // 双击缩放交给 CSS touch-action: manipulation（比 JS 拦 touchend 安全，
    // 后者会吞掉"停止"按钮快速连点的 click）

    // ── 状态 ──
    let ws = null;
    let sessionActive = false;
    let controlMode = false;  // 用户主动进入的"控制模式"（绕过 ses 检查 + 禁用对话）
    let sessionEndSec = 0;
    let controlEndSec = 0;
    let serverTimeOffsetSec = 0;
    let reconnectDelay = 1000;
    // 动作按钮的 300ms 重发：⚠️ 必须绑定"按下那一刻的 socket"（actSock）。
    //   只判断外层 ws 的话，断线重连后定时器会继续往新连接发 act → 没人按
    //   车也一直前进（手机锁屏/切 Wi-Fi 就会触发）。
    let actTimer = null;
    let actSock = null;
    let actionSeq = 0, driveStamp = null, reconnectTimer = null;
    const pressedPointers = new Set();   // 正在按住的按钮 pointerId（去重 + 兜底）
    let speedTouched = false;            // 用户是否已在本页拖过速度滑条

    // ── DOM ──
    const $dot = document.getElementById('dot');
    const $stateText = document.getElementById('stateText');
    const $sessionTimer = document.getElementById('sessionTimer');
    // 舵机右摇杆已删除（本板无舵机）
    const $btns = ['btnFwd','btnBwd','btnL','btnR','btnStop'].map(id => document.getElementById(id));
    const $btnEnterCtrl = document.getElementById('btnEnterCtrl');

    // ── 表情脸 + 差速条 DOM ──
    const $face = document.getElementById('faceEmoji');
    const $fillL = document.getElementById('fillL');
    const $fillR = document.getElementById('fillR');
    const $valL = document.getElementById('valL');
    const $valR = document.getElementById('valR');

    // ── 大表情脸（动作/状态实时变脸，参考 YYXC）──
    let lastFace = '';
    let lastFaceAt = 0;
    let facePending = '';
    let faceTimer = null;
    // ⚠️ 变脸要便宜（动作/状态变化都会调）：
    //   ① emoji 变了才动 DOM；② 130ms 内不重复触发动画（转向时
    //   faceForDrive 会在阈值附近来回切，原来每帧重启动画）；
    //   ③ 用 Web Animations 代替 "void offsetWidth"（那是强制同步重排，
    //   配 .face 的 drop-shadow filter 每帧重新栅格化 → 手机掉帧的主因）。
    function applyFace(emoji) {
        $face.textContent = emoji;
        if (typeof $face.animate === 'function') {
            $face.animate(
                [{transform: 'scale(1)'},
                 {transform: 'scale(1.2) rotate(-6deg)'},
                 {transform: 'scale(1)'}],
                {duration: 320, easing: 'ease-out'});
        } else {
            $face.classList.remove('pop');
            $face.classList.add('pop');
        }
    }
    function setFace(emoji) {
        if (emoji === lastFace && !facePending) return;   // 已经是目标脸
        const now = Date.now();
        const wait = 130 - (now - lastFaceAt);
        if (wait > 0) {
            // 尾随节流：窗口内只记"最后一个"，到期必补。
            //   原来是丢弃式 —— 快进后立刻松手，forceStop 的 😌 落在窗口里
            //   被丢掉，脸就一直停在 😆。
            facePending = emoji;
            if (!faceTimer) {
                faceTimer = setTimeout(() => {
                    faceTimer = null;
                    const p = facePending;
                    facePending = '';
                    if (p) setFace(p);
                }, wait);
            }
            return;
        }
        facePending = '';
        lastFace = emoji;
        lastFaceAt = now;
        applyFace(emoji);
    }

    // ── 差速可视化：和固件 Motor2WD::Drive 同款 mixer（expo + 等比缩放）──
    function expoJs(v) {
        const a = Math.min(100, Math.abs(v));
        const a3 = a * a / 100 * a / 100;
        const e = (a3 * 40 + a * 60) / 100;
        return v < 0 ? -e : e;
    }
    function mixerJs(steer, throttle) {
        if (throttle > -3 && throttle < 3) throttle = 0;
        if (steer > -5 && steer < 5) steer = 0;
        const s = expoJs(steer);
        let vl = throttle + s, vr = throttle - s;
        const m = Math.max(Math.abs(vl), Math.abs(vr));
        if (m > 100) { vl = vl * 100 / m; vr = vr * 100 / m; }
        return { vl: Math.round(vl), vr: Math.round(vr) };
    }
    // 只写合成属性（transform），并且值没变就不碰 DOM —— 这个函数被 40Hz 调用
    function updateBars(vl, vr) {
        const arr = [vl, vr];
        for (let i = 0; i < 2; i++) {
            const f = (i === 0) ? $fillL : $fillR;
            const valEl = (i === 0) ? $valL : $valR;
            const v = arr[i];
            const s = Math.min(100, Math.abs(v)) / 100;
            const nf = 'scaleY(' + s.toFixed(3) + ')';
            if (f._tf !== nf) { f._tf = nf; f.style.transform = nf; }
            const rev = v < 0;
            if (f._rev !== rev) { f._rev = rev; f.classList.toggle('rev', rev); }
            if (valEl._v !== v) { valEl._v = v; valEl.textContent = v; }
        }
    }
    // 动作 → 表情脸
    function faceForDrive(steer, throttle) {
        if (throttle > 15) return '😆';       // 前进
        if (throttle < -15) return '🤔';      // 后退
        if (steer < -15 || steer > 15) return '😏';  // 转向
        return '😌';                          // 停
    }

    // ── 状态显示 ──
    // devState 供其它定时器判断"此刻设备正在说话/在听"，避免在音频关键期
    //   继续往设备塞 WS 轮询（每次轮询都会唤醒 httpd 任务）。
    let devState = 'idle';
    function setUiState(name) {
        devState = name || 'idle';
        $dot.className = 'dot ' + (name || 'connecting');
        const labels = {idle:'待机', listening:'在听...', speaking:'在说话', connecting:'连接中', error:'连接断开'};
        $stateText.textContent = labels[name] || name;
        // 状态联动表情脸（不覆盖行驶中的脸：行驶时由 faceForDrive 管）
        if (name === 'connecting') setFace('🛰️');
        else if (name === 'error') setFace('😵');
        else if (name === 'listening') setFace('👂');
        else if (name === 'speaking') setFace('💬');
    }

    // ── 视图切换（锁定态 / 控制态）──
    //   默认 lockedView：只显示一个"进入控制"按钮
    //   进入控制后 controlView：完整遥控 UI
    const $lockedView = document.getElementById('lockedView');
    const $controlView = document.getElementById('controlView');
    const $lockHint = document.getElementById('lockHint');
    let viewWasControl = false;   // 上一次应用视图时的控制态（只在"控制→锁定"时释放）
    function applyViewMode() {
        if (!hasMotors) {
            $lockedView.hidden = false;
            $controlView.hidden = false;
            return;
        }
        if (controlMode) {
            $lockedView.hidden = true;
            $controlView.hidden = false;
        } else {
            if (viewWasControl) releaseAll();
            $lockedView.hidden = false;
            $controlView.hidden = true;
        }
        viewWasControl = controlMode;
    }

    // ── 调速滑条：30~100% 限制最大油门/转向幅度 ──
    //   默认 100%；用户调到 50% → 摇杆满推只发 50% 给设备
    //   持久化到 localStorage，重启浏览器后保留
    if (hasMotors) {
        const slider = document.getElementById('decorSpeed');
        const value = document.getElementById('decorVal');
        const status = document.getElementById('decorStatus');
        async function syncDecoration(pct) {
            slider.disabled = true;
            try {
                const response = await fetch('/api/decoration_speed', pct === undefined ? {cache:'no-store'} : {
                    method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify({pct})
                });
                if (!response.ok) throw Error();
                const saved = (await response.json()).pct;
                if (!Number.isInteger(saved) || saved < 30 || saved > 55 || saved % 5) throw Error();
                slider.value = saved;
                value.textContent = saved + '%';
                status.textContent = '说话轻摆最低速度 · 受全局限速影响';
                slider.disabled = false;
            } catch {
                value.textContent = '--';
                status.textContent = '未能确认设置，请刷新重试';
            }
        }
        slider.addEventListener('input', () => { value.textContent = slider.value + '%'; });
        slider.addEventListener('change', () => {
            status.textContent = '保存中';
            syncDecoration(Number(slider.value));
        });
        syncDecoration();
    }

    const $speedSlider = document.getElementById('speedSlider');
    const $speedVal = document.getElementById('speedVal');
    let maxSpeedPct = parseInt(localStorage.getItem('maxSpeedPct') || '100', 10);
    if (maxSpeedPct < 30) maxSpeedPct = 30;
    if (maxSpeedPct > 100) maxSpeedPct = 100;
    $speedSlider.value = maxSpeedPct;
    $speedVal.textContent = maxSpeedPct + '%';
    // ⚠️ 滑条拖动时**不能**每个 input 事件都 POST：一次拖动 = 十几个请求，
    //   每个请求在设备端都写一次 NVS（flash 擦写期间整核停顿）→ 正好卡在
    //   遥控/语音上，还平白磨损 flash。这里只即时更新 UI/localStorage，
    //   300ms 无动作后才把最终值推给设备。
    let speedPushTimer = null;
    let speedPushed = null;
    function pushMaxSpeed() {
        if (speedPushed === maxSpeedPct) return;
        speedPushed = maxSpeedPct;
        fetch('/api/max_speed', {
            method: 'POST',
            headers: {'Content-Type': 'application/json'},
            body: JSON.stringify({pct: maxSpeedPct})
        }).catch(() => { speedPushed = null; });
    }
    $speedSlider.addEventListener('input', e => {
        maxSpeedPct = parseInt(e.target.value, 10);
        speedTouched = true;   // 用户已表达意图：页面加载的 GET 不许再覆盖
        $speedVal.textContent = maxSpeedPct + '%';
        localStorage.setItem('maxSpeedPct', maxSpeedPct);   // 本地缓存：打开页面立即生效
        if (speedPushTimer) clearTimeout(speedPushTimer);
        speedPushTimer = setTimeout(() => { speedPushTimer = null; pushMaxSpeed(); }, 300);
    });
    $speedSlider.addEventListener('change', () => {
        if (speedPushTimer) { clearTimeout(speedPushTimer); speedPushTimer = null; }
        pushMaxSpeed();
    });

    // 打开页面时以设备端那一份为准（断电保持的值），覆盖本地缓存
    if (hasMotors) fetch('/api/max_speed').then(r => r.json()).then(d => {
        if (d && typeof d.pct === 'number') {
            // ⚠️ 用户在 GET 返回前已经拖过滑条 → 以用户为准。
            //   否则这里会把 maxSpeedPct/speedPushed 一起覆盖成设备旧值，
            //   之后 pushMaxSpeed 里 speedPushed===maxSpeedPct 直接 return，
            //   滑条显示 50% 而设备端永远是 100%。
            if (speedTouched) return;
            maxSpeedPct = d.pct;
            speedPushed = maxSpeedPct;   // 设备端已有这个值，别再多写一次 NVS
            $speedSlider.value = maxSpeedPct;
            $speedVal.textContent = maxSpeedPct + '%';
            localStorage.setItem('maxSpeedPct', maxSpeedPct);
        }
    }).catch(() => {});

    // ── 屏幕显示模式（🖥 屏幕：表情 / 对话文字）──
    //   只是个开关，值由设备端存 NVS（断电保持）；OLED 侧在收到新消息时开始
    //   滚动播放，新消息直接打断上一条（播放状态下下发同一条互不干扰）。
    const $btnModeEmotion = document.getElementById('btnModeEmotion');
    const $btnModeText    = document.getElementById('btnModeText');
    let chatTextMode = false;
    function paintChatMode() {
        if (!$btnModeEmotion || !$btnModeText) return;
        // 选中的高亮、未选中的压暗（只改 opacity/shadow，不碰 .btn 的 disabled）
        $btnModeEmotion.style.opacity   = chatTextMode ? '0.42' : '1';
        $btnModeEmotion.style.boxShadow = chatTextMode ? 'none' : '0 2px 6px rgba(0,0,0,0.2)';
        $btnModeText.style.opacity      = chatTextMode ? '1' : '0.42';
        $btnModeText.style.boxShadow    = chatTextMode ? '0 2px 6px rgba(0,0,0,0.2)' : 'none';
    }
    function postChatMode(text) {
        if (chatTextMode === text) return;      // 重复点击不写 NVS（flash 擦写很贵）
        chatTextMode = text;
        paintChatMode();
        fetch('/api/chat_mode', {
            method: 'POST',
            headers: {'Content-Type': 'application/json'},
            body: JSON.stringify({text: text ? 1 : 0})
        }).catch(() => {});     // 失败不回滚：下次进页面会以设备端的值重新同步
    }
    if ($btnModeEmotion) $btnModeEmotion.addEventListener('click', () => postChatMode(false));
    if ($btnModeText)    $btnModeText.addEventListener('click',    () => postChatMode(true));
    paintChatMode();
    if (hasMotors) fetch('/api/chat_mode').then(r => r.json()).then(d => {
        if (d && typeof d.text !== 'undefined') { chatTextMode = !!d.text; paintChatMode(); }
    }).catch(() => {});

    // ── 倒计时 ──
    function tickSessionTimer() {
        if (!hasMotors) return;
        // 控制模式：完整 UI + 倒计时
        if (controlMode) {
            const nowSec = Math.floor(Date.now()/1000) + serverTimeOffsetSec;
            const remain = Math.max(0, controlEndSec - nowSec);
            const min = Math.floor(remain / 60);
            const sec = Math.floor(remain % 60);
            $btns.forEach(b => b.disabled = false);
            $sessionTimer.textContent = '🎮 控制模式 剩余 ' + min + ':' + String(sec).padStart(2,'0');
            $sessionTimer.className = 'session-timer' + (remain < 30 ? ' warn' : '');
            const $exit = document.getElementById('btnExitCtrl');
            if ($exit) $exit.style.display = 'inline-block';
            return;
        }
        const $exit = document.getElementById('btnExitCtrl');
        if ($exit) $exit.style.display = 'none';
        $sessionTimer.textContent = '';
        $sessionTimer.className = 'session-timer';
        $btns.forEach(b => b.disabled = true);
        // 锁定态提示：连接成功 → 提示可点击
        if ($lockHint) $lockHint.style.display = (ws && ws.readyState === 1) ? 'block' : 'none';
    }
    setInterval(tickSessionTimer, 1000);

    // ── 控制模式入口 ──
    function enterControlMode() {
        if (!ws || ws.readyState !== 1) return;
        ws.send(JSON.stringify({t:'control_enter'}));
        // 本地立刻切视图 + 解锁（不等 server 回 state，体验更顺）
        controlMode = true;
        sessionActive = true;
        controlEndSec = (Math.floor(Date.now()/1000) + 300) + serverTimeOffsetSec;
        applyViewMode();
        tickSessionTimer();
    }
    function exitControlMode() {
        if (ws && ws.readyState === 1) {
            // 先停车再退出，防止退出后车继续跑
            ws.send(JSON.stringify({t:'joy', s:0, th:0}));
            ws.send(JSON.stringify({t:'stop'}));
            ws.send(JSON.stringify({t:'control_exit'}));
        }
        controlMode = false;
        applyViewMode();
        tickSessionTimer();
    }
    $btnEnterCtrl.addEventListener('click', enterControlMode);
    $btnEnterCtrl.addEventListener('touchend', e => { e.preventDefault(); enterControlMode(); });

    // ── 自定义唤醒词（2026-11-10，控制态里的折叠面板）──
    //   页面只填中文，拼音由设备用内置表生成；保存写 NVS，**重启后生效**。
    const $inpWake = document.getElementById('inpWake');
    const $wakeTh = document.getElementById('wakeTh');
    const $wakeThVal = document.getElementById('wakeThVal');
    const $wakeStatus = document.getElementById('wakeStatus');
    function loadWake() {
        if (!$inpWake) return;
        fetch('/api/wakeword').then(r => r.json()).then(j => {
            if (!j.multinet) {
                $wakeStatus.textContent = '当前固件没有多命令词模型，不支持自定义唤醒词';
                $inpWake.disabled = true;
                return;
            }
            $inpWake.value = j.display || '';
            $wakeTh.value = j.threshold;
            $wakeThVal.textContent = j.threshold;
            $wakeStatus.textContent = '改完点保存，然后给车断电重启才生效';
        }).catch(() => {});
    }
    if ($inpWake) {
        $wakeTh.addEventListener('input', () => { $wakeThVal.textContent = $wakeTh.value; });
        document.getElementById('btnWakeSave').addEventListener('click', () => {
            const d = ($inpWake.value || '').trim();
            if (!d) { $wakeStatus.textContent = '请填写中文唤醒词'; return; }
            $wakeStatus.textContent = '保存中...';
            fetch('/api/wakeword', {
                method: 'POST',
                headers: {'Content-Type': 'application/json'},
                body: JSON.stringify({display: d, threshold: parseInt($wakeTh.value, 10)})
            }).then(r => r.text())
              .then(t => { $wakeStatus.textContent = t; })
              .catch(() => { $wakeStatus.textContent = '保存失败'; });
        });
        loadWake();
    }

    // ── 退出控制模式按钮 ──
    const $btnExitCtrl = document.getElementById('btnExitCtrl');
    if ($btnExitCtrl) {
        $btnExitCtrl.addEventListener('click', () => { exitControlMode(); });
        $btnExitCtrl.addEventListener('touchend', e => { e.preventDefault(); exitControlMode(); });
    }

    // ── 接线修正：勾选即发送 set_motor_calib ──
    const $cbSwapLr = document.getElementById('cbSwapLr');
    const $cbInvL = document.getElementById('cbInvL');
    const $cbInvR = document.getElementById('cbInvR');
    const $calibStatus = document.getElementById('calibStatus');

    function sendCalib() {
        if (!ws || ws.readyState !== 1) return;
        const payload = {t:'set_motor_calib', swap_lr: $cbSwapLr.checked ? 1 : 0,
                         inv_l: $cbInvL.checked ? 1 : 0, inv_r: $cbInvR.checked ? 1 : 0};
        ws.send(JSON.stringify(payload));
        $calibStatus.textContent = '✓ 已生效 (' + JSON.stringify(payload) + ')';
    }
    $cbSwapLr.addEventListener('change', sendCalib);
    $cbInvL.addEventListener('change', sendCalib);
    $cbInvR.addEventListener('change', sendCalib);

    // 页面加载时拉一次当前 motor 配置（通过 /api/motor_calib）
    if (hasMotors) fetch('/api/motor_calib').then(r => r.json()).then(c => {
        if (c.error) return;
        $cbSwapLr.checked = !!c.swap_lr;
        $cbInvL.checked = !!c.inv_l;
        $cbInvR.checked = !!c.inv_r;
        $calibStatus.textContent = '当前: swap=' + c.swap_lr + ' inv_l=' + c.inv_l + ' inv_r=' + c.inv_r;
    }).catch(() => {});

    // ── 距离保护：两个阈值（单位 mm）+ 实时读数 ──
    const $inpObstacle = document.getElementById('inpObstacle');
    const $inpFall = document.getElementById('inpFall');
    const $btnDistSave = document.getElementById('btnDistSave');
    const $distStatus = document.getElementById('distStatus');
    // ⚠️ 只改 textContent，不要每帧 innerHTML：原来 8 帧/秒重建整块 DOM，
    //   手机浏览器要重新解析 HTML + 重排布局，主线程被占住 →
    //   摇杆 touchmove 事件排队 → 体感"控制页面很卡、遥控延迟大"（2026-10-19 实测）。
    const $distState = document.getElementById('distState');
    const $distMm = document.getElementById('distMm');
    const $distBlock = document.getElementById('distBlock');
    const $distMeta  = document.getElementById('distMeta');
    const $distObs   = document.getElementById('distObs');
    const $distExit  = document.getElementById('distExit');
    const $distFall  = document.getElementById('distFall');

    // 用户正在输/刚保存时不回写输入框 —— 否则每 0.3s 一次的读数帧会把
    // 正在敲的数字刷掉，看起来就是"保存/输入时闪一下"。
    let distEditUntil = 0;
    const markDistEditing = () => { distEditUntil = Date.now() + 2500; };
    [$inpObstacle, $inpFall].forEach(el => {
        if (!el) return;
        el.addEventListener('focus', markDistEditing);
        el.addEventListener('input', markDistEditing);
        el.addEventListener('keydown', markDistEditing);
    });

    function sendDistCfg() {
        if (!ws || ws.readyState !== 1) { if ($distStatus) $distStatus.textContent = '⚠️ 未连接'; return; }
        const obs = parseInt($inpObstacle.value, 10) || 0;
        const fal = parseInt($inpFall.value, 10) || 0;
        if (obs <= 0 || fal <= 0 || fal <= obs) {
            if ($distStatus) $distStatus.textContent = '⚠️ 两个值都要 >0，且跌落阈值必须大于碰撞阈值';
            return;
        }
        ws.send(JSON.stringify({t:'dist_cfg', obstacle_mm:obs, fall_mm:fal}));
        markDistEditing();          // 回传帧不要改写刚提交的两个框
        if ($distStatus) $distStatus.textContent = '✓ 已保存：碰撞 ≤' + obs + 'mm，跌落 ≥' + fal + 'mm';
    }
    if ($btnDistSave) {
        $btnDistSave.addEventListener('click', sendDistCfg);
        $btnDistSave.addEventListener('touchend', e => { e.preventDefault(); sendDistCfg(); });
    }
    // 每 250ms 拉一次状态（只走 WS，不占 httpd）。
    //   ⚠️ 别为了"更灵敏"压到 100ms 级：2026-10-19 实测 120ms 时，
    //      手机端每秒要处理 8 帧 JSON + 重排，摇杆 touchmove 被主线程排队，
    //      体感就是"控制页面很卡、遥控延迟大"；设备侧也在小智说话时被
    //      额外的 WS 往返打断。250ms + 只改 textContent 才是稳的组合。
    //   设备正在 TTS 期间直接跳过轮询，把 CPU/WiFi 让给音频。
    //   ⚠️ 面板收起时完全不轮询（摇杆时面板基本都是收起的）——
    //      这样开车时设备侧一条多余 WS 包都不收，遥控最顺。
    let distPollOn = false;
    const $distPanelEl = document.getElementById('distPanel');
    if ($distPanelEl) {
        distPollOn = !!$distPanelEl.open;
        $distPanelEl.addEventListener('toggle', () => {
            distPollOn = !!$distPanelEl.open;
            if (distPollOn) {
                // 展开瞬间立刻拉一帧，不用等下一个 tick
                try { if (ws && ws.readyState === 1) ws.send('{"t":"dist_get"}'); } catch (e) {}
            }
        });
    }
    setInterval(() => {
        if (!distPollOn) return;                  // 面板收起 → 零轮询
        if (devState === 'speaking') return;      // TTS 期间让路给音频
        try { if (ws && ws.readyState === 1) ws.send('{"t":"dist_get"}'); } catch (e) {}
    }, 250);

    // 松手即停：发 (0,0) 停车 + 复位差速条/表情脸（动作按钮松开、页面失焦都会调）
    function forceStop() {
        if (!hasMotors) return;
        if (ws && ws.readyState === 1) ws.send(JSON.stringify({t:'joy', s:0, th:0}));
        updateBars(0, 0);
        setFace('😌');
    }
    // 兜底：页面切后台 / 锁屏 / 失焦时强制停车（touchend 可能在这些场景丢失）
    document.addEventListener('visibilitychange', () => { if (document.hidden) forceStop(); });
    window.addEventListener('blur', () => forceStop());

    // 只释放"动作按钮"通道
    function releaseAct() {
        if (actTimer) { clearInterval(actTimer); actTimer = null; }
        actSock = null;
        pressedPointers.clear();
        forceStop();   // 发 (0,0) + 条/脸复位
    }
    // 全释放：断线/重连/切回锁定态/窗口失焦都必须调。
    //   ⚠️ "按住动作按钮"的 300ms 定时器会跨
    //   socket 存活 —— 手机锁屏→重连后没人按着，车仍每 300ms 收一次前进指令。
    function releaseAll() {
        releaseAct();
    }

    // 舵机右摇杆整段已删除：本板无舵机

    // ── 动作按钮（按下时持续，松开时停）──
    //   ⚠️ actTimer / actSock 在文件顶部状态区声明（避免 TDZ 隐患）
    const actDrive = {  // 按钮对应的 joy 值（驱动差速条 + 表情脸）
        move_forward:  { s:   0, th:  100 },
        move_backward: { s:   0, th: -100 },
        turn_left:     { s:-100, th:    0 },
        turn_right:    { s: 100, th:    0 },
    };
    window.actionDown = function(name) {
        if (!sessionActive || document.hidden || !ws || ws.readyState !== 1) return;
        if (actTimer) clearInterval(actTimer);
        const sock = actSock = ws;
        let last = Date.now();
        const send = () => {
            if (actTimer !== timer || actSock !== sock || ws !== sock) return;
            const now = Date.now();
            // Never restart an expired action after a suspended tab or a blocked send.
            if (!sessionActive || document.hidden || sock.readyState !== 1 || sock.bufferedAmount > 0 ||
                now < last || now - last >= 600) { releaseAct(); return; }
            last = now;
            if (!driveStamp || now - driveStamp.at >= 1200) { releaseAct(); return; }
            sock.send(JSON.stringify({t:'act', a:name, seq:++actionSeq, stamp:driveStamp.ms}));
        };
        const timer = actTimer = setInterval(send, 300);
        send();
        if (actTimer !== timer) return;
        // 差速条 + 脸（应用调速限幅，UI 与实际下发值一致）
        const d = actDrive[name];
        if (d) {
            const k = maxSpeedPct / 100;
            const ss = d.s * k, tt = d.th * k;
            const m = mixerJs(ss, tt);
            updateBars(m.vl, m.vr);
            setFace(faceForDrive(ss, tt));
        }
    };
    window.actionUp = function() {
        releaseAct();   // 松开立即停 + 清掉 pending（防陈旧摇杆值覆盖）
    };

    // 动作按钮统一走 Pointer Events（触摸/鼠标/笔一条路径）：
    //   原来 HTML 里同时绑 ontouchstart + onmousedown，移动端 touchend 后浏览器
    //   还会补发 mousedown → 停完又起步（"松手窜一下"）。
    //   ⚠️ 松手判定放在 **window 捕获阶段** 并用 pointerId 去重：
    //     · pointerup 之后浏览器还会补一个 lostpointercapture，元素级监听会跑两遍；
    //     · setPointerCapture 抛异常（元素不可见/pointerId 失效）或
    //       tickSessionTimer 把按钮设成 disabled（disabled 元素不派发 pointer 事件）
    //       时，元素永远收不到 up → actTimer 每 300ms 重发，车停不下来。
    function endPress(e) {
        if (!pressedPointers.delete(e.pointerId)) return;   // 不是按钮按下的指针
        // 只有一条 act 通道：任一按住中的按钮松开就等于"松手"
        releaseAct();
    }
    [['btnFwd','move_forward'], ['btnBwd','move_backward'],
     ['btnL','turn_left'], ['btnR','turn_right']].forEach(([id, name]) => {
        const el = document.getElementById(id);
        if (!el) return;
        el.addEventListener('pointerdown', e => {
            if (!sessionActive || el.disabled) return;
            e.preventDefault();
            pressedPointers.add(e.pointerId);
            try { el.setPointerCapture(e.pointerId); } catch (err) {}
            window.actionDown(name);
        });
    });
    ['pointerup', 'pointercancel'].forEach(t =>
        window.addEventListener(t, endPress, true));
    // 窗口失焦（切 App / 来电 / 弹权限框）收不到 pointerup → 兜底全放
    window.addEventListener('blur', () => releaseAll());

    window.stopCar = function() {
        releaseAll();          // 动作重发一起清
        if (ws && ws.readyState === 1) ws.send(JSON.stringify({t:'stop'}));
    };

    // 切换对话（与板载 BOOT 键同语义）：
    //   空闲 → 唤醒开始聆听；说话中 → 打断；聆听中 → 关闭回 idle
    //   锁定态也允许（与 ws_handler 的 is_interrupt 放行一致）—— 不需要先进控制模式
    window.sendInterrupt = function() {
        if (!ws || ws.readyState !== 1) return;
        // 视觉反馈：按下缩一下（CSS :active 也有，这里给多一层保险）
        const $btn = document.getElementById('btnInterrupt');
        if ($btn) { $btn.style.transform = 'scale(0.9)'; setTimeout(() => $btn.style.transform = '', 120); }
        ws.send(JSON.stringify({t:'interrupt'}));
    };

    // Green-follow owns only HTTP status/commands; it never enters WS control mode.
    const $followPanel = document.getElementById('followPanel');
    const $followStart = document.getElementById('followStart');
    const $followStop = document.getElementById('followStop');
    const $followDuration = document.getElementById('followDuration');
    const $followObserve = document.getElementById('followObserve');
    const $followStatus = document.getElementById('followStatus');
    let followState = null;
    let followUnavailable = !hasMotors;
    let followExited = false;
    let followFlight = null;
    let followPoll = null;
    function clearFollowPoll() {
        if (followPoll !== null) clearTimeout(followPoll);
        followPoll = null;
    }
    function followButtons() {
        const blocked = followUnavailable || !followState?.available || !!followFlight ||
            document.hidden || followExited;
        $followStart.disabled = blocked || followState?.running === true;
        // Allow a confirmed stop after an ambiguous timeout as well as while running.
        $followStop.disabled = blocked;
        $followDuration.disabled = $followObserve.disabled = blocked || followState?.running === true;
    }
    function paintFollow(state) {
        if (state?.available === false) {
            followUnavailable = true;
            $followPanel.hidden = true;
            clearFollowPoll();
            followState = null;
            return;
        }
        // Runner uses millisecond timing and grid coordinates; retain compatibility
        // with the initial HTTP contract's seconds/target/x/y status names.
        if (state && typeof state === 'object') state = {...state,
            left_s:state.left_s ?? (Number.isFinite(state.remaining_ms) ? Math.ceil(state.remaining_ms / 1000) : undefined),
            target:state.target ?? state.found, x:state.x ?? state.cx, y:state.y ?? state.cy,
            error:state.error ?? ''};
        if (state?.available !== true || typeof state.running !== 'boolean' ||
            typeof state.observe_only !== 'boolean' || typeof state.state !== 'string' ||
            typeof state.target !== 'boolean' || !Number.isFinite(state.left_s) ||
            !Number.isFinite(state.x) || !Number.isFinite(state.y) ||
            !Number.isFinite(state.area) || typeof state.error !== 'string') {
            throw new Error('跟随状态响应无效');
        }
        followState = state;
        $followPanel.hidden = false;
        const stateName = ({stopped:'已停止', starting:'正在启动', searching:'寻找绿色目标',
            tracking:'正在跟随', lost:'目标丢失', stopping:'正在停止',
            observing:'正在检测', error:'运行异常'})[state.state] || '设备运行状态已更新';
        $followStatus.textContent = state.error || (stateName +
            (state.running ? ' ｜ ' + (state.observe_only ? '只检测不动车' : '跟随模式') +
                ' ｜ 剩余 ' + Math.max(0, state.left_s) + ' 秒' : '') +
            (state.target ? ' ｜ 目标坐标 ' + state.x + ', ' + state.y + ' ｜ 面积 ' + state.area : ''));
    }
    function queueFollowPoll() {
        clearFollowPoll();
        if (!followUnavailable && followState?.running && !document.hidden &&
            !followExited && !$followPanel.hidden) {
            followPoll = setTimeout(() => { followPoll = null; requestFollow(); }, 1000);
        }
    }
    async function requestFollow(command) {
        if (followUnavailable || followExited || document.hidden || followFlight) return;
        clearFollowPoll();
        const flight = {controller: typeof AbortController === 'function' ? new AbortController() : null,
            timer: null, cancel: null};
        followFlight = flight;
        followButtons();
        if (command) $followStatus.textContent = '正在等待设备确认...';
        const bounded = new Promise((resolve, reject) => {
            flight.cancel = () => reject(new Error('请求已取消'));
            flight.timer = setTimeout(() => {
                if (flight.controller) flight.controller.abort();
                reject(new Error('请求超时，请重新读取设备状态'));
            }, 8000);
        });
        try {
            const options = {cache:'no-store'};
            if (flight.controller) options.signal = flight.controller.signal;
            if (command) Object.assign(options, {method:'POST',
                headers:{'Content-Type':'application/json'}, body:JSON.stringify(command)});
            // Bound response-body reading too, even if fetch/abort is not implemented by a client.
            const response = await Promise.race([fetch('/api/follow', options).then(async r => {
                let state;
                try { state = await r.json(); } catch (e) {
                    if (r.status !== 501) throw new Error('跟随状态响应无效');
                }
                return {ok:r.ok, status:r.status, state};
            }), bounded]);
            if (followFlight !== flight || followExited || document.hidden) return;
            if (response.status === 501) {
                paintFollow({available:false});
                return;
            }
            if (!response.ok) {
                // A 409 may include the board's authoritative state plus its failure reason.
                if (response.state?.available === true && typeof response.state.running === 'boolean')
                    paintFollow(response.state);
                throw new Error(response.state?.error || '跟随请求失败（' + response.status + '）');
            }
            paintFollow(response.state);
        } catch (error) {
            if (followFlight === flight && !followExited && !document.hidden)
                $followStatus.textContent = error.message || '跟随请求失败';
        } finally {
            clearTimeout(flight.timer);
            if (followFlight === flight) {
                followFlight = null;
                followButtons();
                queueFollowPoll();
            }
        }
    }
    $followStart.addEventListener('click', () => {
        if ($followStart.disabled || followFlight) return;
        const duration = Number($followDuration.value);
        if (!Number.isInteger(duration) || duration < 30 || duration > 120) {
            $followStatus.textContent = '运行时长须为 30 至 120 秒的整数';
            return;
        }
        requestFollow({on:true, duration_s:duration, observe_only:$followObserve.checked});
    });
    $followStop.addEventListener('click', () => {
        if (!$followStop.disabled) requestFollow({on:false});
    });
    function suspendFollow() {
        clearFollowPoll();
        const flight = followFlight;
        followFlight = null;
        if (flight) {
            clearTimeout(flight.timer);
            flight.cancel();
            if (flight.controller) flight.controller.abort();
        }
        followButtons();
    }
    document.addEventListener('visibilitychange', () => {
        if (document.hidden) suspendFollow();
        else requestFollow();
    });
    window.addEventListener('pagehide', () => { followExited = true; suspendFollow(); });
    window.addEventListener('pageshow', () => {
        if (!followExited) return;
        followExited = false;
        requestFollow();
    });
    requestFollow();

    // Manual lamp stays usable without entering motor control mode.
    const $lightPanel = document.getElementById('lightPanel');
    const $lightControls = document.getElementById('lightControls');
    const $lightOn = document.getElementById('lightOn');
    const $lightColor = document.getElementById('lightColor');
    const $lightBrightness = document.getElementById('lightBrightness');
    const $lightBrightnessVal = document.getElementById('lightBrightnessVal');
    const $lightModeRow = document.getElementById('lightModeRow');
    const $lightMode = document.getElementById('lightMode');
    const $lightStatus = document.getElementById('lightStatus');
    const $lightSpeed = document.getElementById('lightSpeed');
    const $lightSpeedVal = document.getElementById('lightSpeedVal');
    const $lightSpeedRow = document.getElementById('lightSpeedRow');
    const $lightSpeedLabel = document.getElementById('lightSpeedLabel');
    let lightSpeedEditing = false;
    let lightSupported = false;
    let lightColorEditing = false;
    let lightBrightnessEditing = false;
    let lightModeEditing = false;
    function requestLight() {
        if (ws && ws.readyState === 1) ws.send(JSON.stringify({t:'light_get'}));
    }
    function disconnectLight() {
        lightSpeedEditing = lightColorEditing = lightBrightnessEditing = lightModeEditing = false;
        $lightControls.disabled = true;
        $lightStatus.textContent = '未连接';
    }
    function paintLight(msg) {
        const d = msg.d;
        if (!d) return;
        lightSupported = !!d.available || !!d.error;
        $lightBrightness.max = Number.isInteger(d.max_brightness)
            ? Math.max(0, Math.min(100, d.max_brightness)) : 100;
        $lightPanel.hidden = !lightSupported;
        $lightControls.disabled = !d.available || !!d.low;
        const modes = Array.isArray(d.modes) ? d.modes : [];
        const effectSupported = Array.from($lightMode.options)
            .some(option => option.value === d.mode && modes.includes(option.value));
        $lightModeRow.hidden = !effectSupported;
        $lightMode.disabled = !d.available || !effectSupported;
        for (const option of $lightMode.options) {
            option.hidden = option.disabled = !modes.includes(option.value);
        }
        if (effectSupported && !lightModeEditing) $lightMode.value = d.mode;
        const adjustable = effectSupported && Number.isInteger(d.speed);
        $lightSpeedRow.hidden = !adjustable || d.mode === 'steady';
        $lightSpeed.disabled = $lightSpeedRow.hidden;
        $lightSpeedLabel.textContent = d.mode === 'rhythm' ? '回落速度' : '速度';
        $lightColor.disabled = adjustable && d.mode === 'rainbow';
        if (adjustable && !lightSpeedEditing) {
            $lightSpeed.value = d.speed;
            $lightSpeedVal.textContent = d.speed + '%';
        }
        if (!lightSupported) return;
        $lightOn.checked = !!d.on;
        if (!lightColorEditing) {
            $lightColor.value = '#' + [d.red, d.green, d.blue]
                .map(v => Number(v).toString(16).padStart(2, '0')).join('');
        }
        if (!lightBrightnessEditing) {
            $lightBrightness.value = d.brightness;
            $lightBrightnessVal.textContent = d.brightness + '%';
        }
        $lightStatus.textContent = msg.error || d.error ||
            (d.low ? '电量低，已关灯' : d.pending ? '正在更新...' :
             d.asleep ? '休眠已关灯，可重新开启' : !d.on ? '已关闭' :
             adjustable && d.mode === 'rhythm' ? '跟随音乐和对话，静音时熄灭' : '已开启');
    }
    function sendLight(changes) {
        if (!ws || ws.readyState !== 1 || $lightControls.disabled) return;
        ws.send(JSON.stringify({t:'light_set', on:$lightOn.checked, ...changes}));
        $lightStatus.textContent = '正在更新...';
    }
    $lightOn.addEventListener('change', () => sendLight({}));
    $lightColor.addEventListener('input', () => { lightColorEditing = true; });
    $lightColor.addEventListener('change', () => {
        const color = $lightColor.value;
        sendLight({red:parseInt(color.slice(1, 3), 16),
                   green:parseInt(color.slice(3, 5), 16), blue:parseInt(color.slice(5, 7), 16)});
        lightColorEditing = false;
    });
    $lightColor.addEventListener('blur', () => { lightColorEditing = false; });
    $lightBrightness.addEventListener('input', () => {
        lightBrightnessEditing = true;
        $lightBrightnessVal.textContent = $lightBrightness.value + '%';
    });
    $lightBrightness.addEventListener('change', () => {
        sendLight({brightness:Number($lightBrightness.value)});
        lightBrightnessEditing = false;
    });
    $lightBrightness.addEventListener('blur', () => { lightBrightnessEditing = false; });
    $lightSpeed.addEventListener('input', () => {
        lightSpeedEditing = true;
        $lightSpeedVal.textContent = $lightSpeed.value + '%';
    });
    $lightSpeed.addEventListener('change', () => {
        if (!$lightSpeed.disabled) sendLight({speed:Number($lightSpeed.value)});
        lightSpeedEditing = false;
    });
    $lightSpeed.addEventListener('blur', () => { lightSpeedEditing = false; });
    $lightMode.addEventListener('focus', () => { lightModeEditing = true; });
    $lightMode.addEventListener('change', () => {
        if (!$lightMode.disabled) sendLight({mode:$lightMode.value});
        lightModeEditing = false;
    });
    $lightMode.addEventListener('blur', () => { lightModeEditing = false; });
    setInterval(() => {
        if (lightSupported && !document.hidden) requestLight();
    }, 2000);

    // ── WebSocket ──
    function connect() {
        const proto = location.protocol === 'https:' ? 'wss' : 'ws';
        const url = proto + '://' + location.host + '/ws';
        if (ws || document.hidden) return;
        setUiState('connecting');
        try { ws = new WebSocket(url); } catch (e) { scheduleReconnect(); return; }
        const sock = ws;
        driveStamp = null;
        let lastReply = Date.now();
        function probe() {
            if (ws !== sock || document.hidden || sock.readyState !== 1) return;
            if (Date.now() - lastReply >= 3500) { disconnect(); return; }
            if (!sock.bufferedAmount) sock.send('{"t":"ping","drive":1}');
        }
        let heartbeat;
        ws.onopen = () => {
            if (ws !== sock || document.hidden) return;
            reconnectDelay = 1000;
            lastReply = Date.now();
            if (hasMotors) { heartbeat = setInterval(probe, 500); probe(); }
            setUiState('idle');
            requestLight();
        };
        ws.onmessage = (ev) => {
            if (ws !== sock || document.hidden) return;
            let msg; try { msg = JSON.parse(ev.data); } catch (e) { return; }
            if (msg.t === 'pong') { lastReply = Date.now(); driveStamp = {ms:msg.ms, at:lastReply}; return; }
            if (msg.t === 'light') { paintLight(msg); return; }
            if (msg.t === 'state') {
                setUiState(msg.s);                      // s = idle/listening/speaking
                // 关键：控制模式（ctrl）也算"可用"，否则 actionDown
                // 的 sessionActive 守卫会把按钮消息静默丢弃
                sessionActive = !!msg.ses || !!msg.ctrl;
                if (msg.ctrl !== undefined) {
                    controlMode = !!msg.ctrl;
                    if (msg.ctrl_end) controlEndSec = msg.ctrl_end;
                }
                if (msg.now) serverTimeOffsetSec = msg.now - Math.floor(Date.now()/1000);
                if (msg.end) sessionEndSec = msg.end;
                applyViewMode();       // 切换 lockedView / controlView
                tickSessionTimer();
            }
            if (msg.t === 'dist' && msg.d) {
                // 距离保护状态帧：{t:'dist', d:{mm,state,obstacle_mm,fall_mm,blocked_forward,...}}
                const d = msg.d;
                const editing = Date.now() < distEditUntil;
                if ($inpObstacle && !editing && document.activeElement !== $inpObstacle) $inpObstacle.value = d.obstacle_mm;
                if ($inpFall && !editing && document.activeElement !== $inpFall) $inpFall.value = d.fall_mm;
                if ($distStatus) {
                    const stName = ({clear:'安全', obstacle:'碰撞', fall:'跌落', unknown:'读数无效',
                                     no_sensor:'无传感器', disabled:'已关闭'})[d.state] || d.state;
                    const stColor = {clear:'#39d98a', obstacle:'#ffb020', fall:'#ff4d4f'}[d.state] || '#8a94a6';
                    // 8190/8191 都是超量程（传感器朝上/前方无反射物）
                    const mmTxt = (d.mm >= 8190) ? (d.mm + '(超量程)') : (d.mm + 'mm');
                    const fresh = d.sensor_ok ? (d.age_ms + 'ms前') : '未装传感器';
                    const fpsTxt = (typeof d.fps === 'number') ? (' ｜ ' + d.fps + 'fps') : '';
                    // fps = 最近 1 秒真正取到的新帧数（正常 30+）。掉到个位数说明
                    // 采样被音频任务饿住 / I2C 被占。
                    // 两行都用 nowrap + ellipsis，容器固定 60px：内容再长也不改变页面高度。
                    // 第二行显式标出"进 ≤X / 出 >Y"，否则用户设了 50、读数 87 被拦会一头雾水
                    //（迟滞带：危险中必须退到 exit 之外才放行）。
                    const exitTxt = (typeof d.obstacle_exit_mm === 'number')
                        ? d.obstacle_exit_mm : (d.obstacle_mm + 20);
                    // ⚠️ 不再显示 "｜I2C失败N"：偶发的计数一出现就把整行顶出宽度
                    //   （手机端看起来像页面被拉宽），而它对用户毫无价值 ——
                    //   真有问题串口有 `I2C失败` / `no ACK` 日志。

                    // 只更新文本/颜色（不重建 DOM，不触发整块重排）
                    if ($distState) {
                        $distState.textContent = '● ' + stName;
                        $distState.style.color = stColor;
                    }
                    if ($distMm) $distMm.textContent = mmTxt;
                    if ($distBlock) {
                        $distBlock.textContent = d.blocked_forward ? '拦截' : '放行';
                        $distBlock.style.color = d.blocked_forward ? '#ff4d4f' : '#39d98a';
                        $distBlock.style.fontWeight = d.blocked_forward ? '600' : '400';
                    }
                    // 阈值单独一行（原来挤在第二行，读数刷新时会把面板顶宽）
                    if ($distObs)  $distObs.textContent  = d.obstacle_mm;
                    if ($distExit) $distExit.textContent = exitTxt;
                    if ($distFall) $distFall.textContent = d.fall_mm;
                    if ($distMeta) {
                        // ⚠️ range_status（st）是区分「真桌沿」和「信号弱被误判」的
                        //   唯一依据：设备端在 st 不是 0/11 时会把读数当成
                        //   "前方没有可靠目标"，见过近平面就判跌落（宁可误拦）。
                        //   所以"读数 146mm 却显示跌落"几乎都对应 st=1/2/4。
                        const stTxt = (typeof d.range_status === 'number')
                            ? ('st=' + d.range_status + ' ｜ ') : '';
                        $distMeta.textContent = stTxt + fresh + fpsTxt;
                    }
                }
            }
        };
        // ⚠️ releaseAll() 必须在断开时先执行：否则"按住动作按钮"的 300ms
        //   定时器会跨 socket 存活，重连后没人按着车也一直前进。
        function disconnect() {
            if (ws !== sock) return;
            clearInterval(heartbeat);
            disconnectLight();
            releaseAll();
            ws = null;
            sessionActive = controlMode = false;
            try { sock.close(); } catch (e) {}
            setUiState('error');
            applyViewMode();
            tickSessionTimer();
            scheduleReconnect();
        }
        ws.onclose = ws.onerror = disconnect;
    }
    function scheduleReconnect() {
        if (document.hidden || reconnectTimer !== null) return;
        reconnectTimer = setTimeout(() => { reconnectTimer = null; connect(); }, reconnectDelay);
        reconnectDelay = Math.min(reconnectDelay * 2, 10000);
    }

    // 页面切到后台（手机锁屏 / 切到别的 App）时主动断开 WS
    //   ─── 为什么要这么做 ──────────────────────────────────────
    //   浏览器会把后台标签页的定时器挂起 → WS 连接僵死 → 服务端 httpd
    //   持续报 ECONNRESET(104)/ENOTCONN(128) 警告刷屏 → 单核 C3 上把
    //   唤醒词检测任务的 CPU 抢光 → 表现为"待机一会后喊小智没反应"。
    //   切后台就干净断开，回前台再连，比放任它半死不活地刷屏好。
    document.addEventListener('visibilitychange', () => {
        if (document.hidden) {
            // 先停车 + 清所有定时器（后台绝不再发任何报文），再断开
            clearTimeout(reconnectTimer);
            reconnectTimer = null;
            if (ws) ws.onclose();
        } else if (!ws) {
            reconnectDelay = 500;           // 回前台：快速重连，不走指数退避
            connect();
        }
    });

    connect();
})();
</script>
</body>
</html>
)html";

#if CONFIG_BOARD_TYPE_ZHENGCHEN_TOY
    // Reuse the shared page and its voice/light logic, without a second page copy.
    static const std::string toy_page = [] {
        std::string page(html_page);
        const auto replace = [&page](const char* from, const char* to) {
            const size_t pos = page.find(from);
            if (pos != std::string::npos) page.replace(pos, strlen(from), to);
        };
        replace("<title>视觉小车遥控</title>", "<title>小智玩具</title>");
        replace("<body>", "<body data-motors=\"false\">");
        replace("🚗 视觉小车", "小智玩具");
        replace("📷 图传遥控", "📷 摄像头与对讲");
        replace("（实时摄像头画面 + 方向遥控）", "（实时摄像头画面 + 双向语音）");
        replace("</style>",
                "#btnEnterCtrl,#lockHint,.speed-row,#calibPanel,#distPanel,"
                ".drive-row,.actions,#sessionTimer,#btnExitCtrl{display:none!important}"
                "#lockedView{min-height:0;margin-bottom:12px}"
                "#controlView{display:block!important}"
                "</style>");
        replace("<div class=\"state-bar\">",
                "<button class=\"btn-mini\" id=\"btnInterrupt\" onclick=\"sendInterrupt()\">"
                "切换对话</button><div class=\"state-bar\">");
        return page;
    }();
    return toy_page.c_str();
#else
    return html_page;
#endif
}


// 配置页面处理器
esp_err_t WebServer::config_get_handler(httpd_req_t *req) {
    if (!kHasMotors) return SendUnsupported(req, "motor configuration");
    WebServer* server = (WebServer*)req->user_ctx;

    // 设置CORS头
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Methods", "GET, POST, OPTIONS");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Headers", "Content-Type");

    const char* html = server->get_config_html_page();
    SendHtmlGzip(req, html, strlen(html), kConfigHtmlGz, kConfigHtmlGzLen);

    return ESP_OK;
}

// 配置页面POST处理器
esp_err_t WebServer::config_post_handler(httpd_req_t *req) {
    if (!kHasMotors) return SendUnsupported(req, "motor configuration");
    WebServer* server = (WebServer*)req->user_ctx;

    // 设置CORS头
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Methods", "GET, POST, OPTIONS");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Headers", "Content-Type");

    char content[512];
    int ret = httpd_req_recv(req, content, sizeof(content) - 1);
    if (ret <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "No content");
        return ESP_FAIL;
    }
    content[ret] = '\0';  // httpd_req_recv 不保证终止，strtok 依赖 C 字符串

    // 解析表单数据（以当前配置为底，表单缺字段时保留现值）
    MotorActionConfig config;
    if (server->get_motor_config_callback_) {
        config = server->get_motor_config_callback_();
    }
    server->parse_config_form_data(content, config);

    // 保存配置
    if (server->set_motor_config_callback_) {
        server->set_motor_config_callback_(config);
        httpd_resp_set_type(req, "text/html");
        httpd_resp_send(req, R"html(<!DOCTYPE html>
<html lang="zh-CN">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>配置已保存</title>
    <style>
        body {
            font-family: 'Segoe UI', Tahoma, Geneva, Verdana, sans-serif;
            background: linear-gradient(135deg, #667eea 0%, #764ba2 100%);
            margin: 0;
            padding: 20px;
            min-height: 100vh;
            display: flex;
            justify-content: center;
            align-items: center;
        }

        .container {
            background: rgba(255, 255, 255, 0.95);
            border-radius: 20px;
            padding: 40px;
            box-shadow: 0 20px 40px rgba(0,0,0,0.1);
            text-align: center;
            max-width: 500px;
            width: 100%;
        }

        .success-icon {
            font-size: 4em;
            margin-bottom: 20px;
        }

        h1 {
            color: #333;
            margin-bottom: 10px;
            font-size: 2.2em;
        }

        .message {
            color: #666;
            margin-bottom: 30px;
            font-size: 1.1em;
        }

        .buttons {
            display: flex;
            gap: 15px;
            justify-content: center;
            flex-wrap: wrap;
        }

        .btn {
            background: linear-gradient(135deg, #4CAF50, #45a049);
            color: white;
            border: none;
            padding: 12px 24px;
            border-radius: 25px;
            font-size: 16px;
            cursor: pointer;
            text-decoration: none;
            display: inline-block;
            transition: all 0.3s ease;
            box-shadow: 0 4px 15px rgba(76, 175, 80, 0.3);
        }

        .btn:hover {
            transform: translateY(-2px);
            box-shadow: 0 6px 20px rgba(76, 175, 80, 0.4);
        }

        .btn.secondary {
            background: linear-gradient(135deg, #2196F3, #1976D2);
        }

        .btn.secondary:hover {
            box-shadow: 0 6px 20px rgba(33, 150, 243, 0.4);
        }

        @media (max-width: 480px) {
            .container {
                padding: 30px 20px;
            }

            .buttons {
                flex-direction: column;
                align-items: center;
            }

            .btn {
                width: 200px;
            }
        }
    </style>
</head>
<body>
    <div class="container">
        <div class="success-icon">✅</div>
        <h1>配置已保存！</h1>
        <div class="message">您的电机动作配置已成功保存到设备中。</div>

        <div class="buttons">
            <a href="/config" class="btn secondary">⚙️ 返回配置页面</a>
            <a href="/" class="btn">🏠 返回遥控器</a>
        </div>
    </div>
</body>
</html>)html", HTTPD_RESP_USE_STRLEN);
    } else {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Configuration callback not set");
    }

    return ESP_OK;
}

// API配置GET处理器
esp_err_t WebServer::api_config_get_handler(httpd_req_t *req) {
    if (!kHasMotors) return SendUnsupported(req, "motor configuration");
    WebServer* server = (WebServer*)req->user_ctx;

    // 设置CORS头
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Methods", "GET, POST, OPTIONS");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Headers", "Content-Type");

    if (server->get_motor_config_callback_) {
        MotorActionConfig config = server->get_motor_config_callback_();

        cJSON *root = cJSON_CreateObject();
        cJSON_AddNumberToObject(root, "forward_ms", config.forward_duration_ms);
        cJSON_AddNumberToObject(root, "backward_ms", config.backward_duration_ms);
        cJSON_AddNumberToObject(root, "left_turn_ms", config.left_turn_duration_ms);
        cJSON_AddNumberToObject(root, "right_turn_ms", config.right_turn_duration_ms);
        cJSON_AddNumberToObject(root, "spin_ms", config.spin_duration_ms);
        cJSON_AddNumberToObject(root, "quick_fwd_ms", config.quick_forward_duration_ms);
        cJSON_AddNumberToObject(root, "quick_bwd_ms", config.quick_backward_duration_ms);
        cJSON_AddNumberToObject(root, "def_speed_pct", config.default_speed_percent);
        cJSON_AddBoolToObject(root, "swap_lr", config.swap_lr);
        cJSON_AddBoolToObject(root, "invert_left", config.invert_left);
        cJSON_AddBoolToObject(root, "invert_right", config.invert_right);

        char *json_str = cJSON_PrintUnformatted(root);
        cJSON_Delete(root);

        if (json_str) {
            httpd_resp_set_type(req, "application/json");
            httpd_resp_send(req, json_str, HTTPD_RESP_USE_STRLEN);
            cJSON_free(json_str);
        } else {
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to generate JSON");
        }
    } else {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Configuration callback not set");
    }

    return ESP_OK;
}

// API配置POST处理器
esp_err_t WebServer::api_config_post_handler(httpd_req_t *req) {
    if (!kHasMotors) return SendUnsupported(req, "motor configuration");
    WebServer* server = (WebServer*)req->user_ctx;

    // 设置CORS头
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Methods", "GET, POST, OPTIONS");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Headers", "Content-Type");

    char content[512];
    int ret = httpd_req_recv(req, content, sizeof(content) - 1);
    if (ret <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "No content");
        return ESP_FAIL;
    }
    content[ret] = '\0';  // httpd_req_recv 不保证终止，cJSON_Parse 依赖 C 字符串

    // 解析JSON数据
    cJSON *root = cJSON_Parse(content);
    if (root == NULL) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    // 以当前配置为底：POST 缺哪个字段就保留哪个字段的现值（部分提交安全）
    MotorActionConfig config;
    if (server->get_motor_config_callback_) {
        config = server->get_motor_config_callback_();
    }
    auto get_int = [&](const char* key, int& field) {
        cJSON* item = cJSON_GetObjectItem(root, key);
        if (cJSON_IsNumber(item)) field = item->valueint;
    };
    get_int("forward_ms", config.forward_duration_ms);
    get_int("backward_ms", config.backward_duration_ms);
    get_int("left_turn_ms", config.left_turn_duration_ms);
    get_int("right_turn_ms", config.right_turn_duration_ms);
    get_int("spin_ms", config.spin_duration_ms);
    get_int("wiggle_ms", config.wiggle_duration_ms);
    get_int("dance_ms", config.dance_duration_ms);
    get_int("quick_fwd_ms", config.quick_forward_duration_ms);
    get_int("quick_bwd_ms", config.quick_backward_duration_ms);
    get_int("def_speed_pct", config.default_speed_percent);
    // 方向修正开关（缺省保留当前值）
    cJSON* jdir = cJSON_GetObjectItem(root, "swap_lr");
    if (cJSON_IsBool(jdir)) config.swap_lr = cJSON_IsTrue(jdir);
    jdir = cJSON_GetObjectItem(root, "invert_left");
    if (cJSON_IsBool(jdir)) config.invert_left = cJSON_IsTrue(jdir);
    jdir = cJSON_GetObjectItem(root, "invert_right");
    if (cJSON_IsBool(jdir)) config.invert_right = cJSON_IsTrue(jdir);

    cJSON_Delete(root);

    // 保存配置
    if (server->set_motor_config_callback_) {
        server->set_motor_config_callback_(config);

        // 在串口中输出保存的配置信息
        ESP_LOGI(TAG, "网页配置已保存:");
        ESP_LOGI(TAG, "  前进时间: %d ms", config.forward_duration_ms);
        ESP_LOGI(TAG, "  后退时间: %d ms", config.backward_duration_ms);
        ESP_LOGI(TAG, "  左转时间: %d ms", config.left_turn_duration_ms);
        ESP_LOGI(TAG, "  右转时间: %d ms", config.right_turn_duration_ms);
        ESP_LOGI(TAG, "  转圈时间: %d ms", config.spin_duration_ms);
        ESP_LOGI(TAG, "  快速前进时间: %d ms", config.quick_forward_duration_ms);
        ESP_LOGI(TAG, "  快速后退时间: %d ms", config.quick_backward_duration_ms);
        ESP_LOGI(TAG, "  默认速度: %d%%", config.default_speed_percent);
        ESP_LOGI(TAG, "  接线修正: swap_lr=%d invert_left=%d invert_right=%d",
                 config.swap_lr, config.invert_left, config.invert_right);

        httpd_resp_set_type(req, "application/json");
        httpd_resp_send(req, "{\"status\":\"success\"}", HTTPD_RESP_USE_STRLEN);
    } else {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Configuration callback not set");
    }

    return ESP_OK;
}

// 解析配置表单数据
void WebServer::parse_config_form_data(const char* data, MotorActionConfig& config) {
    // 完整表单语义：checkbox 未勾选时不会出现在提交数据里
    config.swap_lr = config.invert_left = config.invert_right = false;

    char* str = strdup(data);
    char* token = strtok(str, "&");

    while (token != NULL) {
        char* eq_pos = strchr(token, '=');
        if (eq_pos) {
            *eq_pos = '\0';
            char* key = token;
            char* value = eq_pos + 1;

            if (strcmp(key, "forward_ms") == 0) {
                config.forward_duration_ms = atoi(value);
            } else if (strcmp(key, "backward_ms") == 0) {
                config.backward_duration_ms = atoi(value);
            } else if (strcmp(key, "left_turn_ms") == 0) {
                config.left_turn_duration_ms = atoi(value);
            } else if (strcmp(key, "right_turn_ms") == 0) {
                config.right_turn_duration_ms = atoi(value);
            } else if (strcmp(key, "spin_ms") == 0) {
                config.spin_duration_ms = atoi(value);
            } else if (strcmp(key, "wiggle_ms") == 0) {
                config.wiggle_duration_ms = atoi(value);
            } else if (strcmp(key, "dance_ms") == 0) {
                config.dance_duration_ms = atoi(value);
            } else if (strcmp(key, "quick_fwd_ms") == 0) {
                config.quick_forward_duration_ms = atoi(value);
            } else if (strcmp(key, "quick_bwd_ms") == 0) {
                config.quick_backward_duration_ms = atoi(value);
            } else if (strcmp(key, "def_speed_pct") == 0) {
                config.default_speed_percent = atoi(value);
            } else if (strcmp(key, "swap_lr") == 0) {
                config.swap_lr = (strcmp(value, "on") == 0 || strcmp(value, "1") == 0 ||
                                  strcmp(value, "true") == 0);
            } else if (strcmp(key, "invert_left") == 0) {
                config.invert_left = (strcmp(value, "on") == 0 || strcmp(value, "1") == 0 ||
                                      strcmp(value, "true") == 0);
            } else if (strcmp(key, "invert_right") == 0) {
                config.invert_right = (strcmp(value, "on") == 0 || strcmp(value, "1") == 0 ||
                                       strcmp(value, "true") == 0);
            }
        }
        token = strtok(NULL, "&");
    }

    free(str);
}

// 获取配置页面HTML
const char* WebServer::get_config_html_page() {
    static const char config_html_page[] = R"html(
<!DOCTYPE html>
<html lang="zh-CN">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>电机动作配置</title>
    <style>
        body {
            font-family: 'Segoe UI', Tahoma, Geneva, Verdana, sans-serif;
            background: linear-gradient(135deg, #667eea 0%, #764ba2 100%);
            margin: 0;
            padding: 20px;
            min-height: 100vh;
            display: flex;
            justify-content: center;
            align-items: center;
        }

        .container {
            background: rgba(255, 255, 255, 0.95);
            border-radius: 20px;
            padding: 30px;
            box-shadow: 0 20px 40px rgba(0,0,0,0.1);
            max-width: 600px;
            width: 100%;
        }

        h1 {
            color: #333;
            text-align: center;
            margin-bottom: 30px;
        }

        .form-group {
            margin-bottom: 20px;
        }

        label {
            display: block;
            margin-bottom: 5px;
            font-weight: bold;
            color: #555;
        }

        input[type="number"] {
            width: 100%;
            padding: 10px;
            border: 2px solid #ddd;
            border-radius: 8px;
            font-size: 16px;
            transition: border-color 0.3s ease;
        }

        input[type="number"]:focus {
            outline: none;
            border-color: #4CAF50;
        }

        .unit {
            color: #666;
            font-size: 14px;
            margin-left: 5px;
        }

        .description {
            color: #777;
            font-size: 14px;
            margin-top: 3px;
            font-weight: normal;
        }

        .buttons {
            text-align: center;
            margin-top: 30px;
        }

        .btn {
            background: linear-gradient(135deg, #4CAF50, #45a049);
            color: white;
            border: none;
            padding: 12px 30px;
            border-radius: 25px;
            font-size: 16px;
            cursor: pointer;
            margin: 0 10px;
            text-decoration: none;
            display: inline-block;
            transition: all 0.3s ease;
        }

        .btn:hover {
            transform: translateY(-2px);
            box-shadow: 0 6px 20px rgba(76, 175, 80, 0.4);
        }

        .btn.secondary {
            background: linear-gradient(135deg, #2196F3, #1976D2);
        }

        .btn.secondary:hover {
            box-shadow: 0 6px 20px rgba(33, 150, 243, 0.4);
        }

        .grid {
            display: grid;
            grid-template-columns: 1fr 1fr;
            gap: 20px;
        }

        @media (max-width: 480px) {
            .grid {
                grid-template-columns: 1fr;
            }
        }
    </style>
</head>
<body>
    <div class="container">
        <h1>⚙️ 电机动作配置</h1>
        <form method="POST" action="/config">
            <div class="grid">
                <div class="form-group">
                    <label for="forward_ms">前进时间</label>
                    <input type="number" id="forward_ms" name="forward_ms" min="100" max="30000" step="100" required>
                    <span class="unit">毫秒</span>
                    <div class="description">默认前进动作的持续时间</div>
                </div>

                <div class="form-group">
                    <label for="backward_ms">后退时间</label>
                    <input type="number" id="backward_ms" name="backward_ms" min="100" max="30000" step="100" required>
                    <span class="unit">毫秒</span>
                    <div class="description">默认后退动作的持续时间</div>
                </div>

                <div class="form-group">
                    <label for="left_turn_ms">左转时间</label>
                    <input type="number" id="left_turn_ms" name="left_turn_ms" min="100" max="10000" step="50" required>
                    <span class="unit">毫秒</span>
                    <div class="description">左转动作的持续时间</div>
                </div>

                <div class="form-group">
                    <label for="right_turn_ms">右转时间</label>
                    <input type="number" id="right_turn_ms" name="right_turn_ms" min="100" max="10000" step="50" required>
                    <span class="unit">毫秒</span>
                    <div class="description">右转动作的持续时间</div>
                </div>

                <div class="form-group">
                    <label for="spin_ms">转圈时间</label>
                    <input type="number" id="spin_ms" name="spin_ms" min="500" max="10000" step="100" required>
                    <span class="unit">毫秒</span>
                    <div class="description">转圈动作的持续时间</div>
                </div>


                <div class="form-group">
                    <label for="def_speed_pct">默认速度</label>
                    <input type="number" id="def_speed_pct" name="def_speed_pct" min="10" max="100" step="5" required>
                    <span class="unit">%</span>
                    <div class="description">电机动作的默认速度百分比</div>
                </div>

                <h3 style="grid-column: 1 / -1; margin: 10px 0 0 0; font-size: 16px; color: #333;">🔄 电机方向修正（接线不对时勾选，无需改线）</h3>
                <div class="form-group">
                    <label for="swap_lr" style="display:flex;align-items:center;gap:8px;cursor:pointer;">
                        <input type="checkbox" id="swap_lr" name="swap_lr" style="width:auto;">
                        左右电机对调
                    </label>
                    <div class="description">小车前进变成了原地转圈、或左右转反了时勾选</div>
                </div>
                <div class="form-group">
                    <label for="invert_left" style="display:flex;align-items:center;gap:8px;cursor:pointer;">
                        <input type="checkbox" id="invert_left" name="invert_left" style="width:auto;">
                        左电机反向
                    </label>
                    <div class="description">前进时向左跑偏（左边轮子装反）时勾选</div>
                </div>
                <div class="form-group">
                    <label for="invert_right" style="display:flex;align-items:center;gap:8px;cursor:pointer;">
                        <input type="checkbox" id="invert_right" name="invert_right" style="width:auto;">
                        右电机反向
                    </label>
                    <div class="description">前进时向右跑偏（右边轮子装反）时勾选</div>
                </div>
            </div>

            <div class="buttons">
                <button type="submit" class="btn">💾 保存配置</button>
                <a href="/" class="btn secondary">🏠 返回遥控器</a>
            </div>
        </form>
    </div>

    <script>
        // 页面加载时获取当前配置
        window.onload = function() {
            fetch('/api/config')
                .then(response => response.json())
                .then(config => {
                    document.getElementById('forward_ms').value = config.forward_ms;
                    document.getElementById('backward_ms').value = config.backward_ms;
                    document.getElementById('left_turn_ms').value = config.left_turn_ms;
                    document.getElementById('right_turn_ms').value = config.right_turn_ms;
                    document.getElementById('spin_ms').value = config.spin_ms;
                    document.getElementById('def_speed_pct').value = config.def_speed_pct;
                    document.getElementById('swap_lr').checked = !!config.swap_lr;
                    document.getElementById('invert_left').checked = !!config.invert_left;
                    document.getElementById('invert_right').checked = !!config.invert_right;
                })
                .catch(error => console.error('Failed to load config:', error));
        };

        // 处理表单提交
        document.getElementById('config-form').addEventListener('submit', function(e) {
            e.preventDefault(); // 阻止默认表单提交

            // 显式组装 JSON（数值 + 布尔）；未提交的字段由服务端保留当前值
            const data = {
                forward_ms: parseInt(document.getElementById('forward_ms').value) || 5000,
                backward_ms: parseInt(document.getElementById('backward_ms').value) || 5000,
                left_turn_ms: parseInt(document.getElementById('left_turn_ms').value) || 600,
                right_turn_ms: parseInt(document.getElementById('right_turn_ms').value) || 600,
                spin_ms: parseInt(document.getElementById('spin_ms').value) || 2500,
                def_speed_pct: parseInt(document.getElementById('def_speed_pct').value) || 100,
                swap_lr: document.getElementById('swap_lr').checked,
                invert_left: document.getElementById('invert_left').checked,
                invert_right: document.getElementById('invert_right').checked
            };

            fetch('/api/config', {
                method: 'POST',
                headers: {
                    'Content-Type': 'application/json',
                },
                body: JSON.stringify(data)
            })
            .then(response => response.json())
            .then(result => {
                if (result.status === 'success') {
                    // 显示成功消息
                    alert('配置保存成功！');
                    // 自动跳转回遥控器界面
                    window.location.href = '/';
                } else {
                    alert('配置保存失败，请重试');
                }
            })
            .catch(error => {
                console.error('Failed to save config:', error);
                alert('配置保存失败，请检查网络连接');
            });
        });
    </script>
</body>
</html>
)html";

    return config_html_page;
}

// ════════════════════════════════════════════════════════════════════════════
//  会话控制（5 分钟窗口）
// ════════════════════════════════════════════════════════════════════════════

// 5 分钟定时器任务：到点自动 EndSession
void WebServer::session_timer_task(void* arg) {
    WebServer* srv = static_cast<WebServer*>(arg);
    // One monitor survives session exit/renewal; only Stop requests cancellation.
    for (;;) {
        {
            std::lock_guard<std::mutex> lock(srv->session_timer_mutex_);
            if (srv->session_timer_stop_requested_)
                break;
        }
        vTaskDelay(pdMS_TO_TICKS(500));
        {
            std::lock_guard<std::mutex> lock(srv->session_timer_mutex_);
            if (srv->session_timer_stop_requested_)
                break;
        }
        // Stop joins outside lifecycle; a worker waiting here must still be cancellable.
        if (xSemaphoreTakeRecursive(srv->ws_lifecycle_mutex_, pdMS_TO_TICKS(100)) != pdTRUE)
            continue;
        bool stopping;
        {
            std::lock_guard<std::mutex> lock(srv->session_timer_mutex_);
            stopping = srv->session_timer_stop_requested_;
        }
        const int64_t now_ms = esp_timer_get_time() / 1000;
        if (!stopping && !srv->stopping_ && srv->session_active_ &&
            now_ms >= srv->session_end_ms_.load()) {
            // Contention is not proof of an empty client list: retry on the next tick.
            if (srv->ws_clients_mutex_ &&
                xSemaphoreTake(srv->ws_clients_mutex_, pdMS_TO_TICKS(20)) == pdTRUE) {
                const bool has_client = !srv->ws_clients_.empty();
                xSemaphoreGive(srv->ws_clients_mutex_);
                if (has_client) {
                    xSemaphoreTake(srv->session_mutex_, portMAX_DELAY);
                    srv->session_end_ms_ = now_ms + (int64_t)kSessionDurationMs;
                    xSemaphoreGive(srv->session_mutex_);
                } else {
                    ESP_LOGI(TAG, "Web session expired (no client), ending");
                    srv->EndSession();
                }
            }
        }
        xSemaphoreGiveRecursive(srv->ws_lifecycle_mutex_);
    }
    {
        // No srv access after publishing completion: Stop may destroy its locks.
        std::lock_guard<std::mutex> lock(srv->session_timer_mutex_);
        srv->session_timer_handle_ = nullptr;
    }
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2
    vTaskDeleteWithCaps(nullptr);
#else
    vTaskDelete(nullptr);
#endif
}

void WebServer::CancelSessionTimer() {
    // Only Stop calls this, outside lifecycle/session locks. Never delete a lock owner.
    {
        std::lock_guard<std::mutex> lock(session_timer_mutex_);
        session_timer_stop_requested_ = true;
        if (!session_timer_handle_ || session_timer_handle_ == xTaskGetCurrentTaskHandle())
            return;
        ++session_timer_joiners_;
    }
    for (;;) {
        {
            std::lock_guard<std::mutex> lock(session_timer_mutex_);
            if (!session_timer_handle_) {
                --session_timer_joiners_;
                return;
            }
        }
        vTaskDelay(1);
    }
}

void WebServer::StartSessionTimerLocked() {
    std::lock_guard<std::mutex> lock(session_timer_mutex_);
    if (!server_handle_ || stopping_ || session_timer_joiners_ != 0 || session_timer_handle_)
        return;
    session_timer_stop_requested_ = false;
    // Keep creation/publication atomic with respect to cancellation and worker completion.
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2
    // These monitors only schedule application work and service network/control state.
    // Keep their retained stacks out of the internal RAM needed by TLS and JPEG.
    BaseType_t rc =
        xTaskCreateWithCaps(session_timer_task, "ws_session", 6144, this, 1, &session_timer_handle_,
                            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
#else
    BaseType_t rc =
        xTaskCreate(session_timer_task, "ws_session", 6144, this, 1, &session_timer_handle_);
#endif
    if (rc != pdPASS) {
        ESP_LOGE(TAG, "Failed to create session timer task");
        session_timer_handle_ = nullptr;
    }
}

void WebServer::StartSession() {
    WsLifecycleLock lifecycle(ws_lifecycle_mutex_);
    if (stopping_.load())
        return;
    if (!session_mutex_) {
        ESP_LOGW(TAG, "StartSession: no mutex");
        return;
    }
    xSemaphoreTake(session_mutex_, portMAX_DELAY);
    bool was_active = session_active_;
    session_active_ = true;
    session_end_ms_ = (esp_timer_get_time() / 1000) + (int64_t)kSessionDurationMs;
    if (!was_active) {
        ESP_LOGI(TAG, "Web session STARTED (5 min) - WS clients=%u", (unsigned)ws_clients_.size());
    } else {
        ESP_LOGI(TAG, "Web session RENEWED (5 min)");
    }
    StartSessionTimerLocked();
    xSemaphoreGive(session_mutex_);
}

void WebServer::EndSession() {
    WsLifecycleLock lifecycle(ws_lifecycle_mutex_);
    if (stopping_.load() || !session_mutex_) return;
    bool was_active = false;
    bool had_control = false;

    // ① 持锁期间**只改状态位**（纯内存操作）。
    //    绝不在这里做：调回调、阻塞式 I/O、vTaskDelete（尤其不能自杀——
    //    自杀会让下面的 xSemaphoreGive 永远执行不到，锁被永久带走）。
    xSemaphoreTake(session_mutex_, portMAX_DELAY);
    was_active   = session_active_;
    had_control  = control_mode_;
    session_active_      = false;
    session_end_ms_      = 0;
    xSemaphoreGive(session_mutex_);     // ← 先放锁

    // Monitors remain alive across session exit; Stop joins them outside lifecycle.
    if (had_control) EndControlMode();

    // ③ ⚠️ 安全兜底：会话结束 = 客户端失联（锁屏 / 关标签页 / WiFi 断）。
    //    joy 路径走的是 2 参 Drive()，本身不会自动停，若不显式停车，
    //    车会保持最后一条非零指令一直全速跑下去。
    InvokeSteer(0, 0);
    InvokeMotorControl(0, 0);

    if (was_active) {
        ESP_LOGI(TAG, "Web session ENDED");
    }

    // ⑤ 推一条锁定消息让前端立即显示锁屏
    //   原来只有 session_timer_task 到期路径才推，其他调用 EndSession() 的路径
    //   前端不会立刻锁屏；统一放到这里，与 EndControlMode() 行为一致。
    const char* expired_msg =
        "{\"t\":\"state\",\"s\":\"idle\",\"ses\":false,\"now\":0,\"end\":0,\"ctrl\":false,\"ctrl_end\":0}";
    SendToAllWsClients(expired_msg, strlen(expired_msg));
}

bool WebServer::IsSessionActive() const {
    return session_active_;
}

int64_t WebServer::GetSessionEndMs() const {
    return session_end_ms_;
}

// ════════════════════════════════════════════════════════════════════════════
//  控制模式（按用户要求：进入控制页面后彻底禁用对话）
//   - 绕过 ws_handler 的 IsSessionActive() 检查
//   - 5 分钟无活动自动 EndControlMode
//   - 同时通过弱符号 OnControlModeChange() 通知 application
//     禁用/启用 wake word detection
// ════════════════════════════════════════════════════════════════════════════

void WebServer::control_mode_timer_task(void* arg) {
    WebServer* srv = static_cast<WebServer*>(arg);
    // One monitor survives control-mode exit/re-entry; only server Stop cancels it.
    const TickType_t interval = pdMS_TO_TICKS(1000);
    TickType_t last_check = xTaskGetTickCount();
    for (;;) {
        {
            std::lock_guard<std::mutex> lock(srv->control_mode_timer_mutex_);
            if (srv->control_mode_timer_stop_requested_) break;
        }
        // Session teardown wakes cleanup promptly, without doing motor I/O in free_ctx.
        const TickType_t elapsed = xTaskGetTickCount() - last_check;
        ulTaskNotifyTake(pdTRUE, elapsed < interval ? interval - elapsed : 0);
        {
            std::lock_guard<std::mutex> lock(srv->control_mode_timer_mutex_);
            if (srv->control_mode_timer_stop_requested_) break;
        }

        // Never wait indefinitely for lifecycle: Stop must be able to join us.
        if (!srv->ws_lifecycle_mutex_ ||
            xSemaphoreTakeRecursive(srv->ws_lifecycle_mutex_, pdMS_TO_TICKS(100)) != pdTRUE) {
            continue;
        }
        bool stopping;
        {
            std::lock_guard<std::mutex> lock(srv->control_mode_timer_mutex_);
            stopping = srv->control_mode_timer_stop_requested_;
        }
        // Session destruction only marks the exact client; lifecycle effects run here,
        // even when control mode is off and no state broadcasts are being produced.
        if (!stopping && !srv->stopping_)
            srv->RemoveFailedWsClients();
        const TickType_t now = xTaskGetTickCount();
        const bool check_due = now - last_check >= interval;
        if (check_due) last_check = now;
        if (!stopping && !srv->stopping_ && srv->control_mode_ && check_due) {
            // A busy client-list mutex is not evidence that all clients left.
            bool no_client = false;
            if (srv->ws_clients_mutex_ &&
                xSemaphoreTake(srv->ws_clients_mutex_, pdMS_TO_TICKS(20)) == pdTRUE) {
                no_client = srv->ws_clients_.empty();
                xSemaphoreGive(srv->ws_clients_mutex_);
            }
            if (no_client) {
                ESP_LOGI(TAG, "no WS client left, ending control mode (back to clock)");
                srv->EndControlMode();
            } else {
                // A write detects stale sockets; removal may recursively end control mode.
                const char hb[] = "{\"t\":\"hb\"}";
                srv->SendToAllWsClients(hb, sizeof(hb) - 1);
                int64_t now_ms = esp_timer_get_time() / 1000;
                if (srv->control_mode_ &&
                    now_ms - srv->control_mode_last_msg_ms_ >= (int64_t)kSessionDurationMs) {
                    ESP_LOGI(TAG, "Control mode 5 min idle, auto exit");
                    srv->EndControlMode();
                }
            }
        }
        xSemaphoreGiveRecursive(srv->ws_lifecycle_mutex_);
    }
    {
        // Publish completion only after all lifecycle/I/O work and locks are finished.
        std::lock_guard<std::mutex> lock(srv->control_mode_timer_mutex_);
        srv->control_mode_timer_handle_ = nullptr;
    }
    // No further access to srv: Stop may now destroy its synchronization primitives.
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2
    vTaskDeleteWithCaps(nullptr);
#else
    vTaskDelete(nullptr);
#endif
}

void WebServer::CancelControlModeTimer() {
    // Stop calls this outside lifecycle/session locks; ordinary End keeps the monitor.
    {
        std::lock_guard<std::mutex> lock(control_mode_timer_mutex_);
        control_mode_timer_stop_requested_ = true;
        if (!control_mode_timer_handle_ ||
            control_mode_timer_handle_ == xTaskGetCurrentTaskHandle()) {
            return;
        }
        xTaskNotifyGive(control_mode_timer_handle_);
        ++control_mode_timer_joiners_;
    }
    for (;;) {
        {
            std::lock_guard<std::mutex> lock(control_mode_timer_mutex_);
            if (!control_mode_timer_handle_) {
                --control_mode_timer_joiners_;
                return;
            }
        }
        // No external vTaskDelete: the worker must release any WS send mutex itself.
        vTaskDelay(1);
    }
}

bool WebServer::StartControlModeTimerLocked() {
    std::lock_guard<std::mutex> lock(control_mode_timer_mutex_);
    if (!server_handle_ || stopping_ || control_mode_timer_joiners_ != 0)
        return false;
    if (control_mode_timer_handle_)
        return !control_mode_timer_stop_requested_;
    control_mode_timer_stop_requested_ = false;
    // Disconnect cleanup can nest state broadcasts and audio shutdown; 2 KB overflowed.
    // Hold the timer mutex through creation so the worker cannot finish before publication.
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2
    BaseType_t rc =
        xTaskCreateWithCaps(control_mode_timer_task, "ws_ctrlmode", 6144, this, 1,
                            &control_mode_timer_handle_, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
#else
    BaseType_t rc = xTaskCreate(control_mode_timer_task, "ws_ctrlmode", 6144, this, 1,
                                &control_mode_timer_handle_);
#endif
    if (rc != pdPASS) {
        ESP_LOGE(TAG, "Failed to create control mode timer task");
        control_mode_timer_handle_ = nullptr;
    }
    return rc == pdPASS;
}

void WebServer::SetControlModeEnabled(bool enabled) {
    // 状态变更 → 通知 application（禁用/恢复 wake word + 停 listening）
    if (OnControlModeChange)
        OnControlModeChange(enabled);
}

void WebServer::StartControlMode() {
    std::lock_guard<std::mutex> follow_admission(green_follow_admission_mutex);
    StopBoardGreenFollowIfSupported();
    WsLifecycleLock lifecycle(ws_lifecycle_mutex_);
    if (stopping_.load())
        return;
    if (!session_mutex_) {
        ESP_LOGW(TAG, "StartControlMode: no mutex");
        return;
    }
    xSemaphoreTake(session_mutex_, portMAX_DELAY);
    int64_t now_ms = esp_timer_get_time() / 1000;
    control_mode_last_msg_ms_ = now_ms;
    control_mode_end_ms_ = now_ms + (int64_t)kSessionDurationMs;
    bool was_active = control_mode_;
    control_mode_ = true;
    if (!was_active) {
        ESP_LOGI(TAG, "Control mode STARTED (5 min) - chat disabled");
        SetControlModeEnabled(true);
    } else {
        ESP_LOGI(TAG, "Control mode RENEWED (5 min)");
    }
    StartControlModeTimerLocked();
    xSemaphoreGive(session_mutex_);

    // 主动推一次 state 让前端立即解锁 + 拿到倒计时
    // 复用 application 的 JSON 格式（s/idle, ses=原状态, ctrl=1, ctrl_end=倒计时）
    // 用 uint32 秒（newlib-nano 对 %lld 不友好）
    uint32_t now_sec = (uint32_t)(now_ms / 1000);
    uint32_t ctrl_end_sec = (uint32_t)(control_mode_end_ms_ / 1000);
    uint32_t ses_end_sec = (uint32_t)(session_end_ms_ / 1000);
    char msg[224];
    snprintf(msg, sizeof(msg),
             "{\"t\":\"state\",\"s\":\"idle\",\"ses\":%s,\"now\":%u,\"end\":%u,\"ctrl\":true,"
             "\"ctrl_end\":%u}",
             session_active_ ? "true" : "false", (unsigned)now_sec, (unsigned)ses_end_sec,
             (unsigned)ctrl_end_sec);
    SendToAllWsClients(msg, strlen(msg));
}

void WebServer::EndControlMode() {
    WsLifecycleLock lifecycle(ws_lifecycle_mutex_);
    if (stopping_.load() || !session_mutex_)
        return;
    bool was_active = false;

    // ① 持锁期间**只改状态位**（同 EndSession 的说明）：
    //    绝不在持锁时回调 application 或 vTaskDelete(自己)。
    //    控制模式 5 分钟无操作到期这条路径，正是定时器任务自己走进来的，
    //    一旦自杀 → xSemaphoreGive 执行不到 → session_mutex_ 永久丢失。
    xSemaphoreTake(session_mutex_, portMAX_DELAY);
    was_active = control_mode_;
    control_mode_ = false;
    control_mode_end_ms_ = 0;
    xSemaphoreGive(session_mutex_);  // ← 先放锁

    // The monitor remains alive until Stop, including across exit/re-entry.

    // ③ ⚠️ 安全兜底：退出控制模式立刻停车。
    //    joy 走的是 2 参 Drive()，无自动停止；不显式停的话车会照最后一条
    //    非零指令一直跑（手机锁屏 / 切后台 / 掉线都会触发本函数）。
    InvokeSteer(0, 0);
    InvokeMotorControl(0, 0);

    // 退出控制模式 → 主动停止图传流。浏览器退出页面时对 multipart 流连接不发
    // FIN/RST，recv 探测无效；不主动停 → stream_handler 不退出 → socket 泄漏 →
    // 语音 UDP 通道都建不起来（日志 EspUdp: Failed to create socket）。
    RequestStreamStop();

    // 退出控制模式 → 停对讲：清空上行积压、关下行转发、复位所有客户端的订阅标记。
    //   不复位的话，同一个 WS 连接（页面没刷新）下次进控制模式时客户端不会再发
    //   audio_on（它以为自己还订阅着），结果对讲永久静音。
    if (ws_clients_mutex_ && xSemaphoreTake(ws_clients_mutex_, pdMS_TO_TICKS(30)) == pdTRUE) {
        for (auto& c : ws_clients_) {
            c.audio_on = false;
            c.control_on = false;
        }
        xSemaphoreGive(ws_clients_mutex_);
    }
    AudioBridge::SetDownlinkEnabled(false);
    AudioBridge::Flush();
    Application::GetInstance().EnableAudioMonitor(false);

    // ④ 放锁后再回调 application（内部含阻塞式 WS 发送，不可持锁调用）
    if (was_active) {
        ESP_LOGI(TAG, "Control mode ENDED - chat re-enabled");
        SetControlModeEnabled(false);
    }

    // ⑤ 推一条锁定消息让前端立即显示锁屏
    const char* expired =
        "{\"t\":\"state\",\"s\":\"idle\",\"ses\":false,\"now\":0,\"end\":0,\"ctrl\":false,\"ctrl_"
        "end\":0}";
    SendToAllWsClients(expired, strlen(expired));
    ESP_LOGI(TAG, "Control cleanup task=%s stack_min_free=%uB", pcTaskGetName(nullptr),
             (unsigned)uxTaskGetStackHighWaterMark(nullptr));
}

void WebServer::TouchControlMode() {
    WsLifecycleLock lifecycle(ws_lifecycle_mutex_);
    if (stopping_.load() || !session_mutex_) return;
    xSemaphoreTake(session_mutex_, portMAX_DELAY);
    if (control_mode_) {
        int64_t now_ms = esp_timer_get_time() / 1000;
        control_mode_last_msg_ms_ = now_ms;
        control_mode_end_ms_      = now_ms + (int64_t)kSessionDurationMs;
    }
    xSemaphoreGive(session_mutex_);
}

// 遥控自动表情：动作变化才刷（抖动防抖），停车保持
// 映射到 OledDisplay::SetEmotion 实际支持的 5 种：
//   前进 happy(笑眼) / 后退 sad(哭眼) / 左转 listening(视线向左) / 右转 thinking(视线向右)
//   注意：excited/confused/surprised 等 OLED 不认，会落到 neutral → 表情不动
void WebServer::AutoEmotionForDrive(int steer, int throttle) {
    const char* e = nullptr;
    if      (throttle >  15) e = "happy";      // 前进：笑眼
    else if (throttle < -15) e = "sad";        // 后退：哭眼
    else if (steer < -15)    e = "listening";  // 左转：视线向左
    else if (steer >  15)    e = "thinking";   // 右转：视线向右
    else return;                               // 停车：保持当前表情
    // ⚠️ 必须真的按时间去抖：这个函数被摇杆帧 25~40Hz 调用，而 SetEmotion 内部
    //   要抢显示锁（OledDisplay::Lock(100)）+ std::string 堆分配 + 20 多条 strcmp。
    //   原来注释写"节流 1.5s"但代码只有 strcmp 去重 → 转向在 ±15 附近抖动时
    //   每秒几十次抢锁，正好和渲染任务推整帧（100kHz 下 92ms）撞车，
    //   joy 帧在 httpd 里排队 → 遥控发飘。
    int64_t now_ms = esp_timer_get_time() / 1000;
    if (strcmp(e, last_auto_emotion_) == 0) return;
    if (now_ms - last_auto_emotion_ms_ < 1200) return;
    last_auto_emotion_ms_ = now_ms;
    strncpy(last_auto_emotion_, e, sizeof(last_auto_emotion_) - 1);
    last_auto_emotion_[sizeof(last_auto_emotion_) - 1] = '\0';
    SetEmotion(e);
}

// HTTP handler 共用：检查 session，false 就 503
//   - 浏览器看到 503 不会重试 30s（不浪费 CPU）
esp_err_t WebServer::check_session_active(httpd_req_t *req, bool* is_active) {
    WebServer* server = (WebServer*)req->user_ctx;
    if (!server)
        return ESP_FAIL;
    // ⚠️ 修复"控制模式后按钮 503 遥控不了"：HTTP API 与 WS 同一逻辑——
    //   控制模式同样放行（此前只认语音会话，按钮全被拒）。
    *is_active = server->IsSessionActive() || server->IsControlMode();
    if (*is_active)
        return ESP_OK;
    const char* body =
        "{\"error\":\"session_locked\",\"hint\":\"say \\\"你好小智\\\" to unlock 5 min\"}";
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_status(req, "503 Service Unavailable");
    httpd_resp_send(req, body, HTTPD_RESP_USE_STRLEN);
    return ESP_FAIL;
}

// ════════════════════════════════════════════════════════════════════════════
//  WebSocket 客户端管理
// ════════════════════════════════════════════════════════════════════════════

bool WebServer::AddWsClient(httpd_req_t* req) {
    WsLifecycleLock lifecycle(ws_lifecycle_mutex_);
    if (stopping_.load() || !ws_clients_mutex_ || req->sess_ctx || !StartControlModeTimerLocked())
        return false;
    auto* context = new (std::nothrow)
        WsSessionContext{this, {httpd_req_to_sockfd(req), req->handle, ++ws_client_generation_}};
    if (!context)
        return false;
    xSemaphoreTake(ws_clients_mutex_, portMAX_DELAY);
    // Keep old subscriptions for deferred cleanup, but fd-based handlers must only
    // see the new generation. Another HTTPD can accept the fd before free_ctx runs.
    for (auto& client : ws_clients_) {
        if (client.fd == context->client.fd)
            client.send_failed = true;
    }
    ws_clients_.push_back(context->client);
    const unsigned total = ws_clients_.size();
    xSemaphoreGive(ws_clients_mutex_);
    req->sess_ctx = context;
    req->free_ctx = FreeWsSessionContext;
    ESP_LOGI(TAG, "WS client %d added (total=%u)", context->client.fd, total);
    return true;
}

void WebServer::FreeWsSessionContext(void* ctx) {
    auto* context = static_cast<WsSessionContext*>(ctx);
    WebServer* server = context->server;
    // HTTPD can destroy a session while a producer owns lifecycle and waits for
    // queue_work. Mark the client and wake the monitor; never run lifecycle/I/O.
    xSemaphoreTake(server->ws_clients_mutex_, portMAX_DELAY);
    for (auto& client : server->ws_clients_) {
        if (client.fd == context->client.fd && client.owner == context->client.owner &&
            client.generation == context->client.generation) {
            client.send_failed = true;
            break;
        }
    }
    xSemaphoreGive(server->ws_clients_mutex_);
    {
        std::lock_guard<std::mutex> lock(server->control_mode_timer_mutex_);
        if (server->control_mode_timer_handle_)
            xTaskNotifyGive(server->control_mode_timer_handle_);
    }
    delete context;
}

void WebServer::RemoveFailedWsClients() {
    WsLifecycleLock lifecycle(ws_lifecycle_mutex_);
    for (;;) {
        WsClient failed{};
        bool found = false;
        xSemaphoreTake(ws_clients_mutex_, portMAX_DELAY);
        for (const auto& client : ws_clients_) {
            if (client.send_failed) {
                failed = client;
                found = true;
                break;
            }
        }
        xSemaphoreGive(ws_clients_mutex_);
        if (!found || stopping_.load())
            return;
        RemoveWsClient(failed);
    }
}

// The browser sends compact unsigned decimal fields. Reject overflow, fractions and duplicates.
static bool ReadDriveUint(const char* command, const char* key, uint32_t& value) {
    const char* field = strstr(command, key);
    if (!field) return false;
    const char* p = field + strlen(key);
    if (*p < '0' || *p > '9' || strstr(p, key)) return false;
    value = 0;
    do {
        const unsigned digit = *p++ - '0';
        if (value > (UINT32_MAX - digit) / 10) return false;
        value = value * 10 + digit;
    } while (*p >= '0' && *p <= '9');
    return *p == ',' || *p == '}';
}

// Caller holds lifecycle through dispatch: removal cannot race a checked command.
bool WebServer::AcceptWsDrive(httpd_req_t* req, bool moving, const char* command) {
    auto* ctx = static_cast<WsSessionContext*>(req->sess_ctx);
    if (!ctx || stopping_ || !kHasMotors || (!IsSessionActive() && !IsControlMode())) return false;
    bool live = false;
    xSemaphoreTake(ws_clients_mutex_, portMAX_DELAY);
    for (const auto& c : ws_clients_) {
        if (c.generation == ctx->client.generation && !c.send_failed) {
            live = true;
            break;
        }
    }
    xSemaphoreGive(ws_clients_mutex_);
    if (!live) return false;
    // Both legacy fields must be absent. Never reinterpret a malformed pair as legacy.
    const bool has_metadata = strstr(command, "\"seq\"") || strstr(command, "\"stamp\"");
    if (has_metadata) {
        ctx->stamped_drive = true;
        uint32_t seq = 0, stamp = 0;
        const uint32_t now = esp_timer_get_time() / 1000;
        const bool valid = ReadDriveUint(command, "\"seq\":", seq) &&
                           ReadDriveUint(command, "\"stamp\":", stamp) &&
                           seq > ctx->last_action_seq && now - stamp < 1200 &&
                           (!ctx->last_action_seq || now - stamp <= now - ctx->last_action_stamp);
        if (valid) {
            ctx->last_action_seq = seq;
            ctx->last_action_stamp = stamp;
        } else if (moving) {
            return false;
        }
    } else if (moving && ctx->stamped_drive) {
        return false;
    }
    drive_generation_ = moving ? ctx->client.generation : 0;
    return true;
}

void WebServer::StopWsDrive(uint64_t generation) {
    if (generation && drive_generation_ == generation) {
        drive_generation_ = 0;
        InvokeSteer(0, 0);
        InvokeMotorControl(0, 0);
    }
}

void WebServer::SetWsClientControl(int fd, bool on) {
    WsLifecycleLock lifecycle(ws_lifecycle_mutex_);
    if (stopping_.load() || !ws_clients_mutex_)
        return;
    bool found = false;
    bool any_control = false;
    xSemaphoreTake(ws_clients_mutex_, portMAX_DELAY);
    for (auto& client : ws_clients_) {
        if (client.fd == fd && !client.send_failed) {
            client.control_on = on;
            found = true;
        }
        any_control |= client.control_on;
    }
    xSemaphoreGive(ws_clients_mutex_);
    if (!found)
        return;
    if (on)
        StartControlMode();
    else if (!any_control)
        EndControlMode();
}

void WebServer::RemoveWsClient(const WsClient& client) {
    const int fd = client.fd;
    WsLifecycleLock lifecycle(ws_lifecycle_mutex_);
    if (stopping_.load() || !ws_clients_mutex_)
        return;
    bool removed = false;
    bool last_one_gone = false;
    bool was_audio = false;
    bool was_control = false;
    bool any_control_left = false;
    bool any_audio_left = false;
    if (xSemaphoreTake(ws_clients_mutex_, portMAX_DELAY) == pdTRUE) {
        auto it = ws_clients_.begin();
        while (it != ws_clients_.end()) {
            if (it->fd == fd && it->owner == client.owner && it->generation == client.generation) {
                was_audio = it->audio_on;
                was_control = it->control_on;
                it = ws_clients_.erase(it);
                removed = true;
                break;
            } else
                ++it;
        }
        for (auto& c : ws_clients_) {
            any_audio_left |= c.audio_on;
            any_control_left |= c.control_on;
        }
        // 在锁内判断"是否最后一个"，避免并发下误判
        last_one_gone = ws_clients_.empty();
        xSemaphoreGive(ws_clients_mutex_);
        if (removed)
            ESP_LOGI(TAG, "WS client %d removed (total=%u)", fd, (unsigned)ws_clients_.size());
    }
    if (!removed)
        return;
    StopWsDrive(client.generation);

    // 走掉的是最后一个音频订阅者 → 关掉下行链路（AudioService 侧立即零开销）
    if (was_audio && !any_audio_left) {
        AudioBridge::SetDownlinkEnabled(false);
        AudioBridge::Flush();  // 清掉上行积压，别让下一段对讲先播旧声音
        Application::GetInstance().EnableAudioMonitor(false);
    }

    if (was_control && !any_control_left && control_mode_)
        EndControlMode();

    // ⚠️ 安全兜底（锁外执行）：最后一个网页客户端掉线 → 立即停车。
    //    ─── 为什么必须有 ────────────────────────────────────────
    //    手机锁屏 / 关标签页 / 切后台 / WiFi 断开时，前端来不及发出
    //    松手停车指令；主动停车，不依赖 V2 板级 1200ms 看门狗。
    if (last_one_gone) {
        InvokeSteer(0, 0);
        InvokeMotorControl(0, 0);
        // 停图传流：浏览器退出图传页时 control_exit 常因页面立即导航（location.href='/')
        // 而没送达 → EndControlMode 不触发 → RequestStreamStop 不被调 → stream_handler
        // 泄漏（recv 探测对 multipart 半开连接无效）→ socket/fb 泄漏 → 二次进入黑屏。
        RequestStreamStop();
        // 关标签页 / 切后台 / 手机锁屏时 control_exit 常常送不到 → 控制模式会
        // 挂满 5 分钟：屏幕一直停在表情、唤醒词也一直关着。最后一个客户端
        // 掉线就立即收尾（幂等，已经在控制模式才动）。
        if (control_mode_) {
            ESP_LOGI(TAG, "last WS client gone → EndControlMode (回到待机时钟)");
            EndControlMode();
        }
    }
}

void WebServer::QueueSecureWsSend(const WsClient& client, const uint8_t* data, size_t len,
                                  bool binary) {
    SecureWsJob* job;
    {
        std::lock_guard<std::mutex> lock(secure_ws_mutex_);
        if (stopping_.load())
            return;
        const size_t same_type = std::count_if(
            secure_ws_jobs_.begin(), secure_ws_jobs_.end(),
            [binary](const SecureWsJob* pending) { return pending->binary == binary; });
        // Bound owned audio to three frames; state/heartbeat work has two separate slots.
        if (same_type >= (binary ? 3U : 2U))
            return;
        job = new SecureWsJob{this, client, binary, std::vector<uint8_t>(data, data + len)};
        secure_ws_jobs_.push_back(job);
        ++secure_ws_enqueuing_;
    }
    // Do not hold a mutex the HTTPD callback needs while queue_work can block.
    const esp_err_t err = httpd_queue_work(client.owner, SecureWsSendWork, job);
    {
        std::lock_guard<std::mutex> lock(secure_ws_mutex_);
        --secure_ws_enqueuing_;
        if (err != ESP_OK) {
            const auto it = std::find(secure_ws_jobs_.begin(), secure_ws_jobs_.end(), job);
            if (it != secure_ws_jobs_.end())
                secure_ws_jobs_.erase(it);
            delete job;
        }
    }
}

void WebServer::FinishSecureWsJob(SecureWsJob* job) {
    std::lock_guard<std::mutex> lock(secure_ws_mutex_);
    const auto it = std::find(secure_ws_jobs_.begin(), secure_ws_jobs_.end(), job);
    if (it != secure_ws_jobs_.end())
        secure_ws_jobs_.erase(it);
    delete job;
}

void WebServer::SecureWsSendWork(void* arg) {
    auto* job = static_cast<SecureWsJob*>(arg);
    WebServer* server = job->server;
    bool current = false;
    if (!server->stopping_.load() && server->ws_clients_mutex_ &&
        xSemaphoreTake(server->ws_clients_mutex_, pdMS_TO_TICKS(10)) == pdTRUE) {
        for (const auto& client : server->ws_clients_) {
            if (client.fd == job->client.fd && client.owner == job->client.owner &&
                client.generation == job->client.generation && !client.send_failed &&
                (!job->binary || (client.audio_on && server->control_mode_.load()))) {
                current = true;
                break;
            }
        }
        xSemaphoreGive(server->ws_clients_mutex_);
    }
    // Owner HTTPD serializes TLS reads, writes, automatic control replies, and destruction.
    // A generation check also rejects a new WS session that reused the same fd.
    bool failed = false;
    if (current) {
        if (httpd_ws_get_fd_info(job->client.owner, job->client.fd) != HTTPD_WS_CLIENT_WEBSOCKET) {
            failed = true;
        } else {
            httpd_ws_frame_t frame = {};
            frame.final = true;
            frame.type = job->binary ? HTTPD_WS_TYPE_BINARY : HTTPD_WS_TYPE_TEXT;
            frame.payload = job->data.data();
            frame.len = job->data.size();
            failed = httpd_ws_send_frame_async(job->client.owner, job->client.fd, &frame) != ESP_OK;
            if (failed)
                shutdown(job->client.fd, SHUT_RDWR);
        }
    }
    if (failed && xSemaphoreTake(server->ws_clients_mutex_, pdMS_TO_TICKS(10)) == pdTRUE) {
        for (auto& client : server->ws_clients_) {
            if (client.fd == job->client.fd && client.owner == job->client.owner &&
                client.generation == job->client.generation)
                client.send_failed = true;
        }
        xSemaphoreGive(server->ws_clients_mutex_);
    }
    // Never take lifecycle or call RemoveWsClient here: producers may own lifecycle.
    server->FinishSecureWsJob(job);
}

void WebServer::SendToAllWsClients(const char* data, size_t len) {
    if (!ws_clients_mutex_ || !server_handle_)
        return;
    if (xSemaphoreTake(ws_clients_mutex_, pdMS_TO_TICKS(20)) != pdTRUE)
        return;

    // 复制 fd 列表到局部，避免发送时持锁太久
    std::vector<WsClient> clients;
    for (const auto& client : ws_clients_) {
        if (!client.send_failed)
            clients.push_back(client);
    }
    xSemaphoreGive(ws_clients_mutex_);

    if (clients.empty())
        return;
    for (const auto& client : clients) {
        if (client.owner != server_handle_)
            QueueSecureWsSend(client, reinterpret_cast<const uint8_t*>(data), len, false);
    }

    // ⚠️ 串行化所有 WS 写入：httpd 任务和音频下行发送任务会同时写同一批 fd
    if (ws_send_mutex_ && xSemaphoreTake(ws_send_mutex_, pdMS_TO_TICKS(200)) != pdTRUE)
        return;
    if (stopping_.load()) {
        if (ws_send_mutex_)
            xSemaphoreGive(ws_send_mutex_);
        return;
    }
    std::vector<WsClient> failed;
    for (const auto& client : clients) {
        if (client.owner != server_handle_)
            continue;
        httpd_ws_frame_t frame = {
            .final = true,
            .fragmented = false,
            .type = HTTPD_WS_TYPE_TEXT,
            .payload = (uint8_t*)data,
            .len = len,
        };
        if (httpd_ws_send_frame_async(client.owner, client.fd, &frame) != ESP_OK) {
            failed.push_back(client);  // 失败多半是对端断了，锁外再清理
        }
    }
    if (ws_send_mutex_)
        xSemaphoreGive(ws_send_mutex_);

    for (const auto& client : failed) {
        ESP_LOGD(TAG, "WS send to fd=%d failed, will remove", client.fd);
        RemoveWsClient(client);
    }
}

// 二进制帧广播：只发给 audio_on 的客户端（图传页订阅了"车→手机"音频）
//   ⚠️ 由 AudioBridge 的上行/下行链路在音频任务里调用，必须尽快返回：
//     拿锁用极短超时（失败就丢这一帧），发送失败按断连懒清理。
void WebServer::SendBinaryToWsClients(const uint8_t* data, size_t len) {
    if (data == nullptr || len == 0 || !ws_clients_mutex_ || !server_handle_)
        return;

    std::vector<WsClient> clients;
    if (xSemaphoreTake(ws_clients_mutex_, pdMS_TO_TICKS(10)) == pdTRUE) {
        clients.reserve(ws_clients_.size());
        for (auto& c : ws_clients_) {
            if (c.audio_on && !c.send_failed)
                clients.push_back(c);
        }
        xSemaphoreGive(ws_clients_mutex_);
    }
    if (clients.empty())
        return;  // 没人订阅 → 一字节都不发（省 WiFi 带宽）
    for (const auto& client : clients) {
        if (client.owner != server_handle_)
            QueueSecureWsSend(client, data, len, true);
    }

    httpd_ws_frame_t frame = {
        .final = true,
        .fragmented = false,
        .type = HTTPD_WS_TYPE_BINARY,
        .payload = (uint8_t*)data,
        .len = len,
    };
    // 与 httpd 任务的状态帧串行化（否则同一 socket 上两路写会交错）
    if (ws_send_mutex_ && xSemaphoreTake(ws_send_mutex_, pdMS_TO_TICKS(200)) != pdTRUE)
        return;
    if (stopping_.load()) {
        if (ws_send_mutex_)
            xSemaphoreGive(ws_send_mutex_);
        return;
    }
    std::vector<WsClient> failed;
    for (const auto& client : clients) {
        if (client.owner != server_handle_)
            continue;
        if (httpd_ws_send_frame_async(client.owner, client.fd, &frame) != ESP_OK)
            failed.push_back(client);
    }
    if (ws_send_mutex_)
        xSemaphoreGive(ws_send_mutex_);

    for (const auto& client : failed) {
        ESP_LOGD(TAG, "WS bin send to fd=%d failed, will remove", client.fd);
        RemoveWsClient(client);
    }
}

// 设置某客户端的下行音频订阅，并同步 AudioBridge 全局开关
//   AudioBridge 在音频输入任务里先查全局开关，关着时整条链路零开销
void WebServer::SetWsClientAudio(int fd, bool on) {
    WsLifecycleLock lifecycle(ws_lifecycle_mutex_);
    if (stopping_.load() || !ws_clients_mutex_)
        return;
    if (on && !control_mode_.load())
        return;
    bool any_on = false;
    bool found = false;
    if (xSemaphoreTake(ws_clients_mutex_, pdMS_TO_TICKS(30)) == pdTRUE) {
        for (auto& c : ws_clients_) {
            if (c.fd == fd && !c.send_failed) {
                c.audio_on = on;
                found = true;
            }
            if (c.audio_on)
                any_on = true;
        }
        xSemaphoreGive(ws_clients_mutex_);
    }
    if (!found && on)
        return;  // 客户端不在列表里（可能已断开）
    AudioBridge::SetDownlinkEnabled(any_on);
    // ⚠️ 必须同步开/关 AudioService 的 monitor：
    //   AS_EVENT_AUDIO_MONITOR_RUNNING 既控制"麦克风采不采"，也控制
    //   audio_monitor_sink_ 会不会被调用。不开这个位 = sink 永远收不到帧
    //   （图传页看起来"订阅成功"但一点声音都没有）。
    Application::GetInstance().EnableAudioMonitor(any_on);
    ESP_LOGI(TAG, "audio subscription fd=%d -> %d (any=%d)", fd, on ? 1 : 0, any_on ? 1 : 0);
}

bool WebServer::IsWsClientAudio(int fd) {
    bool enabled = false;
    if (ws_clients_mutex_ && xSemaphoreTake(ws_clients_mutex_, pdMS_TO_TICKS(10)) == pdTRUE) {
        for (const auto& client : ws_clients_) {
            if (client.fd == fd && !client.send_failed) {
                enabled = client.audio_on;
                break;
            }
        }
        xSemaphoreGive(ws_clients_mutex_);
    }
    return enabled;
}

bool WebServer::AnyWsAudioClient() {
    if (!ws_clients_mutex_) return false;
    bool any = false;
    if (xSemaphoreTake(ws_clients_mutex_, pdMS_TO_TICKS(30)) == pdTRUE) {
        for (auto& c : ws_clients_) {
            if (c.audio_on) { any = true; break; }
        }
        xSemaphoreGive(ws_clients_mutex_);
    }
    return any;
}

void WebServer::BroadcastStateJson(const char* json_str) {
    if (!json_str) return;
    size_t len = strlen(json_str);
    if (len == 0 || len >= sizeof(last_state_json_)) return;

    // 1) 缓存最新 state，页面打开时通过 / 的 HTML 嵌入给前端，避免白屏
    if (state_cache_mutex_ && xSemaphoreTake(state_cache_mutex_, pdMS_TO_TICKS(20)) == pdTRUE) {
        memcpy(last_state_json_, json_str, len + 1);
        xSemaphoreGive(state_cache_mutex_);
    }

    // 2) 异步推给所有已连接 WS 客户端
    int n_clients = 0;
    if (ws_clients_mutex_ && xSemaphoreTake(ws_clients_mutex_, pdMS_TO_TICKS(20)) == pdTRUE) {
        n_clients = (int)ws_clients_.size();
        xSemaphoreGive(ws_clients_mutex_);
    }
    SendToAllWsClients(json_str, len);
    ESP_LOGI(TAG, "Broadcast [%s] to %d client(s): %.80s", session_active_ ? "ACTIVE" : "locked", n_clients, json_str);
}

const char* WebServer::GetLastStateJson() const {
    if (state_cache_mutex_ && xSemaphoreTake(state_cache_mutex_, pdMS_TO_TICKS(20)) == pdTRUE) {
        const char* p = last_state_json_;
        xSemaphoreGive(state_cache_mutex_);
        return p;
    }
    return "";
}

// WebSocket handler
//   - httpd 自动处理握手（因为 .is_websocket = true）
//   - 这里只需要管：收消息（来自浏览器的控制）+ 连接关闭
esp_err_t WebServer::ws_handler(httpd_req_t* req) {
    WebServer* server = (WebServer*)req->user_ctx;
    if (!server)
        return ESP_FAIL;
    // ⚠️ 这里绝对不能打 ESP_LOGI：摇杆帧 25~40Hz 全走这个函数，每帧一条串口
    //   日志（USB-Serial-JTAG 一条几 ms）会直接给遥控链路加几十 ms 抖动，
    //   还挤占音频任务。连接/断开这些"低频事件"在下面各自分支里打即可。

    // 区分握手阶段 vs 帧阶段
    //   握手时 httpd 已经处理了 Upgrade，这里只处理已升级后的帧
    if (req->method == HTTP_GET) {
        // is_websocket=true 后，httpd 已发 101 Switching Protocols 并切换到 WS 协议。
        // 这里处理新客户端接入 + 立即推一份最新 state。
        // 之前用 httpd_ws_get_fd_info 检查发现会返回 INVALID → 让客户端重连 → 死循环，
        // 所以这里直接信任 is_websocket 标志，不做额外检查。
        int fd = httpd_req_to_sockfd(req);
        if (!server->AddWsClient(req))
            return ESP_FAIL;
        // ⚠️ 遥控报文是"每帧几十字节"的小包：lwIP 默认开 Nagle，小包要等前一个
        //   ACK 才发（最坏几十 ms）。控制链路必须关掉，否则握手/状态帧也会排队。
        int nodelay = 1;
        setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));

        // 立即推一份最新 state（让新连接同步当前状态，不显示 5s "连接中"）
        const char* cached = server->GetLastStateJson();
        if (cached && cached[0]) {
            httpd_ws_frame_t frame = {
                .final = true, .fragmented = false,
                .type = HTTPD_WS_TYPE_TEXT,
                .payload = (uint8_t*)cached,
                .len = strlen(cached),
            };
            if (server->ws_send_mutex_) xSemaphoreTake(server->ws_send_mutex_, portMAX_DELAY);
            esp_err_t err = httpd_ws_send_frame(req, &frame);
            if (server->ws_send_mutex_) xSemaphoreGive(server->ws_send_mutex_);
            if (err != ESP_OK) {
                ESP_LOGW(TAG, "Initial state push to fd=%d failed: %d", fd, err);
            }
        }
        return ESP_OK;
    }

    // 收帧
    httpd_ws_frame_t pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.type = HTTPD_WS_TYPE_TEXT;
    // 先 peek 长度
    esp_err_t err = httpd_ws_recv_frame(req, &pkt, 0);
    if (err != ESP_OK) {
        // Returning failure destroys the session; free_ctx defers exact cleanup.
        // ⚠️ 必须返回 ESP_FAIL 让 httpd 关掉这个 socket（2026-10-19 实测）：
        //   原来返回 ESP_OK，httpd 认为请求处理完了但连接还在，于是**立刻再次
        //   调用 handler** → recv 又失败 → 又 RemoveWsClient …… 客户端断开后
        //   变成每秒几百次死循环：日志刷屏、CPU 空转、每轮还额外 InvokeSteer(0,0)。
        //   实测日志里 "WS client 58 removed (total=0)" 连打几百行。
        return ESP_FAIL;
    }
    // IDF handles CLOSE/PING automatically (handle_ws_control_frames=false).
    // Session free_ctx covers CLOSE, transport errors, LRU eviction, and Stop.
    if (pkt.type == HTTPD_WS_TYPE_CLOSE)
        return ESP_FAIL;
    if (pkt.len == 0) return ESP_OK;  // ping-only 帧

    // ⚠️ 长度上限校验（防畸形帧头导致溢出 + 越界写）
    //   pkt.len 直接取自 WS 帧头，理论上限 2^64-1。没有这道闸会怎样：
    //     ① malloc(pkt.len + 1)：pkt.len+1 **整数溢出为 0** → malloc(0)
    //        newlib 下返回非 NULL（不是 NULL！），于是 !buf 的判空形同虚设；
    //     ② buf[pkt.len] = '\0'：向 2^64-1 的偏移写 0 → 立即 LoadStore 异常
    //        → 设备 panic 重启。一条畸形帧就能把车打重启。
    //   实测正常控制报文（joy / act / emotion / interrupt）都远小于 512 字节，
    //   超限一律视为异常客户端，断开（断开会触发停车，安全）。
    // 二进制帧 = 上行对讲 PCM（16k/16bit/单声道），比控制报文大得多；
    //   文本帧仍按 512 限制（摇杆/动作报文都远小于此）。
    const bool is_bin = (pkt.type == HTTPD_WS_TYPE_BINARY);
    const size_t max_len = is_bin ? (size_t)(16 * 1024) : (size_t)512;
    if (pkt.len > max_len) {
        ESP_LOGW(TAG, "WS frame too large (%u bytes, bin=%d), dropping client", (unsigned)pkt.len,
                 is_bin ? 1 : 0);
        // Returning failure destroys the session; free_ctx defers exact cleanup.
        return ESP_FAIL;  // 关连接，否则 handler 会被 httpd 反复重入
    }

    // 分配 payload 缓冲（此时 pkt.len <= 512，+1 不可能溢出）
    uint8_t* buf = (uint8_t*)malloc(pkt.len + 1);
    if (!buf)
        return ESP_OK;
    pkt.payload = buf;
    err = httpd_ws_recv_frame(req, &pkt, pkt.len);
    if (err != ESP_OK) {
        free(buf);
        // Returning failure destroys the session; free_ctx defers exact cleanup.
        return ESP_FAIL;  // 关连接，否则 handler 会被 httpd 反复重入
    }
    buf[pkt.len] = '\0';

    // ── 二进制帧：上行对讲（手机麦克风 → 车喇叭）──
    //   payload 是裸 PCM int16 小端，不做任何 JSON 解析。
    //   直接丢给 AudioBridge 的队列（最多 500ms，超了丢最旧），
    //   httpd 任务绝不在这里等 I2S。
    if (is_bin) {
        if constexpr (!AudioBridge::kCameraAudioEnabled) {
            free(buf);
            return ESP_OK;
        }
        WsLifecycleLock lifecycle(server->ws_lifecycle_mutex_);
        if (!server->stopping_.load() && server->IsControlMode() &&
            server->IsWsClientAudio(httpd_req_to_sockfd(req)) && pkt.len >= sizeof(int16_t) &&
            pkt.len % sizeof(int16_t) == 0) {
            server->TouchControlMode();
            AudioBridge::PushUplink(reinterpret_cast<const int16_t*>(buf),
                                    pkt.len / sizeof(int16_t));
            // 低频诊断：每 50 帧（约 1s@20ms/帧）打一条，用于区分
            //   "前端根本没发上来" / "发上来了但喇叭没声"
            static uint32_t s_up_frames = 0;
            if ((++s_up_frames % 50) == 1) {
                ESP_LOGI(TAG, "uplink pcm frames=%u last=%uB",
                         (unsigned)s_up_frames, (unsigned)pkt.len);
            }
        }
        free(buf);
        return ESP_OK;
    }

    // 解析消息类型（极简 JSON 解析，避免 cJSON 体积）
    //   {t:"joy", s:steer, th:throttle}  摇杆
    //   {t:"act", a:"move_forward"}      动作按钮
    //   {t:"stop"}                      停止
    //   {t:"ping"}                      心跳
    char* p = (char*)buf;

#if CONFIG_BOARD_TYPE_ZHENGCHEN_TOY
    // Reject absent hardware explicitly, including commands sent outside a session.
    cJSON* command = cJSON_Parse(p);
    const cJSON* type = cJSON_GetObjectItemCaseSensitive(command, "t");
    const char* name = cJSON_IsString(type) ? type->valuestring : "";
    const bool unsupported = strcmp(name, "joy") == 0 || strcmp(name, "act") == 0 ||
        strcmp(name, "stop") == 0 || strcmp(name, "servo") == 0 ||
        strcmp(name, "set_motor_calib") == 0 || strcmp(name, "dist_get") == 0 ||
        strcmp(name, "dist_cfg") == 0 || strcmp(name, "emotion") == 0 ||
        strcmp(name, "control_enter") == 0 || strcmp(name, "control_exit") == 0;
    cJSON_Delete(command);
    if (unsupported) {
        const char response[] = "{\"t\":\"error\",\"status\":\"unsupported\","
                                "\"error\":\"motor, distance and display controls unsupported on this board\"}";
        httpd_ws_frame_t frame = {};
        frame.type = HTTPD_WS_TYPE_TEXT;
        frame.payload = reinterpret_cast<uint8_t*>(const_cast<char*>(response));
        frame.len = sizeof(response) - 1;
        if (server->ws_send_mutex_) xSemaphoreTake(server->ws_send_mutex_, portMAX_DELAY);
        err = httpd_ws_send_frame(req, &frame);
        if (server->ws_send_mutex_) xSemaphoreGive(server->ws_send_mutex_);
        free(buf);
        return err;
    }
#endif

    // Lamp commands bypass motor sessions without adding JSON allocations to high-rate joy frames.
    if (strstr(p, "light_get") || strstr(p, "light_set")) {
        const char* parse_end = nullptr;
        cJSON* command = cJSON_ParseWithLengthOpts(p, pkt.len + 1, &parse_end, true);
        const cJSON* type = cJSON_GetObjectItemCaseSensitive(command, "t");
        const bool get = cJSON_IsString(type) && strcmp(type->valuestring, "light_get") == 0;
        const bool set = cJSON_IsString(type) && strcmp(type->valuestring, "light_set") == 0;
        const char* error = nullptr;
        if (!cJSON_IsObject(command) || parse_end != p + pkt.len || (!get && !set)) {
            error = "彩灯指令格式错误";
        } else if (set) {
            const cJSON* on = cJSON_GetObjectItemCaseSensitive(command, "on");
            const cJSON* mode = cJSON_GetObjectItemCaseSensitive(command, "mode");
            int values[] = {-1, -1, -1, -1};
            const char* names[] = {"red", "green", "blue", "brightness"};
            const cJSON* speed = cJSON_GetObjectItemCaseSensitive(command, "speed");
            bool valid = cJSON_IsBool(on) && (!speed || (SetBoardLightAnimation &&
                cJSON_IsNumber(speed) && speed->valuedouble == speed->valueint &&
                speed->valueint >= 0 && speed->valueint <= 100));
            for (int i = 0; i < 4; ++i) {
                const cJSON* value = cJSON_GetObjectItemCaseSensitive(command, names[i]);
                if (!value)
                    continue;
                const int max = i == 3 ? 100 : 255;
                if (!cJSON_IsNumber(value) || value->valuedouble != value->valueint ||
                    value->valueint < 0 || value->valueint > max) {
                    valid = false;
                    break;
                }
                values[i] = value->valueint;
            }
            if (mode) {
                valid = valid && cJSON_IsString(mode) &&
                    (strcmp(mode->valuestring, "steady") == 0 ||
                     strcmp(mode->valuestring, "breathe") == 0 ||
                     strcmp(mode->valuestring, "chase") == 0 ||
                     strcmp(mode->valuestring, "rainbow") == 0 ||
                     strcmp(mode->valuestring, "candle") == 0 ||
                     strcmp(mode->valuestring, "rhythm") == 0);
            }
            if (!valid) {
                error = "开关须为布尔值，RGB 须为 0~255 整数，亮度和速度须为 0~100 整数，请选择有效灯效";
            } else if (SetBoardLightAnimation) {
                if (!SetBoardLightAnimation(cJSON_IsTrue(on), values[0], values[1], values[2],
                                            values[3], mode ? mode->valuestring : nullptr,
                                            speed ? speed->valueint : -1)) {
                    error = "彩灯不可用或提交失败";
                }
            } else if (mode ? (!SetBoardLightEffect ||
                       !SetBoardLightEffect(cJSON_IsTrue(on), values[0], values[1],
                                            values[2], values[3], mode->valuestring))
                      : (!SetBoardLight || !SetBoardLight(cJSON_IsTrue(on), values[0], values[1],
                                                          values[2], values[3]))) {
                error = "彩灯不可用或提交失败";
            }
        }
        cJSON_Delete(command);

        cJSON* response = cJSON_CreateObject();
        if (!response || !cJSON_AddStringToObject(response, "t", "light")) {
            cJSON_Delete(response);
            free(buf);
            return ESP_ERR_NO_MEM;
        }
        cJSON* state = GetBoardLightState ? GetBoardLightState() : cJSON_CreateObject();
        if (!state || (!GetBoardLightState && !cJSON_AddBoolToObject(state, "available", false)) ||
            !cJSON_AddItemToObject(response, "d", state)) {
            // Failed attachment leaves ownership with the caller.
            cJSON_Delete(state);
            cJSON_Delete(response);
            free(buf);
            return ESP_ERR_NO_MEM;
        }
        if (error && !cJSON_AddStringToObject(response, "error", error)) {
            cJSON_Delete(response);
            free(buf);
            return ESP_ERR_NO_MEM;
        }
        char* out = cJSON_PrintUnformatted(response);
        cJSON_Delete(response);
        if (!out) {
            free(buf);
            return ESP_ERR_NO_MEM;
        }
        httpd_ws_frame_t frame = {};
        frame.type = HTTPD_WS_TYPE_TEXT;
        frame.payload = reinterpret_cast<uint8_t*>(out);
        frame.len = strlen(out);
        if (server->ws_send_mutex_)
            xSemaphoreTake(server->ws_send_mutex_, portMAX_DELAY);
        err = httpd_ws_send_frame(req, &frame);
        if (server->ws_send_mutex_)
            xSemaphoreGive(server->ws_send_mutex_);
        cJSON_free(out);
        free(buf);
        return err;
    }

    // session 没开就只允许 ping / control_enter / control_exit / set_motor_calib
    //   - control_enter 必须允许通过（否则永远进不去控制模式）
    //   - set_motor_calib 改的是无危害的配置（接线修正），任何时候都允许
    //   - control_mode 开启后绕过此检查（控制页面用户不需要喊"你好小智"）
    bool is_ping = strstr(p, "\"t\":\"ping\"") != nullptr;
    bool is_ctrl_enter = strstr(p, "\"t\":\"control_enter\"") != nullptr;
    bool is_ctrl_exit  = strstr(p, "\"t\":\"control_exit\"")  != nullptr;
    bool is_calib      = strstr(p, "\"t\":\"set_motor_calib\"") != nullptr;
    bool is_emotion    = strstr(p, "\"t\":\"emotion\"")       != nullptr;  // 表情按钮锁定时也放行（不碰电机）
    bool is_interrupt  = strstr(p, "\"t\":\"interrupt\"")    != nullptr;  // 切换对话按钮：锁定时也放行（语义同 BOOT 键）
    // 距离保护面板：锁定时也放行（只是读阈值/实时距离，不动电机）
    bool is_dist_get   = strstr(p, "\"t\":\"dist_get\"")      != nullptr;
    bool is_dist_cfg   = strstr(p, "\"t\":\"dist_cfg\"")      != nullptr;
    // 对讲订阅/退订：锁定时也放行（不碰电机，图传页本身就在控制模式里用）
    bool is_audio_on   = strstr(p, "\"t\":\"audio_on\"")      != nullptr;
    bool is_audio_off  = strstr(p, "\"t\":\"audio_off\"")     != nullptr;
    const bool is_toy_camera_rotate = !kHasMotors &&
        strstr(p, "\"t\":\"cam_rotate\"") != nullptr;
    if (!server->IsSessionActive() && !server->IsControlMode()
        && !is_ping && !is_ctrl_enter && !is_ctrl_exit && !is_calib && !is_emotion && !is_interrupt
        && !is_dist_get && !is_dist_cfg && !is_audio_on && !is_audio_off && !is_toy_camera_rotate) {
        free(buf);
        return ESP_OK;
    }

    if (is_ping) {
        if (kHasMotors && strstr(p, "\"drive\":1")) {
            // A drive probe opts this socket into stamped commands, without renewing motion.
            if (auto* ctx = static_cast<WsSessionContext*>(req->sess_ctx)) ctx->stamped_drive = true;
            char pong[48];
            snprintf(pong, sizeof(pong), "{\"t\":\"pong\",\"ms\":%u}",
                     (unsigned)(esp_timer_get_time() / 1000));
            httpd_ws_frame_t frame = {};
            frame.type = HTTPD_WS_TYPE_TEXT;
            frame.payload = reinterpret_cast<uint8_t*>(pong);
            frame.len = strlen(pong);
            if (server->ws_send_mutex_) xSemaphoreTake(server->ws_send_mutex_, portMAX_DELAY);
            err = httpd_ws_send_frame(req, &frame);
            if (server->ws_send_mutex_) xSemaphoreGive(server->ws_send_mutex_);
            free(buf);
            return err;
        }
        if (server->IsWsClientAudio(httpd_req_to_sockfd(req))) server->TouchControlMode();
    } else if (is_audio_on) {
        if constexpr (!AudioBridge::kCameraAudioEnabled) {
            free(buf);
            return ESP_OK;
        }
        // Audio must own control mode so assistant playback cannot compete with direct PCM.
        WsLifecycleLock lifecycle(server->ws_lifecycle_mutex_);
        const int fd = httpd_req_to_sockfd(req);
        if (!kHasMotors) {
            // Only a talk subscription enters performance mode, never opening the toy camera.
            if (!server->ws_clients_mutex_ || server->stopping_.load()) {
                free(buf);
                return ESP_OK;
            }
            bool busy = false;
            bool registered = false;
            xSemaphoreTake(server->ws_clients_mutex_, portMAX_DELAY);
            for (const auto& client : server->ws_clients_) {
                registered |= client.fd == fd;
                busy |= client.fd != fd && client.audio_on;
            }
            xSemaphoreGive(server->ws_clients_mutex_);
            if (!registered || server->stopping_.load()) {
                free(buf);
                return ESP_OK;
            }
            if (busy) {
                char response[] = "{\"t\":\"error\",\"error\":\"intercom busy\"}";
                httpd_ws_frame_t frame = {};
                frame.type = HTTPD_WS_TYPE_TEXT;
                frame.payload = reinterpret_cast<uint8_t*>(response);
                frame.len = sizeof(response) - 1;
                if (server->ws_send_mutex_) xSemaphoreTake(server->ws_send_mutex_, portMAX_DELAY);
                err = httpd_ws_send_frame(req, &frame);
                if (server->ws_send_mutex_) xSemaphoreGive(server->ws_send_mutex_);
                free(buf);
                return err;
            }
            server->SetWsClientControl(fd, true);
        }
        if (server->IsControlMode()) {
            server->TouchControlMode();
            server->SetWsClientAudio(fd, true);
            if (!kHasMotors && !server->IsWsClientAudio(fd))
                server->SetWsClientControl(fd, false);
        }
    } else if (is_audio_off) {
        WsLifecycleLock lifecycle(server->ws_lifecycle_mutex_);
        const int fd = httpd_req_to_sockfd(req);
        // A nonowner must not flush the toy owner's queued microphone audio.
        if (kHasMotors || server->IsWsClientAudio(fd)) {
            server->SetWsClientAudio(fd, false);
            AudioBridge::Flush();
            if (!kHasMotors) server->SetWsClientControl(fd, false);
        }
    } else if (is_ctrl_enter) {
        server->SetWsClientControl(httpd_req_to_sockfd(req), true);
    } else if (is_ctrl_exit) {
        WsLifecycleLock lifecycle(server->ws_lifecycle_mutex_);
        if (auto* ctx = static_cast<WsSessionContext*>(req->sess_ctx))
            server->StopWsDrive(ctx->client.generation);
        server->SetWsClientAudio(httpd_req_to_sockfd(req), false);
        server->SetWsClientControl(httpd_req_to_sockfd(req), false);
    } else if (strstr(p, "\"t\":\"set_motor_calib\"")) {
        // 接线修正：{t:"set_motor_calib", swap_lr:0/1, inv_l:0/1, inv_r:0/1}
        //   改 motor 自身 invert/swap flag（立即生效）+ 持久化到 NVS（由 application 实现）
        bool swap_lr = false, inv_l = false, inv_r = false;
        char* jp = strstr(p, "\"swap_lr\":");  if (jp) swap_lr = (atoi(jp + 10) != 0) || (strstr(jp, "true") != nullptr);
        jp = strstr(p, "\"inv_l\":");          if (jp) inv_l   = (atoi(jp + 8)  != 0) || (strstr(jp, "true") != nullptr);
        jp = strstr(p, "\"inv_r\":");          if (jp) inv_r   = (atoi(jp + 8)  != 0) || (strstr(jp, "true") != nullptr);
        if (SetMotorSwapLr)     SetMotorSwapLr(swap_lr);
        if (SetMotorInvertLeft) SetMotorInvertLeft(inv_l);
        if (SetMotorInvertRight)SetMotorInvertRight(inv_r);
        if (OnMotorCalibChanged) OnMotorCalibChanged(swap_lr, inv_l, inv_r);
        ESP_LOGI(TAG, "Motor calib updated: swap_lr=%d inv_l=%d inv_r=%d", swap_lr, inv_l, inv_r);
    } else if (is_dist_get) {
        // {t:"dist_get"} → {"t":"dist","d":{...当前阈值 + 实时读数...}}
        if (GetDistanceGuardStatusJson) {
            char out[600];
            snprintf(out, sizeof(out), "{\"t\":\"dist\",\"d\":%s}", GetDistanceGuardStatusJson());
            // ⚠️ 这是**应答**，只回请求方：SendToAllWsClients 会把 A 的轮询结果
            //   也发给 B（含发送者自己），开着两个页面时流量按客户端数平方增长。
            httpd_ws_frame_t f = {};
            f.type = HTTPD_WS_TYPE_TEXT;
            f.payload = (uint8_t*)out;
            f.len = strlen(out);
            if (server->ws_send_mutex_) xSemaphoreTake(server->ws_send_mutex_, portMAX_DELAY);
            httpd_ws_send_frame(req, &f);
            if (server->ws_send_mutex_) xSemaphoreGive(server->ws_send_mutex_);
        }
    } else if (is_dist_cfg) {
        // {t:"dist_cfg", obstacle_mm:N, fall_mm:M} —— 单位 mm，用户自己在页面上填
        int obs = 0, fal = 0;
        char* jp = strstr(p, "\"obstacle_mm\":"); if (jp) obs = atoi(jp + 14);
        jp = strstr(p, "\"fall_mm\":");           if (jp) fal = atoi(jp + 10);
        if (OnDistanceGuardConfig && obs > 0 && fal > 0) {
            OnDistanceGuardConfig(obs, fal);
            ESP_LOGI(TAG, "dist guard: obstacle=%dmm fall=%dmm", obs, fal);
        }
        if (GetDistanceGuardStatusJson) {   // 立刻回一帧，页面不用等轮询
            char out[600];
            snprintf(out, sizeof(out), "{\"t\":\"dist\",\"d\":%s}", GetDistanceGuardStatusJson());
            server->SendToAllWsClients(out, strlen(out));
        }
    } else if (strstr(p, "\"t\":\"stop\"")) {
        WsLifecycleLock lifecycle(server->ws_lifecycle_mutex_);
        if (!server->AcceptWsDrive(req, false, p)) { free(buf); return ESP_OK; }
        if (server->IsControlMode()) server->TouchControlMode();
        server->InvokeSteer(0, 0);
        server->InvokeMotorControl(0, 0);
    } else if (strstr(p, "\"t\":\"act\"")) {
        WsLifecycleLock lifecycle(server->ws_lifecycle_mutex_);
        const char* ap = strstr(p, "\"a\":\"");
        if (!ap || !HandleMotorExecuteByEnum) { free(buf); return ESP_OK; }
        ap += 5;
        const char* end = strchr(ap, '"');
        if (!end) { free(buf); return ESP_OK; }
        const std::string_view name(ap, end - ap);
        struct Action { const char* name; int id, duration, steer, throttle; };
        static constexpr Action actions[] = {
            {"move_forward",  1, 800,    0,  100},
            {"move_backward", 2, 800,    0, -100},
            {"turn_left",     3, 600, -100,    0},
            {"turn_right",    4, 600,  100,    0},
        };
        // An unknown action must not take ownership of another client's running motors.
        for (const auto& action : actions) {
            if (name != action.name) continue;
            if (!server->AcceptWsDrive(req, true, p)) break;
            if (server->IsControlMode()) server->TouchControlMode();
            HandleMotorExecuteByEnum(action.id, 100, action.duration);
            server->AutoEmotionForDrive(action.steer, action.throttle);
            break;
        }
    } else if (strstr(p, "\"t\":\"servo\"")) {
        // {t:"servo", p:pan, ti:tilt} ← 右摇杆：转头 / 抬头
        //   注意："ti" 不会误匹配到类型字段 "t"（"t":"servo" 中 t 后紧跟 ':'）
        int pan = 0, tilt = 0;
        char* pp = strstr(p, "\"p\":");
        if (pp) pan = atoi(pp + 4);
        char* tip = strstr(p, "\"ti\":");
        if (tip) tilt = atoi(tip + 5);
        if (server->IsControlMode()) server->TouchControlMode();
        // 不打日志（同 joy）：高频日志会引入抖动
        server->InvokeServo(pan, tilt);
    } else if (strstr(p, "\"t\":\"joy\"")) {
        // 提取 s / th
        int steer = 0, throttle = 0;
        char* sp = strstr(p, "\"s\":");
        if (sp) steer = atoi(sp + 4);
        char* tp = strstr(p, "\"th\":");
        if (tp) throttle = atoi(tp + 5);
        WsLifecycleLock lifecycle(server->ws_lifecycle_mutex_);
        if (!server->AcceptWsDrive(req, steer || throttle, p)) { free(buf); return ESP_OK; }
        if (server->IsControlMode()) server->TouchControlMode();
        // 不打日志：25Hz 逐条 log 的串口开销会引入抖动延迟
        server->InvokeSteer(steer, throttle);
        // 遥控自动表情（节流 1.5s，别刷爆 display）：
        //   前进 excited / 后退 confused / 转向 loving / 停车 sad
        server->AutoEmotionForDrive(steer, throttle);
    } else if (strstr(p, "\"t\":\"emotion\"")) {
        // {t:"emotion", e:"happy"} → 设备屏幕表情（网页表情按钮）
        char* ep = strstr(p, "\"e\":\"");
        if (ep) {
            ep += 5;
            char* end = strchr(ep, '\"');
            if (end) {
                *end = '\0';
                // 白名单（display 支持的表情）
                static const char* kEmotions[] = {
                    "happy","sad","angry","surprised","confused",
                    "excited","loving","thinking","wake","sad2","neutral"
                };
                for (auto e : kEmotions) {
                    if (strcmp(ep, e) == 0) { server->SetEmotion(ep); break; }
                }
                *end = '\"';
            }
        }
    } else if (strstr(p, "\"t\":\"cam_rotate\"")) {
        // {t:"cam_rotate"} → 图传画面 180° 旋转切换（纠正摄像头颠倒）
        //   弱符号 HandleCameraRotate 在 s3_robot_v2_board.cc 实现（toggle + 存 NVS 断电保持）
        if (HandleCameraRotate) HandleCameraRotate();
    } else if (is_interrupt) {
        // {t:"interrupt"} → 切换对话（与板载 BOOT 键同语义）
        //   空闲 → 唤醒聆听；说话中 → AbortSpeaking；聆听中 → 关闭回 idle
        //   弱符号 HandleBoardToggleChat 在 compact_wifi_board.cc 实现
        //   → Application::GetInstance().ToggleChatState() → MAIN_EVENT_TOGGLE_CHAT
        //   事件组异步派发（main thread 处理），不阻塞 httpd 任务。
        ESP_LOGI(TAG, "WS interrupt: toggle chat");
        server->InvokeToggleChat();
    }

    free(buf);
    return ESP_OK;
}