#include "cam_stream.h"

#include <esp_camera.h>
#include <esp_heap_caps.h>
#include <esp_http_server.h>
#include <esp_https_server.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <errno.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2 || CONFIG_BOARD_TYPE_ZHENGCHEN_TOY
#include <esp_jpeg_enc.h>
#include <freertos/idf_additions.h>
#include <freertos/queue.h>
#include <lwip/inet.h>
#include <climits>
#include <cstdio>
#include <mutex>
#endif
#include <lwip/sockets.h>
#include <atomic>
#include <string>
#include <vector>

#include "jpg/image_to_jpeg.h"
#include "web_server.h"
#include "application.h"
#include "audio_bridge.h"

#define TAG "CamStream"

// 自签证书（CMakeLists 的 EMBED_TXTFILES 嵌入，与主服务器共用一份）
extern const char servercert_pem_start[] asm("_binary_servercert_pem_start");
extern const char servercert_pem_end[]   asm("_binary_servercert_pem_end");
extern const char prvtkey_pem_start[]    asm("_binary_prvtkey_pem_start");
extern const char prvtkey_pem_end[]      asm("_binary_prvtkey_pem_end");

// ───────────────────────────────────────────────────────────────────
//  图传遥控（用户需求：这个状态下关闭一切小智功能，只做图传遥控）
//  /cam     观看+遥控页面（实时视频 + 方向按钮 + 停止）
//  :81/stream  MJPEG 实时流（multipart/x-mixed-replace）
//  /cam_mode?on=1|0  进入/退出图传模式 = WebServer 控制模式
//           （控制模式禁对话；进入时强制小智回 idle，退出恢复）
//  依赖：Esp32Camera 已初始化（esp_camera_fb_get 全局 API 可直接取帧）
//
//  ⚠️ 2026-11-08 延迟修复：原来 /stream 的 MJPEG 死循环跑在**主 httpd(80)
//     的工作任务**里 —— 每帧 JPEG 编码几十 ms + 66ms 节流，把 httpd 任务
//     独占，主页的 WS 摇杆消息（同一个 httpd 实例）全部排队 → 网页遥控
//     延迟高达数百 ms。现在流媒体挪到**独立 httpd 实例（端口 81）**，
//     它有自己独立的工作任务；主 httpd(80) 只跑控制消息 → 遥控零延迟。
//     （esp32-camera 官方例程就是这种"80 控制 + 81 流"双服务器架构。）
// ───────────────────────────────────────────────────────────────────

static httpd_handle_t stream_server_ = nullptr;

// ── JPEG 质量（1..100，越大越清晰、帧越大）────────────────────────
//   ⚠️ 2026-11-10：45 → 62。45 在 320x240 上块效应很明显，画面被前端
//   放大到 480px 后更糊。62 单帧约 11.3KB → 16~18KB，带宽仍只 ~150KB/s。
//   /stream 与 /frame 必须用同一个值，否则 Safari 逐帧路径和 Chrome 流
//   会一个清一个糊。
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2
// Shared by HTTPD and the encoder worker; each frame snapshots it once.
enum class CameraProfile { Speed, Quality };
static std::atomic<CameraProfile> camera_profile_{CameraProfile::Speed};
static int JpegQuality(CameraProfile profile) {
    return profile == CameraProfile::Quality ? 65 : 28;
}
static int CurrentJpegQuality() {
    return JpegQuality(camera_profile_.load(std::memory_order_relaxed));
}
#else
#if CONFIG_BOARD_TYPE_ZHENGCHEN_TOY
static constexpr int kJpegQuality = 40;
#else
static constexpr int kJpegQuality = 62;
#endif
static int CurrentJpegQuality() { return kJpegQuality; }
#endif

// 关 Nagle：TLS 下每帧 JPEG 都是一个记录层写，开着 Nagle 会被 delayed ACK
// 拖成几十~几百毫秒一帧，画面看起来就是"卡住"。
static esp_err_t StreamNoDelay(httpd_handle_t /*hd*/, int sockfd) {
    int nodelay = 1;
    setsockopt(sockfd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
    return ESP_OK;
}

// 停止流请求标志：RequestStreamStop() 置位，stream_handler 循环检测到就退出
static volatile int g_stream_stop_requested = 0;

// 当前活跃流的 socket fd：RequestStreamStop 时主动 shutdown 它，
// 让阻塞在 send() 的 stream_handler 立即返回错误退出。仅设标志不够——
// 对端半开（浏览器关页面不发 FIN/RST）时 send 会一直阻塞，标志要等
// send 返回才被检测到 → 退出慢 → socket/fb 泄漏 → 二次进入黑屏。
static volatile int g_stream_sockfd = -1;

// 活跃流客户端数：0→1 通知 Application 进入"图传性能模式"（关唤醒词/语音处理），
//   最后一个客户端断开后恢复。weak 声明：没接应用层也能单独编译。
static int g_stream_clients = 0;  // Only accessed by the independent stream httpd task.
extern "C" void OnVideoStreamActive(bool active) __attribute__((weak));

void RequestStreamStop() {
    g_stream_stop_requested = 1;
    int fd = g_stream_sockfd;
    if (fd >= 0) {
        shutdown(fd, SHUT_RDWR);
    }
}

static esp_err_t cam_mode_handler(httpd_req_t* req) {
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    auto invalid = [&]() {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"error\":\"invalid camera mode query\"}");
    };
    char query[96] = {};
    const size_t query_len = httpd_req_get_url_query_len(req);
    if (query_len >= sizeof(query) ||
        (query_len && httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK))
        return invalid();
    bool has_on = false, has_profile = false, has_read = false, on = false;
    CameraProfile profile = CameraProfile::Speed;
    char* token = query;
    // Match complete raw tokens: duplicates, escapes and substring matches are rejected.
    while (*token) {
        char* next = strchr(token, '&');
        if (next)
            *next = '\0';
        if (strcmp(token, "on=0") == 0 || strcmp(token, "on=1") == 0) {
            if (has_on)
                return invalid();
            has_on = true;
            on = token[3] == '1';
        } else if (strcmp(token, "profile=speed") == 0 || strcmp(token, "profile=quality") == 0) {
            if (has_profile)
                return invalid();
            has_profile = true;
            profile = strcmp(token, "profile=quality") == 0 ? CameraProfile::Quality
                                                            : CameraProfile::Speed;
        } else if (strcmp(token, "read=1") == 0) {
            if (has_read)
                return invalid();
            has_read = true;
        } else {
            return invalid();
        }
        if (!next)
            break;
        token = next + 1;
        if (!*token)
            return invalid();
    }
    if (has_read && (has_on || has_profile))
        return invalid();
    auto* ws = static_cast<WebServer*>(req->user_ctx);
    if (has_on) {
        if (on) {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() != kDeviceStateIdle)
                app.ToggleChatState();
            ws->StartControlMode();
        } else {
            ws->EndControlMode();
        }
        ESP_LOGI(TAG, "Camera control mode %s", on ? "ON" : "OFF");
    }
    if (has_profile)
        camera_profile_.store(profile, std::memory_order_relaxed);
    profile = camera_profile_.load(std::memory_order_relaxed);
    char response[128];
    snprintf(response, sizeof(response),
             "{\"cam_mode\":%d,\"profile\":\"%s\",\"jpeg_quality\":%d,\"frame_period_ms\":%d}",
             ws->IsControlMode() ? 1 : 0, profile == CameraProfile::Quality ? "quality" : "speed",
             JpegQuality(profile), profile == CameraProfile::Quality ? 250 : 0);
    return httpd_resp_sendstr(req, response);
#else
    char buf[32] = {0};
    size_t len = httpd_req_get_url_query_len(req);
    bool on = false;
    if (len > 0 && len < sizeof(buf)) {
        httpd_req_get_url_query_str(req, buf, sizeof(buf));
        on = (strstr(buf, "on=1") != nullptr);
    }
    auto* ws = static_cast<WebServer*>(req->user_ctx);
    if (on) {
        // 关闭小智侧活动：任何对话状态强制回 idle（音频任务保留但不再收语音指令，
        // 唤醒词在控制模式期间被 web_server 的控制模式分支忽略）
        auto& app = Application::GetInstance();
        if (app.GetDeviceState() != kDeviceStateIdle) {
            app.ToggleChatState();  // speaking/listening → idle
        }
        ws->StartControlMode();
        httpd_resp_sendstr(req, "{\"cam_mode\":1}");
        ESP_LOGI(TAG, "Camera control mode ON");
    } else {
        ws->EndControlMode();
        httpd_resp_sendstr(req, "{\"cam_mode\":0}");
        ESP_LOGI(TAG, "Camera control mode OFF");
    }
    return ESP_OK;
#endif
}

// ── 单帧 JPEG（/frame）─────────────────────────────────────────────
//   Why: Safari 对 chunked 的 multipart/x-mixed-replace 只渲染第一帧
//        （Chrome 正常），表现就是"有画面但定死在打开那一刻"。
//        改成每帧一个独立 HTTP 请求后，Safari 每次换 <img>.src 都会正常刷新。
//        浏览器 keep-alive 会复用同一条 TLS 连接，不会每帧重新握手。
static constexpr int64_t kFirstFrameTimeoutUs = 2000000;
static constexpr int64_t kNextFrameTimeoutUs = 1000000;
static constexpr int64_t kFramePeriodUs = 1000000 / 25;

static esp_err_t CameraUnavailable(httpd_req_t* req) {
    httpd_resp_set_status(req, "503 Service Unavailable");
    httpd_resp_set_type(req, "text/plain");
    httpd_resp_set_hdr(req, "Retry-After", "1");
    return httpd_resp_sendstr(req, "camera unavailable");
}

static camera_fb_t* WaitForFrame(int64_t deadline_us, bool stoppable, int64_t not_before_us = 0) {
    // fb_get itself can wait 4 seconds. Only call it for an already queued frame.
    // Poll with yields for control/watchdogs. Another consumer can race this availability check;
    // in that case fb_get can still take the driver's timeout.
    while (esp_camera_sensor_get() != nullptr && esp_timer_get_time() < deadline_us) {
        if (stoppable && g_stream_stop_requested)
            return nullptr;
        if (esp_camera_available_frames()) {
            camera_fb_t* fb = esp_camera_fb_get();
            if (!fb)
                return nullptr;
            const int64_t captured_us =
                static_cast<int64_t>(fb->timestamp.tv_sec) * 1000000 + fb->timestamp.tv_usec;
            // WHEN_EMPTY keeps queued frames indefinitely while nobody consumes them.
            // A new viewer must wait for a capture made after its request began.
            if (captured_us >= not_before_us)
                return fb;
            esp_camera_fb_return(fb);
        }
        vTaskDelay(1);
    }
    return nullptr;
}

#if CONFIG_BOARD_TYPE_S3_ROBOT_V2 || CONFIG_BOARD_TYPE_ZHENGCHEN_TOY
// Each HTTP stream or HTTPS worker owns its encoder and output buffer.
struct FrameEncoder {
    static constexpr int kHeaderRoom = 96;
    ~FrameEncoder() { Reset(); }
    jpeg_enc_handle_t handle = nullptr;
    uint8_t* storage = nullptr;
    uint8_t* output = nullptr;
    int capacity = 0;
    int width = 0;
    int height = 0;
    int quality = 0;

    void Reset() {
        if (handle)
            jpeg_enc_close(handle);
        heap_caps_free(storage);
        handle = nullptr;
        storage = output = nullptr;
        capacity = width = height = quality = 0;
    }

    bool Encode(const camera_fb_t* fb, int jpeg_quality, int* length) {
        // The S3 encoder reads a complete, 16-byte-aligned RGB565 image directly.
        if (!fb->buf || (reinterpret_cast<uintptr_t>(fb->buf) & 15) != 0 || fb->width == 0 ||
            fb->height == 0 || fb->width > INT_MAX / 2 / fb->height ||
            fb->len != fb->width * fb->height * 2) {
            ESP_LOGW(TAG, "HTTPS /frame invalid RGB565 buffer: %ux%u len=%u aligned=%d",
                     static_cast<unsigned>(fb->width), static_cast<unsigned>(fb->height),
                     static_cast<unsigned>(fb->len),
                     (reinterpret_cast<uintptr_t>(fb->buf) & 15) == 0);
            return false;
        }
        if (width != fb->width || height != fb->height || !output) {
            Reset();
            // Match the existing encoder's bounded capacity; never grow for a profile change.
            size_t output_capacity =
                static_cast<size_t>(fb->width) * fb->height * 3 / 2 + 64 * 1024;
            if (output_capacity < 128 * 1024)
                output_capacity = 128 * 1024;
            // Reserve space for the multipart header and trailing CRLF without copying JPEG data.
            storage = static_cast<uint8_t*>(heap_caps_aligned_alloc(
                16, kHeaderRoom + output_capacity + 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
            if (!storage) {
                ESP_LOGW(TAG, "JPEG output allocation failed: %u",
                         static_cast<unsigned>(output_capacity));
                return false;
            }
            output = storage + kHeaderRoom;
            capacity = static_cast<int>(output_capacity);
            width = fb->width;
            height = fb->height;
        }
        if (!handle || quality != jpeg_quality) {
            // Only the worker owns this handle. Close before open to avoid overlapping
            // internal allocations; retain the same PSRAM output across profile switches.
            if (handle)
                jpeg_enc_close(handle);
            handle = nullptr;
            jpeg_enc_config_t cfg = DEFAULT_JPEG_ENC_CONFIG();
            cfg.width = fb->width;
            cfg.height = fb->height;
            cfg.src_type = JPEG_PIXEL_FORMAT_RGB565_BE;
            cfg.subsampling = JPEG_SUBSAMPLE_420;
            cfg.quality = jpeg_quality;
            cfg.task_enable = false;
            jpeg_error_t err = jpeg_enc_open(&cfg, &handle);
            if (err != JPEG_ERR_OK || !handle) {
                ESP_LOGW(TAG, "HTTPS /frame encoder open failed: %d internal_free=%u",
                         static_cast<int>(err),
                         static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)));
                if (handle)
                    jpeg_enc_close(handle);
                handle = nullptr;
                return false;
            }
            quality = jpeg_quality;
        }
        *length = 0;
        jpeg_error_t err =
            jpeg_enc_process(handle, fb->buf, static_cast<int>(fb->len), output, capacity, length);
        if (err != JPEG_ERR_OK || *length <= 0 || *length > capacity) {
            ESP_LOGW(TAG, "HTTPS /frame encode failed: %d bytes=%d capacity=%d internal_free=%u",
                     static_cast<int>(err), *length, capacity,
                     static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)));
            return false;
        }
        return true;
    }
};

struct SecureFrameStats {
    int64_t since_us = 0;
    int64_t capture_us = 0;
    int64_t encode_us = 0;
    int64_t send_us = 0;
    int64_t age_us = 0;
    unsigned long frames = 0;
    unsigned long capture_failures = 0;
    unsigned long encode_failures = 0;
    unsigned long send_failures = 0;
    unsigned long drops = 0;

    void Record() {
        const int64_t now = esp_timer_get_time();
        const int64_t elapsed_us = now - since_us;
        if (elapsed_us < 5000000)
            return;
        const unsigned long fps_x10 = frames * 10000000LL / elapsed_us;
        const unsigned long divisor = frames ? frames : 1;
        ESP_LOGI(TAG,
                 "HTTPS /frame served_fps=%lu.%lu capture_ms=%lu encode_ms=%lu send_ms=%lu "
                 "age_ms=%lu capture_fail=%lu encode_fail=%lu send_fail=%lu drops=%lu",
                 fps_x10 / 10, fps_x10 % 10,
                 static_cast<unsigned long>(capture_us / divisor / 1000),
                 static_cast<unsigned long>(encode_us / divisor / 1000),
                 static_cast<unsigned long>(send_us / divisor / 1000),
                 static_cast<unsigned long>(age_us / divisor / 1000), capture_failures,
                 encode_failures, send_failures, drops);
        since_us = now;
        capture_us = encode_us = send_us = age_us = 0;
        frames = capture_failures = encode_failures = send_failures = drops = 0;
    }
};

static camera_fb_t* WaitForSecureFrame(int64_t requested_us, SecureFrameStats* stats) {
    const int64_t deadline_us = requested_us + kFirstFrameTimeoutUs;
    while (esp_camera_sensor_get() != nullptr && esp_timer_get_time() < deadline_us) {
        camera_fb_t* latest = nullptr;
        // Inspect at most three already queued buffers per pass, retaining the newest.
        for (int i = 0; i < 3 && esp_camera_available_frames(); ++i) {
            camera_fb_t* fb = esp_camera_fb_get();
            if (!fb)
                break;
            if (latest) {
                esp_camera_fb_return(latest);
                stats->drops++;
            }
            latest = fb;
        }
        if (latest) {
            const int64_t timestamp_us = static_cast<int64_t>(latest->timestamp.tv_sec) * 1000000 +
                                         latest->timestamp.tv_usec;
            const int64_t now = esp_timer_get_time();
            // New captures remain usable even when a low-light exposure itself exceeds 150 ms.
            if (timestamp_us > 0 && timestamp_us <= now &&
                (timestamp_us >= requested_us || now - timestamp_us <= 150000))
                return latest;
            esp_camera_fb_return(latest);
            stats->drops++;
        }
        vTaskDelay(1);
    }
    return nullptr;
}
#endif

#if CONFIG_BOARD_TYPE_S3_ROBOT_V2 || CONFIG_BOARD_TYPE_ZHENGCHEN_TOY
static esp_err_t HandleFrame(httpd_req_t* req, FrameEncoder* encoder = nullptr,
                             SecureFrameStats* stats = nullptr) {
#else
static esp_err_t HandleFrame(httpd_req_t* req) {
#endif
    const int64_t requested_us = esp_timer_get_time();
    const int jpeg_quality = CurrentJpegQuality();
    camera_fb_t* fb = nullptr;
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2 || CONFIG_BOARD_TYPE_ZHENGCHEN_TOY
    if (encoder)
        fb = WaitForSecureFrame(requested_us, stats);
    else
#endif
    if (esp_camera_sensor_get() != nullptr)
        fb = WaitForFrame(requested_us + kFirstFrameTimeoutUs, false, requested_us);
    if (!fb) {
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2 || CONFIG_BOARD_TYPE_ZHENGCHEN_TOY
        if (stats)
            stats->capture_failures++;
#endif
        return CameraUnavailable(req);
    }

#if CONFIG_BOARD_TYPE_S3_ROBOT_V2 || CONFIG_BOARD_TYPE_ZHENGCHEN_TOY
    const int64_t encode_start_us = esp_timer_get_time();
    const int64_t timestamp_us =
        static_cast<int64_t>(fb->timestamp.tv_sec) * 1000000 + fb->timestamp.tv_usec;
#endif
    std::vector<uint8_t> jpg;
    const uint8_t* data = nullptr;
    size_t length = 0;
    bool ok = false;
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2 || CONFIG_BOARD_TYPE_ZHENGCHEN_TOY
    if (encoder && fb->format == PIXFORMAT_RGB565) {
        int encoded_length = 0;
        ok = encoder->Encode(fb, jpeg_quality, &encoded_length);
        data = encoder->output;
        length = ok ? static_cast<size_t>(encoded_length) : 0;
    } else
#endif
    if (fb->format == PIXFORMAT_JPEG) {
        jpg.assign(fb->buf, fb->buf + fb->len);
        ok = true;
    } else {
        v4l2_pix_fmt_t enc_fmt = 0;
        switch (fb->format) {
            case PIXFORMAT_RGB565:
                enc_fmt = V4L2_PIX_FMT_RGB565X;
                break;
            case PIXFORMAT_YUV422:
                enc_fmt = V4L2_PIX_FMT_YUYV;
                break;
            case PIXFORMAT_GRAYSCALE:
                enc_fmt = V4L2_PIX_FMT_GREY;
                break;
            default:
                break;
        }
        if (enc_fmt != 0) {
            // Camera RGB565 is big-endian; RGB565X avoids a full-frame byte swap.
            struct Ctx {
                std::vector<uint8_t>* v;
                bool ok;
            } ctx{&jpg, true};
            bool encoded = image_to_jpeg_cb(
                fb->buf, fb->len, fb->width, fb->height, enc_fmt, jpeg_quality,
                [](void* arg, size_t, const void* data, size_t len) -> size_t {
                    auto* c = static_cast<Ctx*>(arg);
                    if (!c->ok || (len > 0 && data == nullptr)) {
                        c->ok = false;
                        return 0;
                    }
                    if (len > 0) {
                        c->v->insert(c->v->end(), (const uint8_t*)data, (const uint8_t*)data + len);
                    }
                    return len;
                },
                &ctx);
            ok = encoded && ctx.ok && !jpg.empty();
        }
    }
    esp_camera_fb_return(fb);
    if (!jpg.empty()) {
        data = jpg.data();
        length = jpg.size();
    }
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2 || CONFIG_BOARD_TYPE_ZHENGCHEN_TOY
    const int64_t send_start_us = esp_timer_get_time();
#endif
    if (!ok) {
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2 || CONFIG_BOARD_TYPE_ZHENGCHEN_TOY
        if (stats)
            stats->encode_failures++;
#endif
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "encode failed");
        return ESP_FAIL;
    }

    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store, max-age=0");
    // V2 TLS output records are limited to 4096 bytes.
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2 || CONFIG_BOARD_TYPE_ZHENGCHEN_TOY
    const size_t kChunk = 4096;
#else
    const size_t kChunk = 8192;
#endif
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2
    int send_errno = 0;
    int failed_offset = static_cast<int>(length);
#endif
    esp_err_t result = ESP_OK;
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2
    if (encoder) {
        // JPEG length is known. Avoid chunk-size/CRLF TLS records for every body chunk;
        // ESP-TLS fragments the body into records within its 4096-byte output limit.
        result = httpd_resp_send(req, reinterpret_cast<const char*>(data), length);
        if (result != ESP_OK) {
            send_errno = errno;
            failed_offset = -1;  // The response API does not expose partial send progress.
        }
    } else
#endif
    {
        for (size_t off = 0; off < length; off += kChunk) {
            size_t n = (length - off < kChunk) ? (length - off) : kChunk;
            result = httpd_resp_send_chunk(req, reinterpret_cast<const char*>(data) + off, n);
            if (result != ESP_OK) {
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2
                send_errno = errno;
                failed_offset = static_cast<int>(off);
#endif
                break;
            }
        }
        if (result == ESP_OK) {
            result = httpd_resp_send_chunk(req, nullptr, 0);
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2
            if (result != ESP_OK)
                send_errno = errno;
#endif
        }
    }
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2
    if (encoder && result != ESP_OK) {
        ESP_LOGW(TAG,
                 "HTTPS /frame send failed: fd=%d result=%s errno=%d offset=%d length=%u "
                 "send_ms=%lu internal_free=%u internal_largest=%u dma_free=%u dma_largest=%u",
                 httpd_req_to_sockfd(req), esp_err_to_name(result), send_errno,
                 failed_offset, static_cast<unsigned>(length),
                 static_cast<unsigned long>((esp_timer_get_time() - send_start_us) / 1000),
                 static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)),
                 static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL)),
                 static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_DMA)),
                 static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_DMA)));
    }
#endif
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2 || CONFIG_BOARD_TYPE_ZHENGCHEN_TOY
    if (stats) {
        if (result == ESP_OK) {
            const int64_t now = esp_timer_get_time();
            stats->frames++;
            stats->capture_us += encode_start_us - requested_us;
            stats->encode_us += send_start_us - encode_start_us;
            stats->send_us += now - send_start_us;
            if (timestamp_us > 0 && now > timestamp_us)
                stats->age_us += now - timestamp_us;
        } else {
            stats->send_failures++;
        }
    }
#endif
    return result;
}

static esp_err_t frame_handler(httpd_req_t* req) {
    return HandleFrame(req);
}

#if CONFIG_BOARD_TYPE_S3_ROBOT_V2 || CONFIG_BOARD_TYPE_ZHENGCHEN_TOY
// One permanent worker and at most one admitted request, including queued work.
// Never hold this mutex during capture, encoding, network I/O, or shutdown waits.
static std::mutex secure_frame_mutex_;
static QueueHandle_t secure_frame_queue_ = nullptr;
static httpd_handle_t secure_frame_server_ = nullptr;
static bool secure_frame_outstanding_ = false;

static void CompleteSecureFrame(httpd_req_t* req, esp_err_t result) {
    if (result != ESP_OK) {
        // Keep the descriptor/TLS context owned by HTTPD. shutdown makes the failed
        // connection unreadable before complete re-enables owner processing; do not
        // queue a close while the worker still owns the async request.
        shutdown(httpd_req_to_sockfd(req), SHUT_RDWR);
    }
    // Completion wakes HTTPD; publish availability before it can admit the next request.
    std::lock_guard<std::mutex> lock(secure_frame_mutex_);
    const esp_err_t completed = httpd_req_async_handler_complete(req);
    secure_frame_outstanding_ = false;
    if (completed != ESP_OK)
        ESP_LOGW(TAG, "Frame completion notification failed: %s", esp_err_to_name(completed));
}

static void SecureFrameWorker(void*) {
    FrameEncoder encoder;
    SecureFrameStats stats;
    for (;;) {
        httpd_req_t* req = nullptr;
        if (xQueueReceive(secure_frame_queue_, &req, pdMS_TO_TICKS(1000)) == pdTRUE) {
            if (stats.since_us == 0)
                stats.since_us = esp_timer_get_time();
            CompleteSecureFrame(req, HandleFrame(req, &encoder, &stats));
            // Wall time spans browser polling/decode gaps, not just time inside this task.
            stats.Record();
        } else {
            // Release encoder internal RAM for normal voice operation once polling stops.
            encoder.Reset();
            stats = {};
        }
    }
}

static bool StartSecureCameraFrames(httpd_handle_t server) {
    std::lock_guard<std::mutex> lock(secure_frame_mutex_);
    if (!secure_frame_queue_) {
        secure_frame_queue_ = xQueueCreate(1, sizeof(httpd_req_t*));
        if (!secure_frame_queue_)
            return false;
        if (xTaskCreatePinnedToCoreWithCaps(SecureFrameWorker, "cam_frame", 16384, nullptr, 3,
                                            nullptr, 1,
                                            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
            vQueueDelete(secure_frame_queue_);
            secure_frame_queue_ = nullptr;
            return false;
        }
    }
    secure_frame_server_ = server;
    return true;
}

static esp_err_t secure_frame_handler(httpd_req_t* req) {
    httpd_req_t* async_req = nullptr;
    {
        std::lock_guard<std::mutex> lock(secure_frame_mutex_);
        // Reject overload/stop without a synchronous response on the WSS owner.
        if (secure_frame_server_ != req->handle || secure_frame_outstanding_)
            return ESP_FAIL;
        if (httpd_req_async_handler_begin(req, &async_req) != ESP_OK)
            return ESP_FAIL;
        secure_frame_outstanding_ = true;
        if (xQueueSend(secure_frame_queue_, &async_req, 0) == pdTRUE)
            return ESP_OK;
    }
    // Defensive queue failure: undo async ownership exactly once, then let HTTPD
    // observe the shutdown socket. Stop must wait for this cleanup too.
    CompleteSecureFrame(async_req, ESP_FAIL);
    return ESP_OK;
}

static esp_err_t cam_redirect_handler(httpd_req_t* req) {
    // Use the accepted socket's local address, never an untrusted Host header.
    sockaddr_storage local{};
    socklen_t len = sizeof(local);
    const int fd = httpd_req_to_sockfd(req);
    if (getsockname(fd, reinterpret_cast<sockaddr*>(&local), &len) != 0) {
        const int saved_errno = errno;
        ESP_LOGE(TAG, "Camera redirect getsockname failed: fd=%d errno=%d", fd, saved_errno);
        return CameraUnavailable(req);
    }
    int family = AF_INET;
    const void* address = nullptr;
#if LWIP_IPV6
    char ip[INET6_ADDRSTRLEN];
    uint32_t scope = 0;
#else
    char ip[INET_ADDRSTRLEN];
#endif
    if (local.ss_family == AF_INET && len >= sizeof(sockaddr_in)) {
        address = &reinterpret_cast<const sockaddr_in*>(&local)->sin_addr;
#if LWIP_IPV6
    } else if (local.ss_family == AF_INET6 && len >= sizeof(sockaddr_in6)) {
        const auto* local6 = reinterpret_cast<const sockaddr_in6*>(&local);
        if (IN6_IS_ADDR_V4MAPPED(&local6->sin6_addr)) {
            // Dual-stack HTTPD accepts IPv4 connections as ::ffff:a.b.c.d.
            address = &local6->sin6_addr.s6_addr[12];
        } else {
            family = AF_INET6;
            address = &local6->sin6_addr;
            scope = local6->sin6_scope_id;
        }
#endif
    } else {
        ESP_LOGE(TAG, "Camera redirect invalid local address: fd=%d family=%d len=%u", fd,
                 static_cast<int>(local.ss_family), static_cast<unsigned>(len));
        return CameraUnavailable(req);
    }
    if (inet_ntop(family, address, ip, sizeof(ip)) == nullptr) {
        const int saved_errno = errno;
        ESP_LOGE(TAG, "Camera redirect inet_ntop failed: fd=%d family=%d errno=%d", fd, family,
                 saved_errno);
        return CameraUnavailable(req);
    }
    char location[sizeof("https://[]%25/cam") + sizeof(ip) + 10];
#if LWIP_IPV6
    if (family == AF_INET6) {
        if (scope != 0)
            snprintf(location, sizeof(location), "https://[%s%%25%u]/cam", ip,
                     static_cast<unsigned>(scope));
        else
            snprintf(location, sizeof(location), "https://[%s]/cam", ip);
    } else
#endif
    {
        snprintf(location, sizeof(location), "https://%s/cam", ip);
    }
    httpd_resp_set_status(req, "302 Found");
    httpd_resp_set_hdr(req, "Location", location);
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, nullptr, 0);
}
#endif

void StopSecureCameraFrames() {
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2 || CONFIG_BOARD_TYPE_ZHENGCHEN_TOY
    {
        std::lock_guard<std::mutex> lock(secure_frame_mutex_);
        secure_frame_server_ = nullptr;
    }
    for (;;) {
        {
            std::lock_guard<std::mutex> lock(secure_frame_mutex_);
            if (!secure_frame_outstanding_)
                return;
        }
        vTaskDelay(1);
    }
#endif
}

class StreamSession {
public:
    explicit StreamSession(httpd_req_t* req) : fd_(httpd_req_to_sockfd(req)) {
        g_stream_stop_requested = 0;
        g_stream_sockfd = fd_;
    }
    void Activate() {
        active_ = true;
        g_stream_clients++;
        if (g_stream_clients == 1 && OnVideoStreamActive != nullptr)
            OnVideoStreamActive(true);
    }
    ~StreamSession() {
        if (g_stream_sockfd == fd_)
            g_stream_sockfd = -1;
        if (active_ && g_stream_clients > 0) {
            g_stream_clients--;
            if (g_stream_clients == 0 && OnVideoStreamActive != nullptr)
                OnVideoStreamActive(false);
        }
    }

private:
    int fd_;
    bool active_ = false;
};

struct StreamStats {
    int64_t since_us = esp_timer_get_time();
    int64_t last_frame_us = 0;
    int64_t capture_us = 0;
    int64_t encode_us = 0;
    int64_t send_us = 0;
    int64_t age_us = 0;
    int64_t max_interval_us = 0;
    unsigned long frames = 0;
    unsigned long drops = 0;

    void Record(int64_t captured_us, int64_t encoded_us, int64_t sent_us, int64_t timestamp_us) {
        int64_t now = esp_timer_get_time();
        capture_us += captured_us;
        encode_us += encoded_us;
        send_us += sent_us;
        if (timestamp_us > 0 && now > timestamp_us)
            age_us += now - timestamp_us;
        if (last_frame_us != 0 && now - last_frame_us > max_interval_us) {
            max_interval_us = now - last_frame_us;
        }
        last_frame_us = now;
        frames++;
        int64_t elapsed_us = now - since_us;
        if (elapsed_us < 5000000)
            return;
        unsigned long fps_x10 = static_cast<unsigned long>(frames * 10000000LL / elapsed_us);
        ESP_LOGI(TAG,
                 "video fps=%lu.%lu capture_ms=%lu encode_ms=%lu send_ms=%lu age_ms=%lu "
                 "drops=%lu max_interval_ms=%lu",
                 fps_x10 / 10, fps_x10 % 10, static_cast<unsigned long>(capture_us / frames / 1000),
                 static_cast<unsigned long>(encode_us / frames / 1000),
                 static_cast<unsigned long>(send_us / frames / 1000),
                 static_cast<unsigned long>(age_us / frames / 1000), drops,
                 static_cast<unsigned long>(max_interval_us / 1000));
        since_us = now;
        capture_us = encode_us = send_us = age_us = max_interval_us = 0;
        frames = drops = 0;
    }
};

static esp_err_t stream_handler(httpd_req_t* req) {
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    if (esp_camera_sensor_get() == nullptr)
        return CameraUnavailable(req);
    StreamSession session(req);
    StreamStats stats;
    int64_t frame_start_us = esp_timer_get_time();
    camera_fb_t* first_fb =
        WaitForFrame(frame_start_us + kFirstFrameTimeoutUs, true, frame_start_us);
    if (!first_fb) {
        if (g_stream_stop_requested)
            return ESP_FAIL;
        ESP_LOGW(TAG, "first frame unavailable");
        return CameraUnavailable(req);
    }
    if (g_stream_stop_requested) {
        esp_camera_fb_return(first_fb);
        return ESP_FAIL;
    }
    session.Activate();
    httpd_resp_set_type(req, "multipart/x-mixed-replace; boundary=camframe");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store, max-age=0");
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2
    FrameEncoder encoder;
    bool direct_rgb = true;
#endif
    char part[100];
    unsigned long frames = 0;
    esp_err_t result = ESP_OK;
    ESP_LOGI(TAG, "stream started");

    while (true) {
        const int jpeg_quality = CurrentJpegQuality();
        // 停止流请求（退出控制模式时 RequestStreamStop 置位）→ 立即退出释放 socket
        if (g_stream_stop_requested) {
            ESP_LOGI(TAG, "stream stopped by request");
            result = ESP_FAIL;
            break;
        }
        // ⚠️ 2026-11-09 socket 泄漏修复：
        //   浏览器"关闭画面"/退出页面只断 TCP，不通知服务器；send() 在半关闭
        //   下不报错 → stream_handler 一直推流不退出 → socket 泄漏 → lwIP 连接池
        //   耗尽 → accept 报 ENFILE(错误码 23) → "打开画面"/再进图传黑屏。
        //   这里每帧用非阻塞 recv 探测对端是否已断开：
        //   - recv 返回 0  = 对端 FIN（EOF）
        //   - recv 返回 -1 且 errno 是连接错误（ECONNRESET/ENOTCONN 等）= 对端 RST
        //   两种情况都立即 break 退出并释放 socket。
        int sfd = httpd_req_to_sockfd(req);
        if (sfd >= 0) {
            char c;
            int r = recv(sfd, &c, 1, MSG_DONTWAIT);
            if (r == 0) {
                ESP_LOGI(TAG, "client disconnected (EOF), stop stream");
                result = ESP_FAIL;
                break;
            } else if (r < 0) {
                int e = errno;
                if (e != EWOULDBLOCK && e != EAGAIN) {
                    ESP_LOGI(TAG, "client disconnected (errno=%d), stop stream", e);
                    result = ESP_FAIL;
                    break;
                }
            }
        }
        camera_fb_t* fb = first_fb;
        first_fb = nullptr;
        if (!fb) {
            frame_start_us = esp_timer_get_time();
            fb = WaitForFrame(frame_start_us + kNextFrameTimeoutUs, true);
        }
        // Drain only queued frames, with a fixed limit so capture cannot starve sending.
        for (int i = 0; fb && i < 2 && !g_stream_stop_requested && esp_camera_available_frames();
             i++) {
            camera_fb_t* newer = esp_camera_fb_get();
            if (!newer)
                break;
            esp_camera_fb_return(fb);
            fb = newer;
            stats.drops++;
        }
        if (!fb) {
            if (!g_stream_stop_requested)
                ESP_LOGW(TAG, "frame unavailable after %lu frames", frames);
            result = ESP_FAIL;
            break;
        }
        if (g_stream_stop_requested) {
            esp_camera_fb_return(fb);
            result = ESP_FAIL;
            break;
        }
        int64_t capture_us = esp_timer_get_time() - frame_start_us;
        int64_t timestamp_us =
            static_cast<int64_t>(fb->timestamp.tv_sec) * 1000000 + fb->timestamp.tv_usec;
        int64_t encode_start_us = esp_timer_get_time();
        int64_t send_us = 0;
        int64_t encode_us = 0;
        bool frame_ok = true;

        // 像素格式映射（与 esp32_camera.cc 相同规则）
        v4l2_pix_fmt_t enc_fmt = 0;
        switch (fb->format) {
            case PIXFORMAT_RGB565:
                enc_fmt = V4L2_PIX_FMT_RGB565X;
                break;
            case PIXFORMAT_YUV422:
                enc_fmt = V4L2_PIX_FMT_YUYV;
                break;
            case PIXFORMAT_GRAYSCALE:
                enc_fmt = V4L2_PIX_FMT_GREY;
                break;
            default:
                // ⚠️ 修复 double-free：这里只 break（统一在下面 119 行归还），
                //   原来这里 return 一次、119 行又 return 一次
                break;
        }
        bool complete_part = false;
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2
        if (direct_rgb && fb->format == PIXFORMAT_RGB565) {
            int length = 0;
            if (encoder.Encode(fb, jpeg_quality, &length)) {
                esp_camera_fb_return(fb);
                fb = nullptr;
                encode_us = esp_timer_get_time() - encode_start_us;
                const int header = snprintf(
                    part, FrameEncoder::kHeaderRoom,
                    "--camframe\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n", length);
                if (header <= 0 || header >= FrameEncoder::kHeaderRoom) {
                    result = ESP_FAIL;
                    break;
                }
                auto* start = encoder.output - header;
                memcpy(start, part, header);
                memcpy(encoder.output + length, "\r\n", 2);
                const auto sending = esp_timer_get_time();
                result = httpd_resp_send_chunk(req, reinterpret_cast<const char*>(start),
                                               header + length + 2);
                send_us = esp_timer_get_time() - sending;
                if (result != ESP_OK)
                    break;
                complete_part = true;
            } else {
                encoder.Reset();
                direct_rgb = false;
                ESP_LOGW(TAG, "Using converted JPEG for this stream");
            }
        }
#endif
        if (!complete_part) {
            if (fb->format == PIXFORMAT_JPEG) {
                // 已是 JPEG 直接发
                snprintf(part, sizeof(part),
                         "--camframe\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
                         (unsigned)fb->len);
                frame_ok = httpd_resp_send_chunk(req, part, strlen(part)) == ESP_OK &&
                           httpd_resp_send_chunk(req, (const char*)fb->buf, fb->len) == ESP_OK;
                send_us = esp_timer_get_time() - encode_start_us;
            } else if (enc_fmt != 0) {
                struct StreamCtx {
                    httpd_req_t* req;
                    bool ok;
                    int64_t send_us;
                } ctx{req, true, 0};
                bool ok = image_to_jpeg_cb(
                    fb->buf, fb->len, fb->width, fb->height, enc_fmt, jpeg_quality,
                    [](void* arg, size_t index, const void* data, size_t len) -> size_t {
                        auto* c = static_cast<StreamCtx*>(arg);
                        if (!c->ok)
                            return 0;
                        if (len > 0 && data == nullptr) {
                            c->ok = false;
                            return 0;
                        }
                        int64_t start_us = esp_timer_get_time();
                        esp_err_t sent = ESP_OK;
                        if (index == 0) {
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2
                            // Both image_to_jpeg_cb encoders deliver the entire JPEG at index 0.
                            char hdr[100];
                            snprintf(hdr, sizeof(hdr),
                                     "--camframe\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                     "%u\r\n\r\n",
                                     static_cast<unsigned>(len));
#else
                            const char* hdr = "--camframe\r\nContent-Type: image/jpeg\r\n\r\n";
#endif
                            sent = httpd_resp_send_chunk(c->req, hdr, strlen(hdr));
                        }
                        if (sent == ESP_OK && len > 0) {
                            sent = httpd_resp_send_chunk(c->req, (const char*)data, len);
                        }
                        int send_errno = errno;
                        c->ok = sent == ESP_OK;
                        c->send_us += esp_timer_get_time() - start_us;
                        if (!c->ok) {
                            ESP_LOGW(TAG, "video send failed: %s errno=%d bytes=%u send_ms=%lu",
                                     esp_err_to_name(sent), send_errno, (unsigned)len,
                                     (unsigned long)(c->send_us / 1000));
                        }
                        return c->ok ? len : 0;
                    },
                    &ctx);
                if (!ok || !ctx.ok) {
                    ESP_LOGW(TAG, "video encode/send failed: encoded=%d sent=%d internal_free=%u",
                             ok, ctx.ok, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
                }
                frame_ok = ok && ctx.ok;
                send_us = ctx.send_us;
                encode_us = esp_timer_get_time() - encode_start_us - send_us;
            } else {
                frame_ok = false;
            }
            esp_camera_fb_return(fb);
            if (!frame_ok) {
                result = ESP_FAIL;
                break;
            }
            int64_t send_start_us = esp_timer_get_time();
            result = httpd_resp_send_chunk(req, "\r\n", 2);
            send_us += esp_timer_get_time() - send_start_us;
            if (result != ESP_OK) {
                ESP_LOGW(TAG, "video trailer send failed: %s errno=%d", esp_err_to_name(result),
                         errno);
                break;
            }
        }
        frames++;
        stats.Record(capture_us, encode_us, send_us, timestamp_us);
        // Leave CPU and network capacity for full-duplex audio while intercom is active.
        int64_t frame_period_us = kFramePeriodUs;
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2
        frame_period_us = jpeg_quality == 65 ? 250000 : 0;
        if (frame_period_us == 0) {
            taskYIELD();
            continue;
        }
#elif CONFIG_BOARD_TYPE_ZHENGCHEN_TOY
        if (AudioBridge::IsDownlinkEnabled())
            frame_period_us = 125000;
#endif
        int64_t remaining_us = frame_start_us + frame_period_us - esp_timer_get_time();
        TickType_t ticks =
            remaining_us > 0
                ? static_cast<TickType_t>((remaining_us + portTICK_PERIOD_MS * 1000 - 1) /
                                          (portTICK_PERIOD_MS * 1000))
                : 1;
        vTaskDelay(ticks > 0 ? ticks : 1);
    }
    if (first_fb)
        esp_camera_fb_return(first_fb);
    if (result == ESP_OK && !g_stream_stop_requested) {
        result = httpd_resp_send_chunk(req, nullptr, 0);
    }
    ESP_LOGI(TAG, "stream ended, frames=%lu", frames);
    return result;
}

static esp_err_t cam_page_handler(httpd_req_t* req) {
    static const char* PAGE =
        "<!DOCTYPE html><html><head><meta charset='utf-8'>"
        "<meta name='viewport' content='width=device-width,initial-scale=1,user-scalable=no'>"
        "<title>图传遥控</title><link rel='icon' href='data:,'><style>[hidden]{display:none!important}"
        "*{box-sizing:border-box;-webkit-tap-highlight-color:transparent;user-select:none;-webkit-user-select:none}"
        "img,#joy,.wheelbar,button{touch-action:none}"
        "body{background:#111;color:#eee;font-family:sans-serif;text-align:center;margin:0;padding:8px 8px calc(78px + env(safe-area-inset-bottom));min-height:100vh;min-height:100dvh;display:flex;flex-direction:column;align-items:center;overflow-x:hidden}"
        ".cam{width:100%;max-width:480px;background:#000;border-radius:10px;overflow:hidden;border:1px solid rgba(255,255,255,.15)}"
        ".cam img{display:block;width:100%;height:clamp(130px,28vh,260px);object-fit:contain;background:#000}"
        "#joy{position:relative;width:clamp(140px,24vh,220px);height:clamp(140px,24vh,220px);margin:10px auto;border-radius:50%;background:rgba(255,255,255,.05);border:2px solid rgba(255,255,255,.15);touch-action:none}"
        "#knob{position:absolute;width:clamp(56px,10vh,80px);height:clamp(56px,10vh,80px);background:linear-gradient(135deg,#4ade80,#22c55e);border-radius:50%;top:50%;left:50%;transform:translate(-50%,-50%);box-shadow:0 4px 12px rgba(0,0,0,.5);pointer-events:none}"
        ".drive-row{display:flex;align-items:center;gap:8px;margin:6px 0;width:100%;max-width:480px;justify-content:center}"
        ".wheelcol{display:flex;flex-direction:column;align-items:center;gap:4px}"
        ".wheelbar{width:18px;height:clamp(90px,18vh,150px);border-radius:10px;background:rgba(255,255,255,.06);border:1px solid rgba(255,255,255,.1);position:relative;overflow:hidden}"
        ".wheelbar .midline{position:absolute;left:0;right:0;top:50%;height:1px;background:rgba(255,255,255,.25)}"
        ".wheelbar .fill{position:absolute;left:2px;right:2px;top:0;height:50%;background:linear-gradient(180deg,#4ade80,#22c55e);border-radius:8px;transform:scaleY(0);transform-origin:50% 100%}"
        ".wheelbar .fill.rev{top:50%;transform-origin:50% 0%;background:linear-gradient(180deg,#f97316,#ea580c)}"
        ".wheelval{font-size:11px;color:#94a3b8;min-width:34px;text-align:center}"
        ".wheeltag{font-size:11px;color:#64748b;font-weight:700}"
        ".row{display:flex;gap:8px;width:100%;max-width:480px;margin-top:4px}"
        ".row.actions{position:fixed;left:50%;transform:translateX(-50%);width:min(calc(100% - 16px),480px);bottom:calc(6px + env(safe-area-inset-bottom));margin:0;z-index:6;background:#111;padding:6px 0}"
        "button{flex:1 1 0;min-width:0;padding:12px 4px;font-size:clamp(12px,3.8vw,16px);border:none;border-radius:10px;color:#fff;background:#333;white-space:nowrap}"
        "#stop{background:#c33}"
        "#mode{background:#2867d2}"
        "</style></head><body>"
        "<h3 style='margin:4px 0 8px'>图传遥控</h3>"
        "<div id='tip' style='max-width:480px;font-size:12px;line-height:1.35;color:#fbbf24;min-height:16px;margin-bottom:6px'></div>"
        "<div class='cam'><img id='v'></div>"
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2
        "<div class='row'><button id='profileQuality' aria-pressed='false'>画质优先</button>"
        "<button id='profileSpeed' aria-pressed='false'>帧率优先</button></div>"
        "<div id='profileStatus' role='status' style='font-size:12px;min-height:18px;margin:4px'>正在读取画面设置…</div>"
#endif
#if CONFIG_BOARD_TYPE_ZHENGCHEN_TOY
        "<div class='drive-row' hidden>"
#else
        "<div class='drive-row'>"
#endif
        "<div class='wheelcol'><div class='wheeltag'>L</div><div class='wheelbar'><div class='midline'></div><div class='fill' id='fillL'></div></div><div class='wheelval' id='valL'>0</div></div>"
        "<div id='joy'><div id='knob'></div></div>"
        "<div class='wheelcol'><div class='wheeltag'>R</div><div class='wheelbar'><div class='midline'></div><div class='fill' id='fillR'></div></div><div class='wheelval' id='valR'>0</div></div>"
        "</div>"
        "<div class='row'>"
        "<button id='talk' disabled>🎙 声传已关闭</button>"
        "</div>"
        "<div class='row actions'>"
        "<button id='rotate'>🔄 旋转</button>"
        "<button id='camToggle'>📷 关闭画面</button>"
        "<button id='exit'>⏏️ 退出</button>"
        "</div>"
        "<script>"
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2 || CONFIG_BOARD_TYPE_ZHENGCHEN_TOY
        // Camera-only test mode does not use getUserMedia, so Safari can stay on HTTP.
        "var secureIntercom=false;"
#else
        "var secureIntercom=false;"
#endif
#if CONFIG_BOARD_TYPE_ZHENGCHEN_TOY
        "var driveEnabled=false;"
#else
        "var driveEnabled=true;"
#endif
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2
        "var cameraProfiles=true;"
#else
        "var cameraProfiles=false;"
#endif
        "var camProfile='speed',camFramePeriod=0,camFrameStarted=0,profileRequest=0,profileBusy=false,profileTimer=null;"
        "function clearProfileTimer(){if(profileTimer!==null){clearTimeout(profileTimer);profileTimer=null;}}"
        "var secureFrames=(cameraProfiles||!driveEnabled)&&location.protocol==='https:';"
        "var ws=null,drag=false,curS=0,curT=0,keepAlive=null,camOn=true,audioEnabled=false;"
        "var actx=null,talkOn=false,micStream=null,micSrc=null,proc=null,mute=null,playAt=0,upFrames=0,micRequest=0;"
        "function streamUrl(){return secureFrames?'https://'+location.host+'/frame':'http://'+location.hostname+':81/'+(compatFrames?'frame':'stream');}"
        "var vimg=document.getElementById('v'),imgOk=false,camRetry=null,camWatch=null,camRetryDelay=1000,pageLeaving=false;"
        "function clearCamWatch(){if(camWatch!==null){clearTimeout(camWatch);camWatch=null;}}"
        "function clearCamRetry(){clearCamWatch();if(camRetry!==null){clearTimeout(camRetry);camRetry=null;}}"
        "var camSession=null,camSerial=0,compatFrames=false;"
        "function releaseCam(){var s=camSession;camSession=null;clearCamWatch();"
        "if(s&&s.controller)s.controller.abort();vimg.removeAttribute('src');if(s&&s.blob)URL.revokeObjectURL(s.blob);}"
        "function watchCam(s){clearCamWatch();var timer=setTimeout(function(){"
        "if(camWatch===timer&&camSession===s)failCam(s,'timeout');},8000);camWatch=timer;}"
        "function scheduleCam(delay){var timer=setTimeout(function(){if(camRetry!==timer)return;"
        "camRetry=null;openCamStream();},delay);camRetry=timer;}"
        "function failCam(s,why){if(camSession!==s)return;releaseCam();imgOk=false;"
        "if(window.console&&console.warn)console.warn('Camera',s.url,why);"
        "if(s.controller&&!s.loaded&&!s.httpError)compatFrames=true;"
        "setTip('画面连接中断，正在重连…');scheduleCam(camRetryDelay);camRetryDelay=Math.min(camRetryDelay*2,5000);}"
        "function frameLoaded(s){if(camSession!==s)return;s.loaded=true;imgOk=true;clearCamWatch();camRetryDelay=1000;"
        "if(document.getElementById('tip').textContent==='画面连接中断，正在重连…')setTip('');"
        "if(secureFrames||compatFrames){camSession=null;scheduleCam(cameraProfiles?Math.max(0,camFramePeriod-(Date.now()-camFrameStarted)):(talkOn?20:0));}"
        "else if(s.controller){URL.revokeObjectURL(s.blob);s.blob=null;watchCam(s);if(s.latest)showJpeg(s,s.latest);}}"
        "function showJpeg(s,jpeg){if(s.blob){s.latest=jpeg;return;}s.latest=null;"
        "s.blob=URL.createObjectURL(new Blob([jpeg],{type:'image/jpeg'}));vimg.src=s.blob;}"
        "async function readMjpeg(s,url){try{var response=await fetch(url,{signal:s.controller.signal,cache:'no-store'});"
        "if(camSession!==s)return;if(!response.ok){s.httpError=true;throw Error('HTTP '+response.status);}"
        "if(!response.body||!response.body.getReader)throw Error('stream unsupported');"
        "var reader=response.body.getReader(),header='',jpeg=null,used=0;"
        "while(camSession===s){var chunk=await reader.read();if(camSession!==s)return;if(chunk.done)break;"
        "var bytes=chunk.value,i=0;while(i<bytes.length){if(!jpeg){header+=String.fromCharCode(bytes[i++]);"
        "if(header.length>512)throw Error('header');if(!header.endsWith('\\r\\n\\r\\n'))continue;"
        "var m=/Content-Length: *([0-9]+)\\r\\n/i.exec(header);if(!m||!+m[1]||+m[1]>1048576)throw Error('length');"
        "jpeg=new Uint8Array(+m[1]);used=0;header='';continue;}"
        "var n=Math.min(bytes.length-i,jpeg.length-used);jpeg.set(bytes.subarray(i,i+n),used);i+=n;used+=n;"
        "if(used===jpeg.length){showJpeg(s,jpeg);jpeg=null;}}}}catch(e){failCam(s,e);return;}failCam(s,'EOF');}"
        "function openCamStream(){if(!camOn||pageLeaving||document.hidden||camSession||camRetry!==null)return;"
        "var s=camSession={};camFrameStarted=Date.now();var url=s.url=streamUrl()+'?t='+camFrameStarted+'&n='+(++camSerial);"
        "vimg.onload=function(){frameLoaded(s);};vimg.onerror=function(){failCam(s,'image error');};"
        "if(secureFrames||cameraProfiles)watchCam(s);"
        "if(!secureFrames&&!compatFrames&&cameraProfiles&&window.fetch&&window.ReadableStream&&window.AbortController&&window.URL&&URL.createObjectURL){"
        "s.controller=new AbortController();readMjpeg(s,url);}else vimg.src=url;}"
        "function suspendCam(){clearCamRetry();releaseCam();imgOk=false;}"
        "document.addEventListener('visibilitychange',function(){if(document.hidden)suspendCam();else openCamStream();});"
        "function leaveCamPage(){pageLeaving=true;++profileRequest;clearProfileTimer();suspendCam();stopTalk();}"
        "function profileButtons(busy){['profileSpeed','profileQuality'].forEach(function(id){document.getElementById(id).disabled=busy;});}"
        "function requestCamProfile(profile){if(!cameraProfiles||pageLeaving||profileBusy)return;"
        "var request=++profileRequest;profileBusy=true;profileButtons(true);"
        "var status=document.getElementById('profileStatus');status.textContent=profile?'正在切换画面设置…':'正在读取画面设置…';"
        "profileTimer=setTimeout(function(){if(pageLeaving||request!==profileRequest)return;profileTimer=null;++profileRequest;"
        "profileBusy=false;profileButtons(false);status.textContent='画面设置超时，请重试';},8000);"
        "fetch('/cam_mode?'+(profile?'profile='+encodeURIComponent(profile):'read=1'),{cache:'no-store'})"
        ".then(function(response){if(!response.ok)throw new Error('HTTP '+response.status);return response.json();})"
        ".then(function(state){if(pageLeaving||request!==profileRequest)return;"
        "if(!state||(state.profile!=='speed'&&state.profile!=='quality')||"
        "state.jpeg_quality!==(state.profile==='quality'?65:28)||state.frame_period_ms!==(state.profile==='quality'?250:0))throw new Error('invalid state');"
        "camProfile=state.profile;camFramePeriod=state.frame_period_ms;"
        "['speed','quality'].forEach(function(p){var b=document.getElementById(p==='speed'?'profileSpeed':'profileQuality');"
        "b.setAttribute('aria-pressed',p===camProfile?'true':'false');b.style.background=p===camProfile?'#2867d2':'#333';});"
        "status.textContent=camProfile==='quality'?'画质优先 · 目标 4 帧/秒':'帧率优先 · 全速图传';"
        "}).catch(function(){if(pageLeaving||request!==profileRequest)return;status.textContent='画面设置失败，请重试';})"
        ".then(function(){if(pageLeaving||request!==profileRequest)return;clearProfileTimer();profileBusy=false;profileButtons(false);});}"
        "function setCamProfile(profile){if(profile==='speed'||profile==='quality')requestCamProfile(profile);}"
        "if(cameraProfiles){document.getElementById('profileSpeed').onclick=function(){setCamProfile('speed');};"
        "document.getElementById('profileQuality').onclick=function(){setCamProfile('quality');};requestCamProfile(null);}"
        "openCamStream();"
        "function ensureCtx(){if(actx)return actx;var AC=window.AudioContext||window.webkitAudioContext;if(!AC)return null;"
        "try{actx=new AC({sampleRate:16000});}catch(e){try{actx=new AC();}catch(e2){return null;}}"
        "return actx;}"
        "function rsTo16k(inp,rate){if(rate===16000)return inp;var ratio=rate/16000,n=Math.floor(inp.length/ratio),out=new Float32Array(n);"
        "for(var i=0;i<n;i++){var x=i*ratio,i0=Math.floor(x),f=x-i0;var a=inp[i0]||0,b=inp[i0+1]||0;out[i]=a+(b-a)*f;}return out;}"
        "function playPcm(ab){var ac=ensureCtx();if(!ac)return;if(ac.state==='suspended')ac.resume();"
        "var pcm=new Int16Array(ab),n=pcm.length;if(n<2)return;"
        // ⚠️ iOS Safari 不接受与 AudioContext 采样率不同的 AudioBuffer（会静音），
        //   所以这里统一重采样到 ac.sampleRate 再建 buffer。
        "var rate=ac.sampleRate||16000,outN=n,f32;"
        "if(rate!==16000){outN=Math.floor(n*rate/16000);f32=new Float32Array(outN);"
        "for(var i=0;i<outN;i++){var x=i*16000/rate,i0=Math.floor(x),fr=x-i0;"
        "var a=pcm[i0]/32768;var b=(i0+1<n?pcm[i0+1]:pcm[i0])/32768;f32[i]=a+(b-a)*fr;}}"
        "else{f32=new Float32Array(n);for(var j=0;j<n;j++)f32[j]=pcm[j]/32768;}"
        "var buf=ac.createBuffer(1,outN,rate);buf.getChannelData(0).set(f32);"
        "var src=ac.createBufferSource();src.buffer=buf;src.connect(ac.destination);"
        "var now=ac.currentTime;if(playAt<now+0.02)playAt=now+0.08;"
        "if(playAt>now+0.5)playAt=now+0.08;"
        "src.start(playAt);playAt+=outN/rate;}"
        "function setTip(s){var t=document.getElementById('tip');if(t)t.textContent=s||'';}"
        "if(secureFrames&&audioEnabled)setTip('点击对讲开启麦克风，再点一次关闭。首次使用请允许麦克风权限。');"
        "function startMic(){"
        // ⚠️ Chrome/Safari 只在**安全上下文**（https 或 localhost）暴露 getUserMedia。
        //   用 http://<内网IP> 打开时 navigator.mediaDevices 直接是 undefined，
        //   采集永远拿不到麦克风；此时必须**保留下行**（只听车），不能连对讲一起关。
        "if(!window.isSecureContext||!navigator.mediaDevices||!navigator.mediaDevices.getUserMedia){"
        "setTip('⚠️ 浏览器禁止非 HTTPS 页面使用麦克风：现在只能听车（上行不可用）。"
        "电脑可用 chrome://flags 把 http://'+location.host+' 列为安全来源；手机需 HTTPS。');return;}"
        "var ac=ensureCtx();if(!ac)return;if(ac.state==='suspended')ac.resume();var request=++micRequest;"
        "navigator.mediaDevices.getUserMedia({audio:{channelCount:1,echoCancellation:true,noiseSuppression:true,autoGainControl:true}})"
        ".then(function(s){if(!talkOn||request!==micRequest){s.getTracks().forEach(function(t){t.stop();});return;}"
        // ⚠️ 2026-11-10：缓冲 4096 → 1024。ScriptProcessor 的回调是"攒满一块才回调一次"，
        //   4096 在 16k 上下文里 = 256ms、48k = 85ms 才发出第一批上行音频，
        //   这就是电脑端说话后车里"反应慢半拍"的主因。1024 → 21~64ms，音质不变。
        "micStream=s;micSrc=ac.createMediaStreamSource(s);proc=ac.createScriptProcessor(1024,1,1);"
        "var pending=new Float32Array(0);"
        "proc.onaudioprocess=function(e){"
        // ⚠️ 输出必须显式写 0：ScriptProcessor 直连 destination 才会被驱动，
        //   但直接把麦克风送到扬声器会啸叫 —— 写零＝"占着链路但不发声"。
        "var ob=e.outputBuffer.getChannelData(0);for(var k=0;k<ob.length;k++)ob[k]=0;"
        "if(request!==micRequest||!talkOn||!ws||ws.readyState!==1||ws.bufferedAmount>6400)return;"
        "var pcm=rsTo16k(e.inputBuffer.getChannelData(0),ac.sampleRate);"
        "var all=new Float32Array(pending.length+pcm.length);all.set(pending,0);all.set(pcm,pending.length);"
        "var off=0;while(all.length-off>=320){var chunk=new Int16Array(320);"
        "for(var i=0;i<320;i++){var v=all[off+i];if(v>1)v=1;if(v<-1)v=-1;chunk[i]=v<0?v*32768:v*32767;}"
        "ws.send(chunk.buffer);off+=320;upFrames++;}"
        "pending=all.slice(off);"
        "if(upFrames%25<2)setTip('🎙 双向对讲中 · 已上行 '+upFrames+' 帧');};"
        "micSrc.connect(proc);proc.connect(ac.destination);"
        "setTip('🎙 麦克风已开，正在等待采集…（不涨帧数说明采集没跑起来）');"
        "}).catch(function(err){if(request!==micRequest)return;console.warn('mic',err);stopTalk();"
        "setTip('麦克风不可用（'+((err&&err.name)||'未知')+'）。请允许麦克风权限，再点击对讲开启。');});}"
        "function stopMic(){micRequest++;if(proc){try{proc.disconnect();}catch(e){}proc.onaudioprocess=null;proc=null;}"
        "if(micSrc){try{micSrc.disconnect();}catch(e){}micSrc=null;}"
        "if(mute){try{mute.disconnect();}catch(e){}mute=null;}"
        "if(micStream){micStream.getTracks().forEach(function(t){t.stop();});micStream=null;}}"
        "function setTalkUi(){var b=document.getElementById('talk');if(!b)return;"
        "b.textContent=talkOn?'🎙 对讲中':'🎙 对讲';b.style.background=talkOn?'#c33':'#333';}"
        "function stopTalk(){talkOn=false;stopMic();setTalkUi();"
        "if(ws&&ws.readyState===1)ws.send(JSON.stringify({t:'audio_off'}));}"
        "function toggleTalk(){if(!audioEnabled){setTip('声传已关闭');return;}if(talkOn){stopTalk();return;}"
        "if(secureIntercom&&location.protocol!=='https:'){"
        "location.href='https://'+location.hostname+'/cam';return;}"
        "if(!ws||ws.readyState!==1){setTip('⚠️ WebSocket 未连接，稍后再点');return;}"
        "if(!ensureCtx()){setTip('⚠️ 此浏览器不支持 AudioContext，听不到也传不了');return;}"
        // ⚠️ iOS 要求 resume() 必须在用户手势的调用栈里；放到消息回调里会被拒绝，
        //   表现就是"麦克风被禁 + 下行也完全没声"。
        "if(actx.state==='suspended')actx.resume();"
        "talkOn=true;playAt=0;upFrames=0;setTalkUi();setTip('正在请求麦克风权限…');"
        "ws.send(JSON.stringify({t:'audio_on'}));startMic();}"
        "var reconnectTimer=null,reconnectDelay=1000,heartbeat=null,driveStamp=null,joySeq=0;"
        "function cancelReconnect(){clearTimeout(reconnectTimer);reconnectTimer=null;}"
        "function scheduleReconnect(){if(pageLeaving||(driveEnabled&&document.hidden)||ws||reconnectTimer!==null)return;"
        "var id=reconnectTimer=setTimeout(function(){if(reconnectTimer!==id)return;reconnectTimer=null;connect();},reconnectDelay);"
        "reconnectDelay=Math.min(reconnectDelay*2,10000);}"
        "function disconnect(sock){if(!sock||sock!==ws)return;ws=null;driveStamp=null;"
        "clearInterval(heartbeat);heartbeat=null;if(driveEnabled)resetJoy();if(talkOn)stopTalk();"
        "try{if(driveEnabled&&sock.readyState===1)sock.send(JSON.stringify({t:'stop'}));}catch(e){}"
        "try{sock.close();}catch(e){}scheduleReconnect();}"
        "function connect(){if(ws||pageLeaving||(driveEnabled&&document.hidden))return;cancelReconnect();"
        "var p=location.protocol==='https:'?'wss://':'ws://';"
        "try{ws=new WebSocket(p+location.host+'/ws');}catch(e){scheduleReconnect();return;}"
        "var sock=ws,lastReply=Date.now();sock.binaryType='arraybuffer';"
        "function probe(){if(ws!==sock||pageLeaving||document.hidden)return;"
        "if(Date.now()-lastReply>=3500){disconnect(sock);return;}"
        "if(sock.readyState===1&&!sock.bufferedAmount)sock.send(JSON.stringify({t:'ping',drive:1}));}"
        "sock.onopen=function(){if(ws!==sock||pageLeaving||(driveEnabled&&document.hidden))return;reconnectDelay=1000;"
        "if(driveEnabled){lastReply=Date.now();probe();sock.send(JSON.stringify({t:'control_enter'}));"
        "heartbeat=setInterval(probe,500);}};"
        "sock.onmessage=function(ev){if(ws!==sock||pageLeaving||(driveEnabled&&document.hidden))return;"
        "if(typeof ev.data!=='string'){if(talkOn)playPcm(ev.data);return;}"
        "try{var state=JSON.parse(ev.data);if(driveEnabled&&state.t==='pong'&&state.ms===(state.ms>>>0)){"
        "lastReply=Date.now();driveStamp={ms:state.ms,at:lastReply};return;}"
        "if(driveEnabled&&state.t==='state'&&state.ctrl===false&&talkOn){"
        "stopTalk();setTip('对讲已结束，请重新打开对讲页面连接。');}}catch(e){}};"
        "sock.onerror=sock.onclose=function(){disconnect(sock);};}"
        "document.getElementById('talk').onclick=toggleTalk;"
        "document.getElementById('exit').onclick=function(){"
        "closeCamPage();setTip('正在退出…');"
        // 顺序很重要：先停车 → 再发 control_exit → 主动关 WS（阻止 onclose 自动重连）
        //   → 延迟跳转。原来直接 location.href='/' 会和服务端退出流程抢时间，
        //   旧连接被重连定时器续命，表现就是"点退出卡死"。
        "setTimeout(function(){location.href=secureFrames?'http://'+location.hostname+'/':'/';},300);};"
        // 关标签页 / 切后台 / 手机锁屏：来不及点"退出"，但 pagehide 里发的
        // 两个小帧通常还能送出去 → 设备立即停车 + 退出控制模式（屏幕回时钟）。
        "function closeCamPage(){if(pageLeaving)return;leaveCamPage();cancelReconnect();"
        "clearInterval(heartbeat);heartbeat=null;driveStamp=null;if(driveEnabled)resetJoy();"
        "if(driveEnabled&&ws&&ws.readyState===1){try{ws.send(JSON.stringify({t:'stop'}));"
        "ws.send(JSON.stringify({t:'control_exit'}));}catch(e){}}"
        "var w=ws;ws=null;try{if(w)w.close();}catch(e){}}"
        // Refresh starts the new HTTPS response before pagehide; release the old session earlier.
        "window.addEventListener('beforeunload',closeCamPage);"
        "window.addEventListener('pagehide',closeCamPage);"
        "window.addEventListener('pageshow',function(e){if(e.persisted)location.reload();});"
        "var joy=document.getElementById('joy'),knob=document.getElementById('knob');"
        "function resetKnob(){knob.style.transform='translate(-50%,-50%)';}"
        // ⚠️ 2026-11-10 摇杆节流：pointermove/touchmove 在电脑上是 125Hz、手机上 60~120Hz，
        //   原来每个事件都发一帧 WS JSON → 消息量是主站(40Hz)的 3 倍，且和
        //   "车→电脑"的下行音频共用同一条 WS 连接，把音频挤得断续、摇杆反而更钝。
        //   这里压到 40ms 一帧（25Hz，和主站的发送频率一致），并保留**尾沿**：
        //   最后一次移动一定补发，不会停在半路。计时器由 keepAlive(200ms) 兜底。
        "var jLastAt=0,jTimer=null,jPendS=0,jPendT=0;"
        "function joySend(s,t){if(!driveEnabled||pageLeaving)return;"
        "if(!ws||ws.readyState!==1){resetJoy();return;}"
        "var msg={t:'joy',s:s,th:t};if(s||t){"
        "if(document.hidden||ws.bufferedAmount>0||!driveStamp||Date.now()-driveStamp.at>=1200){stopJoy();return;}"
        "msg.seq=++joySeq;msg.stamp=driveStamp.ms;}ws.send(JSON.stringify(msg));}"
        "function sendJoy(s,t){if(!driveEnabled||!drag)return;updateBarsFrom(s,t);jPendS=s;jPendT=t;var now=Date.now();"
        "if(now-jLastAt>=40){clearTimeout(jTimer);jTimer=null;jLastAt=now;joySend(s,t);}"
        "else if(!jTimer){var id=jTimer=setTimeout(function(){if(jTimer!==id||!drag)return;"
        "jTimer=null;jLastAt=Date.now();joySend(jPendS,jPendT);},40-(now-jLastAt));}}"
        "function expoJs(v){var a=Math.min(100,Math.abs(v));var a3=a*a/100*a/100;var e=(a3*40+a*60)/100;return v<0?-e:e;}"
        "function updateBarsFrom(s,t){if(t>-3&&t<3)t=0;if(s>-5&&s<5)s=0;var e=expoJs(s);var vl=t+e,vr=t-e;var m=Math.max(Math.abs(vl),Math.abs(vr));if(m>100){vl=vl*100/m;vr=vr*100/m;}var arr=[Math.round(vl),Math.round(vr)];for(var i=0;i<2;i++){var f=i===0?document.getElementById('fillL'):document.getElementById('fillR');var valEl=i===0?document.getElementById('valL'):document.getElementById('valR');var v=arr[i];var sc=Math.min(100,Math.abs(v))/100;var nf='scaleY('+sc.toFixed(3)+')';if(f._tf!==nf){f._tf=nf;f.style.transform=nf;}var rev=v<0;if(f._rev!==rev){f._rev=rev;f.classList.toggle('rev',rev);}if(valEl._v!==v){valEl._v=v;valEl.textContent=v;}}}"
        "function joyPos(cx,cy){var r=joy.getBoundingClientRect();var dx=cx-(r.left+r.width/2);var dy=cy-(r.top+r.height/2);"
        "var max=Math.max(1,r.width/2-knob.offsetWidth/2);var d=Math.sqrt(dx*dx+dy*dy);"
        "if(d>max){dx=dx/d*max;dy=dy/d*max;}"
        "knob.style.transform='translate(calc(-50% + '+dx+'px),calc(-50% + '+dy+'px))';"
        "curS=Math.round(dx/max*100);curT=Math.round(-dy/max*100);sendJoy(curS,curT);}"
        "function startKeepAlive(){if(keepAlive)return;"
        "var id=keepAlive=setInterval(function(){if(keepAlive===id&&drag&&(curS!==0||curT!==0))sendJoy(curS,curT);},200);}"
        "function resetJoy(){drag=false;curS=curT=jPendS=jPendT=jLastAt=0;resetKnob();updateBarsFrom(0,0);"
        "clearTimeout(jTimer);jTimer=null;clearInterval(keepAlive);keepAlive=null;}"
        "function stopJoy(){if(!drag)return;resetJoy();joySend(0,0);}"
        "function evPos(e){var p=e.touches&&e.touches[0]?e.touches[0]:e;joyPos(p.clientX,p.clientY);}"
        "if(driveEnabled){joy.addEventListener('touchstart',function(e){e.preventDefault();drag=true;startKeepAlive();evPos(e);});"
        "joy.addEventListener('touchmove',function(e){e.preventDefault();if(drag)evPos(e);});"
        "joy.addEventListener('touchend',stopJoy);joy.addEventListener('touchcancel',stopJoy);"
        "joy.addEventListener('mousedown',function(e){drag=true;startKeepAlive();joyPos(e.clientX,e.clientY);});"
        "document.addEventListener('mousemove',function(e){if(drag)joyPos(e.clientX,e.clientY);});"
        "document.addEventListener('mouseup',stopJoy);"
        "window.addEventListener('blur',stopJoy);"
        "document.addEventListener('visibilitychange',function(){if(document.hidden){cancelReconnect();disconnect(ws);}"
        "else if(!ws){reconnectDelay=500;connect();}});}"
        "document.getElementById('camToggle').onclick=function(){toggleCam(!camOn);};"
        "function toggleCam(on){var b=document.getElementById('camToggle');"
        "if(pageLeaving||camOn===on)return;camOn=on;camRetryDelay=1000;"
        "if(on){openCamStream();}else{suspendCam();setTip('');}"
        "b.textContent=on?'📷 关闭画面':'📷 打开画面';}"
        "document.getElementById('rotate').onclick=function(){"
        "if(ws&&ws.readyState===1)ws.send(JSON.stringify({t:'cam_rotate'}));};"
        "setInterval(function(){if(talkOn&&!pageLeaving&&ws&&ws.readyState===1)"
        "ws.send(JSON.stringify({t:'ping'}));},10000);"
        "connect();"
        "</script></body></html>";
    httpd_resp_set_type(req, "text/html");
    const size_t page_len = strlen(PAGE);
    const int page_fd = httpd_req_to_sockfd(req);
    const int64_t page_start_us = esp_timer_get_time();
    ESP_LOGI(TAG, "/cam begin fd=%d internal_free=%u internal_largest=%u", page_fd,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
    const size_t page_chunk_size = 4096;
    for (size_t offset = 0; offset < page_len; offset += page_chunk_size) {
        const size_t remaining = page_len - offset;
        esp_err_t result = httpd_resp_send_chunk(
            req, PAGE + offset, remaining < page_chunk_size ? remaining : page_chunk_size);
        if (result != ESP_OK) {
            ESP_LOGW(TAG, "/cam failed fd=%d offset=%u result=%s errno=%d elapsed_ms=%u",
                     page_fd, (unsigned)offset, esp_err_to_name(result), errno,
                     (unsigned)((esp_timer_get_time() - page_start_us) / 1000));
            return result;
        }
    }
    const esp_err_t result = httpd_resp_send_chunk(req, nullptr, 0);
    ESP_LOGI(TAG, "/cam end fd=%d bytes=%u result=%s elapsed_ms=%u", page_fd,
             (unsigned)page_len, esp_err_to_name(result),
             (unsigned)((esp_timer_get_time() - page_start_us) / 1000));
    return result;
}

// 独立的流媒体 httpd（端口 81）：有自己的工作任务，MJPEG 编码不再阻塞控制通道
static void StartStreamServer() {
    if (stream_server_) return;
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.server_port = 81;
    cfg.ctrl_port = 32769;          // 与主 httpd 的 ctrl_port(32768) 错开
    cfg.max_open_sockets = 2;
    cfg.stack_size = 16384;         // MJPEG 编码需要大栈
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2 || CONFIG_BOARD_TYPE_ZHENGCHEN_TOY
    // This server only captures/encodes video; keep internal RAM for TLS and audio.
    cfg.task_caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
#endif
    cfg.lru_purge_enable = true;
    cfg.open_fn = StreamNoDelay;   // 关 Nagle（见上方注释）
    // ⚠️ 默认 keep-alive 是关的 → 每个请求都重新 TLS 握手（>1s），
    //   逐帧轮询/多资源加载会被握手开销彻底拖死。必须打开。
    cfg.keep_alive_enable = true;
    cfg.keep_alive_idle = 10;
    cfg.keep_alive_interval = 1;
    cfg.keep_alive_count = 3;
    // 发送超时从默认 5s 缩到 2s：WiFi 丢包时 send 阻塞最多卡 2 秒就返回错误退出，
    //   不再让整条流"卡死 5 秒"。配合 sdkconfig 里 RTO 500ms，丢包恢复更快。
    // TLS 下每次写都要过 mbedtls 记录层，慢客户端会把流任务阻塞住（画面冻住）。
    //   缩到 1s：卡住就快速断流，浏览器会自动重连，而不是拖到 2s 一帧都没有。
    cfg.send_wait_timeout = 1;
    // 编码任务优先级降到 3（主 httpd 的摇杆链路是默认 5）：高帧率编码会把核 1 吃满，
    //   和主 httpd 同优先级时间片轮转 → 摇杆 WS 消息被拖慢 → "摇杆偶尔失效，过会才好"。
    //   降优先级后，摇杆消息一到就抢占编码，处理完再让编码继续跑。
    cfg.task_priority = 3;
    cfg.core_id = 1;                // 与主 httpd 一致：网络任务全部让开核 0（音频/唤醒词）

    // 图传保持明文：TLS 会把 12KB/帧的 MJPEG 压到 3fps（详见 web_server.cc 里的取舍说明）
    if (httpd_start(&stream_server_, &cfg) == ESP_OK) {
        httpd_uri_t stream = {.uri = "/stream", .method = HTTP_GET, .handler = stream_handler, .user_ctx = nullptr};
        httpd_register_uri_handler(stream_server_, &stream);
        // 单帧 JPEG：Safari 兼容路径（前端默认用这个逐帧轮询）
        httpd_uri_t frame = {.uri = "/frame", .method = HTTP_GET, .handler = frame_handler, .user_ctx = nullptr};
        httpd_register_uri_handler(stream_server_, &frame);
        ESP_LOGI(TAG, "TLS stream server on :%d (independent task)", cfg.server_port);
    } else {
        ESP_LOGE(TAG, "Failed to start TLS stream server on :%d", cfg.server_port);
    }
}

void RegisterCameraHandlers(httpd_handle_t server, void* webserver_ptr, bool secure) {
    StartStreamServer();

    httpd_uri_t cam_page = {
        .uri = "/cam", .method = HTTP_GET, .handler = cam_page_handler, .user_ctx = webserver_ptr};
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2 || CONFIG_BOARD_TYPE_ZHENGCHEN_TOY
    if (!secure && AudioBridge::kCameraAudioEnabled)
        cam_page.handler = cam_redirect_handler;
#endif
    httpd_uri_t cam_mode = {.uri = "/cam_mode",
                            .method = HTTP_GET,
                            .handler = cam_mode_handler,
                            .user_ctx = webserver_ptr};
    httpd_register_uri_handler(server, &cam_page);
    httpd_register_uri_handler(server, &cam_mode);
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2 || CONFIG_BOARD_TYPE_ZHENGCHEN_TOY
    if (secure) {
        if (!StartSecureCameraFrames(server)) {
            ESP_LOGE(TAG, "Failed to start HTTPS frame worker");
            return;
        }
        httpd_uri_t frame = {.uri = "/frame",
                             .method = HTTP_GET,
                             .handler = secure_frame_handler,
                             .user_ctx = nullptr};
        esp_err_t result = httpd_register_uri_handler(server, &frame);
        if (result != ESP_OK) {
            StopSecureCameraFrames();
            ESP_LOGE(TAG, "Failed to register HTTPS /frame: %s", esp_err_to_name(result));
        }
    }
#else
    (void)secure;
#endif
    ESP_LOGI(TAG, "Camera handlers registered on %s: /cam /cam_mode%s", secure ? "HTTPS" : "HTTP",
             secure ? " /frame" : " (stream on :81)");
}
