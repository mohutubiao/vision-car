#include "audio_bridge.h"

#include <esp_log.h>
#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#include <freertos/idf_additions.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include <atomic>
#include <deque>
#include <mutex>

#include "board.h"
#include "audio_codec.h"

#define TAG "AudioBridge"

namespace {

// 上行队列：25 帧 × 20ms = 500ms 上限（超过就丢最旧的，宁可断一下也不要越积越延迟）
constexpr size_t kMaxUplinkChunks  = 25;
constexpr size_t kMaxChunkSamples  = 2048;   // 单帧上限（防止畸形二进制帧）

std::mutex g_mutex;
std::deque<std::vector<int16_t>> g_uplink;
SemaphoreHandle_t g_sem = nullptr;
std::atomic<bool> g_started{false};
std::atomic<bool> g_downlink{false};
std::function<void(const int16_t*, size_t)> g_sender;

// ── 下行（车→手机）发送队列 ──────────────────────────────────────
//   ⚠️ 绝不能在 audio_input 任务里直接 httpd_ws_send_frame_async：
//     · 那是**同步 send**，对端不读/网络差时会阻塞最长 5s →
//       整个音频采集链路停摆、唤醒词失效；
//     · 同时 httpd 任务也在往同一批 fd 写状态帧，两个任务并发写
//       同一个 socket 会让 WS 数据流交错 → 客户端解析错乱 →
//       连接被判非法后断掉（实测错误：WS frame is not properly masked），
//       httpd 任务随后卡死，整个网页都打不开。
//   这里只做入队（最多 3 帧 = 60ms），由独立任务负责发送，
//   绝不回压音频采集链路。
//   ⚠️ 2026-11-10：原来深度 1（覆盖式，永远只留最新帧）→ WiFi 抖动一下
//      就丢一整帧，车→电脑的声音断续、发"咔"声。改成 3 帧小缓冲：
//      60ms 足够吸收单次抖动，满了仍丢最旧，延迟上限被钉死在 60ms。
constexpr size_t kMaxDownChunks = 3;
std::mutex g_down_mutex;
std::deque<std::vector<int16_t>> g_down;
SemaphoreHandle_t g_down_sem = nullptr;

void DownlinkTask(void*) {
    while (true) {
        if (xSemaphoreTake(g_down_sem, portMAX_DELAY) != pdTRUE)
            continue;
        // Binary semaphore wakes coalesce; drain all queued frames after each wake.
        while (true) {
            std::vector<int16_t> pcm;
            {
                std::lock_guard<std::mutex> lock(g_down_mutex);
                if (g_down.empty())
                    break;
                pcm = std::move(g_down.front());
                g_down.pop_front();
            }
            if (!g_downlink.load())
                continue;
            if (g_sender)
                g_sender(pcm.data(), pcm.size());
        }
    }
}

void UplinkTask(void*) {
    std::vector<int16_t> chunk;
    while (true) {
        if (xSemaphoreTake(g_sem, portMAX_DELAY) != pdTRUE) continue;
        {
            std::lock_guard<std::mutex> lock(g_mutex);
            if (g_uplink.empty()) continue;
            chunk = std::move(g_uplink.front());
            g_uplink.pop_front();
        }
        auto* codec = Board::GetInstance().GetAudioCodec();
        if (codec == nullptr) continue;
        if (!codec->output_enabled()) {
            codec->EnableOutput(true);
        }
        codec->OutputData(chunk);   // 直写 I2S（图传模式下 TTS 是停的，不会有第二路抢）
    }
}

}  // namespace

namespace AudioBridge {

void Start() {
    if (g_started.exchange(true)) return;
    g_sem = xSemaphoreCreateCounting(64, 0);
    if (g_sem == nullptr) {
        g_started.store(false);
        ESP_LOGE(TAG, "sem create failed");
        return;
    }
    // 核 1、优先级 6：比图传编码(3)高，保证对讲不卡顿；比音频输入(8)低
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2 || CONFIG_BOARD_TYPE_ZHENGCHEN_TOY
    // Playback uses synchronous codec/I2S writes; reserve internal RAM for network buffers.
    BaseType_t ok = xTaskCreatePinnedToCoreWithCaps(
        UplinkTask, "audio_uplink", 4096, nullptr, 6, nullptr, 1,
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
#else
    BaseType_t ok = xTaskCreatePinnedToCore(UplinkTask, "audio_uplink", 4096, nullptr, 6, nullptr, 1);
#endif
    if (ok != pdPASS) {
        g_started.store(false);
        ESP_LOGE(TAG, "task create failed");
        return;
    }
    // 下行发送任务：优先级比 uplink 低，比图传编码高；栈 5K 是因为
    //   httpd_ws_send_frame_async 内部会有几十字节的临时缓冲与 lwIP 调用。
    g_down_sem = xSemaphoreCreateBinary();
    if (g_down_sem == nullptr) {
        g_started.store(false);
        ESP_LOGE(TAG, "downlink semaphore create failed");
        return;
    }
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2 || CONFIG_BOARD_TYPE_ZHENGCHEN_TOY
    ok = xTaskCreatePinnedToCoreWithCaps(DownlinkTask, "audio_down", 5120, nullptr, 4, nullptr, 1,
                                         MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
#else
    ok = xTaskCreatePinnedToCore(DownlinkTask, "audio_down", 5120, nullptr, 4, nullptr, 1);
#endif
    if (ok != pdPASS) {
        g_started.store(false);
        ESP_LOGE(TAG, "downlink task create failed");
        return;
    }
    ESP_LOGI(TAG, "uplink player + downlink sender started");
}

void SetSender(std::function<void(const int16_t*, size_t)> fn) {
    g_sender = std::move(fn);
}

void SetDownlinkEnabled(bool on) {
    g_downlink.store(on);
    ESP_LOGW(TAG, "downlink (car->phone) %s", on ? "ON" : "OFF");
}

bool IsDownlinkEnabled() {
    return g_downlink.load();
}

void OnMicFrame(std::vector<int16_t>&& pcm) {
    // 跑在 audio_input 任务：只做入队，绝不在这里做任何发送/阻塞操作
    if (!g_downlink.load() || pcm.empty() || g_down_sem == nullptr) return;
    {
        std::lock_guard<std::mutex> lock(g_down_mutex);
        if (g_down.size() >= kMaxDownChunks) g_down.pop_front();   // 满了丢最旧
        g_down.push_back(std::move(pcm));
    }
    xSemaphoreGive(g_down_sem);
}

void PushUplink(const int16_t* pcm, size_t samples) {
    if (pcm == nullptr || samples == 0) return;
    if (!g_started.load()) Start();

    {
        std::lock_guard<std::mutex> lock(g_mutex);
        if (g_uplink.size() >= kMaxUplinkChunks) {
            g_uplink.pop_front();   // 丢最旧，控制延迟
        }
        if (samples > kMaxChunkSamples) samples = kMaxChunkSamples;
        g_uplink.emplace_back(pcm, pcm + samples);
    }
    if (g_sem) xSemaphoreGive(g_sem);
}

void Flush() {
    {
        std::lock_guard<std::mutex> lock(g_mutex);
        g_uplink.clear();
    }
    {
        std::lock_guard<std::mutex> lock(g_down_mutex);
        g_down.clear();
    }
}

}  // namespace AudioBridge
