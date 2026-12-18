#include "audio_codec.h"
#include "board.h"
#include "display/car_oled_display.h"
#include "wy_music.h"
#include "esp_crt_bundle.h"
#include "esp_http_client.h"
#include "esp_mp3_dec.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/stream_buffer.h"

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <strings.h>
#include <memory>
#include <new>
#include <string>
#include <vector>

namespace {
constexpr int kOutputRate = 16000;
constexpr int kMaxBody = 64 * 1024 * 1024;
constexpr int kMaxTag = 4 * 1024 * 1024;

struct Playback {
    esp_http_client_handle_t client = nullptr;
    void* decoder = nullptr;
    AudioCodec* codec = nullptr;
    bool enabled_here = false;
    char expected_range[48]{};
    bool range_ok = false;

    static esp_err_t on_header(esp_http_client_event_t* event) {
        if (event->event_id == HTTP_EVENT_ON_HEADER && !strcasecmp(event->header_key, "Content-Range")) {
            auto* p = static_cast<Playback*>(event->user_data);
            p->range_ok = !strcasecmp(event->header_value, p->expected_range);
        }
        return ESP_OK;
    }

    ~Playback() {
        if (enabled_here) codec->EnableOutput(false);
        if (decoder) esp_mp3_dec_close(decoder);
        if (client) esp_http_client_cleanup(client);
    }
};

// Keep unread bytes across network reads, including partial headers and frames.
struct Reader {
    Playback& playback;
    bool (*active)();
    int total;
    uint8_t buf[4096];
    int begin = 0, end = 0;
    bool eof = false;

    // IDF 5.5.4's WithCaps stream deleter calls vSemaphoreDelete on the stream.
    // Keep the control block and backing storage owned by the reader instead.
    StaticStreamBuffer_t control{};
    std::unique_ptr<uint8_t, decltype(&heap_caps_free)> storage{nullptr, heap_caps_free};
    StreamBufferHandle_t stream = nullptr;
    std::atomic<bool> stop{false}, finished{false};

    ~Reader() {
        if (!stream) return;
        stop = true;
        // The downloader must release the HTTP client before Playback cleans it up.
        while (!finished.load()) vTaskDelay(1);
        vStreamBufferDelete(stream);
    }

    bool start() {
        constexpr auto caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
        constexpr size_t bytes = 128 * 1024 + 1;  // Static streams reserve one byte.
        storage.reset(static_cast<uint8_t*>(heap_caps_malloc(bytes, caps)));
        if (!storage) return false;
        stream = xStreamBufferCreateStatic(bytes, 1, storage.get(), &control);
        if (!stream) return false;
        if (xTaskCreateWithCaps([](void* arg) {
                auto* r = static_cast<Reader*>(arg);
                r->download();
                r->finished = true;
                vTaskDeleteWithCaps(nullptr);
            }, "wy_fetch", 12288, this, 2, nullptr, caps) != pdPASS) {
            vStreamBufferDelete(stream);
            stream = nullptr;
            return false;
        }
        return true;
    }

    bool resume(int received) {
        auto client = playback.client;
        esp_http_client_close(client);
        char range[32];
        snprintf(range, sizeof(range), "bytes=%d-", received);
        snprintf(playback.expected_range, sizeof(playback.expected_range),
                 "bytes %d-%d/%d", received, total - 1, total);
        playback.range_ok = false;
        if (esp_http_client_set_header(client, "Range", range) != ESP_OK || stop || !active() ||
            esp_http_client_open(client, 0) != ESP_OK || stop || !active()) return false;
        return esp_http_client_fetch_headers(client) == total - received &&
               esp_http_client_get_status_code(client) == 206 && playback.range_ok;
    }

    void download() {
        char chunk[4096];
        auto client = playback.client;
        int received = 0, timeouts = 0, retries = 0;
        while (!stop && active()) {
            const int n = esp_http_client_read(client, chunk, sizeof(chunk));
            if (n <= 0) {
                if (n == 0 && esp_http_client_is_complete_data_received(client)) {
                    eof = !total || received == total;
                    break;
                }
                if (n == -ESP_ERR_HTTP_EAGAIN && ++timeouts <= 1) continue;
                if (!total || received >= total || stop || !active() || retries >= 2) break;
                ++retries;
                ESP_LOGW("Music", "Resuming at byte %d, attempt %d", received, retries);
                if (!resume(received)) break;
                timeouts = 0;
                continue;
            }
            timeouts = 0;
            if (n > kMaxBody - received) break;
            received += n;
            size_t sent = 0;
            while (sent < size_t(n) && !stop && active()) {
                sent += xStreamBufferSend(stream, chunk + sent, n - sent, pdMS_TO_TICKS(30));
            }
        }
    }

    int available() const { return end - begin; }
    uint8_t* data() { return buf + begin; }
    bool ensure(int need) {
        if (available() < need && begin) {
            const int left = available();
            std::memmove(buf, data(), left);
            end = left;
            begin = 0;
        }
        while (available() < need && active()) {
            const bool done = finished.load();
            size_t n = xStreamBufferReceive(stream, buf + end, sizeof(buf) - end,
                                            done ? 0 : pdMS_TO_TICKS(30));
            if (!n && done) return false;
            end += n;
        }
        return active() && available() >= need;
    }
    bool skip(int count) {
        while (count > 0) {
            if (!ensure(1)) return false;
            int n = std::min(count, available());
            begin += n;
            count -= n;
        }
        return true;
    }
};

bool skip_id3(Reader& r) {
    if (!r.ensure(10)) return false;
    const auto* h = r.data();
    if (std::memcmp(h, "ID3", 3) != 0) return true;
    if (h[3] < 2 || h[3] > 4 || h[4] == 0xff) return false;
    int size = 0;
    for (int i = 6; i < 10; ++i) {
        if (h[i] & 0x80) return false;
        size = (size << 7) | h[i];
    }
    const int footer = h[3] == 4 && (h[5] & 0x10) ? 10 : 0;
    return size <= kMaxTag && r.skip(10 + size + footer);
}

// Layer III: MPEG-1 has 1152 samples/frame; MPEG-2 and 2.5 have 576.
int frame_length(const uint8_t* h, int& rate) {
    constexpr int rates[] = {44100, 48000, 32000};
    constexpr int mpeg1[] = {0,32,40,48,56,64,80,96,112,128,160,192,224,256,320,0};
    constexpr int mpeg2[] = {0,8,16,24,32,40,48,56,64,80,96,112,128,144,160,0};
    int version = (h[1] >> 3) & 3, freq = (h[2] >> 2) & 3;
    if (h[0] != 0xff || (h[1] & 0xe6) != 0xe2 || version == 1 || freq == 3) return 0;
    int kbps = (version == 3 ? mpeg1 : mpeg2)[h[2] >> 4];
    if (!kbps) return 0;
    rate = rates[freq] / (version == 3 ? 1 : version == 2 ? 2 : 4);
    return (version == 3 ? 144000 : 72000) * kbps / rate + ((h[2] >> 1) & 1);
}
}  // namespace

bool PlayWyStream(const std::string& url, bool (*active)(), const WyLyrics* lyrics) {
    if (!active || !active() || url.compare(0, 8, "https://") != 0 ||
        url.find('\0') != std::string::npos) return false;
    Playback p;
    auto* display = static_cast<CarOledDisplay*>(Board::GetInstance().GetDisplay());
    uint64_t samples = 0;
    int cue = -1;
    bool lyrics_pending = true;
    p.codec = Board::GetInstance().GetAudioCodec();
    if (!p.codec || p.codec->output_sample_rate() != kOutputRate) return false;
    esp_http_client_config_t cfg{};
    cfg.url = url.c_str();
    cfg.crt_bundle_attach = esp_crt_bundle_attach;
    cfg.disable_auto_redirect = true;
    cfg.timeout_ms = 2000;
    cfg.event_handler = Playback::on_header;
    cfg.user_data = &p;
    p.client = esp_http_client_init(&cfg);
    if (!p.client || esp_http_client_open(p.client, 0) != ESP_OK || !active()) return false;
    auto length = esp_http_client_fetch_headers(p.client);
    if (!active() || length < 0 || length > kMaxBody || esp_http_client_get_status_code(p.client) != 200 ||
        (length == 0 && !esp_http_client_is_chunked_response(p.client))) return false;

    std::unique_ptr<Reader> reader(new (std::nothrow) Reader{p, active, static_cast<int>(length), {}});
    if (!reader || !reader->start() || !skip_id3(*reader)) return false;
    Reader& r = *reader;
    // Prime about one second at 128 kbps, excluding any ID3 artwork.
    while (active() && !r.finished && xStreamBufferBytesAvailable(r.stream) < 16 * 1024)
        vTaskDelay(1);
    if (!active() || esp_mp3_dec_open(nullptr, 0, &p.decoder) != ESP_AUDIO_ERR_OK) return false;
    std::unique_ptr<int16_t[]> pcm(new (std::nothrow) int16_t[2304]);
    if (!pcm) return false;
    std::vector<int16_t> mono;
    mono.reserve(1152);
    int phase = 0, sum = 0, count = 0, previous_rate = 0;
    bool played = false;
    while (r.ensure(4)) {
        if (std::memcmp(r.data(), "TAG", 3) == 0) {
            if (!r.skip(128) || r.ensure(1)) return false;
            break;
        }
        int rate = 0;
        int size = frame_length(r.data(), rate);
        if (size < 4 || size > static_cast<int>(sizeof(r.buf)) || !r.ensure(size)) return false;
        esp_audio_dec_in_raw_t in{};
        in.buffer = r.data();
        in.len = size;
        in.frame_recover = ESP_AUDIO_DEC_RECOVERY_NONE;
        esp_audio_dec_out_frame_t out{};
        out.buffer = reinterpret_cast<uint8_t*>(pcm.get());
        out.len = 2304 * sizeof(int16_t);
        esp_audio_dec_info_t info{};
        if (esp_mp3_dec_decode(p.decoder, &in, &out, &info) != ESP_AUDIO_ERR_OK ||
            in.consumed != static_cast<unsigned>(size) || out.decoded_size > out.len) return false;
        r.begin += size;
        if (!out.decoded_size) continue;
        if (info.bits_per_sample != 16 || (info.channel != 1 && info.channel != 2) ||
            info.sample_rate != static_cast<unsigned>(rate) || out.decoded_size % (2 * info.channel)) return false;
        if (previous_rate != rate) {
            phase = sum = count = 0;
            previous_rate = rate;
        }
        mono.clear();
        for (unsigned i = 0; i < out.decoded_size / 2; i += info.channel) {
            sum += info.channel == 1 ? pcm[i] : (pcm[i] + pcm[i + 1]) / 2;
            ++count;
            phase += kOutputRate;
            if (phase >= rate) {
                const int16_t sample = sum / count;
                do {
                    mono.push_back(sample);
                    phase -= rate;
                } while (phase >= rate);
                sum = count = 0;
            }
        }
        if (!mono.empty()) {
            if (!active()) return false;
            if (!p.codec->output_enabled()) {
                p.codec->EnableOutput(true);
                p.enabled_here = true;
            }
            display->FeedPlaybackPcm(mono.data(), mono.size(), kOutputRate);
            p.codec->OutputData(mono);
            if (lyrics && active()) {
                samples += mono.size();
                int next = lyrics->Advance(cue, samples * 1000 / kOutputRate);
                if (lyrics_pending || next != cue) {
                    cue = next;
                    const char* current = lyrics->Line(cue);
                    if (!*current) current = cue < 0 ? "前奏" : "间奏";
                    lyrics_pending = !display->SetTimedLyrics(current, lyrics->Line(cue + 1));
                }
            }
            if (!played) ESP_LOGI("Music", "First PCM frame sent, volume=%d", p.codec->output_volume());
            played = true;
        }
    }
    return played && active() && r.eof && r.available() == 0;
}
