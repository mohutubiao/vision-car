#include "robot_release.h"
#include "esp_app_desc.h"
#include "esp_crt_bundle.h"
#include "esp_http_client.h"
#include "esp_image_format.h"
#include "esp_ota_ops.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "mbedtls/sha256.h"
#include <atomic>
#include <functional>
#include <cstring>
#include <string>

namespace {
using namespace robot_release;
constexpr char root[] = "https://ota-firmware-1316978694.cos.ap-beijing.myqcloud.com/s3-robot-v2/v1/";
// The linker places this immediately after esp_app_desc_t in the first segment.
__attribute__((section(".rodata_custom_desc"), used)) const volatile Descriptor release = {"s3-robot-v2/ota", kSequence};
constexpr size_t offset = sizeof(esp_image_header_t) + sizeof(esp_image_segment_header_t) + sizeof(esp_app_desc_t);
static_assert(offset == 288 && sizeof(Descriptor) == 20);
struct Request {
    esp_http_client_handle_t client = nullptr;
    int64_t Open(const std::string& url) {
        esp_http_client_config_t cfg{};
        cfg.url = url.c_str();
        cfg.timeout_ms = 8000;
        cfg.disable_auto_redirect = true;
        cfg.transport_type = HTTP_TRANSPORT_OVER_SSL;
        cfg.crt_bundle_attach = esp_crt_bundle_attach;
        client = esp_http_client_init(&cfg);
        if (!client) { ESP_LOGW("CosOta", "client init failed"); return -1; }
        auto err = esp_http_client_open(client, 0);
        if (err != ESP_OK) {
            int code = 0, flags = 0;
            auto tls = esp_http_client_get_and_clear_last_tls_error(client, &code, &flags);
            ESP_LOGW("CosOta", "open err=%s tls=%s code=%d flags=%x", esp_err_to_name(err), esp_err_to_name(tls), code, (unsigned)flags);
            return -1;
        }
        auto length = esp_http_client_fetch_headers(client);
        auto status = esp_http_client_get_status_code(client);
        // The V2 nano printf build does not support %lld. Valid app sizes fit a long.
        ESP_LOGI("CosOta", "headers status=%d length=%ld overflow=%d", status,
                 length > INT32_MAX ? -1L : (long)length, length > INT32_MAX);
        return status == 200 ? length : -1;
    }
    ~Request() { if (client) esp_http_client_cleanup(client); }
};
struct Update {
    esp_ota_handle_t handle{};
    mbedtls_sha256_context sha;
    Update() { mbedtls_sha256_init(&sha); }
    ~Update() { if (handle) esp_ota_abort(handle); mbedtls_sha256_free(&sha); }
};
bool Matches(const esp_partition_t* p, uint32_t seq) {
    Descriptor d{};
    return p && esp_partition_read(p, offset, &d, sizeof(d)) == ESP_OK &&
        memcmp(d.board, kIdentity, sizeof(d.board)) == 0 && d.sequence == seq;
}
}

bool CheckRobotRelease(Candidate& candidate) {
    const auto* part = esp_ota_get_next_update_partition(nullptr);
    const auto* running = esp_ota_get_running_partition();
    ESP_LOGI("CosOta", "manifest start seq=%lu running=%s target=%s", (unsigned long)release.sequence, running ? running->label : "none", part ? part->label : "none");
    if (!part) return false;
    char manifest[192];
    Manifest m{};
    {
        Request r;
        auto n = r.Open(std::string(root) + "latest.txt");
        if (n <= 0 || n > sizeof(manifest)) return false;
        int used = 0;
        while (used < n) {
            int got = esp_http_client_read(r.client, manifest + used, n - used);
            if (got <= 0) {
                ESP_LOGW("CosOta", "manifest read=%d used=%d expected=%d", got, used, (int)n);
                return false;
            }
            used += got;
        }
        bool parsed = used == n && Parse({manifest, static_cast<size_t>(n)}, 0, part->size, m);
        ESP_LOGI("CosOta", "manifest read=%d parsed=%d seq=%lu size=%lu", used, parsed, (unsigned long)m.sequence, (unsigned long)m.size);
        if (!parsed) return false;
    }
    if (m.sequence <= release.sequence || Matches(esp_ota_get_last_invalid_partition(), m.sequence)) {
        ESP_LOGW("CosOta", "sequence gate old=%d", m.sequence <= release.sequence);
        return false;
    }
    candidate.sequence = m.sequence;
    candidate.size = m.size;
    memcpy(candidate.hash, m.hash.data(), sizeof(candidate.hash));
    return true;
}

const esp_partition_t* StageRobotRelease(const Candidate& m, const std::atomic<bool>& allowed,
                                         const std::function<void(int)>& progress) {
    const auto* part = esp_ota_get_next_update_partition(nullptr);
    auto deadline = esp_timer_get_time() + 180000000LL;
    auto safe = [&] { return allowed.load() && esp_timer_get_time() < deadline; };
    if (!part || !safe()) return nullptr;
    Request r;
    if (r.Open(std::string(root) + std::to_string(m.sequence) + "/app.bin") != m.size || !safe()) return nullptr;
    Update u;
    if (mbedtls_sha256_starts(&u.sha, 0)) return nullptr;
    auto begin = esp_ota_begin(part, OTA_WITH_SEQUENTIAL_WRITES, &u.handle);
    ESP_LOGI("CosOta", "begin slot=%s err=%s", part->label, esp_err_to_name(begin));
    if (begin != ESP_OK) return nullptr;
    char buf[2048];
    for (uint32_t left = m.size; left;) {
        if (!safe()) return nullptr;
        int got = esp_http_client_read(r.client, buf, std::min<size_t>(left, sizeof(buf)));
        if (got <= 0 || !safe() || mbedtls_sha256_update(&u.sha, reinterpret_cast<unsigned char*>(buf), got) ||
            esp_ota_write(u.handle, buf, got) != ESP_OK) return nullptr;
        left -= got;
        // Reserve 100% for successful validation and boot slot selection.
        progress(std::min<uint32_t>(99, (m.size - left) * 100 / m.size));
    }
    unsigned char digest[32];
    constexpr char hex[] = "0123456789abcdef";
    if (!esp_http_client_is_complete_data_received(r.client) || mbedtls_sha256_finish(&u.sha, digest)) return nullptr;
    for (unsigned i = 0; i < sizeof(digest); ++i) {
        if (m.hash[2*i] != hex[digest[i] >> 4] || m.hash[2*i+1] != hex[digest[i] & 15]) return nullptr;
    }
    if (!safe()) return nullptr;
    auto err = esp_ota_end(u.handle);
    u.handle = 0;
    return err == ESP_OK && Matches(part, m.sequence) && safe() ? part : nullptr;
}
