#include "wy_music.h"
#include "esp_timer.h"

#include <algorithm>
#include <cstdint>
#include <ctime>
#include <memory>
#include <string_view>
#include <tuple>

#include "cJSON.h"
#include "esp_crt_bundle.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mbedtls/aes.h"
#include "mbedtls/md5.h"
#include "mbedtls/ssl.h"

// The IDF 5.5 bundle verifier is installed by esp_crt_bundle_attach.
extern "C" int esp_crt_verify_callback(void*, mbedtls_x509_crt*, int, uint32_t*);

namespace {
using View = std::string_view;
using Json = std::unique_ptr<cJSON, decltype(&cJSON_Delete)>;
constexpr char kHex[] = "0123456789ABCDEF";
constexpr size_t kMaxBody = 16384;

int Verify(void* ctx, mbedtls_x509_crt* cert, int depth, uint32_t* flags) {
    const int rc = esp_crt_verify_callback(ctx, cert, depth, flags);
    if (rc) return rc;
    const time_t now = time(nullptr);
    struct tm utc{};
    if (now < 1735689600 || !gmtime_r(&now, &utc)) return MBEDTLS_ERR_X509_CERT_VERIFY_FAILED;
    const auto instant = std::make_tuple(utc.tm_year + 1900, utc.tm_mon + 1, utc.tm_mday,
                                         utc.tm_hour, utc.tm_min, utc.tm_sec);
    auto date = [](const mbedtls_x509_time& t) {
        return std::make_tuple(t.year, t.mon, t.day, t.hour, t.min, t.sec);
    };
    if (instant < date(cert->valid_from)) *flags |= MBEDTLS_X509_BADCERT_FUTURE;
    if (instant > date(cert->valid_to)) *flags |= MBEDTLS_X509_BADCERT_EXPIRED;
    return 0;
}

esp_err_t Attach(void* config) {
    const auto rc = esp_crt_bundle_attach(config);
    if (rc == ESP_OK) mbedtls_ssl_conf_verify(static_cast<mbedtls_ssl_config*>(config), Verify, nullptr);
    return rc;
}

bool Alnum(unsigned char c) {
    return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9');
}

bool Host(View h) {
    if (h.empty() || h.size() > 253 || h.back() == '.') return false;
    while (!h.empty()) {
        auto dot = h.find('.');
        auto label = h.substr(0, dot);
        if (label.empty() || label.size() > 63 || !Alnum(label.front()) || !Alnum(label.back())) return false;
        for (auto c : label) if (!Alnum(c) && c != '-') return false;
        if (dot == View::npos) break;
        h.remove_prefix(dot + 1);
    }
    return true;
}

std::string Escape(View q) {
    if (q.empty() || q.size() > 480) return {};
    std::string out;
    unsigned chars = 0;
    for (size_t i = 0; i < q.size();) {
        const unsigned char lead = q[i];
        unsigned len = lead < 0x80 ? 1 : lead >= 0xc2 && lead <= 0xdf ? 2 :
                       lead >= 0xe0 && lead <= 0xef ? 3 : lead >= 0xf0 && lead <= 0xf4 ? 4 : 0;
        if (++chars > 120 || !len || len > q.size() - i || lead < 32 || lead == 127) return {};
        for (unsigned j = 0; j < len; ++j) {
            unsigned char c = q[i++];
            if (j && (c & 0xc0) != 0x80) return {};
            if (j == 1 && ((lead == 0xe0 && c < 0xa0) || (lead == 0xed && c >= 0xa0) ||
                           (lead == 0xf0 && c < 0x90) || (lead == 0xf4 && c >= 0x90))) return {};
            if (Alnum(c) || c == '-' || c == '.' || c == '_' || c == '~') out += char(c);
            else { out += '%'; out += kHex[c >> 4]; out += kHex[c & 15]; }
        }
    }
    return out;
}

// Bound cJSON's recursive parser and reject NULs that would truncate its C strings.
bool SafeJson(View body) {
    bool quoted = false;
    unsigned depth = 0;
    for (size_t i = 0; i < body.size(); ++i) {
        char c = body[i];
        if (!c) return false;
        if (quoted && c == '\\') {
            if (++i == body.size() || !body[i] || body.substr(i, 5) == "u0000") return false;
        } else if (c == '"') quoted = !quoted;
        else if (!quoted && (c == '[' || c == '{')) { if (++depth > 16) return false; }
        else if (!quoted && (c == ']' || c == '}')) { if (!depth) return false; --depth; }
    }
    return !depth && !quoted;
}

enum class Request { Search, Address, Lyrics };

Json FetchOnce(Request request, const std::string& payload, bool& retry, bool (*active)()) {
    Json result(nullptr, cJSON_Delete);
    const bool search = request == Request::Search;
    const bool lyrics = request == Request::Lyrics;
    const View form = lyrics ? View{} : View(payload);
    const char* stage = lyrics ? "lyrics" : search ? "search" : "address";
    const auto deadline = esp_timer_get_time() + 2000000;
    auto cancelled = [&] { return !active() || (lyrics && esp_timer_get_time() >= deadline); };
    auto fail = [&](const char* reason, int code, bool transient) -> Json {
        retry = transient;
        ESP_LOGW("Wy", "%s %s code=%d block=%u", stage, reason, code,
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        return Json(nullptr, cJSON_Delete);
    };
    esp_http_client_config_t cfg{};
    cfg.url = lyrics ? payload.c_str() : search ? "https://music.163.com/api/search/get"
                     : "https://interface3.music.163.com/eapi/song/enhance/player/url";
    cfg.method = lyrics ? HTTP_METHOD_GET : HTTP_METHOD_POST;
    cfg.crt_bundle_attach = Attach;
    cfg.disable_auto_redirect = true;
    cfg.timeout_ms = lyrics ? 2000 : 10000;
    auto h = esp_http_client_init(&cfg);
    if (!h) return fail("init", 0, false);
    std::unique_ptr<esp_http_client, decltype(&esp_http_client_cleanup)> client(h, esp_http_client_cleanup);
    if (!lyrics && esp_http_client_set_header(h, "Content-Type", "application/x-www-form-urlencoded") != ESP_OK)
        return fail("header", 0, false);
    if (request == Request::Address && esp_http_client_set_header(h, "Cookie", "os=pc") != ESP_OK)
        return fail("header", 0, false);
    if (cancelled()) return result;
    auto rc = esp_http_client_open(h, form.size());
    if (rc != ESP_OK) return fail("open", rc, true);
    if (cancelled()) return result;
    for (size_t off = 0; off < form.size();) {
        int n = esp_http_client_write(h, form.data() + off, form.size() - off);
        if (n <= 0) return fail("write", n, true);
        off += n;
    }
    const auto length = esp_http_client_fetch_headers(h);
    int status = esp_http_client_get_status_code(h);
    if (length < 0) return fail("headers", (int)length, true);
    if (status != 200) return fail("http", status, status == 408 || status >= 500);
    if (length > static_cast<int64_t>(kMaxBody)) return fail("size", (int)length, false);
    std::string body;
    if (lyrics) body.reserve(kMaxBody);
    else if (length) body.reserve(length);
    char buf[512];
    for (;;) {
        if (cancelled()) return result;
        int n = esp_http_client_read(h, buf, sizeof(buf));
        if (!n && esp_http_client_is_complete_data_received(h)) break;
        if (n <= 0) return fail("read", n, true);
        if (size_t(n) > kMaxBody - body.size()) return fail("size", n, false);
        body.append(buf, n);
    }
    if (SafeJson(body)) result.reset(cJSON_ParseWithLengthOpts(body.c_str(), body.size() + 1, nullptr, true));
    if (!result) return fail("json", (int)body.size(), false);
    ESP_LOGI("Wy", "%s received bytes=%u", stage, (unsigned)body.size());
    return result;
}

Json Fetch(Request request, const std::string& form, bool (*active)()) {
    bool retry = false;
    auto result = FetchOnce(request, form, retry, active);
    if (retry && active()) {
        vTaskDelay(pdMS_TO_TICKS(400));
        if (active()) return FetchOnce(request, form, retry, active);
    }
    return result;
}

std::string Hex(const unsigned char* bytes, size_t len, const char* alphabet) {
    std::string out;
    out.reserve(2 * len);
    for (size_t i = 0; i < len; ++i) { out += alphabet[bytes[i] >> 4]; out += alphabet[bytes[i] & 15]; }
    return out;
}

std::string Form(const std::string& id) {
    const std::string path = "/api/song/enhance/player/url";
    const std::string text = "{\"ids\":\"[" + id + "]\",\"br\":128000}";
    const std::string msg = "nobody" + path + "use" + text + "md5forencrypt";
    unsigned char digest[16];
    if (mbedtls_md5(reinterpret_cast<const unsigned char*>(msg.data()), msg.size(), digest)) return {};
    std::string plain = path + "-36cd479b6b5-" + text + "-36cd479b6b5-" + Hex(digest, 16, "0123456789abcdef");
    const auto pad = 16 - plain.size() % 16;
    plain.append(pad, char(pad));
    mbedtls_aes_context aes;
    mbedtls_aes_init(&aes);
    int rc = mbedtls_aes_setkey_enc(&aes, reinterpret_cast<const unsigned char*>("e82ckenh8dichen8"), 128);
    std::string form = "params=";
    for (size_t i = 0; !rc && i < plain.size(); i += 16) {
        unsigned char block[16];
        rc = mbedtls_aes_crypt_ecb(&aes, MBEDTLS_AES_ENCRYPT,
                                   reinterpret_cast<const unsigned char*>(plain.data() + i), block);
        if (!rc) form += Hex(block, 16, kHex);
    }
    mbedtls_aes_free(&aes);
    return rc ? std::string{} : form;
}

View String(const cJSON* obj, const char* field) {
    const auto* v = cJSON_GetObjectItemCaseSensitive(obj, field);
    return cJSON_IsString(v) ? View(v->valuestring) : View{};
}

bool Number(const cJSON* obj, const char* field, double expected) {
    const auto* v = cJSON_GetObjectItemCaseSensitive(obj, field);
    return cJSON_IsNumber(v) && v->valuedouble == expected;
}

std::string CdnUrl(View url) {
    if (url.size() > 2048) return {};
    if (url.substr(0, 8) == "https://") url.remove_prefix(8);
    else if (url.substr(0, 7) == "http://") url.remove_prefix(7);
    else return {};
    const auto slash = url.find('/');
    const auto host = url.substr(0, slash);
    constexpr View suffix = ".music.126.net";
    if (slash == View::npos || slash + 1 == url.size() || !Host(host) || host.size() <= suffix.size() ||
        host.substr(host.size() - suffix.size()) != suffix) return {};
    for (unsigned char c : url) if (c <= 32 || c >= 127 || c == '#' || c == '\\') return {};
    return "https://" + std::string(url);
}
}  // namespace

WyLyricsPtr FetchWyLyrics(uint64_t id, bool (*active)()) {
    WyLyricsPtr lyrics(nullptr, heap_caps_free);
    try {
        bool retry = false;
        auto response = FetchOnce(Request::Lyrics, "https://music.163.com/api/song/lyric?id=" +
                                  std::to_string(id) + "&lv=-1&kv=-1&tv=-1", retry, active);
        if (!response || !active() || !Number(response.get(), "code", 200) ||
            cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(response.get(), "nolyric")) ||
            cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(response.get(), "uncollected"))) return lyrics;
        auto text = String(cJSON_GetObjectItemCaseSensitive(response.get(), "lrc"), "lyric");
        if (text.empty()) return lyrics;
        void* storage = heap_caps_malloc(sizeof(WyLyrics), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!storage) return lyrics;
        lyrics.reset(new (storage) WyLyrics);
        if (!lyrics->Parse(text)) lyrics.reset();
    } catch (const std::exception&) {
        lyrics.reset();
        ESP_LOGW("Wy", "Lyrics unavailable");
    }
    return lyrics;
}

namespace {
constexpr int kPageSize = 5;
constexpr int kMaxPages = 3;

std::string Fold(View text) {
    std::string out(text);
    for (char& c : out) if (c >= 'A' && c <= 'Z') c += 'a' - 'A';
    return out;
}

bool Cover(View text) {
    if (text.find("翻唱") != View::npos || text.find("翻自") != View::npos) return true;
    for (auto pos = text.find("cover"); pos != View::npos; pos = text.find("cover", pos + 5)) {
        if ((!pos || !Alnum(text[pos - 1])) && (pos + 5 == text.size() || !Alnum(text[pos + 5]))) return true;
    }
    return false;
}

// Compare credits only against the part of the query outside the song title.
View RequestedArtist(View query, View title) {
    auto pos = query.find(title);
    if (pos == View::npos) return {};
    View artist = pos == 0 ? query.substr(title.size()) : query.substr(0, pos);
    while (!artist.empty() && (artist.front() == ' ' || artist.front() == '-')) artist.remove_prefix(1);
    while (!artist.empty() && (artist.back() == ' ' || artist.back() == '-')) artist.remove_suffix(1);
    constexpr View possessive = "的";
    if (artist.size() >= possessive.size() && artist.substr(artist.size() - possessive.size()) == possessive)
        artist.remove_suffix(possessive.size());
    return artist;
}

using Rank = std::tuple<bool, bool, bool, bool, bool, bool>;
struct WySearch {
    std::string first_title;
    std::string fallback_title;
    WyTrack best;
    Rank rank{};
    uint64_t seen[kPageSize * kMaxPages];
    int seen_count = 0;
    bool more = false;
};

void ResolvePage(const std::string& query, const std::string& term, int page,
                 WySearch& search, bool (*active)()) {
    search.more = false;
    const int offset = page * kPageSize;
    auto hits = Fetch(Request::Search, "s=" + term + "&type=1&limit=" + std::to_string(kPageSize) +
                      "&offset=" + std::to_string(offset), active);
    if (!hits || !active() || !Number(hits.get(), "code", 200)) return;
    auto result = cJSON_GetObjectItemCaseSensitive(hits.get(), "result");
    auto songs = cJSON_GetObjectItemCaseSensitive(result, "songs");
    if (!cJSON_IsArray(songs)) return;

    search.more = cJSON_GetArraySize(songs) >= kPageSize;
    const bool want_cover = Cover(query);
    const bool want_backing = query.find("伴奏") != View::npos;
    struct Candidate { uint64_t id; std::string label; Rank rank; bool ideal; } candidates[kPageSize];
    int count = 0;
    std::string ids;
    for (int i = 0; i < kPageSize; ++i) {
        auto song = cJSON_GetArrayItem(songs, i);
        if (!song) break;
        auto id = cJSON_GetObjectItemCaseSensitive(song, "id");
        auto name = String(song, "name");
        if (name.empty() || name.size() > 480 || !cJSON_IsNumber(id) ||
            !(id->valuedouble >= 1 && id->valuedouble <= 9007199254740991.0) ||
            static_cast<uint64_t>(id->valuedouble) != id->valuedouble) continue;
        auto base = name.substr(0, name.find('('));
        base = base.substr(0, base.find("（"));
        base = base.substr(0, base.find("【"));
        while (!base.empty() && base.back() == ' ') base.remove_suffix(1);
        if (base.empty()) base = name;
        const bool backing = name.find("伴奏") != View::npos;
        if (backing && !want_backing) continue;
        auto title = Fold(base);
        if (search.first_title.empty()) search.first_title = title;
        bool direct = true;
        if (query.find(title) == View::npos && title != search.first_title) {
            auto dash = title.rfind('-');
            if (dash == View::npos) continue;
            title.erase(0, dash + 1);
            title.erase(0, title.find_first_not_of(' '));
            if (title.empty()) continue;
            direct = false;
        }
        const auto requested = RequestedArtist(query, title);
        auto artists = cJSON_GetObjectItemCaseSensitive(song, "artists");
        auto artist = String(cJSON_GetArrayItem(artists, 0), "name");
        bool credited = false;
        const cJSON* credit;
        cJSON_ArrayForEach(credit, artists) {
            auto singer = String(credit, "name");
            if (!singer.empty() && singer.size() <= 240 && Fold(singer) == requested) {
                credited = true;
                artist = singer;
                break;
            }
        }
        // A later exact title or artist/title pair can correct a misleading first hit.
        if (credited && search.fallback_title.empty()) search.fallback_title = Escape(title);
        const bool exact = title == query || credited;
        if (!exact && title != search.first_title) continue;
        const bool cover = Cover(Fold(name));
        const Rank rank{backing == want_backing, !want_cover || cover, credited, exact, !cover, direct && name == base};
        if (!search.best.url.empty() && rank <= search.rank) continue;
        const auto song_id = static_cast<uint64_t>(id->valuedouble);
        auto end = search.seen + search.seen_count;
        if (std::find(search.seen, end, song_id) != end) continue;
        search.seen[search.seen_count++] = song_id;
        auto& candidate = candidates[count++];
        candidate.id = song_id;
        candidate.label = name;
        if (!artist.empty() && artist.size() <= 240) candidate.label += " - " + std::string(artist);
        candidate.rank = rank;
        candidate.ideal = exact && direct && backing == want_backing && cover == want_cover &&
                          (name == base || cover || backing);
        if (!ids.empty()) ids += ',';
        ids += std::to_string(candidate.id);
    }
    hits.reset();
    if (!active() || !count) return;
    auto form = Form(ids);
    if (form.empty()) return;
    auto response = Fetch(Request::Address, form, active);
    if (!response || !active() || !Number(response.get(), "code", 200)) return;
    auto rows = cJSON_GetObjectItemCaseSensitive(response.get(), "data");
    if (!cJSON_IsArray(rows)) return;
    // Batch responses are unordered. Only accept complete tracks for requested IDs.
    int best = -1;
    std::string url;
    for (int i = 0; i < count; ++i) {
        if (best >= 0 && candidates[i].rank <= candidates[best].rank) continue;
        const cJSON* row;
        cJSON_ArrayForEach(row, rows) {
            if (!Number(row, "id", candidates[i].id) || !Number(row, "code", 200)) continue;
            auto trial = cJSON_GetObjectItemCaseSensitive(row, "freeTrialInfo");
            if (trial && !cJSON_IsNull(trial)) continue;
            auto link = CdnUrl(String(row, "url"));
            if (link.empty()) continue;
            best = i;
            url = std::move(link);
            break;
        }
    }
    ESP_LOGI("Wy", "address candidates=%d selected=%d page=%d", count, best + 1, page + 1);
    if (best < 0) return;
    auto& selected = candidates[best];
    search.rank = selected.rank;
    search.best = {selected.id, std::move(selected.label), std::move(url)};
    if (selected.ideal) search.more = false;
}
}  // namespace

WyTrack ResolveWyQuery(const std::string& query, bool (*active)()) {
    auto q = Escape(query);
    if (q.empty()) return {};
    WySearch search;
    const auto folded = Fold(query);
    for (int page = 0; page < kMaxPages && active(); ++page) {
        ResolvePage(folded, q, page, search, active);
        if (!search.more) {
            // If the credited version was unavailable, spend one remaining page on the title alone.
            if (search.best.url.empty() && !search.fallback_title.empty() && page + 1 < kMaxPages && active())
                ResolvePage(folded, search.fallback_title, 0, search, active);
            break;
        }
    }
    if (!active()) return {};
    return std::move(search.best);
}
