#include "wake_word_models.h"

#include "settings.h"
#include "pinyin_table.h"   // 汉字 → 无调拼音（脚本生成，约 55KB flash）

#define TAG "WakeWordCfg"

namespace wakeword {

namespace {

constexpr const char* kNamespace = "wakeword";

/* 二分查表：码点 → "ni\0" 这样的无调拼音 */
const char* LookupPinyin(uint32_t cp) {
    int lo = 0;
    int hi = kPyCount - 1;
    while (lo <= hi) {
        const int mid = (lo + hi) / 2;
        const uint16_t v = kPyCodepoints[mid];
        if (v == cp) {
            return kPyBlob + kPyOffsets[mid];
        }
        if (v < cp) {
            lo = mid + 1;
        } else {
            hi = mid - 1;
        }
    }
    return nullptr;
}

/* 默认灵敏度：8（越小越敏感）。sdkconfig 的 CONFIG_CUSTOM_WAKE_WORD_THRESHOLD
   默认 20（0.20）偏高，实测隔一两米就要喊得很大声，这里改默认 8。
   网页滑条 1~99 可随时回调。 */
constexpr int kDefaultThreshold = 8;

bool g_has_multinet = false;

}  // namespace

void RegisterAvailable(bool has_multinet) {
    g_has_multinet = has_multinet;
}

bool HasMultinet() {
    return g_has_multinet;
}

std::string GetCustomText() {
    Settings s(kNamespace, false);
    return s.GetString("text", "");
}

void SetCustomText(const std::string& text) {
    Settings s(kNamespace, true);
    s.SetString("text", text);
}

std::string GetCustomDisplay() {
    Settings s(kNamespace, false);
    return s.GetString("display", "");
}

void SetCustomDisplay(const std::string& display) {
    Settings s(kNamespace, true);
    s.SetString("display", display);
}

int GetThreshold() {
    Settings s(kNamespace, false);
    int v = s.GetInt("threshold", kDefaultThreshold);
    if (v < 1) {
        v = 1;
    } else if (v > 99) {
        v = 99;
    }
    return v;
}

void SetThreshold(int value) {
    if (value < 1) {
        value = 1;
    } else if (value > 99) {
        value = 99;
    }
    Settings s(kNamespace, true);
    s.SetInt("threshold", value);
}

bool IsValidCommand(const std::string& text) {
    if (text.empty()) {
        return false;
    }
    for (unsigned char c : text) {
        const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                        (c >= '0' && c <= '9') || c == ' ' || c == '\'';
        if (!ok) {
            return false;   // 中文、全角标点等一律拒收
        }
    }
    return true;
}

std::string ToPinyin(const std::string& utf8) {
    std::string out;
    size_t i = 0;
    while (i < utf8.size()) {
        const unsigned char c = static_cast<unsigned char>(utf8[i]);
        uint32_t cp = 0;
        int len = 1;
        if (c < 0x80) {
            cp = c;
        } else if ((c & 0xE0) == 0xC0) {
            cp = c & 0x1F;
            len = 2;
        } else if ((c & 0xF0) == 0xE0) {
            cp = c & 0x0F;
            len = 3;
        } else if ((c & 0xF8) == 0xF0) {
            cp = c & 0x07;
            len = 4;
        } else {
            ++i;            // 非法起始字节，跳过
            continue;
        }
        if (i + len > utf8.size()) {
            break;
        }
        for (int k = 1; k < len; ++k) {
            cp = (cp << 6) | (static_cast<unsigned char>(utf8[i + k]) & 0x3F);
        }
        i += len;

        if (cp < 0x80) {
            // 空白当分隔符；其它 ASCII（字母/数字/标点）一律丢弃——
            // 唤醒词只认汉字，混字母反而会让拼音串变脏。
            if (cp == ' ' || cp == '\t' || cp == '\r' || cp == '\n') {
                if (!out.empty() && out.back() != ' ') {
                    out += ' ';
                }
            }
            continue;
        }
        const char* py = LookupPinyin(cp);
        if (py != nullptr) {
            out += py;
            out += ' ';
        }
    }
    while (!out.empty() && out.back() == ' ') {
        out.pop_back();
    }
    return out;
}

}  // namespace wakeword
