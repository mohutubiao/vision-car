#pragma once

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <string_view>

class WyLyrics {
    using View = std::string_view;
    struct Cue { uint32_t ms; uint16_t text; };
    Cue cues_[512];
    char text_[16385];
    int count_ = 0;
    int offset_ = 0;

    static int Digits(View s, size_t limit) {
        if (s.empty() || s.size() > limit) return -1;
        int value = 0;
        for (char c : s) {
            if (c < '0' || c > '9') return -1;
            value = value * 10 + c - '0';
        }
        return value;
    }

    static int Timestamp(View tag) {
        auto colon = tag.find(':');
        if (colon == View::npos) return -1;
        int minutes = Digits(tag.substr(0, colon), 4);
        tag.remove_prefix(colon + 1);
        if (minutes < 0 || tag.size() < 2) return -1;
        int seconds = Digits(tag.substr(0, 2), 2);
        if (seconds < 0 || seconds >= 60) return -1;
        int ms = (minutes * 60 + seconds) * 1000;
        if (tag.size() == 2) return ms;
        if (tag[2] != '.' && tag[2] != ':') return -1;
        int fraction = Digits(tag.substr(3), 3);
        if (fraction < 0) return -1;
        return ms + fraction * (tag.size() == 4 ? 100 : tag.size() == 5 ? 10 : 1);
    }

public:
    bool Parse(View input) {
        count_ = offset_ = 0;
        if (input.empty() || input.size() >= sizeof(text_) || input.find('\0') != View::npos) return false;
        if (input.substr(0, 3) == "\xef\xbb\xbf") input.remove_prefix(3);
        size_t used = 0;
        bool has_words = false;
        while (!input.empty()) {
            auto end = input.find_first_of("\r\n");
            auto line = input.substr(0, end);
            input.remove_prefix(end == View::npos ? input.size() : end + 1);
            auto trim_left = [&] { while (!line.empty() && (line.front() == ' ' || line.front() == '\t')) line.remove_prefix(1); };
            trim_left();
            int first = count_;
            while (!line.empty() && line.front() == '[') {
                auto close = line.find(']');
                if (close == View::npos) break;
                auto tag = line.substr(1, close - 1);
                if (tag.substr(0, 7) == "offset:") {
                    tag.remove_prefix(7);
                    bool negative = !tag.empty() && tag.front() == '-';
                    if (negative || (!tag.empty() && tag.front() == '+')) tag.remove_prefix(1);
                    int value = Digits(tag, 7);
                    if (value >= 0) offset_ = negative ? -value : value;
                } else {
                    int ms = Timestamp(tag);
                    if (ms < 0) break;
                    if (count_ == 512) { count_ = 0; return false; }
                    cues_[count_++] = {uint32_t(ms), uint16_t(used)};
                }
                line.remove_prefix(close + 1);
                trim_left();
            }
            if (count_ == first) continue;
            while (!line.empty() && (line.back() == ' ' || line.back() == '\t')) line.remove_suffix(1);
            has_words |= !line.empty();
            // Each stored line drops at least one timestamp, leaving room for its terminator.
            std::memcpy(text_ + used, line.data(), line.size());
            used += line.size();
            text_[used++] = 0;
        }
        if (!has_words) { count_ = 0; return false; }
        std::sort(cues_, cues_ + count_, [](Cue a, Cue b) {
            return a.ms != b.ms ? a.ms < b.ms : a.text < b.text;
        });
        int unique = 0;
        for (int i = 0; i < count_; ++i) {
            if (unique && cues_[unique - 1].ms == cues_[i].ms) {
                if (text_[cues_[i].text]) cues_[unique - 1] = cues_[i];
            } else cues_[unique++] = cues_[i];
        }
        count_ = unique;
        if (count_ == 1 && View(Line(0)).find("纯音乐") != View::npos) {
            std::strcpy(text_, "纯音乐");
            cues_[0] = {0, 0};
            offset_ = 0;
        }
        return true;
    }

    const char* Line(int index) const {
        return index >= 0 && index < count_ ? text_ + cues_[index].text : "";
    }

    // Playback is sequential. A positive LRC offset advances the lyrics.
    int Advance(int index, int64_t elapsed_ms) const {
        while (index + 1 < count_ && cues_[index + 1].ms <= elapsed_ms + offset_) ++index;
        return index;
    }
};
