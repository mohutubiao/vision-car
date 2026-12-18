#pragma once

#include <memory>
#include <string>
#include "wy_lyrics.h"

struct WyTrack {
    uint64_t id = 0;
    std::string title;
    std::string url;
};

using WyLyricsPtr = std::unique_ptr<WyLyrics, void (*)(void*)>;
WyTrack ResolveWyQuery(const std::string& query, bool (*active)());
WyLyricsPtr FetchWyLyrics(uint64_t id, bool (*active)());
bool PlayWyStream(const std::string& url, bool (*active)(), const WyLyrics* lyrics);
