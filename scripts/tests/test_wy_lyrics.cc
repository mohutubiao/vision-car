#include "wy_lyrics.h"
#include <cassert>
#include <cstdio>
#include <string>

int main(int argc, char**) {
    WyLyrics lyrics;
    using View = std::string_view;
    assert(!lyrics.Parse(""));
    assert(!lyrics.Parse("[ar:name]\n[00:60]bad\n[999999:00]bad\n[00:01.1234]bad"));
    assert(!lyrics.Parse("[01:02]\r\n[00:01] "));
    assert(lyrics.Parse("\xef\xbb\xbf[00:04.123][00:01.2] 甲 \r\n[00:02:34]乙\n[00:03]\n[00:02.34]\n[offset:+100]"));
    assert(lyrics.Advance(-1, 1099) == -1);
    assert(lyrics.Advance(-1, 1100) == 0 && View(lyrics.Line(0)) == "甲");
    assert(lyrics.Advance(0, 2240) == 1 && View(lyrics.Line(1)) == "乙");
    assert(lyrics.Advance(1, 2900) == 2 && !*lyrics.Line(2));
    assert(lyrics.Advance(2, 4023) == 3 && View(lyrics.Line(3)) == "甲");
    assert(!*lyrics.Line(4));
    assert(lyrics.Parse("[offset:-50]\n[00:00]start\n[03:00]end"));
    assert(lyrics.Advance(-1, 49) == -1 && lyrics.Advance(-1, 50) == 0);
    int index = -1;
    for (uint64_t samples = 0; samples < 181 * 16000; samples += 418) {
        auto ms = samples * 1000 / 16000;
        index = lyrics.Advance(index, ms);
        assert(index == (ms < 50 ? -1 : ms < 180050 ? 0 : 1));
        assert(lyrics.Advance(index, ms) == index);
    }
    assert(lyrics.Parse("[00:05]纯音乐测试") && View(lyrics.Line(0)) == "纯音乐" && lyrics.Advance(-1, 0) == 0);
    assert(lyrics.Parse("[00:00]" + std::string(16377, 'x')));
    assert(!lyrics.Parse("[00:00]" + std::string(16378, 'x')));
    std::string many;
    for (int i = 0; i < 512; ++i) many += "[00:00]x\n";
    assert(lyrics.Parse(many) && lyrics.Advance(-1, 0) == 0);
    assert(!lyrics.Parse(many + "[00:01]y"));
    if (argc == 1) {
        std::printf("PASS, storage=%zu\n", sizeof(lyrics));
        return 0;
    }
    char buf[16385];
    size_t size = std::fread(buf, 1, sizeof(buf), stdin);
    if (!lyrics.Parse(View(buf, size))) return 1;
    index = -1;
    for (uint64_t samples = 418; samples <= 3600 * 16000; samples += 418) {
        auto ms = samples * 1000 / 16000;
        int next = lyrics.Advance(index, ms);
        if (next != index) std::printf("%llu %d\n", static_cast<unsigned long long>(ms), next);
        index = next;
    }
}
