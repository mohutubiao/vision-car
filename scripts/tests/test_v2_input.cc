#include "../../main/boards/s3-robot-v2/conversation_key_filter.h"

struct Trace {
    ConversationKeyFilter key{700, 900, 3000};
    uint32_t ms = 0xfffffe00;  // Exercise timer wraparound during the gesture.
    unsigned down = 0, singles = 0, doubles = 0;
    constexpr void Feed(int mv, unsigned samples) {
        while (samples--) {
            auto e = key.Sample(mv, ms);
            ms += 20;
            down += e == ConversationKeyFilter::Event::FirstDown;
            singles += e == ConversationKeyFilter::Event::Single;
            doubles += e == ConversationKeyFilter::Event::Double;
        }
    }
};

constexpr bool Click(int mv, bool twice) {
    Trace t;
    t.Feed(3001, 4);
    t.Feed(mv, 4);
    t.Feed(3001, 4);
    if (t.singles != 1 || t.doubles || t.down != 1) return false;
    if (twice) t.Feed(mv, 4);
    t.Feed(3001, 40);
    return t.down == (twice ? 2u : 1u) && t.singles == 1 && t.doubles == twice;
}
static_assert(Click(0, false) && Click(900, false));
static_assert(Click(700, true) && Click(3000, true));

constexpr bool Noise() {
    Trace t;
    t.Feed(0, 20);  // Held at startup cannot arm.
    t.Feed(3001, 4);
    for (int i = 0; i < 12; ++i) {
        t.Feed(700, 3); t.Feed(900, 3);  // Cross-band chatter.
        t.Feed(1500, 3); t.Feed(1900, 3); // Same-band drift.
        t.Feed(700, 3); t.Feed(-1, 1);   // ADC failure.
        t.Feed(0, 3); t.Feed(701, 1);
        t.Feed(900, 3); t.Feed(899, 1);
    }
    t.Feed(3001, 30);
    return !t.down && !t.singles && !t.doubles;
}
static_assert(Noise());

constexpr bool Hold() {
    Trace t;
    t.Feed(3300, 4); t.Feed(400, 30); t.Feed(1800, 30);
    t.Feed(3300, 3); t.Feed(0, 4); // Incomplete release.
    t.Feed(3300, 30);
    return t.down == 1 && !t.singles && !t.doubles;
}
static_assert(Hold());
