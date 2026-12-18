#pragma once

#include <stdint.h>

class ConversationKeyFilter {
public:
    enum class Event { None, FirstDown, Single, Double };
    constexpr ConversationKeyFilter(int low_max, int high_min, int high_max)
        : low_max_(low_max), high_min_(high_min), high_max_(high_max) {}

    constexpr Event Sample(int mv, uint32_t now_ms) {
        const Band band = mv > high_max_ ? Band::Released : mv >= high_min_ ? Band::High :
                          mv >= 0 && mv <= low_max_ ? Band::Low : Band::Unknown;
        const bool key = band == Band::High || band == Band::Low;
        if (band != candidate_ || (key && (mv < peak_ - 120 || mv > floor_ + 120))) {
            candidate_ = band;
            consecutive_ = 0;
            floor_ = peak_ = mv;
        }
        if (mv < floor_) floor_ = mv;
        if (mv > peak_) peak_ = mv;
        if (band != Band::Unknown && consecutive_ < 4 && ++consecutive_ == 4) {
            if (band == Band::Released) {
                armed_ = true;
                if (down_) {
                    down_ = false;
                    if (now_ms - pressed_at_ < 1000) {
                        if (second_) return Event::Double;
                        pending_ = true;
                        released_at_ = now_ms;
                        return Event::Single;
                    }
                }
            } else if (armed_) {
                armed_ = false;
                down_ = true;
                pressed_at_ = now_ms;
                second_ = pending_ && now_ms - released_at_ < 350;
                pending_ = false;
                return Event::FirstDown;
            }
        }
        return Event::None;
    }

private:
    enum class Band { Unknown, Released, Low, High };
    const int low_max_, high_min_, high_max_;
    Band candidate_ = Band::Unknown;
    int floor_ = 0, peak_ = 0;
    unsigned consecutive_ = 0;
    uint32_t pressed_at_ = 0, released_at_ = 0;
    bool armed_ = false, down_ = false, pending_ = false, second_ = false;
};
