#pragma once

#include <cstddef>
#include <cstdint>

// RGB565 big-endian detector/planner. The caller owns the per-worker scratch storage.
namespace green_follow {
struct Target {
    bool found = false;
    int area = 0;
    int cx = 0, cy = 0;
    int x = 0, y = 0, width = 0, height = 0;
};
struct Plan {
    bool acquired = false;
    bool near = false;
    int steer = 0, throttle = 0;
};

class DetectorWorkspace {
public:
    static constexpr int kWidth = 80;
    static constexpr int kHeight = 60;
    static constexpr int kPixels = kWidth * kHeight;

    static bool IsGreen(uint16_t pixel) {
        const int r = ((pixel >> 11) & 31) * 255 / 31;
        const int g = ((pixel >> 5) & 63) * 255 / 63;
        const int b = (pixel & 31) * 255 / 31;
        return g >= 100 && g - r >= 45 && g - b >= 35 && g * 100 >= r * 145 && g * 100 >= b * 135;
    }

    Target Detect(const uint8_t* data, size_t len, size_t width, size_t height) {
        Target best;
        if (!data || width < kWidth || height < kHeight || width > 4096 || height > 4096 ||
            len < width * height * 2)
            return best;
        for (int y = 0; y < kHeight; ++y) {
            const size_t sy = (static_cast<size_t>(2 * y + 1) * height) / (2 * kHeight);
            for (int x = 0; x < kWidth; ++x) {
                const size_t sx = (static_cast<size_t>(2 * x + 1) * width) / (2 * kWidth);
                const size_t offset = (sy * width + sx) * 2;
                mask_[y * kWidth + x] = IsGreen((uint16_t(data[offset]) << 8) | data[offset + 1]);
            }
        }
        for (int seed = 0; seed < kPixels; ++seed) {
            if (!mask_[seed])
                continue;
            int head = 0, tail = 0;
            queue_[tail++] = static_cast<uint16_t>(seed);
            mask_[seed] = 0;
            int xmin = kWidth, xmax = 0, ymin = kHeight, ymax = 0;
            int sumx = 0, sumy = 0;
            while (head < tail) {
                const int index = queue_[head++];
                const int x = index % kWidth, y = index / kWidth;
                sumx += x;
                sumy += y;
                if (x < xmin)
                    xmin = x;
                if (x > xmax)
                    xmax = x;
                if (y < ymin)
                    ymin = y;
                if (y > ymax)
                    ymax = y;
                if (x > 0)
                    Enqueue(index - 1, tail);
                if (x + 1 < kWidth)
                    Enqueue(index + 1, tail);
                if (y > 0)
                    Enqueue(index - kWidth, tail);
                if (y + 1 < kHeight)
                    Enqueue(index + kWidth, tail);
            }
            const int w = xmax - xmin + 1, h = ymax - ymin + 1;
            if (tail < 24 || w < 4 || h < 4 || w > h * 4 || h > w * 4 || tail * 100 < w * h * 45 ||
                tail <= best.area)
                continue;
            best = {true, tail, sumx / tail, sumy / tail, xmin, ymin, w, h};
        }
        return best;
    }

private:
    void Enqueue(int index, int& tail) {
        if (!mask_[index])
            return;
        mask_[index] = 0;
        queue_[tail++] = static_cast<uint16_t>(index);
    }
    uint8_t mask_[kPixels];
    uint16_t queue_[kPixels];
};

class Tracker {
public:
    void Reset() {
        hits_ = 0;
        previous_ = {};
    }

    Plan Update(const Target& target, bool fresh_and_safe) {
        Plan plan;
        if (!fresh_and_safe || !target.found) {
            Reset();
            return plan;
        }
        const int dx = target.cx - previous_.cx, dy = target.cy - previous_.cy;
        if (hits_ && (dx > 18 || dx < -18 || dy > 18 || dy < -18 ||
                      target.area > previous_.area * 3 || previous_.area > target.area * 3))
            hits_ = 0;
        previous_ = target;
        if (hits_ < 3)
            ++hits_;
        if (hits_ < 3)
            return plan;
        plan.acquired = true;
        plan.near = target.area >= 850 || target.width >= 58 || target.height >= 45;
        if (plan.near)
            return plan;
        const int error = target.cx - DetectorWorkspace::kWidth / 2;
        if (error <= -26 || error >= 26) {
            plan.steer = error < 0 ? -38 : 38;
            return plan;
        }
        plan.throttle = target.area >= 450 ? 20 : 28;
        if (error < -7 || error > 7) {
            plan.steer = error;
            if (plan.steer < -28)
                plan.steer = -28;
            if (plan.steer > 28)
                plan.steer = 28;
        }
        return plan;
    }

private:
    int hits_ = 0;
    Target previous_;
};
}  // namespace green_follow
