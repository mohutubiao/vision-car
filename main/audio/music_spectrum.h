#ifndef MUSIC_SPECTRUM_H
#define MUSIC_SPECTRUM_H

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>

// One nonblocking PCM producer; SetEnabled/Update belong to the display owner.
// No display mutex, allocation or FFT in Feed(). All large workspaces live here.
class MusicSpectrum {
public:
    static constexpr size_t kFftSize = 512;
    static constexpr size_t kBands = 16;
    static constexpr int64_t kStartDelayMs = 600;
    // With the 60 ms display tick, hard zero occurs 280..340 ms after PCM stops.
    static constexpr int64_t kStaleMs = 280;

    MusicSpectrum();
    void SetEnabled(bool enabled, int64_t now_ms);
    void Feed(const int16_t* pcm, size_t count, int sample_rate, int64_t now_ms);
    void Update(int64_t now_ms);
    const std::array<float, kBands>& levels() const { return levels_; }
    bool ready() const { return fft_ready_; }

private:
    std::atomic<bool> enabled_{false};
    std::mutex pcm_mutex_;
    std::array<int16_t, kFftSize> ring_{};
    std::array<int16_t, kFftSize> snapshot_{};
    size_t write_pos_ = 0;
    size_t sample_count_ = 0;
    int sample_rate_ = 0;
    uint32_t sequence_ = 0;
    int64_t last_pcm_ms_ = 0;
    int64_t start_ms_ = 0;
    int64_t last_update_ms_ = -1;
    uint32_t analyzed_sequence_ = 0;
    int64_t snapshot_time_ms_ = 0;
    alignas(16) std::array<float, kFftSize * 2> fft_{};
    std::array<float, kFftSize> window_{};
    std::array<float, kBands> targets_{};
    std::array<float, kBands> levels_{};
    bool fft_ready_ = false;
    void Analyze();
};

#endif
