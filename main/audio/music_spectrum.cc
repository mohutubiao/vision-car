#include "music_spectrum.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include "dsps_fft2r.h"
#include "esp_log.h"

MusicSpectrum::MusicSpectrum() {
    // Constructed before audio tasks/AFE start. Never resize or release the table:
    // ESP-SR also uses it, and init returns success even for an existing small table.
    const auto err = dsps_fft2r_initialized ? ESP_OK :
        dsps_fft2r_init_fc32(nullptr, CONFIG_DSP_MAX_FFT_SIZE);
    fft_ready_ = err == ESP_OK && dsps_fft_w_table_fc32 != nullptr &&
        dsps_fft_w_table_size >= static_cast<int>(kFftSize);
    if (!fft_ready_) {
        ESP_LOGE("MusicSpectrum", "FFT unavailable: err=%d table=%d need=%u",
                 err, dsps_fft_w_table_size, static_cast<unsigned>(kFftSize));
    }
    constexpr float pi = 3.14159265358979323846f;
    for (size_t i = 0; i < kFftSize; ++i) {
        window_[i] = 0.5f - 0.5f * std::cos(2.0f * pi * i / (kFftSize - 1));
    }
}

void MusicSpectrum::SetEnabled(bool enabled, int64_t now_ms) {
    enabled_.store(false);
    {
        std::lock_guard<std::mutex> lock(pcm_mutex_);
        ring_.fill(0);
        write_pos_ = sample_count_ = 0;
        sample_rate_ = 0;
        sequence_ = 0;
        last_pcm_ms_ = 0;
    }
    snapshot_.fill(0);
    targets_.fill(0);
    levels_.fill(0);
    fft_.fill(0);
    analyzed_sequence_ = 0;
    snapshot_time_ms_ = 0;
    start_ms_ = enabled ? now_ms : 0;
    last_update_ms_ = -1;
    enabled_.store(enabled);
}

void MusicSpectrum::Feed(const int16_t* pcm, size_t count, int sample_rate, int64_t now_ms) {
    if (!enabled_.load() || !pcm || count == 0 || sample_rate <= 0) return;
    std::unique_lock<std::mutex> lock(pcm_mutex_, std::try_to_lock);
    if (!lock.owns_lock() || !enabled_.load()) return;
    if (sample_rate_ != sample_rate ||
        (sample_count_ != 0 && now_ms - last_pcm_ms_ >= kStaleMs)) {
        write_pos_ = sample_count_ = 0;
    }
    sample_rate_ = sample_rate;
    // Keep contiguous samples at the actual output rate, never decimate/alias.
    if (count >= kFftSize) {
        std::memcpy(ring_.data(), pcm + count - kFftSize, sizeof(ring_));
        write_pos_ = 0;
        sample_count_ = kFftSize;
    } else {
        const size_t first = std::min(count, kFftSize - write_pos_);
        std::memcpy(ring_.data() + write_pos_, pcm, first * sizeof(int16_t));
        std::memcpy(ring_.data(), pcm + first, (count - first) * sizeof(int16_t));
        write_pos_ = (write_pos_ + count) % kFftSize;
        sample_count_ = std::min(kFftSize, sample_count_ + count);
    }
    last_pcm_ms_ = now_ms;
    ++sequence_;
}

void MusicSpectrum::Update(int64_t now_ms) {
    if (!enabled_.load()) return;
    const int64_t dt = last_update_ms_ < 0 ? 60 : now_ms - last_update_ms_;
    if (last_update_ms_ >= 0 && dt < 50) return;
    last_update_ms_ = now_ms;
    bool fresh = false;
    {
        std::unique_lock<std::mutex> lock(pcm_mutex_, std::try_to_lock);
        if (lock.owns_lock()) {
            snapshot_time_ms_ = last_pcm_ms_;
            if (now_ms - start_ms_ >= kStartDelayMs &&
                sample_count_ == kFftSize && sequence_ != analyzed_sequence_) {
                const size_t first = kFftSize - write_pos_;
                std::memcpy(snapshot_.data(), ring_.data() + write_pos_, first * sizeof(int16_t));
                std::memcpy(snapshot_.data() + first, ring_.data(), write_pos_ * sizeof(int16_t));
                analyzed_sequence_ = sequence_;
                fresh = true;
            }
        }
    }
    // Hard zero on stalled playback, including animation. A repeated old frame
    // must never keep bars moving after the output task has stopped producing PCM.
    if (now_ms - start_ms_ < kStartDelayMs ||
        now_ms - snapshot_time_ms_ >= kStaleMs || !fft_ready_) {
        targets_.fill(0);
        levels_.fill(0);
        return;
    }
    if (fresh) Analyze();
    const float step_ms = static_cast<float>(std::min<int64_t>(dt, 150));
    for (size_t i = 0; i < kBands; ++i) {
        const float tau = targets_[i] > levels_[i] ? 55.0f : 140.0f;
        levels_[i] += (targets_[i] - levels_[i]) * (1.0f - std::exp(-step_ms / tau));
        if (levels_[i] < 0.01f) levels_[i] = 0;
    }
}

void MusicSpectrum::Analyze() {
    float mean = 0;
    for (const auto sample : snapshot_) mean += sample;
    mean /= kFftSize;
    for (size_t i = 0; i < kFftSize; ++i) {
        fft_[2 * i] = (snapshot_[i] - mean) * window_[i] / 32768.0f;
        fft_[2 * i + 1] = 0;
    }
    if (dsps_fft2r_fc32(fft_.data(), kFftSize) != ESP_OK ||
        dsps_bit_rev_fc32_ansi(fft_.data(), kFftSize) != ESP_OK) {
        targets_.fill(0);
        return;
    }
    // Log-like contiguous FFT-bin ranges: 31.25 Hz through 8 kHz at 16 kHz.
    // Every positive-frequency bin belongs to exactly one band; DC is excluded.
    static constexpr int edges[kBands + 1] = {
        1, 2, 3, 4, 6, 8, 11, 15, 21, 29, 40, 55, 76, 105, 145, 195, 257
    };
    constexpr float amplitude_scale = 4.0f / (kFftSize - 1); // Hann coherent gain
    for (size_t band = 0; band < kBands; ++band) {
        float peak_power = 0;
        for (int bin = edges[band]; bin < edges[band + 1]; ++bin) {
            const float re = fft_[2 * bin], im = fft_[2 * bin + 1];
            peak_power = std::max(peak_power, re * re + im * im);
        }
        const float amplitude = std::sqrt(peak_power) * amplitude_scale;
        const float db = 20.0f * std::log10(std::max(amplitude, 1e-7f));
        targets_[band] = std::max(0.0f, std::min(1.0f, (db + 60.0f) / 60.0f));
    }
}
