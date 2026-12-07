#pragma once

// Independent direct DFT oracle for host tests. Production uses ESP-DSP's FFT.
#include <cmath>
#include <vector>

constexpr int ESP_OK = 0;
constexpr int CONFIG_DSP_MAX_FFT_SIZE = 4096;
inline unsigned char dsps_fft2r_initialized = 0;
inline int dsps_fft_w_table_size = 0;
inline float host_table[CONFIG_DSP_MAX_FFT_SIZE];
inline float* dsps_fft_w_table_fc32 = nullptr;
inline int host_fft_calls = 0;
inline int host_init_calls = 0;

inline int dsps_fft2r_init_fc32(float*, int size) {
    ++host_init_calls;
    dsps_fft2r_initialized = 1;
    dsps_fft_w_table_size = size;
    dsps_fft_w_table_fc32 = host_table;
    return ESP_OK;
}

inline int dsps_fft2r_fc32(float* data, int size) {
    ++host_fft_calls;
    const std::vector<float> input(data, data + 2 * size);
    constexpr double pi = 3.14159265358979323846;
    for (int k = 0; k < size; ++k) {
        double re = 0, im = 0;
        for (int n = 0; n < size; ++n) {
            const double angle = -2 * pi * k * n / size;
            re += input[2 * n] * std::cos(angle) - input[2 * n + 1] * std::sin(angle);
            im += input[2 * n] * std::sin(angle) + input[2 * n + 1] * std::cos(angle);
        }
        data[2 * k] = static_cast<float>(re);
        data[2 * k + 1] = static_cast<float>(im);
    }
    return ESP_OK;
}

// DFT oracle already produces natural order. ESP-DSP needs the real bit reversal.
inline int dsps_bit_rev_fc32_ansi(float*, int) { return ESP_OK; }
