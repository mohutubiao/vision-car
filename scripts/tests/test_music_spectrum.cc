// Compile with -std=c++17 -pthread -I main/audio -I scripts/tests/music_spectrum_host
// and main/audio/music_spectrum.cc. Uses an independent DFT, not a copied FFT.
#include "music_spectrum.h"
#include "dsps_fft2r.h"
#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <iostream>

using Pcm = std::array<int16_t, MusicSpectrum::kFftSize>;

Pcm Tone(int bin) {
    Pcm pcm{};
    constexpr double pi = 3.14159265358979323846;
    for (size_t i = 0; i < pcm.size(); ++i) {
        pcm[i] = static_cast<int16_t>(16000 * std::sin(2 * pi * bin * i / pcm.size()));
    }
    return pcm;
}

void ExpectZero(const MusicSpectrum& spectrum) {
    for (float level : spectrum.levels()) assert(level == 0);
}

void Feed(MusicSpectrum& spectrum, const Pcm& pcm, int64_t now) {
    spectrum.Feed(pcm.data(), pcm.size(), 16000, now);
    spectrum.Update(now);
}

int main() {
    MusicSpectrum spectrum;
    assert(spectrum.ready());
    assert(host_init_calls == 1);
    const Pcm tone = Tone(32); // 1 kHz at 16 kHz, band 9 (bins 29..39)
    Feed(spectrum, tone, 1000); // Explicit music enable is required.
    ExpectZero(spectrum);
    assert(host_fft_calls == 0);

    spectrum.SetEnabled(true, 2000);
    for (int t = 2000; t < 2600; t += 60) {
        Feed(spectrum, tone, t);
        ExpectZero(spectrum);
    }
    assert(host_fft_calls == 0);
    Feed(spectrum, tone, 2600);
    assert(spectrum.levels()[9] > 0.4f);
    const int calls_after_frame = host_fft_calls;
    spectrum.Update(2660);
    assert(host_fft_calls == calls_after_frame); // Never analyze the same PCM twice.
    spectrum.Update(2600 + MusicSpectrum::kStaleMs);
    ExpectZero(spectrum); // Stale deadline, before the next 60 ms refresh.

    // DC removal occurs before the Hann window, so constant PCM has no spectrum.
    spectrum.SetEnabled(true, 3000);
    Pcm dc{};
    dc.fill(15000);
    Feed(spectrum, dc, 3600);
    ExpectZero(spectrum);
    Pcm silence{};
    Feed(spectrum, silence, 3660);
    ExpectZero(spectrum);

    // Frequency localization, including upper frequencies/Nyquist-side band.
    const int bins[] = {8, 32, 128, 224};
    const int bands[] = {5, 9, 13, 15};
    int64_t epoch = 4000;
    for (int i = 0; i < 4; ++i) {
        spectrum.SetEnabled(true, epoch);
        Feed(spectrum, Tone(bins[i]), epoch + 600);
        const auto& levels = spectrum.levels();
        assert(std::distance(levels.begin(), std::max_element(levels.begin(), levels.end())) == bands[i]);
        assert(levels[bands[i]] > 0.4f);
        assert(levels[(bands[i] + 8) % 16] < 0.05f);
        // New digital silence drives release smoothing down even while frames arrive.
        for (int frame = 1; frame <= 24; ++frame) Feed(spectrum, silence, epoch + 600 + frame * 60);
        ExpectZero(spectrum);
        epoch += 3000;
    }

    // Incomplete buffers do not transform; consecutive short chunks form one frame.
    spectrum.SetEnabled(true, epoch);
    for (int chunk = 0; chunk < 4; ++chunk) {
        spectrum.Feed(tone.data() + chunk * 128, 128, 16000, epoch + 600 + chunk * 60);
        spectrum.Update(epoch + 600 + chunk * 60);
        if (chunk < 3) ExpectZero(spectrum);
    }
    assert(spectrum.levels()[9] > 0.4f);

    // Repeated stops clear samples/targets/animation and each start waits 600 ms.
    for (int cycle = 0; cycle < 10; ++cycle) {
        epoch += 3000;
        spectrum.SetEnabled(false, epoch);
        Feed(spectrum, tone, epoch + 60);
        ExpectZero(spectrum);
        spectrum.SetEnabled(true, epoch + 120);
        spectrum.Update(epoch + 720); // No stale frame survives a restart.
        ExpectZero(spectrum);
        Feed(spectrum, tone, epoch + 780);
        assert(spectrum.levels()[9] > 0.4f);
        spectrum.Feed(nullptr, 512, 16000, epoch + 840);
        spectrum.Feed(tone.data(), 0, 16000, epoch + 840);
        spectrum.Feed(tone.data(), tone.size(), 0, epoch + 840);
        spectrum.Update(epoch + 1080);
        ExpectZero(spectrum); // Invalid feeds cannot refresh the stale deadline.
    }
    assert(host_init_calls == 1); // No global FFT table reinit on toggles.
    std::cout << "MusicSpectrum host behavior tests passed\n";
}
