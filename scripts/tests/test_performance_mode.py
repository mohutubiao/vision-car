"""Execute the application performance-mode transitions with host audio stubs."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]


class PerformanceModeTests(unittest.TestCase):
    def test_sources_coalesce_and_last_exit_restores_wake(self):
        compiler = os.environ.get("PERFORMANCE_MODE_CXX") or shutil.which("g++")
        if not compiler:
            self.skipTest("No host C++ compiler; set PERFORMANCE_MODE_CXX")
        source = (ROOT / "main/application.cc").read_text(encoding="utf-8")
        methods = source.split("void Application::NotifyControlMode(bool on) {", 1)[1]
        methods = "void Application::NotifyControlMode(bool on) {" + methods.split(
            "// web_server.cc", 1)[0]
        harness = r'''
#include <atomic>
#include <cassert>
#define MAIN_EVENT_PERFORMANCE_CHANGED 1
#define ESP_LOGW(...) ((void)0)
#define kDeviceStateIdle 3
#define kAbortReasonNone 0
void xEventGroupSetBits(int& bits, int mask) { bits |= mask; }
struct Audio {
    bool wake = true;
    void EnableVoiceProcessing(bool) {}
    void SetExclusiveWakeWordDetection(bool on) { wake = on; }
    void EnableWakeWordDetection(bool on) { wake = on; }
};
struct Display { void SetAnimatedEmotionMode(bool) {} };
struct Board {
    static Board& GetInstance() { static Board b; return b; }
    Display* GetDisplay() { static Display d; return &d; }
};
struct Protocol {
    bool IsAudioChannelOpened() { return true; }
    void CloseAudioChannel() {}
};
struct Application {
    std::atomic<bool> perf_control_{false}, perf_stream_{false}, perf_active_{false};
    std::atomic<bool> green_follow_desired_{false}, green_follow_active_{false};
    std::atomic<bool> exploration_music_active_{false};
    bool idle_sound_active_ = false;
    int event_group_ = 0, state = kDeviceStateIdle;
    Audio audio_service_;
    Protocol* protocol_ = nullptr;
    int GetDeviceState() { return state; }
    void SetDeviceState(int value) { state = value; }
    void SetGreenFollowActive(bool) {}
    void AbortSpeaking(int) {}
    void NotifyControlMode(bool);
    void NotifyVideoStream(bool);
    void UpdatePerformanceMode();
    void Drain() { if (event_group_) { event_group_ = 0; UpdatePerformanceMode(); } }
};
@METHODS@
int main() {
    Application app;
    app.NotifyControlMode(true);
    app.NotifyControlMode(false);
    app.Drain();
    assert(!app.perf_active_ && app.audio_service_.wake);
    app.NotifyControlMode(true);
    app.Drain();
    assert(app.perf_active_ && !app.audio_service_.wake);
    app.NotifyVideoStream(true);
    app.NotifyControlMode(false);
    app.Drain();
    assert(app.perf_active_ && !app.audio_service_.wake);
    app.NotifyVideoStream(false);
    app.Drain();
    assert(!app.perf_active_ && app.audio_service_.wake);
    app.state = 5;
    app.NotifyVideoStream(true);
    app.Drain();
    assert(app.state == kDeviceStateIdle && !app.audio_service_.wake);
    app.NotifyVideoStream(false);
    app.NotifyControlMode(true);
    app.Drain();
    assert(app.perf_active_ && !app.audio_service_.wake);
    app.NotifyControlMode(false);
    app.Drain();
    assert(!app.perf_active_ && app.audio_service_.wake);
}
'''.replace("@METHODS@", methods)
        with tempfile.TemporaryDirectory(prefix="performance-mode-") as directory:
            cpp = Path(directory) / "test.cc"
            binary = Path(directory) / "test.exe"
            cpp.write_text(harness, encoding="utf-8")
            subprocess.run([compiler, "-std=c++17", str(cpp), "-o", str(binary)], check=True)
            subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    unittest.main()
