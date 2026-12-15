"""Check close-token wiring and run production callback snippets on a host compiler."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[2]


def between(source, start, end):
    return source.split(start, 1)[1].split(end, 1)[0]


class WebsocketChannelCloseTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.ws = (ROOT / "main/protocols/websocket_protocol.cc").read_text(encoding="utf-8")
        cls.app = (ROOT / "main/application.cc").read_text(encoding="utf-8")
        cls.attempt = "    audio_channel_token_ =" + between(
            cls.ws, "    audio_channel_token_ =", "    auto network =")
        cls.disconnect = "websocket_->OnDisconnected(" + between(
            cls.ws, "websocket_->OnDisconnected(", "\n\n    ESP_LOGI(TAG, \"Connecting")
        cls.registration = "websocket_protocol->OnAudioChannelClosedWithToken(" + between(
            cls.app, "websocket_protocol->OnAudioChannelClosedWithToken(", "\n    } else {")
        cls.teardown = between(
            cls.ws, "WebsocketProtocol::~WebsocketProtocol() {", "\n}")

    def test_invalidate_before_socket_replacement_and_event_group_teardown(self):
        opening = self.ws.split("bool WebsocketProtocol::OpenAudioChannel() {", 1)[1]
        self.assertLess(opening.index(self.attempt), opening.index("websocket_ = network->"))
        self.assertLess(self.teardown.index("audio_channel_token_.reset()"),
                        self.teardown.index("websocket_.reset()"))
        self.assertLess(self.teardown.index("websocket_.reset()"),
                        self.teardown.index("vEventGroupDelete"))
        self.assertEqual(self.ws.count("audio_channel_token_ ="), 1)

    def test_no_protocol_pointer_or_strong_token_in_pending_close(self):
        self.assertNotIn("this", self.disconnect)
        self.assertNotIn(".lock()", self.disconnect + self.registration)
        self.assertIn("else if (on_closed != nullptr)", self.disconnect)
        self.assertNotIn("websocket_protocol", self.registration.split("(", 1)[1])
        self.assertIn("const auto session = audio_session_generation_.load();", self.registration)
        self.assertIn("Schedule([this, session, channel_token, on_audio_channel_closed]()",
                      self.registration)
        self.assertIn("if (!channel_token.expired() && session == audio_session_generation_.load())",
                      self.registration)
        data = between(self.ws, "websocket_->OnData(", "        if (binary) {")
        self.assertIn("if (channel_token.expired())", data)

    def test_exploration_wake_cancels_pending_entry_and_old_close(self):
        compiler = (os.environ.get("WEBSOCKET_CLOSE_CXX") or shutil.which("g++")
                    or shutil.which("clang++"))
        if not compiler:
            self.skipTest("No host C++ compiler; set WEBSOCKET_CLOSE_CXX to g++/clang++")
        # Execute the production accepted-wake prefix and FIFO source/close callbacks.
        # Peripheral/audio effects are stubs; cancellation and ordering are real code.
        wake = between(self.app, "void Application::HandleWakeWordDetectedEvent() {",
                       "    if (!protocol_) {")
        update = "void Application::SetExplorationMusic(" + between(
            self.app, "void Application::SetExplorationMusic(",
            "void Application::ApplyExplorationMusic(")
        close = "void Application::ScheduleExplorationAudioClose(" + between(
            self.app, "void Application::ScheduleExplorationAudioClose(",
            "void Application::SetExplorationMusic(")
        resume = "    if (voice_session_suspended_.load()) {" + between(
            self.app.split("void Application::ContinueWakeWordInvoke(", 1)[1],
            "    if (voice_session_suspended_.load()) {",
            "    // Switch to performance mode")
        harness = r'''
#include <atomic>
#include <cassert>
#include <cstdint>
#include <deque>
#include <functional>
#include <string>
#include <string_view>
#include <utility>
#define CONFIG_BOARD_TYPE_S3_ROBOT_V2 1
struct Protocol {
    bool opened = true;
    int closes = 0;
    bool IsAudioChannelOpened() const { return opened; }
    void CloseAudioChannel() { opened = false; ++closes; }
};
struct Audio {
    std::string GetLastWakeWord() const { return "wake"; }
};
void OnRobotExplorationWakeWord();
struct Application {
    bool idle_sound_active_ = false;
    std::atomic<bool> perf_active_{false}, exploration_music_active_{false};
    std::atomic<bool> voice_session_suspended_{true};
    std::atomic<uint32_t> exploration_wake_generation_{0}, audio_session_generation_{1};
    Audio audio_service_;
    Protocol owned_protocol;
    Protocol* protocol_ = &owned_protocol;
    std::deque<std::function<void()>> tasks;
    bool worker = true;
    bool enqueue_during_fence = false;
    int entries = 0, stops = 0;
    void Schedule(std::function<void()>&& f) { tasks.push_back(std::move(f)); }
    void Drain() {
        while (!tasks.empty()) {
            auto f = std::move(tasks.front()); tasks.pop_front(); f();
        }
    }
    void SetExplorationMusic(std::string_view);
    void ScheduleExplorationAudioClose(uint32_t);
    void ApplyExplorationMusic(std::string_view sound) {
        exploration_music_active_ = !sound.empty();
        ++audio_session_generation_;
        if (sound.empty()) ++stops; else ++entries;
        ScheduleExplorationAudioClose(audio_session_generation_.load());
    }
    void AcceptedWake() {
@WAKE@
        (void)wake_word;
    }
    void ResumeVoice() {
@RESUME@
        protocol_->opened = true; // Successful new channel open.
    }
};
Application* current = nullptr;
void OnRobotExplorationWakeWord() {
    // Simulate a StartMusic finishing while Stop waits for the worker lock.
    if (current->enqueue_during_fence) current->SetExplorationMusic("late-start");
    current->worker = false;
}
@UPDATE@
@CLOSE@
int main() {
    for (bool active : {false, true}) {
        for (bool concurrent_start : {false, true}) {
            Application app;
            current = &app;
            app.exploration_music_active_ = active;
            app.enqueue_during_fence = concurrent_start;
            app.SetExplorationMusic("pending-start");
            app.SetExplorationMusic({});
            app.ScheduleExplorationAudioClose(app.audio_session_generation_.load());
            app.AcceptedWake();
            assert(!app.worker);
            assert(!app.exploration_music_active_);
            assert(app.stops == (active ? 1 : 0));
            app.ResumeVoice();
            int closes = app.protocol_->closes;
            app.Drain();
            assert(app.entries == 0);
            assert(!app.exploration_music_active_);
            assert(app.protocol_->opened);
            assert(app.protocol_->closes == closes);
        }
    }
    Application perf;
    current = &perf;
    perf.perf_active_ = true;
    perf.exploration_music_active_ = true;
    perf.AcceptedWake();
    assert(perf.worker && perf.exploration_music_active_);
    assert(perf.exploration_wake_generation_ == 0 && perf.stops == 0);
    Application normal;
    current = &normal;
    normal.SetExplorationMusic("start");
    normal.Drain();
    assert(normal.entries == 1); // Valid source updates still run without a wake.
}
'''
        for marker, snippet in (("@WAKE@", wake), ("@UPDATE@", update),
                                ("@CLOSE@", close), ("@RESUME@", resume)):
            harness = harness.replace(marker, snippet)
        with tempfile.TemporaryDirectory(prefix="exploration-wake-host-") as temp:
            source = Path(temp) / "wake.cc"
            binary = Path(temp) / ("wake.exe" if os.name == "nt" else "wake")
            source.write_text(harness, encoding="utf-8")
            subprocess.run([compiler, "-std=c++17", "-Wall", "-Wextra", "-Werror",
                            str(source), "-o", str(binary)], cwd=temp, check=True)
            subprocess.run([str(binary)], cwd=temp, check=True)

    def test_close_interleavings_with_production_callbacks(self):
        compiler = (os.environ.get("WEBSOCKET_CLOSE_CXX") or shutil.which("g++")
                    or shutil.which("clang++"))
        if not compiler:
            self.skipTest("No host C++ compiler; set WEBSOCKET_CLOSE_CXX to g++/clang++")
        # Compile actual callback/attempt/teardown snippets, not a rewritten token model.
        harness = r'''
#include <atomic>
#include <cassert>
#include <cstdint>
#include <functional>
#include <memory>
#include <utility>
#include <vector>
#define ESP_LOGI(...) ((void)0)
void vEventGroupDelete(int) {}
struct Socket {
    std::function<void()> close;
    void OnDisconnected(std::function<void()> callback) { close = std::move(callback); }
};
struct WebsocketProtocol {
    std::shared_ptr<void> audio_channel_token_;
    std::unique_ptr<Socket> websocket_;
    std::function<void()> on_audio_channel_closed_;
    std::function<void(std::weak_ptr<void>)> on_audio_channel_closed_with_token_;
    int event_group_handle_ = 0;
    void OnAudioChannelClosedWithToken(std::function<void(std::weak_ptr<void>)> callback) {
        on_audio_channel_closed_with_token_ = std::move(callback);
    }
    void Open() {
@ATTEMPT@
        websocket_ = std::make_unique<Socket>();
        @DISCONNECT@
    }
    ~WebsocketProtocol() {
@TEARDOWN@
    }
};
struct Application {
    std::atomic<uint32_t> audio_session_generation_{0};
    std::vector<std::function<void()>> queue;
    int closed = 0;
    void Schedule(std::function<void()>&& callback) { queue.push_back(std::move(callback)); }
    void Register(WebsocketProtocol* websocket_protocol) {
        auto on_audio_channel_closed = [this]() { ++closed; };
        @REGISTRATION@
    }
    void Drain() {
        auto pending = std::move(queue);
        queue.clear();
        for (auto& callback : pending) callback();
    }
};
int main() {
    Application app;
    auto protocol = std::make_unique<WebsocketProtocol>();
    app.Register(protocol.get());
    protocol->Open();
    auto old_close = protocol->websocket_->close;
    old_close();                         // Old close queued before replacement.
    protocol->Open();
    app.Drain();
    assert(app.closed == 0);
    old_close();                         // Old callback arriving after replacement.
    app.Drain();
    assert(app.closed == 0);
    protocol->websocket_->close();       // Genuine current close, even before hello.
    app.Drain();
    assert(app.closed == 1);
    protocol->websocket_->close();       // Valid token, but queued in the previous app session.
    ++app.audio_session_generation_;
    app.Drain();
    assert(app.closed == 1);
    protocol->websocket_->close();       // Same transport callback captures the new session.
    app.Drain();
    assert(app.closed == 2);
    protocol->Open();
    protocol->websocket_->close();       // Current close queued, then destruction.
    auto destroyed_close = protocol->websocket_->close;
    protocol.reset();
    auto replacement = std::make_unique<WebsocketProtocol>();
    app.Register(replacement.get());
    replacement->Open();
    app.Drain();
    destroyed_close();                  // Must not dereference destroyed protocol.
    app.Drain();
    assert(app.closed == 2);
    replacement->websocket_->close();
    app.Drain();
    assert(app.closed == 3);
    int fallback = 0;
    WebsocketProtocol legacy;
    legacy.on_audio_channel_closed_ = [&]() { ++fallback; };
    legacy.Open();
    legacy.websocket_->close();
    assert(fallback == 1);
    replacement->on_audio_channel_closed_ = [&]() { ++fallback; };
    replacement->Open();
    replacement->websocket_->close();
    app.Drain();
    assert(app.closed == 4 && fallback == 1);  // No duplicate token/base notification.
}
'''
        for marker, snippet in (("@ATTEMPT@", self.attempt),
                                ("@DISCONNECT@", self.disconnect),
                                ("@TEARDOWN@", self.teardown),
                                ("@REGISTRATION@", self.registration)):
            harness = harness.replace(marker, snippet)
        with tempfile.TemporaryDirectory(prefix="websocket-close-host-") as temp:
            source = Path(temp) / "close.cc"
            binary = Path(temp) / ("close.exe" if os.name == "nt" else "close")
            source.write_text(harness, encoding="utf-8")
            subprocess.run([compiler, "-std=c++17", "-Wall", "-Wextra", "-Werror",
                            str(source), "-o", str(binary)], cwd=temp, check=True)
            subprocess.run([str(binary)], cwd=temp, check=True)


if __name__ == "__main__":
    unittest.main(verbosity=2)
