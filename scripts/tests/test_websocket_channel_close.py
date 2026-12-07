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
        self.assertIn("Schedule([channel_token, on_audio_channel_closed]()", self.registration)
        self.assertIn("if (!channel_token.expired())", self.registration)
        data = between(self.ws, "websocket_->OnData(", "        if (binary) {")
        self.assertIn("if (channel_token.expired())", data)

    def test_close_interleavings_with_production_callbacks(self):
        compiler = (os.environ.get("WEBSOCKET_CLOSE_CXX") or shutil.which("g++")
                    or shutil.which("clang++"))
        if not compiler:
            self.skipTest("No host C++ compiler; set WEBSOCKET_CLOSE_CXX to g++/clang++")
        # Compile actual callback/attempt/teardown snippets, not a rewritten token model.
        harness = r'''
#include <cassert>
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
    assert(app.closed == 1);
    replacement->websocket_->close();
    app.Drain();
    assert(app.closed == 2);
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
    assert(app.closed == 3 && fallback == 1);  // No duplicate token/base notification.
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
