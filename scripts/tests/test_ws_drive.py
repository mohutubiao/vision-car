"""Exercise the production WebSocket drive gate with C++17 constant evaluation."""
import os
from pathlib import Path
import shutil
import subprocess
import unittest


WEB = Path(__file__).resolve().parents[2] / 'main/web_server'
SOURCE = (WEB / 'web_server.cc').read_text(encoding='utf-8')
HEADER = (WEB / 'web_server.h').read_text(encoding='utf-8')


class DriveCompatibility(unittest.TestCase):
    def test_probe_does_not_renew_drive(self):
        probe = SOURCE.split('if (is_ping) {', 1)[1].split('return err;', 1)[0]
        self.assertIn('ctx->stamped_drive = true', probe)
        self.assertIn('httpd_ws_send_frame', probe)
        for call in ('TouchControlMode', 'AcceptWsDrive', 'InvokeSteer', 'InvokeMotorControl',
                     'HandleMotorExecuteByEnum', 'last_action_seq', 'last_action_stamp'):
            self.assertNotIn(call, probe)

    def test_drive_gate(self):
        compiler = os.getenv('WS_DRIVE_CXX') or shutil.which('g++') or shutil.which('clang++')
        if not compiler:
            self.skipTest('Set WS_DRIVE_CXX to a C++17 compiler')
        context = HEADER[HEADER.index('struct WsSessionContext {'):HEADER.index('bool AddWsClient(')]
        gate = SOURCE[SOURCE.index('static bool ReadDriveUint('):SOURCE.index('void WebServer::StopWsDrive(')]
        gate = gate.replace('static bool ReadDriveUint', 'static constexpr bool ReadDriveUint')
        gate = gate.replace('bool WebServer::AcceptWsDrive', 'constexpr bool WebServer::AcceptWsDrive')
        # No SDK or linker needed. Supply a clock, a live client, and constexpr C string primitives.
        harness = r'''
using uint32_t = __UINT32_TYPE__;
constexpr uint32_t UINT32_MAX = ~uint32_t(0);
constexpr const char* strstr(const char* s, const char* key) {
    for (; *s; ++s) {
        unsigned i = 0;
        while (key[i] && s[i] == key[i]) ++i;
        if (!key[i]) return s;
    }
    return nullptr;
}
constexpr unsigned strlen(const char* s) { return __builtin_strlen(s); }
struct WebServer {
    struct WsClient { unsigned generation; bool send_failed; };
''' + context + r'''
    struct httpd_req_t { WsSessionContext* sess_ctx; };
    WsClient ws_clients_[1] = {{7, false}};
    bool stopping_ = false, kHasMotors = true;
    unsigned drive_generation_ = 0, now = 2000;
    constexpr bool IsSessionActive() { return true; }
    constexpr bool IsControlMode() { return false; }
    constexpr unsigned long long esp_timer_get_time() { return now * 1000ULL; }
    constexpr bool AcceptWsDrive(httpd_req_t*, bool, const char*);
};
#define xSemaphoreTake(...)
#define xSemaphoreGive(...)
''' + gate + r'''
#define CHECK(expr) if (!(expr)) return __LINE__
constexpr int exercise() {
    WebServer server;
    WebServer::WsSessionContext ctx{&server, {7, false}};
    WebServer::httpd_req_t req{&ctx};
    auto send = [&](const char* cmd, bool moving = true) {
        return server.AcceptWsDrive(&req, moving, cmd);
    };
    const char* act = R"({"t":"act","a":"move_forward"})";
    const char* joy = R"({"t":"joy","s":0,"th":100})";
    CHECK(send(act) && send(joy) && server.drive_generation_ == 7);
    CHECK(!send(R"({"seq":1})") && !send(R"({"stamp":2000})"));
    CHECK(!send(R"({"seq":null,"stamp":2000})"));
    CHECK(!send(R"({"seq":4294967296,"stamp":2000})"));
    CHECK(!send(R"({"seq":2,"stamp":2000,"seq":3})"));
    CHECK(!send(R"({"seq":2,"stamp":800})"));
    CHECK(!send(R"({"seq":2,"stamp":2001})"));
    CHECK(send(R"({"t":"act","a":"turn_left","seq":2,"stamp":801})"));
    CHECK(!send(joy) && !send(act));
    CHECK(!send(R"({"t":"joy","s":5,"seq":2,"stamp":2000})"));
    CHECK(!send(R"({"seq":1,"stamp":2000})"));
    CHECK(send(R"({"seq":3,"stamp":1900})"));
    CHECK(!send(R"({"seq":4,"stamp":1899})"));
    CHECK(send(R"({"seq":4,"stamp":1900})"));
    CHECK(send(R"({"t":"stop","seq":1})", false) && !server.drive_generation_);
    CHECK(!send(joy) && !send(R"({"seq":4,"stamp":2000})"));
    CHECK(send(R"({"t":"joy","s":0,"th":0})", false));
    CHECK(send(R"({"t":"stop","seq":7,"stamp":2000})", false));
    CHECK(!send(R"({"seq":6,"stamp":2000})"));
    WebServer::WsSessionContext next{&server, {8, false}};
    server.ws_clients_[0].generation = 8;
    CHECK(!send(R"({"seq":8,"stamp":2000})"));
    req.sess_ctx = &next;
    CHECK(send(joy));
    server.now = 20;
    CHECK(send(R"({"seq":1,"stamp":4294967295})"));
    CHECK(!send(act));
    CHECK(send(R"({"seq":2,"stamp":10})"));
    return 0;
}
static_assert(exercise() == 0, "drive gate failed at CHECK line");
'''
        subprocess.run([compiler, '-std=c++17', '-fsyntax-only', '-x', 'c++', '-'],
                       input=harness, encoding='utf-8', check=True)


if __name__ == '__main__':
    unittest.main()
