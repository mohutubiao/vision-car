"""Prepare board-local copies of the three affected 78/esp-ml307 sources."""

import hashlib
from pathlib import Path
import sys


def section(source, start, end, replacement):
    """Replace [start, end) in the digest-checked original."""
    first = source.index(start)
    last = source.index(end, first + len(start))
    return source[:first] + replacement + source[last:]


def receiver(source, tls):
    kind = 'SSL' if tls else 'TCP'
    error = 'ESP_ERR_NO_MEM' if tls else 'ENOMEM'
    name = kind.lower()
    exit_bit = f'ESP_{kind}_EVENT_RECEIVE_TASK_EXIT'
    connect = f'bool Esp{kind.title()}::Connect(const std::string& host, int port) {{\n'
    source = source.replace(connect, connect + f'''    if (!event_group_) {{
        last_error_ = {error};
        ESP_LOGE(TAG, "No memory for receive event group");
        return false;
    }}
''')
    source = source.replace('    xTaskCreate(', '    BaseType_t created = xTaskCreate(')
    marker = f'    }}, "{name}_receive", 4096, this, 1, &receive_task_handle_);\n'
    release = ('esp_tls_conn_destroy(tls_client_);\n        tls_client_ = nullptr;'
               if tls else 'close(tcp_fd_);\n        tcp_fd_ = -1;')
    source = source.replace(marker, marker + f'''    if (created != pdPASS) {{
        connected_ = false;
        receive_task_handle_ = nullptr;
        last_error_ = {error};
        {release}
        xEventGroupSetBits(event_group_, {exit_bit});
        ESP_LOGE(TAG, "No memory for {name}_receive (4096 byte stack), error=%d", last_error_);
        return false;
    }}
''')
    if tls:
        source = source.replace('#include <unistd.h>', '#include <unistd.h>\n#include <sys/socket.h>')
        source = source.replace('        ESP_LOGE(TAG, "Failed to initialize TLS");',
                                '        last_error_ = ESP_ERR_NO_MEM;\n        ESP_LOGE(TAG, "Failed to initialize TLS");')
        source = section(source, '        int sockfd;', '        esp_tls_conn_destroy', '''        // Wake a blocking read. esp_tls_conn_destroy owns the only close.
        int sockfd = -1;
        if (esp_tls_get_conn_sockfd(tls_client_, &sockfd) == ESP_OK && sockfd >= 0) {
            shutdown(sockfd, SHUT_RDWR);
        }
        xEventGroupWaitBits(event_group_, ESP_SSL_EVENT_RECEIVE_TASK_EXIT,
                            pdFALSE, pdFALSE, portMAX_DELAY);
        receive_task_handle_ = nullptr;
''')
    else:
        # Leave fd ownership with the connecting task. EOF can wake Connect()
        # while the receive callback is still running on the other core.
        source = source.replace('if (connected_) {\n        Disconnect();',
                                'if (tcp_fd_ >= 0) {\n        Disconnect();')
        source = section(source, '    // 如果已经断开', 'int EspTcp::Send', '''    if (tcp_fd_ < 0) {
        return;
    }
    connected_ = false;
    shutdown(tcp_fd_, SHUT_RDWR);
    xEventGroupWaitBits(event_group_, ESP_TCP_EVENT_RECEIVE_TASK_EXIT,
                        pdFALSE, pdFALSE, portMAX_DELAY);
    close(tcp_fd_);
    tcp_fd_ = -1;
    receive_task_handle_ = nullptr;
}

''')
        source = source.replace('            DoDisconnect(false);', '            connected_ = false;')
        source = source.replace('\n}\n\nint EspTcp::GetLastError', '''
    if (disconnect_callback_) {
        disconnect_callback_();
    }
}

int EspTcp::GetLastError''')
    # IDF 5.5 reads the event group again *after* unblocking the waiter in
    # xEventGroupSetBits. Let the setter finish before the waiter can delete it.
    source = source.replace('static const char *TAG', '#include <mutex>\n\nstatic std::mutex receiver_exit_mutex;\nstatic const char *TAG')
    signal = f'xEventGroupSetBits({name}->event_group_, {exit_bit});'
    source = source.replace(signal, '{\n            std::lock_guard<std::mutex> lock(receiver_exit_mutex);\n            ' + signal + '\n        }')
    wait_end = 'pdFALSE, pdFALSE, portMAX_DELAY);'
    source = source.replace(wait_end, wait_end + '\n        { std::lock_guard<std::mutex> joined(receiver_exit_mutex); }')
    # Keep the vendor header/layout. The owner can request stop from a second core.
    for flag in ('true', 'false'):
        source = source.replace(f'connected_ = {flag};', f'__atomic_store_n(&connected_, {flag}, __ATOMIC_RELEASE);')
    return source.replace('while (connected_)', 'while (__atomic_load_n(&connected_, __ATOMIC_ACQUIRE))').replace(
        'if (!connected_)', 'if (!__atomic_load_n(&connected_, __ATOMIC_ACQUIRE))')


def websocket(source):
    source = source.replace('#define TAG "WebSocket"', '''#define TAG "WebSocket"

namespace {
// FAILED is sticky for the attempt. OPEN marks publication to the caller.
// ANNOUNCING defers a close callback until on_connected_ has returned.
constexpr EventBits_t kFailed = BIT1, kOpen = BIT2, kAnnouncing = BIT3;
std::mutex upgrade_mutex;

void MarkClosed(EventGroupHandle_t group, const std::function<void()>& callback) {
    EventBits_t before;
    {
        std::lock_guard<std::mutex> lock(upgrade_mutex);
        before = xEventGroupGetBits(group);
        xEventGroupSetBits(group, kFailed);
    }
    if ((before & (kFailed | kOpen | kAnnouncing)) == kOpen && callback) {
        callback();
    }
}
}  // namespace''')
    source = source.replace('    if (connected_) {\n        tcp_->Disconnect();\n    }', '''    if (tcp_) {
        tcp_->Disconnect();  // Join even after a passive close or failed upgrade.
        tcp_.reset();
    }''')
    source = source.replace('    return connected_;', '''    return handshake_event_group_ &&
        (xEventGroupGetBits(handshake_event_group_) & (kOpen | kFailed)) == kOpen;''')
    source = source.replace('    std::string uri_str(uri);', '''    if (!handshake_event_group_) {
        ESP_LOGE(TAG, "No memory for WebSocket handshake event group");
        return false;
    }
    std::string uri_str(uri);''')
    marker = '    if (protocol == "wss" || protocol == "https") {'
    source = source.replace(marker, '''    if (tcp_) {
        tcp_->Disconnect();
        tcp_.reset();
    }
    handshake_completed_ = false;
    receive_buffer_.clear();
    current_message_.clear();
    is_fragmented_ = continuation_ = false;
    xEventGroupClearBits(handshake_event_group_, HANDSHAKE_SUCCESS_BIT | kFailed | kOpen | kAnnouncing);
''' + marker)
    source = source.replace('    connected_ = false;\n    // 使用 tcp 建立连接', '''    if (!tcp_) {
        return false;
    }
    tcp_->OnStream([this](const std::string& data) { OnTcpData(data); });
    tcp_->OnDisconnected([this]() { MarkClosed(handshake_event_group_, on_disconnected_); });
    // 使用 tcp 建立连接''')
    source = section(source, '    // 清除事件位', '    if (tcp_->Send(request)', '')
    source = source.replace('if (tcp_->Send(request) < 0)', 'if (tcp_->Send(request) != static_cast<int>(request.size()))')
    source = source.replace('        ESP_LOGE(TAG, "Failed to send WebSocket handshake request");', '''        MarkClosed(handshake_event_group_, on_disconnected_);
        tcp_->Disconnect();
        ESP_LOGE(TAG, "Failed to send WebSocket handshake request");''')
    source = section(source, '    if (bits & HANDSHAKE_SUCCESS_BIT)', '\n}\n', '''    bool opened;
    {
        std::lock_guard<std::mutex> lock(upgrade_mutex);
        opened = (bits & HANDSHAKE_SUCCESS_BIT) && !(xEventGroupGetBits(handshake_event_group_) & kFailed);
        xEventGroupSetBits(handshake_event_group_, opened ? (kOpen | kAnnouncing) : kFailed);
    }
    if (!opened) {
        ESP_LOGE(TAG, "WebSocket handshake %s", bits ? "failed or closed" : "timed out");
        tcp_->Disconnect();
        if (bits && on_error_) {
            on_error_(-1);
        }
        return false;
    }
    ESP_LOGI(TAG, "WebSocket handshake done, cost=%u tcp=%u handshake=%u", t_handshaked - t_connect, t_connected - t_connect, t_handshaked - t_connected);
    if (on_connected_) {
        on_connected_();
    }
    bool closed;
    {
        std::lock_guard<std::mutex> lock(upgrade_mutex);
        closed = xEventGroupGetBits(handshake_event_group_) & kFailed;
        xEventGroupClearBits(handshake_event_group_, kAnnouncing);
    }
    if (closed) {
        tcp_->Disconnect();
        if (on_disconnected_) {
            on_disconnected_();
        }
    }
    return !closed;''')
    source = source.replace('    if (connected_) {', '    if (IsConnected()) {')
    source = source.replace('    receive_buffer_.append(data);', '''    if (xEventGroupGetBits(handshake_event_group_) & kFailed) {
        return;
    }
    const bool upgrading = !handshake_completed_;
    receive_buffer_.append(data);''')
    source = source.replace('                // 设置握手成功事件\n                xEventGroupSetBits(handshake_event_group_, HANDSHAKE_SUCCESS_BIT);',
                            '                // Publish after parsing any coalesced close frame.')
    source = section(source, '                connected_ = false;', '            case 0x9:', '''                MarkClosed(handshake_event_group_, on_disconnected_);
                return;
''')
    return source.replace('    // 保留未处理的数据', '''    if (upgrading) {
        xEventGroupSetBits(handshake_event_group_, HANDSHAKE_SUCCESS_BIT);
    }
    // 保留未处理的数据''')


SOURCES = {
    'src/esp/esp_ssl.cc': ('d37ffe4b1dca5cdaba5059c44c606d93972adc5ed0f1d1e5610fbdf4e7b2e700', lambda s: receiver(s, True)),
    'src/esp/esp_tcp.cc': ('2523fed4601ffcd1cf87845ac02f13ca4b6f8c1e93f109fd347c7d8a23c0f3f6', lambda s: receiver(s, False)),
    'src/web_socket.cc': ('b7709bfcc4db43e554b8f06d310553aa3663207935b06bef41bd98765517b852', websocket),
}


def main(component, output):
    if output == component or component in output.parents:
        raise SystemExit('Transport overlay output must be outside the component')
    for name, (expected, patch) in SOURCES.items():
        text = (component / name).read_text(encoding='utf-8')
        if hashlib.sha256(text.encode()).hexdigest() != expected:
            raise SystemExit(f'{name} changed: review the V2 transport overlay before building')
        path = output / name
        content = patch(text).encode()
        if not path.exists() or path.read_bytes() != content:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(content)


if __name__ == '__main__':
    main(*(Path(arg).resolve() for arg in sys.argv[1:]))
