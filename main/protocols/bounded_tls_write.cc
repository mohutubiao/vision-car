#include "bounded_tls_write.h"

#include <esp_tls.h>

namespace {
thread_local bool bounded_tls_write_enabled = false;

// IDF 5.5 S3 AES uses up to 1600 DMA bytes per bounce. Bound the actual
// record payload, not its PSRAM allocation; EspSsl::Send retries short writes.
constexpr size_t kMaxTlsWriteSize = 512;
}  // namespace

ScopedBoundedTlsWrite::ScopedBoundedTlsWrite() noexcept
    : previously_enabled_(bounded_tls_write_enabled) {
    bounded_tls_write_enabled = true;
}

ScopedBoundedTlsWrite::~ScopedBoundedTlsWrite() { bounded_tls_write_enabled = previously_enabled_; }

extern "C" ssize_t __real_esp_tls_conn_write(esp_tls_t* tls, const void* data, size_t len);

extern "C" ssize_t __wrap_esp_tls_conn_write(esp_tls_t* tls, const void* data, size_t len) {
    // HTTPS server WebSocket sends do not retry short writes. Leave all
    // callers outside the assistant client's synchronous send scope unchanged.
    if (bounded_tls_write_enabled && len > kMaxTlsWriteSize) {
        len = kMaxTlsWriteSize;
    }
    return __real_esp_tls_conn_write(tls, data, len);
}
