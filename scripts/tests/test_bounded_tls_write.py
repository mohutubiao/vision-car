"""Exercise the production TLS wrapper with a host esp-tls stub."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


class BoundedTlsWriteTest(unittest.TestCase):
    def test_scoped_short_writes(self):
        compiler = os.environ.get("BOUNDED_TLS_CXX") or shutil.which("g++") or shutil.which("clang++")
        if not compiler:
            self.skipTest("No host C++ compiler; set BOUNDED_TLS_CXX to a host g++/clang++")
        root = Path(__file__).resolve().parents[2]
        with tempfile.TemporaryDirectory(prefix="bounded-tls-host-") as temp:
            temp_path = Path(temp)
            (temp_path / "esp_tls.h").write_text(
                "#pragma once\n#include <stddef.h>\n#include <sys/types.h>\n"
                "struct esp_tls {};\ntypedef struct esp_tls esp_tls_t;\n",
                encoding="ascii",
            )
            harness = temp_path / "test.cc"
            harness.write_text(r'''
#include "bounded_tls_write.h"
#include "esp_tls.h"
#include <cassert>
#include <initializer_list>
#include <thread>

thread_local size_t last_len;
thread_local const void* last_data;
thread_local esp_tls_t* last_tls;
thread_local ssize_t mock_result = 29;
thread_local unsigned calls;

extern "C" ssize_t __real_esp_tls_conn_write(esp_tls_t* tls, const void* data, size_t len) {
    ++calls;
    last_tls = tls;
    last_data = data;
    last_len = len;
    return mock_result;
}
extern "C" ssize_t __wrap_esp_tls_conn_write(esp_tls_t*, const void*, size_t);

int main() {
    esp_tls_t tls;
    char data[6263] = {};
    auto write = [&](size_t len) {
        unsigned before = calls;
        assert(__wrap_esp_tls_conn_write(&tls, data, len) == mock_result);
        assert(calls == before + 1);
        assert(last_tls == &tls && last_data == data);
    };
    write(sizeof(data));
    assert(last_len == sizeof(data));
    {
        ScopedBoundedTlsWrite outer;
        for (size_t len : {size_t{0}, size_t{1}, size_t{511}, size_t{512}, size_t{513}, sizeof(data)}) {
            write(len);
            assert(last_len == (len > 512 ? 512 : len));
        }
        {
            ScopedBoundedTlsWrite inner;
            write(sizeof(data));
            assert(last_len == 512);
        }
        write(sizeof(data));
        assert(last_len == 512);
        for (ssize_t result : {ssize_t{-73}, ssize_t{0}, ssize_t{17}}) {
            mock_result = result;
            write(sizeof(data));
        }
        std::thread unrelated([&] {
            assert(__wrap_esp_tls_conn_write(&tls, data, sizeof(data)) == 29);
            assert(last_len == sizeof(data));
            ScopedBoundedTlsWrite local;
            __wrap_esp_tls_conn_write(&tls, data, sizeof(data));
            assert(last_len == 512);
        });
        unrelated.join();
        mock_result = -91;
        assert(__wrap_esp_tls_conn_write(nullptr, nullptr, 0) == -91);
        assert(last_tls == nullptr && last_data == nullptr && last_len == 0);
    }
    write(sizeof(data));
    assert(last_len == sizeof(data));
}
''', encoding="ascii")
            binary = temp_path / ("bounded-tls.exe" if os.name == "nt" else "bounded-tls")
            subprocess.run([
                compiler, "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pthread",
                "-I", str(temp_path),
                "-I", str(root / "main/protocols"), str(harness),
                str(root / "main/protocols/bounded_tls_write.cc"), "-o", str(binary),
            ], cwd=temp, check=True)
            subprocess.run([str(binary)], cwd=temp, check=True)


if __name__ == "__main__":
    unittest.main(verbosity=2)
