#include "../../main/boards/s3-robot-v2/smart_wifi.h"

#define CHECK(expr) do { if (!(expr)) return __LINE__; } while (0)

int main() {
    using namespace smart_wifi;
    Evidence e;
    Window loss{12, 120}, good{16, 320}, silent{}, slow{16, 1920}, marginal{14, 140};
    CHECK(!e.add(loss, -59));
    CHECK(!e.add(good, -68));
    CHECK(!e.add(loss, -59));
    CHECK(!e.add(silent, -80));
    CHECK(!e.add(silent, -80));
    CHECK(!e.add(loss, -59));
    CHECK(e.add(loss, -59));
    CHECK(e.improved(good, -68));
    CHECK(!e.improved(loss, -58));
    CHECK(!e.improved(silent, -55));
    CHECK(!marginal.poor(-74));
    CHECK(marginal.poor(-75));
    e = {};
    CHECK(!e.add(slow, -55));
    CHECK(e.add(slow, -55));
    CHECK(!e.improved(Window{16, 1600}, -60));
    CHECK(e.improved(Window{16, 1120}, -68));
    CHECK(!e.improved(Window{16, 1120}, -80));
    return 0;
}
