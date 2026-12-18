// Compile with a C++23 compiler (-fsyntax-only); assertions execute on the build host.
#include "../../main/boards/s3-robot-v2/robot_release.h"
using namespace robot_release;
#define HEADER "robot-ota-v1\ns3-robot-v2\n"
#define HASH "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef\n"
constexpr bool accepts(std::string_view input, uint32_t current = 1, uint32_t capacity = 1024) {
    Manifest m{};
    return Parse(input, current, capacity, m);
}
static_assert(accepts(HEADER "2\n1024\n" HASH));
static_assert(!accepts(HEADER "1\n1024\n" HASH));
static_assert(!accepts(HEADER "1\n1024\n" HASH, 2));
static_assert(!accepts(HEADER "4294967296\n1024\n" HASH));
static_assert(!accepts(HEADER "02\n1024\n" HASH));
static_assert(!accepts(HEADER "2\n307\n" HASH));
static_assert(!accepts(HEADER "2\n1025\n" HASH));
static_assert(!accepts(HEADER "2\n512\n" HASH "extra"));
static_assert(!accepts(HEADER "2\n512\n?" HASH));
static_assert(!accepts("robot-ota-v1\ns3-robot-v1\n2\n1024\n" HASH));
static_assert(!accepts(HEADER "https://example.org/app.bin\n512\n" HASH));

static_assert(!BatteryReady(-1) && !BatteryReady(49));
static_assert(BatteryReady(50) && BatteryReady(100));
