#pragma once
#include <charconv>
#include <cstdint>
#include <string_view>

namespace robot_release {
constexpr uint32_t kSequence = 5;
constexpr char kIdentity[16] = "s3-robot-v2/ota";
struct Descriptor { char board[16]; uint32_t sequence; };
struct Candidate { uint32_t sequence, size; char hash[64]; };
constexpr bool BatteryReady(int pct) { return pct >= 50; }
struct Manifest { uint32_t sequence, size; std::string_view hash; };

// ASCII, canonical decimal integers and lowercase hex; no URL is accepted from COS.
constexpr bool Parse(std::string_view text, uint32_t current, uint32_t capacity, Manifest& out) {
    constexpr std::string_view prefix = "robot-ota-v1\ns3-robot-v2\n";
    if (text.substr(0, prefix.size()) != prefix) return false;
    text.remove_prefix(prefix.size());
    auto number = [&](uint32_t& value) {
        auto n = text.find('\n');
        if (!n || n == text.npos || text.front() == '0') return false;
        auto r = std::from_chars(text.data(), text.data() + n, value);
        if (r.ec != std::errc{} || r.ptr != text.data() + n) return false;
        text.remove_prefix(n + 1);
        return true;
    };
    if (!number(out.sequence) || out.sequence <= current || !number(out.size) ||
        out.size > capacity || out.size < 308 || text.size() != 65 || text.back() != '\n') return false;
    out.hash = text.substr(0, 64);
    return out.hash.find_first_not_of("0123456789abcdef") == text.npos;
}
}  // namespace robot_release
