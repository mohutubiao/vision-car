#ifndef LOOPING_SOUND_H
#define LOOPING_SOUND_H

#include <cstdint>
#include <cstring>
#include <string_view>
#include <vector>

namespace looping_sound {

// The streaming OggDemuxer callbacks point into a reusable packet buffer, so
// they cannot index flash. Accept the bounded, page-local format of explore.ogg.
inline bool Parse(const std::string_view& ogg, std::vector<std::string_view>& packets) {
    packets.clear();
    constexpr size_t kMaxPackets = 512;
    auto read32 = [](const uint8_t* p) {
        return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) |
               (uint32_t(p[3]) << 24);
    };
    size_t offset = 0;
    size_t packet_number = 0;
    uint32_t serial = 0;
    uint32_t sequence = 0;
    bool ended = false;
    auto fail = [&]() {
        packets.clear();
        return false;
    };
    while (offset < ogg.size()) {
        if (ended || ogg.size() - offset < 27)
            return fail();
        const auto* page = reinterpret_cast<const uint8_t*>(ogg.data() + offset);
        if (std::memcmp(page, "OggS", 4) != 0 || page[4] != 0 || (page[5] & ~uint8_t(6)) != 0)
            return fail();
        if (offset == 0) {
            if (!(page[5] & 2) || read32(page + 18) != 0)
                return fail();
            serial = read32(page + 14);
        } else if ((page[5] & 2) || read32(page + 14) != serial) {
            return fail();
        }
        if (read32(page + 18) != sequence++)
            return fail();
        const size_t segments = page[26];
        if (ogg.size() - offset - 27 < segments)
            return fail();
        size_t body_size = 0;
        for (size_t i = 0; i < segments; ++i)
            body_size += page[27 + i];
        const size_t body = offset + 27 + segments;
        if (body_size > ogg.size() - body)
            return fail();
        size_t cursor = body;
        for (size_t i = 0; i < segments;) {
            const size_t start = cursor;
            uint8_t lace;
            do {
                lace = page[27 + i++];
                cursor += lace;
            } while (lace == 255 && i < segments);
            if (lace == 255 || cursor == start)
                return fail();
            const auto packet = ogg.substr(start, cursor - start);
            const auto* data = reinterpret_cast<const uint8_t*>(packet.data());
            if (packet_number == 0) {
                if (packet.size() != 19 || std::memcmp(data, "OpusHead", 8) != 0 || data[8] != 1 ||
                    data[9] != 1 || read32(data + 12) != 24000 || data[16] != 0 || data[17] != 0 ||
                    data[18] != 0)
                    return fail();
            } else if (packet_number == 1) {
                if (packet.size() < 16 || std::memcmp(data, "OpusTags", 8) != 0)
                    return fail();
                size_t pos = 12;
                const size_t vendor_size = read32(data + 8);
                if (vendor_size > packet.size() - pos)
                    return fail();
                pos += vendor_size;
                if (packet.size() - pos < 4)
                    return fail();
                const uint32_t comments = read32(data + pos);
                pos += 4;
                for (uint32_t j = 0; j < comments; ++j) {
                    if (packet.size() - pos < 4)
                        return fail();
                    const size_t length = read32(data + pos);
                    pos += 4;
                    if (length > packet.size() - pos)
                        return fail();
                    pos += length;
                }
            } else {
                if (packets.size() == kMaxPackets || packet.size() > 4096)
                    return fail();
                // Opus TOC duration at 48 kHz; only the asset's 60 ms packets.
                const unsigned toc = data[0];
                const unsigned samples =
                    (toc & 128)
                        ? (120u << ((toc >> 3) & 3))
                        : ((toc & 96) == 96
                               ? ((toc & 8) ? 960u : 480u)
                               : (((toc >> 3) & 3) == 3 ? 2880u : (480u << ((toc >> 3) & 3))));
                const unsigned code = toc & 3;
                if (code != 0 && packet.size() < 2)
                    return fail();
                const unsigned frames = code == 0 ? 1 : (code == 3 ? (data[1] & 63) : 2);
                if (samples * frames != 2880)
                    return fail();
                packets.push_back(packet);
            }
            ++packet_number;
        }
        ended = (page[5] & 4) != 0;
        offset = body + body_size;
    }
    if (!ended || packets.empty())
        return fail();
    return true;
}

}  // namespace looping_sound

#endif
