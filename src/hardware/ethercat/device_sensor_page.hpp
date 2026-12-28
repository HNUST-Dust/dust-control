/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include <algorithm>
#include <array>
#include <cstdint>

#include "pdo_schema.hpp"
#include "wire.hpp"

namespace dust_control::ethercat::sensor {
constexpr size_t kBytes = pdo::kHi91Bytes;
constexpr size_t kHeaderBytes = 12;
constexpr size_t kChunkBytes = kBytes - kHeaderBytes;
constexpr size_t kMaxVt03Bytes = 128;
enum class Kind : uint8_t {
    Sbus = 0x41,
    ImuCompact = 0x45,
    Vt03 = 0x46,
};
constexpr uint8_t kVt03TxStatusKind = 0x47;
constexpr uint8_t kVt03TxKind = 0x48;
constexpr uint8_t kVt03TxFlagQueueFull = 1;
constexpr uint8_t kVt03TxFlagBusy = 2;
constexpr uint8_t kRxAckFlagDbus = 1;
constexpr uint8_t kRxAckFlagVt03 = 2;

using Page = std::array<uint8_t, kBytes>;
inline void Put32(uint8_t* bytes, uint32_t value) {
    wire::Put32(bytes, value);
}
inline uint32_t Get32(const uint8_t* bytes) {
    return wire::U32(bytes);
}
struct Fragment {
    Kind kind{};
    uint32_t sequence = 0, capture_us = 0;
    uint8_t length = 0;
    bool discontinuity = false;
    std::array<uint8_t, kChunkBytes> data{};
    uint8_t offset = 0;
    bool last = true;
};
inline bool DecodeFragment(const uint8_t* bytes, size_t size, Fragment& out) {
    if (!bytes || size != kBytes) {
        return false;
    }
    const auto kind = Kind(bytes[0]);
    const auto flags = bytes[1];
    const auto offset = bytes[10];
    const auto length = bytes[11];
    const bool last = (flags & 1U) != 0;
    if ((flags & ~3U) != 0 || !length || length > kChunkBytes ||
        (offset % kChunkBytes) != 0) {
        return false;
    }
    if (kind == Kind::Sbus) {
        if (!last || offset != 0 || length > 32) {
            return false;
        }
    } else if (kind == Kind::ImuCompact) {
        if (!last || offset != 0 || length != 16) {
            return false;
        }
    } else if (kind == Kind::Vt03) {
        if (size_t(offset) + length > kMaxVt03Bytes ||
            (!last && (length != kChunkBytes ||
                       size_t(offset) + length == kMaxVt03Bytes))) {
            return false;
        }
    } else {
        return false;
    }
    if (!std::all_of(bytes + kHeaderBytes + length, bytes + kBytes,
                     [](uint8_t value) { return value == 0; })) {
        return false;
    }
    out = {kind,   Get32(bytes + 2),   Get32(bytes + 6),
           length, (flags & 2U) != 0, {}, offset, last};
    std::copy_n(bytes + kHeaderBytes, length, out.data.begin());
    return true;
}
inline bool Decode(const uint8_t* bytes, size_t size, Fragment& out) {
    Fragment candidate{};
    if (!DecodeFragment(bytes, size, candidate) ||
        (candidate.kind != Kind::Sbus && candidate.kind != Kind::ImuCompact)) {
        return false;
    }
    out = candidate;
    return true;
}
inline bool Encode(Kind kind, uint32_t sequence, uint32_t capture_us,
                   bool discontinuity, const uint8_t* data, size_t size,
                   Page& page, size_t offset = 0) {
    if (!data || !size) {
        return false;
    }
    if (kind == Kind::Sbus) {
        if (offset != 0 || size > 32) return false;
    } else if (kind == Kind::ImuCompact) {
        if (offset != 0 || size != 16) return false;
    } else if (kind == Kind::Vt03) {
        if (size > kMaxVt03Bytes || offset >= size ||
            (offset % kChunkBytes) != 0) {
            return false;
        }
    } else {
        return false;
    }
    const size_t length = std::min(kChunkBytes, size - offset);
    page = {};
    page[0] = uint8_t(kind);
    page[1] = uint8_t((offset + length == size ? 1U : 0U) |
                      (discontinuity ? 2U : 0U));
    Put32(page.data() + 2, sequence);
    Put32(page.data() + 6, capture_us);
    page[10] = uint8_t(offset);
    page[11] = uint8_t(length);
    std::copy_n(data + offset, length, page.begin() + kHeaderBytes);
    return true;
}
inline bool EncodeVt03Tx(uint32_t sequence, const uint8_t* data, size_t length,
                         Page& page) {
    if (!data || !length || length > kChunkBytes || !sequence) {
        return false;
    }
    page = {};
    page[0] = kVt03TxKind;
    page[1] = 0;
    Put32(page.data() + 2, sequence);
    page[11] = uint8_t(length);
    std::copy_n(data, length, page.begin() + kHeaderBytes);
    return true;
}
inline bool DecodeVt03Tx(const uint8_t* page, size_t size, uint32_t& sequence,
                         const uint8_t*& data, size_t& length) {
    if (!page || size != kBytes || page[0] != kVt03TxKind || page[1] != 0) {
        return false;
    }
    const uint32_t seq = Get32(page + 2);
    const size_t len = page[11];
    if (!seq || !len || len > kChunkBytes) {
        return false;
    }
    sequence = seq;
    data = page + kHeaderBytes;
    length = len;
    return true;
}
}  // namespace dust_control::ethercat::sensor
