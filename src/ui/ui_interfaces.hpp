/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace dust_control::ui {

struct Vt03Frame {
    static constexpr size_t kMaxBytes = 128;
    static constexpr size_t kMaxTxBytes = 48;
    uint32_t sequence = 0;
    uint32_t capture_us = 0;
    uint64_t receive_us = 0;
    uint8_t length = 0;
    bool discontinuity = false;
    std::array<uint8_t, kMaxBytes> data{};
};

struct Vt03LinkState {
    uint64_t rx_packets = 0;
    uint64_t rx_bytes = 0;
    uint64_t rx_dropped = 0;
    uint64_t tx_queued_total = 0;
    uint32_t tx_pending = 0;
    uint32_t tx_acked_sequence = 0;
    uint32_t tx_completed = 0;
    uint32_t tx_dropped = 0;
    bool slave_queue_full = false;
    bool slave_busy = false;
    bool connected = false;
};

// VT03 双向图传串口端口抽象；由装配层绑定至 Adapter 1 (UART1 921600 bps)。
class Vt03Port {
   public:
    virtual ~Vt03Port() = default;
    virtual bool TakeRx(Vt03Frame& out) = 0;
    virtual bool QueueTx(std::span<const uint8_t> bytes) = 0;
    virtual Vt03LinkState ReadTxStatus() const = 0;
};

}  // namespace dust_control::ui
