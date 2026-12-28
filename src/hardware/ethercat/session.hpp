/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include "commands.hpp"
#include "concurrency/priority_mutex.hpp"
#include "concurrency/published_snapshot.hpp"
#include "device_sensor_page.hpp"
#include "hardware/imu/hi91_imu.hpp"
#include "hardware/imu/onboard_imu.hpp"
#include "hardware/remote/wfly_sbus_protocol.h"

namespace dust_control::host {
struct AuxCanFrame {
    uint8_t bus = 0;
    uint16_t id = 0;
    std::array<uint8_t, 8> bytes{};
    uint64_t sample_us = 0;
    uint8_t sequence = 0;
    bool valid = false;
};
struct AuxCanSnapshot {
    static constexpr size_t kMaxSlots = 3;
    std::array<AuxCanFrame, kMaxSlots> frames{};
    size_t count = 0;
};
struct Vt03Packet {
    static constexpr size_t kMaxBytes = ethercat::sensor::kMaxVt03Bytes;
    uint32_t sequence = 0;
    uint32_t capture_us = 0;
    uint64_t receive_us = 0;
    uint8_t length = 0;
    bool discontinuity = false;
    std::array<uint8_t, kMaxBytes> data{};
};
struct Vt03TxState {
    uint32_t queued = 0;
    uint32_t acked_sequence = 0;
    uint32_t completed = 0;
    uint32_t dropped = 0;
    bool slave_queue_full = false;
    bool slave_busy = false;
};

class EthercatSession {
   public:
    explicit EthercatSession(const ethercat::AdapterPdoLayout& layout,
                             const devices::MotorConfig& motors = {});
    ethercat::AdapterProtocol protocol() const {
        return protocol_;
    }
    bool healthy() const {
        return transmitter_.healthy();
    }
    std::string error() const {
        return transmitter_.error();
    }
    EthercatTransmitter& transmitter() {
        return transmitter_;
    }
    const EthercatTransmitter& transmitter() const {
        return transmitter_;
    }
    const MotorCommandEncoder& motor_encoder() const {
        return motor_encoder_;
    }
    const devices::MotorFeedbackDecoder& motor_decoder() const {
        return motors_;
    }
    const devices::WflySbusDecoder& wfly_sbus_decoder() const {
        return remote_;
    }
    const devices::Hi91Imu& hi91_imu() const {
        return imu_;
    }
    const devices::OnboardImu& onboard_imu() const {
        return onboard_imu_;
    }
    // 辅助 CAN 槽位（Adapter 1 摩擦轮+俯仰；Adapter 2 偏航+拨盘）的线程安全接口。
    AuxCanSnapshot aux_can_feedback() const {
        return aux_can_feedback_.Read();
    }
    bool SetAuxCanCommand(uint8_t bus, uint16_t id,
                          const std::array<uint8_t, 8>& bytes, uint64_t now_ns);
    void ClearAuxCanCommands();
    // Adapter 1 VT03 双向串口接口（RX 多片重组、TX 序号确认重传）。
    bool TakeVt03Rx(Vt03Packet& packet);
    bool QueueVt03Tx(std::span<const uint8_t> bytes);
    Vt03TxState vt03_tx_state() const {
        return vt03_tx_state_.Read();
    }
    // 以下状态和周期入口只由主站线程访问，不执行总线 I/O。
    bool discovered() const {
        return discovered_;
    }
    bool active() const {
        return active_;
    }
    void PrepareReconnect(uint64_t now_ns);
    bool Receive(std::span<const uint8_t> image, uint64_t now_ns,
                 uint64_t session_id);
    bool Encode(std::span<uint8_t> image, uint64_t now_ns, uint64_t session_id,
                uint32_t flags);
    void Activate(uint64_t now_ns) {
        transmitter_.Activate(now_ns);
    }
    void Fail(const std::string& reason) {
        transmitter_.Fail(reason);
    }

   private:
    static constexpr size_t kMaxRxBytes = 90;
    static constexpr size_t kMaxMotorSlots = 8;
    static constexpr size_t kAuxCommandSlots = 2;
    static constexpr size_t kVt03QueueCapacity = 16;
    static constexpr uint64_t kIdleRefreshPeriodNs = 1'000'000ULL;

    struct AuxCommandSlot {
        std::array<uint8_t, 8> bytes{};
        uint64_t updated_ns = 0;
        uint64_t version = 0;
        bool valid = false;
    };
    struct Vt03TxEntry {
        std::array<uint8_t, ethercat::sensor::kChunkBytes> data{};
        uint8_t length = 0;
    };

    bool FailInput(const char* reason);
    std::array<uint8_t, 8> ResolveAuxPayload(size_t aux_index,
                                             const std::array<uint8_t, 8>& idle,
                                             uint64_t now_ns,
                                             uint64_t& version_out);
    void DecodeOnboardImu(const uint8_t* data, uint64_t now_ns, bool& ok);
    void DecodeHi91(const uint8_t* sensor, uint64_t now_ns, bool& ok);
    void DecodeSbus(const uint8_t* sensor, uint64_t now_ns, bool& ok);
    void DecodeVt03Rx(const uint8_t* page, uint64_t now_ns, bool& ok);
    void DecodeVt03TxStatus(const uint8_t* status);
    void EncodeAdapter1UartCtrl(std::span<uint8_t> image);

    const ethercat::AdapterProtocol protocol_;
    EthercatTransmitter transmitter_;
    devices::MotorFeedbackDecoder motors_;
    MotorCommandEncoder motor_encoder_;
    devices::WflySbusDecoder remote_;
    devices::Hi91Imu imu_;
    devices::OnboardImu onboard_imu_;
    concurrency::PublishedSnapshot<AuxCanSnapshot> aux_can_feedback_;
    concurrency::PublishedSnapshot<Vt03TxState> vt03_tx_state_;
    mutable concurrency::PriorityMutex aux_mutex_;
    std::array<AuxCommandSlot, kAuxCommandSlots> aux_commands_{};
    mutable concurrency::PriorityMutex vt03_mutex_;
    std::array<Vt03Packet, kVt03QueueCapacity> vt03_rx_ring_{};
    size_t vt03_rx_head_ = 0, vt03_rx_count_ = 0;
    std::array<Vt03TxEntry, kVt03QueueCapacity> vt03_tx_ring_{};
    size_t vt03_tx_head_ = 0, vt03_tx_count_ = 0;
    Vt03TxEntry vt03_tx_inflight_item_{};
    uint32_t vt03_tx_inflight_seq_ = 0;
    uint32_t vt03_tx_next_seq_ = 1;
    uint32_t vt03_tx_acked_seq_ = 0;
    uint32_t vt03_tx_completed_ = 0;
    uint32_t vt03_tx_dropped_ = 0;
    bool vt03_tx_inflight_ = false;
    bool vt03_tx_queue_full_ = false;
    bool vt03_tx_busy_ = false;
    const bool decode_motors_;
    bool discovered_ = false, active_ = false;
    struct State {
        std::array<uint8_t, kMaxRxBytes> held{};
        std::array<uint8_t, kMaxMotorSlots> motor_sequence{};
        std::array<bool, kMaxMotorSlots> have_motor{};
        AuxCanSnapshot aux_snapshot{};
        std::array<uint64_t, kAuxCommandSlots> applied_aux_version{};
        uint64_t last_idle_tx_ns = 0;
        uint32_t command_source_sequence = 0, hi91_sequence = 0;
        uint32_t sbus_ack = 0, imu_sequence = 0;
        uint32_t vt03_ack_seq = 0;
        uint8_t vt03_ack_offset = 0;
        Vt03Packet vt03_rx_assembly{};
        uint8_t vt03_rx_expected_offset = 0;
        bool vt03_rx_assembling = false;
        uint8_t sequence = 0, ack_repeats = 0;
        bool have_command = false, have_hi91 = false;
        bool have_sbus = false, have_imu = false, have_vt03_ack = false;
    } state_;
};
}  // namespace dust_control::host
