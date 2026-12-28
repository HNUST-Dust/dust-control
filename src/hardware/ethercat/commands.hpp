/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include <array>
#include <atomic>
#include <optional>
#include <span>
#include <string>

#include "concurrency/priority_mutex.hpp"
#include "hardware/motors/motor_protocol.hpp"
#include "pdo_config.hpp"

namespace dust_control::host {
inline constexpr uint32_t kCommandTimeoutUs = 20000;
struct CanCommandGroup {
    uint8_t bus = 0;
    uint16_t id = 0;
    bool operator==(const CanCommandGroup&) const = default;
};
// 只按当前周期目标补齐底盘六电机批次，不读取控制状态或历史目标。
class MotorCommandEncoder {
   public:
    explicit MotorCommandEncoder(const devices::MotorConfig& motors)
        : encoder_(motors) {}
    std::optional<devices::CanTransmitBatch> Encode(
        const devices::MotorTargets& targets,
        const devices::MotorTargets& idle_targets) const;

   private:
    devices::MotorEncoder encoder_;
};
// 业务线程提交完整批次，唯一主站线程读取；注册在启动前完成。
class EthercatTransmitter {
   public:
    explicit EthercatTransmitter(
        ethercat::AdapterProtocol protocol = ethercat::AdapterProtocol::kDtg1)
        : protocol_(protocol) {}
    bool ConfigureCan(std::span<const CanCommandGroup> groups,
                      uint64_t timeout_ns);
    bool SubmitCan(std::span<const devices::CanFrame> frames, uint64_t sequence,
                   uint64_t generated_ns, uint64_t generation = 0);
    bool healthy() const {
        return active_.load() && !stopped_.load();
    }
    // Lifecycle health stays true during reconnection so producers keep running.
    // Communication permission and its generation are separate from that health.
    bool communication_ready() const { return communication_ready_.load(); }
    bool registered() const { return registered_atomic_.load(); }
    uint64_t generation() const { return generation_.load(); }
    void Suspend(uint64_t now_ns);
    std::string error() const;
    void Activate(uint64_t now_ns);
    void SealRegistration();
    void Fail(const std::string& reason);
    struct Batch {
        std::array<devices::CanFrame, 8> frames{};
        size_t count = 0;
        uint32_t sequence = 0;
        bool valid = false;
    };
    bool ReadBatch(uint64_t now_ns, Batch& batch);

   private:
    const ethercat::AdapterProtocol protocol_;
    mutable concurrency::PriorityMutex mutex_;
    std::array<CanCommandGroup, 8> groups_{};
    size_t expected_count_ = 0;
    uint64_t timeout_ns_ = 0, generated_ns_ = 0, sequence_ = 0;
    Batch batch_;
    uint64_t started_ns_ = 0;
    bool registered_ = false, started_ = false, registration_closed_ = false;
    std::atomic<bool> registered_atomic_{false};
    std::atomic<bool> active_{false}, stopped_{false};
    std::atomic<bool> communication_ready_{false};
    std::atomic<uint64_t> generation_{0};
    std::string error_;
};
}  // namespace dust_control::host
