/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <type_traits>

#include "gimbal_interfaces.hpp"

// 与视觉侧 mailbox_protocol.hpp 对齐的 POSIX 共享内存线协议 v3（88 字节双向 seqlock）。
namespace dust_control::gimbal::vision_shm_wire {

inline constexpr uint32_t kVersion = 0x48520003U;

struct RobotToVision {
    float q[4] = {1.0F, 0.0F, 0.0F, 0.0F};
    float yaw_vel = 0.0F;
    float pitch_vel = 0.0F;
    float bullet_speed = 0.0F;
    uint16_t bullet_count = 0U;
    uint8_t enemy_color = 0U;
    uint8_t reserved = 0U;
};

struct VisionCommand {
    uint8_t mode = 0U;
    uint8_t reserved[3] = {0U, 0U, 0U};
    float yaw = 0.0F;
    float yaw_vel = 0.0F;
    float yaw_acc = 0.0F;
    float pitch = 0.0F;
    float pitch_vel = 0.0F;
    float pitch_acc = 0.0F;
};

template <typename T>
struct alignas(8) Slot {
    uint32_t seq = 0U;
    uint32_t reserved = 0U;
    T data{};
};

using RobotSlot = Slot<RobotToVision>;
using CommandSlot = Slot<VisionCommand>;

struct Region {
    uint32_t version = 0U;
    uint32_t reserved = 0U;
    RobotSlot robot_to_vision{};
    CommandSlot vision_to_robot{};
};

static_assert(std::is_standard_layout_v<RobotToVision> &&
              std::is_trivially_copyable_v<RobotToVision>);
static_assert(std::is_standard_layout_v<VisionCommand> &&
              std::is_trivially_copyable_v<VisionCommand>);
static_assert(std::is_standard_layout_v<RobotSlot> &&
              std::is_trivially_copyable_v<RobotSlot>);
static_assert(std::is_standard_layout_v<CommandSlot> &&
              std::is_trivially_copyable_v<CommandSlot>);
static_assert(std::is_standard_layout_v<Region> &&
              std::is_trivially_copyable_v<Region>);

static_assert(offsetof(RobotToVision, q) == 0 &&
              offsetof(RobotToVision, yaw_vel) == 16 &&
              offsetof(RobotToVision, pitch_vel) == 20 &&
              offsetof(RobotToVision, bullet_speed) == 24 &&
              offsetof(RobotToVision, bullet_count) == 28 &&
              offsetof(RobotToVision, enemy_color) == 30 &&
              offsetof(RobotToVision, reserved) == 31 &&
              sizeof(RobotToVision) == 32);
static_assert(offsetof(VisionCommand, mode) == 0 &&
              offsetof(VisionCommand, yaw) == 4 &&
              offsetof(VisionCommand, yaw_vel) == 8 &&
              offsetof(VisionCommand, yaw_acc) == 12 &&
              offsetof(VisionCommand, pitch) == 16 &&
              offsetof(VisionCommand, pitch_vel) == 20 &&
              offsetof(VisionCommand, pitch_acc) == 24 &&
              sizeof(VisionCommand) == 28);
static_assert(offsetof(RobotSlot, data) == 8 && sizeof(RobotSlot) == 40);
static_assert(offsetof(CommandSlot, data) == 8 && sizeof(CommandSlot) == 40);
static_assert(offsetof(Region, version) == 0 &&
              offsetof(Region, reserved) == 4 &&
              offsetof(Region, robot_to_vision) == 8 &&
              offsetof(Region, vision_to_robot) == 48 &&
              sizeof(Region) == 88);

}  // namespace dust_control::gimbal::vision_shm_wire

namespace dust_control::gimbal {

bool IsValidVisionShmName(const std::string& name);

// 将 HI91 原生 Z-X-Y（+Y前/+X右/+Z上，抬头 pitch 为正）四元数映射为视觉侧
// zyx_neg_x（-X前/+Y右/+Z上，抬头 pitch 为正）四元数，保持 yaw/pitch 角与角速度同号等值。
std::array<float, 4> Hi91ImuToVisionQuaternionWxyz(
    const devices::ImuSample& imu);

// 同机 POSIX 共享内存视觉端口实现（Owner 角色：控制端创建并管理生命周期）。
class ShmVisionPort final : public GimbalVisionPort {
   public:
    explicit ShmVisionPort(std::string shm_name, uint32_t shm_mode = 0666U);
    ~ShmVisionPort() override;

    ShmVisionPort(const ShmVisionPort&) = delete;
    ShmVisionPort& operator=(const ShmVisionPort&) = delete;

    void PublishFeedback(const VisionFeedbackState& state) override;
    bool ReadCommand(VisionAimCommand& out) const override;

    const std::string& shm_name() const {
        return name_;
    }

   private:
    std::string name_;
    int fd_ = -1;
    vision_shm_wire::Region* region_ = nullptr;
};

}  // namespace dust_control::gimbal
