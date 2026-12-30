/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>

#include "concurrency/thread.hpp"
#include "hardware/imu/hi91_imu.hpp"
#include "hardware/imu/onboard_imu.hpp"
#include "hardware/motors/dm_protocol.h"
#include "hardware/motors/motor_types.hpp"
#include "hardware/remote/wfly_sbus_protocol.h"

namespace dust_control::gimbal {

// DM4310 默认 MIT 量程（俯仰 / 偏航轴），可按电机上位机参数在配置中覆盖。
inline constexpr protocols::DmMitRange kDefaultDm4310MitRange{
    -12.5F, 12.5F, -30.0F, 30.0F, 0.0F, 500.0F, 0.0F, 5.0F, -10.0F, 10.0F};

inline constexpr int16_t kFrictionCurrentLimit = 16384;  // C620 / M3508
inline constexpr int16_t kFeederCurrentLimit = 10000;    // C610 / M2006

struct RawCanFrame {
    uint8_t bus = 0;
    uint16_t id = 0;
    std::array<uint8_t, 8> bytes{};
    uint64_t sample_us = 0;
    uint8_t sequence = 0;
    bool valid = false;
};

// 底层传输端口抽象；由装配层绑定至 Adapter 1 (CAN0 摩擦轮+俯仰) 与 Adapter 2 (CAN2 偏航+拨盘)。
class GimbalCanPort {
   public:
    virtual ~GimbalCanPort() = default;
    virtual bool ReadPitchFeedback(RawCanFrame& out) const = 0;
    virtual bool ReadYawFeedback(RawCanFrame& out) const = 0;
    virtual bool ReadFrictionLeftFeedback(RawCanFrame& out) const = 0;
    virtual bool ReadFrictionRightFeedback(RawCanFrame& out) const = 0;
    virtual bool ReadFeederFeedback(RawCanFrame& out) const = 0;
    virtual bool SendPitchCommand(const std::array<uint8_t, 8>& bytes,
                                  uint64_t now_ns) = 0;
    virtual bool SendYawCommand(const std::array<uint8_t, 8>& bytes,
                                uint64_t now_ns) = 0;
    virtual bool SendFrictionCommand(const std::array<uint8_t, 8>& bytes,
                                     uint64_t now_ns) = 0;
    virtual bool SendFeederCommand(const std::array<uint8_t, 8>& bytes,
                                   uint64_t now_ns) = 0;
    virtual void ClearCommands() = 0;
};

enum class GimbalRecoveryAlignMode : uint8_t {
    kNormal = 0U,
    kSoftAlignLow,      // 翻倒/翻身期(dir=-1 滚过底盘后)：小力矩柔顺将头对向底盘前(0°)，头后部着地
    kSoftAlignReady,    // 直立预摆期：温和编码器回中锁定正前方(0°)（防摆腿碰撞云台）
    kSoftAlignLowRear,  // 翻身期(dir=+1 滚过底盘前)：小力矩柔顺将头对向底盘后(180°)，头后部着地
};

struct GimbalRecoveryDirective {
    GimbalRecoveryAlignMode mode = GimbalRecoveryAlignMode::kNormal;
    double yaw_zero_rad = 0.0;
    double yaw_sign = 1.0;
};

enum class VisionCommandMode : uint8_t {
    kRelease = 0U,
    kAimOnly = 1U,
    kAimAndFire = 2U,
};

// 控制端 -> 视觉端姿态与发射状态快照（与视觉 zyx_neg_x 坐标系对齐：-X前/+Y右/+Z上）。
struct VisionFeedbackState {
    std::array<float, 4> q_wxyz{1.0F, 0.0F, 0.0F, 0.0F};
    float yaw_vel_rad_s = 0.0F;
    float pitch_vel_rad_s = 0.0F;
    float bullet_speed_mps = 0.0F;
    uint16_t bullet_count = 0U;
    uint8_t enemy_color = 0U;
};

// 视觉端 -> 控制端相对瞄准增量与前馈指令。
struct VisionAimCommand {
    VisionCommandMode mode = VisionCommandMode::kRelease;
    float delta_yaw_rad = 0.0F;
    float yaw_vel_rad_s = 0.0F;
    float yaw_acc_rad_s2 = 0.0F;
    float delta_pitch_rad = 0.0F;
    float pitch_vel_rad_s = 0.0F;
    float pitch_acc_rad_s2 = 0.0F;
    uint32_t sequence = 0U;
};

// 视觉通信端口抽象；由装配层绑定至同机共享内存或测试替身，控制层不感知传输细节。
class GimbalVisionPort {
   public:
    virtual ~GimbalVisionPort() = default;
    virtual void PublishFeedback(const VisionFeedbackState& state) = 0;
    virtual bool ReadCommand(VisionAimCommand& out) const = 0;
};

struct GimbalDevices {
    std::shared_ptr<GimbalCanPort> can_port;
    const devices::OnboardImu* onboard_imu = nullptr;
    const devices::WflySbusDecoder* remote = nullptr;
    const devices::Hi91Imu* gimbal_imu = nullptr;
    std::function<GimbalRecoveryDirective()> read_recovery_directive;
    std::shared_ptr<GimbalVisionPort> vision_port;
    std::function<devices::RemoteSample()> read_remote;
};

struct GimbalMotorState {
    devices::MotorFeedback feedback{};
    uint16_t raw_encoder = 0;    // DJI 原始编码器计数 (0..8191)
    uint8_t temperature_c = 0;   // 电机/MOS 温度 (°C)
    uint8_t control_status = 0;  // DM 状态码高 4 位
    uint8_t sequence = 0;
    bool fresh = false;
};

struct GimbalState {
    uint64_t monotonic_ns = 0;
    uint64_t sequence = 0;
    GimbalMotorState pitch{};
    GimbalMotorState yaw{};
    GimbalMotorState friction_left{};
    GimbalMotorState friction_right{};
    GimbalMotorState feeder{};
    devices::ImuSample gimbal_imu{};
    bool gimbal_imu_fresh = false;
    devices::OnboardImuSample onboard_imu{};
    devices::RemoteSample remote{};
    bool remote_fresh = false;
    bool output_enabled = false;
    bool output_active = false;
    bool gimbal_lqi_active = false;
    double pitch_target_rad = 0.0;
    double yaw_target_rad = 0.0;
    double pitch_torque_command = 0.0;
    double yaw_torque_command = 0.0;
    double pitch_integral_nm = 0.0;
    double yaw_integral_nm = 0.0;
    int16_t friction_left_command = 0;
    int16_t friction_right_command = 0;
    int16_t feeder_command = 0;
    bool vision_command_fresh = false;
    bool vision_aim_active = false;
    bool vision_fire_allowed = false;
    uint8_t vision_command_mode = 0U;
    uint32_t vision_command_sequence = 0U;
    double vision_delta_yaw_rad = 0.0;
    double vision_delta_pitch_rad = 0.0;
};

struct DmAxisCommand {
    devices::MotorMode mode = devices::MotorMode::kDisable;
    float position_rad = 0.0F;
    float velocity_rad_s = 0.0F;
    float kp = 0.0F;
    float kd = 0.0F;
    float torque_nm = 0.0F;
};

// 云台双轴 + 摩擦轮与拨盘指令接口；未下发或租约超时时自动保持安全空闲状态。
struct GimbalCommand {
    DmAxisCommand pitch{};
    DmAxisCommand yaw{};
    int16_t friction_left_current = 0;   // C620 原始电流 (-16384..16384)
    int16_t friction_right_current = 0;  // C620 原始电流 (-16384..16384)
    int16_t feeder_current = 0;          // C610 原始电流 (-10000..10000)
};

}  // namespace dust_control::gimbal
