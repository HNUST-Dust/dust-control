/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include <array>
#include <optional>
#include <hardware/motors/motor_types.hpp>
#include <hardware/remote/remote_input_state.hpp>

#include "hardware/imu/imu_sample.hpp"

namespace dust_control::chassis {
// 控制线程组合后冻结的输入；设备独立采样，时间戳均使用主机单调时钟。
struct ControllerInputs {
    std::array<dust_control::devices::MotorFeedback, 6> motors{};
    dust_control::input::RemoteInputState remote{};
    dust_control::devices::ImuSample imu{};
    bool remote_disable_pose = false;
    bool gimbal_available = false;
    bool gimbal_yaw_valid = false;
    double gimbal_yaw_rad = 0.0;
    // Optional direct wheel-ground measurement, ordered left then right.
    std::optional<std::array<double, 2>> wheel_ground_force_n;
};
}  // namespace dust_control::chassis
