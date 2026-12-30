/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include <array>
#include <cstdint>
#include <optional>

namespace dust_control::control {

// Chassis feedback uses motor coordinates before the controller applies its calibration.
struct AxisFeedback {
    std::uint64_t sampled_at_us = 0;
    double position_rad = 0.0;
    double velocity_rad_s = 0.0;
    std::optional<double> measured_torque_nm;
    bool enabled = false;
};

struct ImuFeedback {
    std::uint64_t sampled_at_us = 0;
    // Expressed in the frame of the body carrying this IMU.
    std::array<double, 3> angular_velocity_rad_s{};
    std::array<double, 3> specific_force_m_s2{};
    // Unit quaternion rotating body vectors into world coordinates.
    std::array<double, 4> world_from_body_wxyz{1.0, 0.0, 0.0, 0.0};
};

struct WheelGroundForce {
    // World-up force in newtons, in controller left/right order.
    double left_n = 0.0;
    double right_n = 0.0;
};

struct ChassisFeedback {
    std::optional<AxisFeedback> left_wheel;
    std::optional<AxisFeedback> right_wheel;
    std::optional<AxisFeedback> left_b;
    std::optional<AxisFeedback> left_d;
    std::optional<AxisFeedback> right_b;
    std::optional<AxisFeedback> right_d;
    std::optional<ImuFeedback> imu;
    // Synchronized with the input frame. Empty uses the drivetrain estimator.
    std::optional<WheelGroundForce> wheel_ground_force;
};

struct GimbalFeedback {
    std::optional<AxisFeedback> yaw;
    std::optional<AxisFeedback> pitch;
    std::optional<ImuFeedback> imu;
};

struct ChassisRequest {
    std::uint64_t sampled_at_us = 0;
    bool enable = false;
    bool run = false;
    // Normalized requests in [-1, 1].
    double forward = 0.0;
    double turn = 0.0;
    double leg_length_rate = 0.0;
    bool climb_stairs = false;
    bool fast_spin = false;
    bool jump = false;
};

struct GimbalRequest {
    std::uint64_t sampled_at_us = 0;
    bool enable = false;
    // Joint position targets relative to the calibrated zero of each axis.
    double yaw_rad = 0.0;
    double pitch_rad = 0.0;
};

struct ControlInput {
    // Strictly increasing microseconds. All sample times use this clock.
    std::uint64_t now_us = 0;
    ChassisFeedback chassis;
    GimbalFeedback gimbal;
    std::optional<ChassisRequest> chassis_request;
    std::optional<GimbalRequest> gimbal_request;
    bool chassis_permission = false;
    bool gimbal_permission = false;
};

enum class AxisCommandMode { kNone, kTorque, kDisable, kClearError, kEnable };

struct AxisCommand {
    // kNone represents no command this cycle. It carries no torque target.
    AxisCommandMode mode = AxisCommandMode::kNone;
    double torque_nm = 0.0;  // Used only for kTorque.
};

struct ChassisOutput {
    AxisCommand left_wheel;
    AxisCommand right_wheel;
    AxisCommand left_b;
    AxisCommand left_d;
    AxisCommand right_b;
    AxisCommand right_d;
};

struct GimbalOutput {
    AxisCommand yaw;
    AxisCommand pitch;
};

struct RecoveryObservation {
    uint8_t phase = 0;  // Init, TurnOver, YawFront, Swing, DrawBack, Return, Failed.
    double raw_az_g = 0.0;
    double phase_elapsed_s = 0.0;
    double upright_elapsed_s = 0.0;
    std::array<double, 2> target_leg_angle_rad{};
    std::array<double, 2> actual_leg_angle_rad{};
    int turnover_direction = -1;
};

struct ChassisObservation {
    int state = 0;
    bool feedback_valid = false;
    bool imu_fresh = false;
    bool arm_complete = false;
    std::array<double, 4> leg_xz{};  // Left X/Z, right X/Z, in meters.
    std::array<double, 2> leg_angle_rad{};
    bool hip_height_valid = false;
    double hip_height_m = 0.0;
    double pitch_rad = 0.0;
    double pitch_rate_rad_s = 0.0;
    std::array<double, 2> theta_rad{};
    bool speed_valid = false;
    double target_speed_m_s = 0.0;
    double estimated_speed_m_s = 0.0;
    bool support_force_valid = false;
    std::array<double, 2> raw_support_force_n{};
    std::array<double, 2> filtered_support_force_n{};
    double liftoff_elapsed_s = 0.0;
    double target_position_m = 0.0;
    double estimated_position_m = 0.0;
    double unclamped_position_error_m = 0.0;  // Estimated minus target.
    std::array<double, 2> longitudinal_leg_force_n{};
    std::optional<RecoveryObservation> recovery{};
    std::optional<std::uint8_t> jump_phase{};
    std::uint8_t gimbal_recovery_mode = 0;
};

struct ControlOutput {
    // Wheel commands use body coordinates. B/D commands use motor coordinates.
    ChassisOutput chassis;
    // Use this cycle's idle command when the corresponding primary mode is kNone.
    ChassisOutput chassis_idle;
    ChassisObservation observation;
    // Empty while gimbal control is unavailable.
    std::optional<GimbalOutput> gimbal;
};

}  // namespace dust_control::control
