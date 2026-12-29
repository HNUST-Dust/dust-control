/*
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>

#include "chassis/estimation/body_motion_estimator.h"

namespace dust_control::chassis::chassis_config {
// 多个底盘模块共用的物理量、坐标约定及关节控制限值。
inline constexpr double kGravity = 9.80665;
inline constexpr double kLegLengthCommandRate = 0.24;
inline constexpr double kYawTrackingErrorLimitDeg = 45.0;
inline constexpr double kJointPositionKi = 0.0;
inline constexpr double kJointSpeedKi = 0.0;
inline constexpr double kJointIntegralTorqueLimit = 20.0;
inline constexpr double kJointTorqueMax = 54.0;
inline constexpr int kLeftKinematicBranch = 1;
inline constexpr double kLeftLegCoordinateSign = -1.0;
inline constexpr double kLeftWheelFeedbackSign = 1.0;
inline constexpr double kLeftVmcTorqueSign = -1.0;
inline constexpr int kRightKinematicBranch = -1;
inline constexpr double kRightLegCoordinateSign = 1.0;
inline constexpr double kRightWheelFeedbackSign = -1.0;
inline constexpr double kRightVmcTorqueSign = 1.0;

inline constexpr uint64_t kControlPeriodNs = 1000000;
inline constexpr double kDefaultDt =
    static_cast<double>(kControlPeriodNs) / 1e9;

struct LegHardwareMap {
    int kinematic_branch;
    double leg_angle_offset;
    double leg_coordinate_sign;
    double wheel_feedback_sign;
    double vmc_torque_sign;
};

inline constexpr double kTwoPi = 6.28318530717958647692;
inline constexpr double kDegToRad = 0.01745329251994329577;
inline constexpr double kDpsToRadPerSec = kDegToRad;
inline constexpr double kRpmToRadPerSec = 0.10471975511965977;
inline constexpr double kYawTrackingErrorLimit =
    kYawTrackingErrorLimitDeg * kDegToRad;
// 离线控制器的默认轮力矩预算；正式运行由设备层注入实际协议限值。
inline constexpr double kWheelTorqueLimit = 4.748985507246377;

}  // namespace dust_control::chassis::chassis_config

namespace dust_control::chassis {
// 启动时加载后按值复制给使用者，控制周期不读 YAML、不访问全局可变配置。
struct ChassisConfig {
    BodyMotionParameters motion_estimation;
    // -1 disables uncalibrated forward acceleration; otherwise raw HI91 axis
    // 0..2. Selected/signed axis must align with BODY forward, with pitch
    // convention verified.
    int forward_acceleration_axis = -1;
    double forward_acceleration_sign = 1.0;
    bool forward_acceleration_fusion_enabled = true;
    // Scalar forward model omits lateral-velocity and IMU lever-arm spin terms.
    double acceleration_max_yaw_rate =
        0.5;  // rad/s, outside: wheel-only estimation
    double joint_b_zero_offset = 0.0;
    double joint_d_zero_offset = 3.141592653589793;
    double wheel_reduction = 15.764705882352942;
    double wheel_radius = 0.058;
    double half_wheel_track = 0.215;
    double robot_mass = 16.631;
    double theta_balance_bias_deg = 5.0;
    // 平衡控制固定使用14状态模型；保留IMU roll方向标定。
    double lqr_roll_sign = 1.0;
    double remote_deadband = 0.05;
    double min_commanded_leg_length = 0.15;
    double max_commanded_leg_length = 0.33;
    double post_climb_leg_length = 0.24;
    double max_body_speed = 1.6;
    double body_acceleration_limit = 0.8;
    double max_turn_wheel_speed = 2.7;
    double turn_acceleration_limit = 1.5;
    double turn_torque_limit = 1.2;
    double gimbal_follow_yaw_zero_rad = 0.0;
    double gimbal_follow_yaw_sign = 1.0;
    double gimbal_follow_kp = 3.0;
    double gimbal_follow_max_yaw_rate = 4.5;
    double gimbal_follow_deadband_rad = 0.03;
    double roll_compensation_kp = 80.0;
    double roll_compensation_force_limit = 20.0;
    double single_support_roll_force_limit = 0.0;
    double joint_torque_limit = 54.0;
    double tilt_cutoff_deg = 75.0;
    // 仅用于架空台架辨识：平衡/腾空/跳跃状态下轮电机强制零力矩，腿部控制不变。
    bool suspended_wheel_output_disabled = false;
    double liftoff_min_leg_length_m = 0.17;
    std::optional<double> liftoff_max_leg_length_m;
    bool IsSupportForceLegLengthTrusted(double length) const;
    double length_ab = 0.0945;
    double length_bc = 0.1125;
    double length_cd = 0.116;
    double length_ad = 0.09;
    double length_ag = 0.21;
    double length_gh = 0.25;
    // 使能后的平衡默认腿长，配置键为 stool.target_leg_length_m。
    double default_leg_length = 0.15;
    double joint_position_kp = 20.0;
    double joint_position_max_speed = 44.0;
    double joint_speed_kp = 4.0;
    double gas_spring_left_force = 300.0;
    double gas_spring_right_force = 300.0;
    double gas_spring_left_stiffness = 0.0;
    double gas_spring_right_stiffness = 0.0;
    double gas_spring_left_reference_length = 0.0;
    double gas_spring_right_reference_length = 0.0;
    double gas_spring_upper_along_ag = 0.01315673;
    double gas_spring_left_upper_offset = 0.04303371;
    double gas_spring_right_upper_offset = -0.04303371;
    double gas_spring_lower_distance = 0.0505;
    double support_wheel_mass = 0.6;
    double flight_airborne_push_force = 80.0;
    bool flight_single_support_roll_enabled = false;
    bool flight_roll_use_joint_torque_limit = false;
    bool flight_step_down_leg_coordination_enabled = false;
    std::optional<double> flight_return_max_height_difference_m;
    bool flight_return_requires_stable_landing = false;
    double jump_thrust_torque = 30.0;
    double jump_thrust_exit_leg_length = 0.33;
    double jump_air_retract_leg_length = 0.16;
    double jump_air_retract_rate_tracking = 0.0;
    std::optional<double> jump_landing_leg_length;
    std::optional<double> jump_landing_support_weight_fraction;
    std::optional<double> jump_landing_grounded_support_weight_fraction;
    std::optional<double> jump_landing_wheel_ramp_s;
    bool jump_latch_position_at_takeoff = false;
    double jump_landing_position_ramp_s = 0.0;
    double jump_landing_neutral_deceleration_mps2 = 0.0;
    std::optional<double> jump_touchdown_support_n;
    double jump_precompress_speed_retention = 0.0;
    std::optional<double> jump_precompress_high_speed_retention;
    double jump_landing_pitch_feedback_scale = 0.0;
    std::optional<double> jump_stationary_landing_pitch_feedback_scale;
    double jump_thrust_pitch_wheel_feedforward_nm = 0.0;
    std::optional<double> jump_stationary_thrust_pitch_wheel_feedforward_nm;
    double leg_length_kp = 600.0;
    double leg_length_ki = 100.0;
    double leg_length_kd = 120.0;
    double integral_force_limit = 60.0;
    double force_limit = 200.0;
    double left_leg_angle_offset = -0.036063;
    double right_leg_angle_offset = -3.12101;
    double max_yaw_rate() const {
        return max_turn_wheel_speed / half_wheel_track;
    }
    double yaw_acceleration_limit() const {
        return turn_acceleration_limit / half_wheel_track;
    }
    double theta_balance_bias() const {
        return theta_balance_bias_deg * chassis_config::kDegToRad;
    }
    chassis_config::LegHardwareMap leg_hardware(bool right) const {
        using namespace chassis_config;
        return right
                   ? LegHardwareMap{kRightKinematicBranch,
                                    right_leg_angle_offset,
                                    kRightLegCoordinateSign,
                                    kRightWheelFeedbackSign,
                                    kRightVmcTorqueSign}
                   : LegHardwareMap{kLeftKinematicBranch, left_leg_angle_offset,
                                    kLeftLegCoordinateSign,
                                    kLeftWheelFeedbackSign, kLeftVmcTorqueSign};
    }
};
void ValidateChassisConfig(const ChassisConfig& config);
ChassisConfig LoadChassisConfig(const std::string& file);
}  // namespace dust_control::chassis
