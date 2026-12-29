/* SPDX-License-Identifier: Apache-2.0 */
#include "chassis_config.h"

#include <cmath>
#include <stdexcept>
namespace dust_control::chassis {
bool ChassisConfig::IsSupportForceLegLengthTrusted(double length) const {
    return std::isfinite(length) && length >= liftoff_min_leg_length_m &&
           (!liftoff_max_leg_length_m || length <= *liftoff_max_leg_length_m);
}

void ValidateChassisConfig(const ChassisConfig& config) {
    ValidateBodyMotionParameters(config.motion_estimation);
    if (config.forward_acceleration_axis < -1 ||
        config.forward_acceleration_axis > 2 ||
        !std::isfinite(config.forward_acceleration_sign) ||
        std::abs(config.forward_acceleration_sign) != 1.0 ||
        !std::isfinite(config.acceleration_max_yaw_rate) ||
        config.acceleration_max_yaw_rate <= 0.) {
        throw std::runtime_error("Invalid motion_estimation IMU calibration");
    }
    if (!std::isfinite(config.joint_b_zero_offset)) {
        throw std::runtime_error(
            "Invalid chassis parameter: mechanics.joint_b_zero_offset_rad");
    }
    if (!std::isfinite(config.joint_d_zero_offset)) {
        throw std::runtime_error(
            "Invalid chassis parameter: mechanics.joint_d_zero_offset_rad");
    }
    if (!std::isfinite(config.wheel_reduction) ||
        config.wheel_reduction <= 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: mechanics.wheel_reduction");
    }
    if (!std::isfinite(config.wheel_radius) || config.wheel_radius <= 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: mechanics.wheel_radius_m");
    }
    if (!std::isfinite(config.half_wheel_track) ||
        config.half_wheel_track <= 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: mechanics.half_wheel_track_m");
    }
    if (!std::isfinite(config.robot_mass) || config.robot_mass <= 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: mechanics.robot_mass_kg");
    }
    if (!std::isfinite(config.theta_balance_bias_deg) ||
        config.theta_balance_bias_deg < -90.0 ||
        config.theta_balance_bias_deg > 90.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: balance.theta_bias_deg");
    }
    if (config.lqr_roll_sign != 1.0 && config.lqr_roll_sign != -1.0) {
        throw std::runtime_error("balance.lqr.roll_sign must be +1 or -1");
    }
    // 增益对应固定质量/轮径/轮距及 CSV；不允许悄悄使用另一台机器的增益。
    if (
        (std::abs(config.robot_mass - 16.631) > 1e-8 ||
         std::abs(config.wheel_radius - 0.058) > 1e-8 ||
         std::abs(config.wheel_reduction - 15.764705882352942) > 1e-8 ||
         std::abs(config.half_wheel_track - 0.215) > 1e-8 ||
         std::abs(config.support_wheel_mass - 0.6) > 1e-8)) {
        throw std::runtime_error(
            "LQR configuration does not match generated model/range");
    }
    if (!std::isfinite(config.remote_deadband) ||
        config.remote_deadband < 0.0 || config.remote_deadband > 0.99) {
        throw std::runtime_error(
            "Invalid chassis parameter: balance.remote_deadband");
    }
    if (!std::isfinite(config.min_commanded_leg_length) ||
        config.min_commanded_leg_length <= 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: balance.min_leg_length_m");
    }
    if (!std::isfinite(config.max_commanded_leg_length) ||
        config.max_commanded_leg_length <= 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: balance.max_leg_length_m");
    }
    if (!std::isfinite(config.max_body_speed) || config.max_body_speed <= 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: balance.max_body_speed_mps");
    }
    if (!std::isfinite(config.body_acceleration_limit) ||
        config.body_acceleration_limit < 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: balance.body_acceleration_limit_mps2");
    }
    if (!std::isfinite(config.post_climb_leg_length) ||
        config.post_climb_leg_length <= 0.0) {
        throw std::invalid_argument(
            "Invalid chassis parameter: balance.post_climb_leg_length_m");
    }
    if (!std::isfinite(config.max_turn_wheel_speed) ||
        config.max_turn_wheel_speed <= 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: balance.max_turn_wheel_speed_mps");
    }
    if (!std::isfinite(config.turn_acceleration_limit) ||
        config.turn_acceleration_limit < 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: balance.turn_acceleration_limit_mps2");
    }
    if (!std::isfinite(config.turn_torque_limit) ||
        config.turn_torque_limit < 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: balance.turn_torque_limit_nm");
    }
    if (!std::isfinite(config.gimbal_follow_yaw_zero_rad) ||
        !std::isfinite(config.gimbal_follow_yaw_sign) ||
        std::abs(config.gimbal_follow_yaw_sign) != 1.0 ||
        !std::isfinite(config.gimbal_follow_kp) ||
        config.gimbal_follow_kp < 0.0 ||
        !std::isfinite(config.gimbal_follow_max_yaw_rate) ||
        config.gimbal_follow_max_yaw_rate < 0.0 ||
        !std::isfinite(config.gimbal_follow_deadband_rad) ||
        config.gimbal_follow_deadband_rad < 0.0 ||
        config.gimbal_follow_deadband_rad >= 1.0) {
        throw std::invalid_argument(
            "Invalid chassis parameter: balance.gimbal_follow");
    }
    if (!std::isfinite(config.roll_compensation_kp) ||
        config.roll_compensation_kp < 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: "
            "balance.roll_compensation_kp_n_per_rad");
    }
    if (!std::isfinite(config.roll_compensation_force_limit) ||
        config.roll_compensation_force_limit < 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: "
            "balance.roll_compensation_force_limit_n");
    }
    if (!std::isfinite(config.single_support_roll_force_limit) ||
        config.single_support_roll_force_limit < 0.0) {
        throw std::invalid_argument(
            "Invalid chassis parameter: balance.single_support_roll_force_limit_n");
    }
    if (!std::isfinite(config.joint_torque_limit) ||
        config.joint_torque_limit < 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: actuator.joint_torque_limit_nm");
    }
    if (!std::isfinite(config.liftoff_min_leg_length_m) ||
        config.liftoff_min_leg_length_m <= 0.0 ||
        (config.liftoff_max_leg_length_m &&
         (!std::isfinite(*config.liftoff_max_leg_length_m) ||
          *config.liftoff_max_leg_length_m <= config.liftoff_min_leg_length_m))) {
        throw std::invalid_argument("Invalid chassis parameters: flight liftoff leg length bounds");
    }
    if (!std::isfinite(config.tilt_cutoff_deg) ||
        config.tilt_cutoff_deg < 0.0 || config.tilt_cutoff_deg > 180.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: safety.tilt_cutoff_deg");
    }
    if (const auto limit = config.flight_return_max_height_difference_m;
        limit && (!std::isfinite(*limit) || *limit <= 0.0)) {
        throw std::invalid_argument(
            "Invalid chassis parameter: flight.return_max_height_difference_m");
    }
    if (!std::isfinite(config.length_ab) || config.length_ab <= 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: mechanics.leg_geometry_m.ab");
    }
    if (!std::isfinite(config.length_bc) || config.length_bc <= 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: mechanics.leg_geometry_m.bc");
    }
    if (!std::isfinite(config.length_cd) || config.length_cd <= 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: mechanics.leg_geometry_m.cd");
    }
    if (!std::isfinite(config.length_ad) || config.length_ad <= 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: mechanics.leg_geometry_m.ad");
    }
    if (!std::isfinite(config.length_ag) || config.length_ag <= 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: mechanics.leg_geometry_m.ag");
    }
    if (!std::isfinite(config.length_gh) || config.length_gh <= 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: mechanics.leg_geometry_m.gh");
    }
    if (!std::isfinite(config.default_leg_length) ||
        config.default_leg_length <= 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: stool.target_leg_length_m");
    }
    if (!std::isfinite(config.joint_position_kp) ||
        config.joint_position_kp < 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: stool.joint_position_kp");
    }
    if (!std::isfinite(config.joint_position_max_speed) ||
        config.joint_position_max_speed <= 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: stool.joint_position_max_speed_rad_s");
    }
    if (!std::isfinite(config.joint_speed_kp) || config.joint_speed_kp < 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: stool.joint_speed_kp");
    }
    if (!std::isfinite(config.gas_spring_left_force) ||
        config.gas_spring_left_force < 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: gas_spring.left_spring_force_n");
    }
    if (!std::isfinite(config.gas_spring_right_force) ||
        config.gas_spring_right_force < 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: gas_spring.right_spring_force_n");
    }
    if (!std::isfinite(config.gas_spring_left_stiffness) ||
        config.gas_spring_left_stiffness < 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: "
            "gas_spring.left_spring_stiffness_n_per_m");
    }
    if (!std::isfinite(config.gas_spring_right_stiffness) ||
        config.gas_spring_right_stiffness < 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: "
            "gas_spring.right_spring_stiffness_n_per_m");
    }
    if (!std::isfinite(config.gas_spring_left_reference_length) ||
        config.gas_spring_left_reference_length < 0.0 ||
        (config.gas_spring_left_stiffness > 0.0 &&
         config.gas_spring_left_reference_length <= 0.0)) {
        throw std::runtime_error(
            "Invalid chassis parameter: "
            "gas_spring.left_spring_reference_length_m");
    }
    if (!std::isfinite(config.gas_spring_right_reference_length) ||
        config.gas_spring_right_reference_length < 0.0 ||
        (config.gas_spring_right_stiffness > 0.0 &&
         config.gas_spring_right_reference_length <= 0.0)) {
        throw std::runtime_error(
            "Invalid chassis parameter: "
            "gas_spring.right_spring_reference_length_m");
    }
    if (!std::isfinite(config.gas_spring_upper_along_ag)) {
        throw std::runtime_error(
            "Invalid chassis parameter: gas_spring.spring_upper_along_ag_m");
    }
    if (!std::isfinite(config.gas_spring_left_upper_offset)) {
        throw std::runtime_error(
            "Invalid chassis parameter: gas_spring.left_spring_upper_offset_m");
    }
    if (!std::isfinite(config.gas_spring_right_upper_offset)) {
        throw std::runtime_error(
            "Invalid chassis parameter: "
            "gas_spring.right_spring_upper_offset_m");
    }
    if (!std::isfinite(config.gas_spring_lower_distance) ||
        config.gas_spring_lower_distance < 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: gas_spring.spring_lower_distance_m");
    }
    if (!std::isfinite(config.support_wheel_mass) ||
        config.support_wheel_mass < 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: support_force_estimator.wheel_mass_kg");
    }
    if (!std::isfinite(config.flight_airborne_push_force) ||
        config.flight_airborne_push_force < 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: flight.airborne_push_force_n");
    }
    if (!std::isfinite(config.jump_thrust_torque) ||
        config.jump_thrust_torque < 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: jump.thrust_torque_nm");
    }
    if (!std::isfinite(config.jump_thrust_exit_leg_length) ||
        config.jump_thrust_exit_leg_length <= 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: jump.thrust_exit_leg_length_m");
    }
    if (!std::isfinite(config.jump_air_retract_leg_length) ||
        config.jump_air_retract_leg_length <= 0.0 ||
        config.jump_air_retract_leg_length >= config.jump_thrust_exit_leg_length) {
        throw std::runtime_error(
            "Invalid chassis parameter: jump.air_retract_leg_length_m");
    }
    if (!std::isfinite(config.jump_thrust_pitch_wheel_feedforward_nm) ||
        std::abs(config.jump_thrust_pitch_wheel_feedforward_nm) >
            chassis_config::kWheelTorqueLimit) {
        throw std::runtime_error("Invalid chassis parameter: jump.thrust_pitch_wheel_feedforward_nm");
    }
    if (const auto feedforward = config.jump_stationary_thrust_pitch_wheel_feedforward_nm;
        feedforward && (!std::isfinite(*feedforward) ||
                        std::abs(*feedforward) > chassis_config::kWheelTorqueLimit)) {
        throw std::runtime_error(
            "Invalid chassis parameter: jump.stationary_thrust_pitch_wheel_feedforward_nm");
    }
    if (!std::isfinite(config.jump_air_retract_rate_tracking) ||
        config.jump_air_retract_rate_tracking < 0.0 ||
        config.jump_air_retract_rate_tracking > 1.0) {
        throw std::runtime_error("Invalid chassis parameter: jump.air_retract_rate_tracking");
    }
    if (!std::isfinite(config.jump_precompress_speed_retention) ||
        config.jump_precompress_speed_retention < 0.0 ||
        config.jump_precompress_speed_retention > 1.0) {
        throw std::runtime_error("Invalid chassis parameter: jump.precompress_speed_retention");
    }
    if (const auto retention = config.jump_precompress_high_speed_retention;
        retention && (!std::isfinite(*retention) ||
                      *retention < config.jump_precompress_speed_retention ||
                      *retention > 1.0)) {
        throw std::runtime_error("Invalid chassis parameter: jump.precompress_high_speed_retention");
    }
    if (!std::isfinite(config.jump_landing_pitch_feedback_scale) ||
        config.jump_landing_pitch_feedback_scale < 0.0 ||
        config.jump_landing_pitch_feedback_scale > 1.0) {
        throw std::runtime_error("Invalid chassis parameter: jump.landing_pitch_feedback_scale");
    }
    if (const auto scale = config.jump_stationary_landing_pitch_feedback_scale;
        scale && (!std::isfinite(*scale) || *scale < 0.0 || *scale > 1.0)) {
        throw std::runtime_error("Invalid chassis parameter: jump.stationary_landing_pitch_feedback_scale");
    }
    if (const auto weight = config.jump_landing_support_weight_fraction;
        weight && (!std::isfinite(*weight) || *weight <= 0.0 || *weight > 1.0 ||
                   !config.jump_landing_leg_length)) {
        throw std::runtime_error("Invalid chassis parameter: jump.landing_support_weight_fraction");
    }
    if (const auto weight = config.jump_landing_grounded_support_weight_fraction;
        weight && (!std::isfinite(*weight) || *weight <= 0.0 || *weight > 1.0 ||
                   !config.jump_landing_leg_length)) {
        throw std::runtime_error("Invalid chassis parameter: jump.landing_grounded_support_weight_fraction");
    }
    if (!std::isfinite(config.jump_landing_neutral_deceleration_mps2) ||
        config.jump_landing_neutral_deceleration_mps2 < 0.0) {
        throw std::runtime_error("Invalid chassis parameter: jump.landing_neutral_deceleration_mps2");
    }
    if (!std::isfinite(config.jump_landing_position_ramp_s) ||
        config.jump_landing_position_ramp_s < 0.0) {
        throw std::runtime_error("Invalid chassis parameter: jump.landing_position_ramp_s");
    }
    if (const auto ramp = config.jump_landing_wheel_ramp_s;
        ramp && (!std::isfinite(*ramp) || *ramp <= 0.0)) {
        throw std::runtime_error("Invalid chassis parameter: jump.landing_wheel_ramp_s");
    }
    if (const auto force = config.jump_touchdown_support_n;
        force && (!std::isfinite(*force) || *force <= 0.0)) {
        throw std::runtime_error("Invalid chassis parameter: jump.touchdown_support_n");
    }
    if (const auto length = config.jump_landing_leg_length;
        length && (!std::isfinite(*length) ||
                   !config.IsSupportForceLegLengthTrusted(*length))) {
        throw std::runtime_error("Invalid chassis parameter: jump.landing_leg_length_m");
    }
    if (!std::isfinite(config.leg_length_kp) || config.leg_length_kp < 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: vmc.leg_length_kp");
    }
    if (!std::isfinite(config.leg_length_ki) || config.leg_length_ki < 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: vmc.leg_length_ki");
    }
    if (!std::isfinite(config.leg_length_kd) || config.leg_length_kd < 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: vmc.leg_length_kd");
    }
    if (!std::isfinite(config.integral_force_limit) ||
        config.integral_force_limit < 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: vmc.integral_force_limit_n");
    }
    if (!std::isfinite(config.force_limit) || config.force_limit < 0.0) {
        throw std::runtime_error(
            "Invalid chassis parameter: vmc.force_limit_n");
    }
    if (!std::isfinite(config.left_leg_angle_offset)) {
        throw std::runtime_error(
            "Invalid chassis parameter: hardware.left.leg_angle_offset_rad");
    }
    if (!std::isfinite(config.right_leg_angle_offset)) {
        throw std::runtime_error(
            "Invalid chassis parameter: hardware.right.leg_angle_offset_rad");
    }
    if (config.min_commanded_leg_length >= config.max_commanded_leg_length ||
        config.default_leg_length < config.min_commanded_leg_length ||
        config.default_leg_length > config.max_commanded_leg_length ||
        config.gas_spring_lower_distance > config.length_gh ||
        !std::isfinite(config.max_yaw_rate()) ||
        !std::isfinite(config.yaw_acceleration_limit())) {
        throw std::runtime_error(
            "Inconsistent chassis dimensions or operating limits");
    }
}
}  // namespace dust_control::chassis
