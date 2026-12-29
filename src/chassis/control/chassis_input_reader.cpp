/* SPDX-License-Identifier: Apache-2.0 */

#include "chassis/control/chassis_input_reader.h"

#include <cmath>

#include "chassis/balance/balance_lqr.h"
#include "chassis_config.h"
#include "chassis/leg/leg_joint_coordinates.h"
#include "chassis/leg/leg_kinematics.h"

namespace dust_control::chassis {
using namespace chassis_config;

void ChassisInputReader::Read(const ControllerInputs &sources,
                              ChassisCycleInput &input, uint64_t now_us,
                              double dt, bool arm_complete) {
    input.dt = dt;

    // 内部反馈槽位固定为：左轮、右轮、左 B/D、右 B/D，与 YAML 排列无关。
    // CAN 总线及 ID 由设备层按 YAML 路由，控制层只读取物理反馈。
    const auto &motors = sources.motors;
    const SidePair<JointPair<dust_control::devices::MotorFeedback>> joints = {
        {motors[2], motors[3]}, {motors[4], motors[5]}};

    // sequence 用于区分新样本和通道中残留的旧值。
    input.remote = {};
    input.remote = sources.remote;
    if (input.remote.sequence != 0U &&
        input.remote.sequence != last_remote_sequence_) {
        last_remote_sequence_ = input.remote.sequence;
        last_remote_update_us_ = now_us;
    }

    input.remote_age_ms =
        last_remote_sequence_ != 0U
            ? static_cast<uint32_t>((now_us - last_remote_update_us_) / 1000)
            : UINT32_MAX;
    input.remote_fresh =
        last_remote_sequence_ != 0U && now_us >= last_remote_update_us_ &&
        now_us - last_remote_update_us_ <= deadlines_.remote_us;
    input.requested_enable = input.remote_fresh && input.remote.robot_enable;
    input.gimbal_available = sources.gimbal_available;
    input.gimbal_yaw_valid =
        sources.gimbal_yaw_valid && std::isfinite(sources.gimbal_yaw_rad);
    input.gimbal_yaw_rad = input.gimbal_yaw_valid ? sources.gimbal_yaw_rad : 0.0;

    dust_control::devices::ImuSample new_imu = {};
    new_imu = sources.imu;
    if (new_imu.sequence != 0U) {
        input.imu = new_imu;
        if (input.imu.sequence != last_imu_sequence_) {
            last_imu_sequence_ = input.imu.sequence;
        }
    }

    // 本周期使用调用方提供的单调时间，所有设备年龄基于同一份冻结快照计算。
    const uint64_t feedback_now_us = now_us;
    input.imu_age_us =
        input.imu.valid && input.imu.precise_timestamp_us <= feedback_now_us
            ? feedback_now_us - input.imu.precise_timestamp_us
            : UINT64_MAX;
    input.imu_fresh = input.imu.valid && last_imu_sequence_ != 0U &&
                      input.imu_age_us <= deadlines_.hi91_us;

    const auto frame_age_us =
        [feedback_now_us](const dust_control::devices::MotorFeedback &frame) {
            if (!frame.valid || frame.precise_timestamp_us > feedback_now_us) {
                return UINT32_MAX;
            }
            const uint64_t age_us =
                feedback_now_us - frame.precise_timestamp_us;
            return age_us > UINT32_MAX ? UINT32_MAX
                                       : static_cast<uint32_t>(age_us);
        };
    for (unsigned i = 0; i < motors.size(); ++i) {
        input.motor_feedback_age_us[i] = frame_age_us(motors[i]);
    }
    input.motor_stale_mask = 0U;
    for (size_t i = 0; i < motors.size(); ++i) {
        if (input.motor_feedback_age_us[i] > deadlines_.motors[i]) {
            input.motor_stale_mask |= static_cast<uint8_t>(1U << i);
        }
    }
    const bool motors_fresh = input.motor_stale_mask == 0;

    // 正运动学输出统一采用校准后的左右腿坐标。
    input.leg = {};
    SidePair<bool> leg_valid;
    const auto update_leg_kinematics = [&](Side side) {
        const LegHardwareMap &hardware =
            config_.leg_hardware(side == Side::kRight);
        const auto &feedback = joints.Get(side);
        LegKinematics &leg = input.leg.Get(side);
        bool &valid = leg_valid.Get(side);
        if (!feedback.b.valid || !feedback.d.valid) {
            return;
        }
        valid = ComputeLegKinematics(
            feedback.d.position_rad, feedback.b.position_rad,
            feedback.d.velocity_rad_s, feedback.b.velocity_rad_s,
            hardware.kinematic_branch, leg, config_);
        if (valid) {
            leg.angle = CalibratedLegAngle(leg.angle, hardware);
            leg.angle_rate *= hardware.leg_coordinate_sign;
        }
    };

    update_leg_kinematics(Side::kLeft);
    update_leg_kinematics(Side::kRight);

    input.feedback_invalid_mask = static_cast<uint8_t>(
        (input.motor_stale_mask ? 1U : 0U) | (!input.imu_fresh ? 2U : 0U) |
        (!leg_valid.left ? 4U : 0U) | (!leg_valid.right ? 8U : 0U));
    input.feedback_valid =
        motors_fresh && input.imu_fresh && leg_valid.left && leg_valid.right;
    input.wheel_current_feedback_raw = {double(motors[0].raw_current), double(motors[1].raw_current)};
    input.wheel_motor_speed_rpm.left = motors[0].speed_rpm;
    input.wheel_motor_speed_rpm.right = motors[1].speed_rpm;
    input.dm_ready = motors[2].enabled && motors[3].enabled &&
                     motors[4].enabled && motors[5].enabled;
    input.arm_complete = arm_complete;

    input.pitch = input.imu_fresh
                      ? static_cast<double>(input.imu.pitch_deg) * kDegToRad
                      : 0.0;
    input.pitch_rate =
        input.imu_fresh ? static_cast<double>(input.imu.pitch_rate_rad_s) : 0.0;
    input.roll = input.imu_fresh
                     ? static_cast<double>(input.imu.roll_deg) * kDegToRad
                     : 0.0;
    input.roll_rate =
        input.imu_fresh ? static_cast<double>(input.imu.roll_rate_rad_s) : 0.0;
    input.forward_acceleration_sample_valid = false;
    input.forward_acceleration_valid = false;
    input.forward_acceleration_mps2 = 0.;
    if (config_.forward_acceleration_axis >= 0 && input.imu_fresh) {
        // Match the LQR forward-speed coordinate, not an assumed IMU body X.
        // On the calibrated HI91 axis, static specific force is +g*sin(pitch).
        // Remove that projection; dynamic logs independently verify the sign.
        input.forward_acceleration_mps2 =
            kGravity *
            (config_.forward_acceleration_sign *
                 input.imu.accel_g[config_.forward_acceleration_axis] -
             std::sin(input.pitch));
        input.forward_acceleration_sample_valid =
            std::isfinite(input.forward_acceleration_mps2);
        input.forward_acceleration_valid = input.forward_acceleration_sample_valid &&
            std::abs(input.imu.yaw_rate_rad_s) <= config_.acceleration_max_yaw_rate;
    }
    input.theta = {};
    input.theta_rate = {};
    input.common_theta = 0.0;
    input.common_theta_rate = 0.0;
    if (input.feedback_valid) {
        // 论文坐标满足 alpha = theta + pitch，因此 theta = alpha - pitch。
        input.theta.left =
            std::remainder(input.leg.left.angle - input.pitch, kTwoPi);
        input.theta.right =
            std::remainder(input.leg.right.angle - input.pitch, kTwoPi);
        input.theta_rate.left = input.leg.left.angle_rate - input.pitch_rate;
        input.theta_rate.right = input.leg.right.angle_rate - input.pitch_rate;
        input.common_theta = std::remainder(
            0.5 * (input.leg.left.angle + input.leg.right.angle) - input.pitch,
            kTwoPi);
        input.common_theta_rate =
            0.5 * (input.leg.left.angle_rate + input.leg.right.angle_rate) -
            input.pitch_rate;
    }

    for (Side side : {Side::kLeft, Side::kRight}) {
        for (Joint joint : {Joint::kB, Joint::kD}) {
            const auto &feedback = joints.Get(side).Get(joint);
            input.joint_position.Get(side).Get(joint) = feedback.position_rad;
            input.joint_velocity.Get(side).Get(joint) = feedback.velocity_rad_s;
            input.joint_torque_feedback.Get(side).Get(joint) =
                feedback.torque_nm;
        }
    }
    const auto height = EstimateFlatGroundHipHeight(input, config_);
    input.hip_height_valid = height.valid;
    input.hip_height_m = height.height_m;
    input.hip_height_rate_m_s = height.rate_m_s;
    input.flat_ground_mismatch_m = height.ground_mismatch_m;
    input.hip_height_side_m = {
        config_.wheel_radius + height.vertical_projection.left,
        config_.wheel_radius + height.vertical_projection.right};
}

}  // namespace dust_control::chassis
