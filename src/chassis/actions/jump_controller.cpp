/* SPDX-License-Identifier: Apache-2.0 */
#include "chassis/actions/jump_controller.h"

#include <algorithm>
#include <cmath>

#include "chassis_config.h"
#include "chassis/leg/leg_vmc.h"
#include "chassis/balance/lqr_action_gain.h"

namespace {
// 本模块使用的固定算法参数，调整时与对应控制逻辑一起审查。
constexpr double kJumpPrecompressLegLength = 0.15;
constexpr double kJumpPrecompressLengthTolerance = 0.01;
constexpr double kJumpPrecompressSpeedTolerance = 0.2;
constexpr uint32_t kJumpPrecompressTimeoutMs = 200;
constexpr double kJumpJointBThrustSign = 1;
constexpr double kJumpJointDThrustSign = -1;
constexpr uint32_t kJumpThrustTimeoutMs = 300;
constexpr double kJumpThrustWheelBlendStart = 0.230;
constexpr double kJumpThrustWheelBlendFull = 0.265;
constexpr double kJumpThrustWheelMaxInitialPitchDeg = 2.0;
constexpr double kJumpThrustWheelMaxInitialPitchRateDegS = 10.0;
constexpr double kJumpStationaryMaxWheelSpeedMps = 0.08;
constexpr double kJumpAirRetractRate = 2.5;
constexpr double kJumpAirRetractRateTrackingTimeS = 0.10;
constexpr double kJumpAirRetractGravityFeedforward = -12.0;
constexpr double kJumpAirRetractLengthTolerance = 0.01;
constexpr uint32_t kJumpAirRetractHoldMs = 100;
constexpr uint32_t kJumpAirRetractTimeoutMs = 500;
constexpr uint32_t kJumpTotalTimeoutMs = 2000;
}  // namespace

namespace dust_control::chassis {
namespace {
using namespace chassis_config;
constexpr size_t kStateCount = 10U;
constexpr size_t kOutputCount = 4U;
constexpr size_t kLeftTheta = 4U;
constexpr size_t kLeftThetaRate = 5U;
constexpr size_t kRightTheta = 6U;
constexpr size_t kRightThetaRate = 7U;
constexpr size_t kLeftWheel = 0U;
constexpr size_t kRightWheel = 1U;
constexpr size_t kLeftLegTorque = 2U;
constexpr size_t kRightLegTorque = 3U;

double MoveToward(double value, double target, double maximum_delta) {
    return value + std::clamp(target - value, -maximum_delta, maximum_delta);
}
}  // namespace

void JumpController::Reset() {
    phase_ = JumpPhase::kInit;
    phase_elapsed_s_ = 0.0;
    total_elapsed_s_ = 0.0;
    air_retract_hold_s_ = 0.0;
    theta_reference_ = {};
    yaw_reference_ = 0.0;
    thrust_pitch_wheel_feedforward_nm_ = 0.0;
    landing_pitch_feedback_scale_ = 0.0;
    retract_reference_ = {};
    landing_wheel_support_time_s_ = {};
    airborne_controller_.Reset();
}

void JumpController::EnterPhase(JumpPhase phase,
                                const ChassisCycleInput &input) {
    phase_ = phase;
    phase_elapsed_s_ = 0.0;
    if (phase == JumpPhase::kAirRetract) {
        retract_reference_ = {input.leg.left.length, input.leg.right.length};
        air_retract_hold_s_ = 0.0;
    } else if (phase == JumpPhase::kAir) {
        airborne_controller_.Reset();
    }
}

JumpControllerOutput JumpController::Update(const ChassisCycleInput &input) {
    const double dt = std::clamp(input.dt, 0.0005, 0.01);
    if (phase_ == JumpPhase::kInit) {
        theta_reference_ = {input.theta.left, input.theta.right};
        // Lock the correction at the request edge, before precompression changes the pose.
        const bool steady_pitch =
            std::abs(input.pitch) <= kJumpThrustWheelMaxInitialPitchDeg * kDegToRad &&
            std::abs(input.pitch_rate) <= kJumpThrustWheelMaxInitialPitchRateDegS * kDegToRad;
        const double wheel_speed = std::max(std::abs(input.wheel_motor_speed_rpm.left),
                                            std::abs(input.wheel_motor_speed_rpm.right)) *
            kRpmToRadPerSec * config_.wheel_radius / config_.wheel_reduction;
        const bool stationary =
            std::abs(input.remote.chassis_x) <= config_.remote_deadband &&
            std::abs(input.remote.chassis_rotate) <= config_.remote_deadband &&
            wheel_speed <= kJumpStationaryMaxWheelSpeedMps;
        const double feedforward = stationary
            ? config_.jump_stationary_thrust_pitch_wheel_feedforward_nm.value_or(
                  config_.jump_thrust_pitch_wheel_feedforward_nm)
            : config_.jump_thrust_pitch_wheel_feedforward_nm;
        thrust_pitch_wheel_feedforward_nm_ = steady_pitch ? feedforward : 0.0;
        landing_pitch_feedback_scale_ = stationary
            ? config_.jump_stationary_landing_pitch_feedback_scale.value_or(
                  config_.jump_landing_pitch_feedback_scale)
            : config_.jump_landing_pitch_feedback_scale;
        yaw_reference_ = static_cast<double>(input.imu.yaw_deg) * kDegToRad;
        total_elapsed_s_ = 0.0;
        EnterPhase(JumpPhase::kPreCompress, input);
    }

    total_elapsed_s_ += dt;
    phase_elapsed_s_ += dt;
    JumpControllerOutput output = {};

    // 各阶段先生成本周期输出，再推进阶段；不可按返回 phase 重新计算输出。
    UpdatePhase(input, dt, output);

    if (phase_ != JumpPhase::kReturn && phase_ != JumpPhase::kFailed &&
        total_elapsed_s_ >= static_cast<double>(kJumpTotalTimeoutMs) * 0.001) {
        EnterPhase(JumpPhase::kFailed, input);
    }

    output.phase = phase_;
    output.finished = phase_ == JumpPhase::kReturn;
    output.failed = phase_ == JumpPhase::kFailed;
    return output;
}

void JumpController::UpdatePhase(const ChassisCycleInput &input, double dt,
                                 JumpControllerOutput &output) {
    switch (phase_) {
        case JumpPhase::kPreCompress:
            UpdatePreCompress(input, output);
            break;
        case JumpPhase::kThrust:
            UpdateThrust(input, output.control);
            break;
        case JumpPhase::kAirRetract:
            UpdateAirRetract(input, dt, output.control);
            break;
        case JumpPhase::kAir: {
            const FlightControllerOutput airborne =
                airborne_controller_.Update(input, true,
                    {config_.jump_landing_leg_length, landing_pitch_feedback_scale_,
                     config_.jump_landing_support_weight_fraction, config_.jump_touchdown_support_n,
                     config_.jump_landing_grounded_support_weight_fraction});
            output.control = airborne.control;
            if (const auto ramp = config_.jump_landing_wheel_ramp_s; ramp && !airborne.failed) {
                const double minimum_force = config_.motion_estimation.contact.contact_on_fraction *
                    config_.robot_mass * chassis_config::kGravity;
                const auto wheel_weight = [&](Side side) {
                    const bool supported = airborne.touched_down.Get(side) &&
                        input.feedback_valid && input.imu_fresh && input.support_force_valid &&
                        config_.IsSupportForceLegLengthTrusted(input.leg.Get(side).length) &&
                        input.measured_support_force_n.Get(side) >= minimum_force;
                    double &elapsed = landing_wheel_support_time_s_.Get(side);
                    elapsed = supported ? std::min(elapsed + dt, *ramp) : 0.0;
                    return elapsed / *ramp;
                };
                output.landing_wheel_weights = {
                    wheel_weight(Side::kLeft), wheel_weight(Side::kRight)};
            }
            if (airborne.failed) {
                EnterPhase(JumpPhase::kFailed, input);
            } else if (airborne.finished) {
                EnterPhase(JumpPhase::kReturn, input);
            }
            break;
        }
        case JumpPhase::kInit:
        case JumpPhase::kReturn:
        case JumpPhase::kFailed:
            break;
    }
}

void JumpController::UpdatePreCompress(const ChassisCycleInput &input,
                                       JumpControllerOutput &output) {
    const double precompress_length =
        std::clamp(kJumpPrecompressLegLength, config_.min_commanded_leg_length,
                   config_.max_commanded_leg_length);
    // 即使本周期末切换到推力，也保留本周期的预压缩请求。
    output.precompress_leg_length = precompress_length;
    const auto ready = [&](Side side) {
        const LegKinematics &leg = input.leg.Get(side);
        return std::abs(leg.length - precompress_length) <=
                   kJumpPrecompressLengthTolerance &&
               std::abs(leg.length_rate) <= kJumpPrecompressSpeedTolerance;
    };
    if ((ready(Side::kLeft) && ready(Side::kRight)) ||
        phase_elapsed_s_ >=
            static_cast<double>(kJumpPrecompressTimeoutMs) * 0.001) {
        EnterPhase(JumpPhase::kThrust, input);
    }
}

void JumpController::UpdateThrust(const ChassisCycleInput &input,
                                  ChassisControlOutput &output) {
    output.bypass_gas_spring_compensation = true;
    double actuator[kOutputCount] = {};
    ComputeAttitudeControl(input, actuator);
    const double shortest_leg = std::min(input.leg.left.length, input.leg.right.length);
    const double blend = std::clamp(
        (shortest_leg - kJumpThrustWheelBlendStart) /
            (kJumpThrustWheelBlendFull - kJumpThrustWheelBlendStart), 0.0, 1.0);
    const double wheel_feedforward = blend * thrust_pitch_wheel_feedforward_nm_;
    output.physical_wheel_torque = {actuator[kLeftWheel] + wheel_feedforward,
                                    actuator[kRightWheel] + wheel_feedforward};
    ComputeVmcLeg(input, Side::kLeft, input.leg.left.length, 0.0, 0.0,
                  actuator[kLeftLegTorque], output);
    ComputeVmcLeg(input, Side::kRight, input.leg.right.length, 0.0, 0.0,
                  actuator[kRightLegTorque], output);
    for (Side side : {Side::kLeft, Side::kRight}) {
        JointPair<double> &torque = output.joint_torque.Get(side);
        // 左右五连杆互为镜像，需在各自运动学分支应用配置的关节方向，
        // 使正跳跃力矩伸展双腿，而非只伸展左腿。
        const double mirror_sign = static_cast<double>(
            config_.leg_hardware(side == Side::kRight).kinematic_branch);
        torque.b =
            std::clamp(torque.b + mirror_sign * kJumpJointBThrustSign *
                                      config_.jump_thrust_torque,
                       -config_.joint_torque_limit, config_.joint_torque_limit);
        torque.d =
            std::clamp(torque.d + mirror_sign * kJumpJointDThrustSign *
                                      config_.jump_thrust_torque,
                       -config_.joint_torque_limit, config_.joint_torque_limit);
    }
    if (input.leg.left.length >= config_.jump_thrust_exit_leg_length &&
        input.leg.right.length >= config_.jump_thrust_exit_leg_length) {
        EnterPhase(JumpPhase::kAirRetract, input);
    } else if (phase_elapsed_s_ >=
               static_cast<double>(kJumpThrustTimeoutMs) * 0.001) {
        EnterPhase(JumpPhase::kFailed, input);
    }
}

void JumpController::UpdateAirRetract(const ChassisCycleInput &input, double dt,
                                      ChassisControlOutput &output) {
    double actuator[kOutputCount] = {};
    ComputeAttitudeControl(input, actuator);
    const double target_length = config_.jump_air_retract_leg_length;
    const double maximum_delta = kJumpAirRetractRate * dt;
    retract_reference_.left = MoveToward(
        retract_reference_.left, target_length, maximum_delta);
    retract_reference_.right = MoveToward(
        retract_reference_.right, target_length, maximum_delta);
    const double left_rate = retract_reference_.left > target_length
                                 ? -kJumpAirRetractRate
                                 : 0.0;
    const double right_rate =
        retract_reference_.right > target_length
            ? -kJumpAirRetractRate
            : 0.0;
    ComputeVmcLeg(input, Side::kLeft, retract_reference_.left, left_rate,
                  kJumpAirRetractGravityFeedforward, actuator[kLeftLegTorque],
                  output);
    ComputeVmcLeg(input, Side::kRight, retract_reference_.right, right_rate,
                  kJumpAirRetractGravityFeedforward, actuator[kRightLegTorque],
                  output);
    const bool retracted =
        std::abs(input.leg.left.length - target_length) <=
            kJumpAirRetractLengthTolerance &&
        std::abs(input.leg.right.length - target_length) <=
            kJumpAirRetractLengthTolerance &&
        std::abs(input.leg.left.length_rate) <=
            kJumpPrecompressSpeedTolerance &&
        std::abs(input.leg.right.length_rate) <= kJumpPrecompressSpeedTolerance;
    air_retract_hold_s_ = retracted ? air_retract_hold_s_ + dt : 0.0;
    if (air_retract_hold_s_ >=
        static_cast<double>(kJumpAirRetractHoldMs) * 0.001) {
        EnterPhase(JumpPhase::kAir, input);
    } else if (phase_elapsed_s_ >=
               static_cast<double>(kJumpAirRetractTimeoutMs) * 0.001) {
        EnterPhase(JumpPhase::kFailed, input);
    }
}

void JumpController::ComputeAttitudeControl(
    const ChassisCycleInput &input, double actuator[kOutputCount]) const {
    double state_error[kStateCount] = {};
    const bool thrust = phase_ == JumpPhase::kThrust;
    // 本工程腿角零点为竖直方向，参考文档使用 pi/2。
    const double retract_theta_reference = -input.pitch;
    if (thrust) {
        state_error[2] = std::clamp(
            std::remainder(static_cast<double>(input.imu.yaw_deg) * kDegToRad -
                               yaw_reference_,
                           kTwoPi),
            -kYawTrackingErrorLimit, kYawTrackingErrorLimit);
        state_error[3] = input.imu.yaw_rate_rad_s;
        state_error[8] = input.pitch;
        state_error[9] = input.pitch_rate;
    }

    state_error[kLeftTheta] =
        input.theta.left -
        (thrust ? theta_reference_.left : retract_theta_reference);
    state_error[kLeftThetaRate] =
        input.theta_rate.left + (thrust ? 0.0 : input.pitch_rate);
    state_error[kRightTheta] =
        input.theta.right -
        (thrust ? theta_reference_.right : retract_theta_reference);
    state_error[kRightThetaRate] =
        input.theta_rate.right + (thrust ? 0.0 : input.pitch_rate);
    double gain[kOutputCount][kStateCount] = {};
    EvaluateLqrActionGain(
        0.5 * (input.leg.left.length + input.leg.right.length), gain);
    for (size_t row = 0U; row < kOutputCount; ++row) {
        actuator[row] = 0.0;
        for (size_t column = 2U; column < kStateCount; ++column) {
            actuator[row] -= gain[row][column] * state_error[column];
        }
    }
}

void JumpController::ComputeVmcLeg(const ChassisCycleInput &input, Side side,
                                   double target_length, double target_rate,
                                   double support_force, double leg_torque,
                                   ChassisControlOutput &output) const {
    const LegKinematics &leg = input.leg.Get(side);
    const LegHardwareMap &hardware = config_.leg_hardware(side == Side::kRight);
    // 推力阶段仅通过 VMC 计算切向姿态力矩，不引入轴向阻尼。
    double damping_speed = phase_ == JumpPhase::kThrust ? 0.0 : leg.length_rate;
    if (phase_ == JumpPhase::kAirRetract) {
        // 跟踪有界的收腿速度，速度参考随当前腿长误差缩小，在目标处归零。
        const double retract_rate = std::clamp(
            (target_length - leg.length) / kJumpAirRetractRateTrackingTimeS,
            -kJumpAirRetractRate, 0.0);
        damping_speed -= config_.jump_air_retract_rate_tracking * retract_rate;
    }
    const LegVmcOutput vmc =
        ComputeLegVmc(leg, target_length, support_force, 0.0,
                      hardware.vmc_torque_sign * leg_torque, damping_speed,
                      target_rate, config_);
    output.leg_axial_force.Get(side) = vmc.axial_force;
    output.body_on_leg_torque.Get(side) = leg_torque;
    JointPair<double> &torque = output.joint_torque.Get(side);
    torque.b = std::clamp(vmc.phi2_torque, -config_.joint_torque_limit,
                          config_.joint_torque_limit);
    torque.d = std::clamp(vmc.phi1_torque, -config_.joint_torque_limit,
                          config_.joint_torque_limit);
}

}  // namespace dust_control::chassis
