/* SPDX-License-Identifier: Apache-2.0 */
#include "chassis/control/chassis_controller.h"

#include <algorithm>

#include "chassis_config.h"

namespace dust_control::chassis {
using namespace chassis_config;
namespace {
constexpr double kAirbornePositionErrorLimitM = 0.8;
}  // namespace

ChassisController::ChassisController(InputDeadlines deadlines,
                                     double wheel_torque_limit,
                                     ChassisConfig config)
    : latch_jump_position_at_takeoff_(config.jump_latch_position_at_takeoff),
      recovery_controller_(config),
      climb_stairs_controller_(config),
      balance_controller_(wheel_torque_limit, config),
      config_(config),
      input_reader_(deadlines, config),
      support_force_estimator_(config),
      flight_controller_(config),
      jump_controller_(config),
      state_machine_(config),
      output_policy_(config) {
    ValidateChassisConfig(config);
}

ChassisControlOutput ChassisController::Tick(
    const ControllerInputs& sources, uint64_t now_us, bool operator_permission,
    ChassisCycleInput* observed_input) {
    ChassisCycleInput input{};
    const double dt = last_us_ && now_us > last_us_
                          ? std::clamp((now_us - last_us_) * 1e-6, 0.0005, 0.01)
                          : kDefaultDt;
    last_us_ = now_us;
    input_reader_.Read(sources, input, now_us, dt,
                       output_policy_.arm_complete());
    input.requested_enable = input.requested_enable && operator_permission;
    auto support = support_force_estimator_.Update(input);
    if (const auto& measured = sources.wheel_ground_force_n;
        measured && input.feedback_valid) {
        support.valid = true;
        support.raw_force_n = support.filtered_force_n = {(*measured)[0], (*measured)[1]};
    }
    input.support_force_valid = support.valid;
    input.measured_support_force_n = support.filtered_force_n;
    balance_controller_.UpdateImpactProtection(
        input, state_machine_.state() == ChassisControlState::kBalance);
    state_machine_.SetFlightDetected(flight_controller_.UpdateLiftoffDetection(
        input, support,
        state_machine_.state() == ChassisControlState::kBalance));
    if (observed_input) {
        input.raw_support_force_n = support.raw_force_n;
        input.longitudinal_leg_force_n = support.longitudinal_leg_force_n;
        input.liftoff_elapsed_s = flight_controller_.liftoff_elapsed_s();
    }
    if (state_machine_.state() == ChassisControlState::kFlight &&
        flight_controller_.CanReturnToBalance(input)) {
        state_machine_.MarkFlightCompleted();
    }
    UpdateControlState(input);
    ChassisControlOutput output{};
    // 动作的完成/失败在本周期反馈，下一周期 Update 才切换状态。
    ComputeControlOutput(input, output);
    if (output_policy_.Apply(state_machine_.state(), loop_ticks_, input,
                             output)) {
        balance_controller_.Reset();
    }
    ++loop_ticks_;
    if (observed_input) {
        *observed_input = input;
    }

    return output;
}

void ChassisController::UpdateControlState(const ChassisCycleInput& input) {
    const ChassisStateTransition transition = state_machine_.Update(input);
    if (transition.enable_changed && transition.enabled) {
        // 即使安全条件使使能后的首周期直接进入停止状态，
        // 仍保留使能边沿的初始化。
        balance_controller_.ResetForEnable();
    }

    if (!transition.changed) {
        return;
    }

    // 状态进入动作集中在此处；状态机只负责转换策略，
    // 不直接操作控制器或硬件。
    constexpr double kClimbPositionErrorLimitM = 0.5;
    switch (transition.to) {
        case ChassisControlState::kDisabled:
        case ChassisControlState::kSafetyStop:
        case ChassisControlState::kActionFault:
        case ChassisControlState::kTiltFault:
        case ChassisControlState::kDmArming:
            balance_controller_.Reset();
            output_policy_.ResetArming();
            recovery_controller_.Reset();
            flight_controller_.Reset();
            jump_controller_.Reset();
            climb_stairs_controller_.Reset();
            break;
        case ChassisControlState::kWaitingFeedback:
            balance_controller_.Reset();
            flight_controller_.Reset();
            break;
        case ChassisControlState::kRecovery:
            balance_controller_.Reset();
            recovery_controller_.Reset();
            break;
        case ChassisControlState::kBalance:
            if (transition.from == ChassisControlState::kRecovery ||
                transition.from == ChassisControlState::kClimbStairs ||
                transition.from == ChassisControlState::kFlight ||
                transition.from == ChassisControlState::kJump) {
                if (transition.from == ChassisControlState::kRecovery) {
                    balance_controller_.ResumeAfterRecovery(input);
                } else if (transition.from == ChassisControlState::kClimbStairs) {
                    balance_controller_.ResumeAfterClimb(input, action_position_error_);
                } else if (transition.from == ChassisControlState::kJump) {
                    balance_controller_.ResumeAfterJump(input, action_position_error_);
                } else {
                    balance_controller_.ResumeAfterAction(input, action_position_error_, true);
                }
                recovery_controller_.Reset();
                climb_stairs_controller_.Reset();
                flight_controller_.Reset();
                jump_controller_.Reset();
            }
            break;
        case ChassisControlState::kFlight:
            action_position_error_ = std::clamp(
                balance_controller_.PositionReferenceError(),
                -kAirbornePositionErrorLimitM, kAirbornePositionErrorLimitM);
            // Preserve the supporting side observed during Balance.
            break;
        case ChassisControlState::kJump:
            action_position_error_ = std::clamp(
                balance_controller_.PositionReferenceError(),
                -kAirbornePositionErrorLimitM, kAirbornePositionErrorLimitM);
            balance_controller_.BeginJumpPrecompression(input);
            jump_controller_.Reset();
            break;
        case ChassisControlState::kClimbStairs:
            action_position_error_ = std::clamp(
                balance_controller_.PositionReferenceError(),
                -kClimbPositionErrorLimitM, kClimbPositionErrorLimitM);
            climb_stairs_controller_.Reset();
            break;
    }
}

void ChassisController::ComputeControlOutput(const ChassisCycleInput& input,
                                             ChassisControlOutput& output) {
    output = {};
    switch (state_machine_.state()) {
        case ChassisControlState::kDisabled:
        case ChassisControlState::kSafetyStop:
        case ChassisControlState::kDmArming:
        case ChassisControlState::kWaitingFeedback:
        case ChassisControlState::kActionFault:
        case ChassisControlState::kTiltFault:
            return;
        case ChassisControlState::kRecovery: {
            RecoveryGimbalStatus gimbal{};
            if (input.gimbal_available) {
                gimbal.available = true;
                const bool yaw_ok =
                    input.gimbal_yaw_valid && std::isfinite(input.gimbal_yaw_rad);
                const double rel_yaw =
                    yaw_ok ? std::remainder(
                                 config_.gimbal_follow_yaw_sign *
                                     (input.gimbal_yaw_rad -
                                      config_.gimbal_follow_yaw_zero_rad),
                                 chassis_config::kTwoPi)
                           : 0.0;
                const bool aligned =
                    yaw_ok &&
                    std::abs(rel_yaw) <= 12.0 * chassis_config::kDegToRad;
                gimbal.aligned = aligned;
                gimbal.safe_for_leg_motion = aligned;
                gimbal.yaw_valid = yaw_ok;
                gimbal.rel_yaw_rad = rel_yaw;
            }
            const auto recovery = recovery_controller_.Update(input, gimbal);
            output = recovery.control;
            if (recovery.failed) {
                state_machine_.MarkRecoveryFailed();
            } else if (recovery.finished) {
                state_machine_.MarkRecoveryCompleted();
            }
            return;
        }
        case ChassisControlState::kBalance:
            output.joint_control_active = true;
            balance_controller_.Update(input, output);
            return;
        case ChassisControlState::kFlight: {
            const auto flight = flight_controller_.Update(input, true);
            output = flight.control;
            balance_controller_.UpdateMotionEstimation(input, output, false);
            if (flight.failed) {
                state_machine_.MarkFlightFailed();
            }
            return;
        }
        case ChassisControlState::kJump: {
            // Update 返回的是处理后的阶段，观测策略使用本周期开始时的阶段。
            const auto jump_phase = jump_controller_.phase();
            const auto jump = jump_controller_.Update(input);
            output = jump.control;
            if (jump.precompress_leg_length) {
                balance_controller_.set_target_leg_length(
                    *jump.precompress_leg_length);
                ChassisCycleInput precompress_input = input;
                precompress_input.remote.leg_length_delta = 0.0;
                balance_controller_.Update(precompress_input, output, nullptr,
                                           false);
            } else {
                balance_controller_.UpdateMotionEstimation(
                    input, output, jump_phase == JumpPhase::kThrust, jump.landing_wheel_weights);
                if (latch_jump_position_at_takeoff_ && jump_phase == JumpPhase::kThrust &&
                    jump.phase == JumpPhase::kAirRetract) {
                    action_position_error_ = std::clamp(
                        balance_controller_.PositionReferenceError(),
                        -kAirbornePositionErrorLimitM, kAirbornePositionErrorLimitM);
                }
            }
            output.joint_control_active = !jump.failed && !jump.finished;
            if (jump.failed) {
                state_machine_.MarkJumpFailed();
            } else if (jump.finished) {
                state_machine_.MarkJumpCompleted();
            }
            return;
        }
        case ChassisControlState::kClimbStairs: {
            const auto climb = climb_stairs_controller_.Update(input);
            output = climb.control;
            balance_controller_.UpdateMotionEstimation(input, output, false);
            if (climb.failed) {
                state_machine_.MarkClimbFailed();
            } else if (climb.finished) {
                state_machine_.MarkClimbCompleted();
            }
            return;
        }
    }
}

}  // namespace dust_control::chassis
