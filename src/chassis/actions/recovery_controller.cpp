/* SPDX-License-Identifier: Apache-2.0 */

#include "chassis/actions/recovery_controller.h"

#include <algorithm>
#include <cmath>

#include "chassis_config.h"
#include "chassis/leg/leg_joint_coordinates.h"

namespace {
// 本模块使用的固定算法参数，调整时与对应控制逻辑一起审查。
constexpr double kRecoveryUprightAccelSign = 1;
constexpr double kRecoveryUprightAccelThresholdG = 0.4;
constexpr double kRecoveryMaximumLegLength = 0.33;
constexpr double kRecoveryMinimumLegLength = 0.15;
constexpr double kRecoverySwingTheta = 1.45;
constexpr double kRecoveryTurnoverAlignmentRateDeg = 140.0;
constexpr double kRecoveryTurnoverSweepRateDeg = 360.0;
constexpr double kRecoveryTurnoverGimbalYieldRateDeg = 160.0;
constexpr double kRecoveryTurnoverApproachRateDeg = 100.0;
constexpr double kRecoveryTurnoverSlowProjection = -0.10;
constexpr double kRecoveryTurnoverHoldProjection = 0.68;
constexpr double kRecoveryTurnoverUprightProjection = 0.84;
constexpr double kRecoveryTurnoverResumeProjection = 0.45;
constexpr double kRecoveryTurnoverSettleRateDeg = 150.0;
constexpr double kRecoveryTurnoverAlignmentDeg = 10.0;
constexpr double kRecoveryTurnoverTrackingDeg = 25.0;
constexpr double kRecoveryTurnoverGimbalSafeYawDeg = 45.0;
constexpr double kRecoverySwingAngleRateDeg = 220.0;
constexpr double kRecoverySwingFinishRateDeg = 60.0;
constexpr double kRecoverySwingFinishArcDeg = 45.0;
constexpr double kRecoveryDrawbackAngleRateDeg = 150.0;
constexpr double kRecoveryExtendLegRate = 1.0;
constexpr double kRecoveryEscapeLegRate = 1.5;
constexpr double kRecoveryDrawbackLegRate = 0.9;
constexpr double kRecoveryTurnoverStuckSpeedDeg = 35.0;
constexpr double kRecoverySwingStuckSpeedDeg = 15.0;
constexpr uint32_t kRecoveryStuckTimeoutMs = 600;
constexpr uint32_t kRecoveryTurnoverGimbalYieldMaxMs = 800;
constexpr uint32_t kRecoveryInitAccelTimeoutMs = 250;
constexpr uint32_t kRecoveryUprightHoldMs = 50;
constexpr uint32_t kRecoveryTurnoverSettleHoldMs = 25;
constexpr uint32_t kRecoveryReadyHoldMs = 50;
constexpr uint32_t kRecoveryTurnoverTimeoutMs = 6000;
constexpr uint32_t kRecoveryYawFrontTimeoutMs = 3000;
constexpr uint32_t kRecoverySwingTimeoutMs = 4000;
constexpr uint32_t kRecoveryDrawbackTimeoutMs = 2000;
constexpr uint32_t kRecoveryMaximumTurnoverReversals = 3;
}  // namespace

namespace {
using namespace dust_control::chassis::chassis_config;
constexpr double kRecoveryPitchLimit = 0.45;
constexpr double kRecoveryRollLimit = 20.0 * kDegToRad;

double MoveToward(double current, double target, double maximum_delta) {
    return current +
           std::clamp(target - current, -maximum_delta, maximum_delta);
}

double MoveTowardAngle(double current, double target, double maximum_delta) {
    const double error = std::remainder(target - current, kTwoPi);
    return std::remainder(
        current + std::clamp(error, -maximum_delta, maximum_delta), kTwoPi);
}
double MoveSwingAboveBody(double current, double target, double dt) {
    // Leg angle zero points down. Lift both angles onto the interval that
    // crosses the upward direction at pi instead of wrapping through zero.
    auto above_body_arc = [](double angle) {
        const double wrapped = std::fmod(angle, kTwoPi);
        return wrapped < 0.0 ? wrapped + kTwoPi : wrapped;
    };
    current = above_body_arc(current);
    target = above_body_arc(target);
    const double blend = std::clamp(std::abs(target - current) /
        (kRecoverySwingFinishArcDeg * kDegToRad), 0.0, 1.0);
    const double rate = std::lerp(kRecoverySwingFinishRateDeg, kRecoverySwingAngleRateDeg, blend);
    return std::remainder(MoveToward(current, target, rate * kDegToRad * dt), kTwoPi);
}
}  // namespace

namespace dust_control::chassis {

void RecoveryController::Reset() {
    phase_ = RecoveryPhase::kInit;
    phase_elapsed_s_ = ready_elapsed_s_ = upright_elapsed_s_ = 0.0;
    turnover_settled_elapsed_s_ = 0.0;
    turnover_stuck_elapsed_s_ = turnover_angle_ = 0.0;
    turnover_aligned_ = false;
    turnover_upright_hold_ = false;
    turnover_direction_ = -1;
    turnover_reversals_ = 0U;
    reference_initialized_ = false;
    leg_length_reference_ = {};
    leg_angle_reference_ = {};
    swing_stuck_elapsed_s_ = {};
    swing_escape_phase_ = {};
    target_initialized_ = {};
    joint_target_ = {};
    joint_pid_ = {};
}

void RecoveryController::EnterPhase(RecoveryPhase phase,
                                    const ChassisCycleInput &input,
                                    const RecoveryGimbalStatus &gimbal) {
    phase_ = phase;
    phase_elapsed_s_ = ready_elapsed_s_ = 0.0;
    if (phase == RecoveryPhase::kTurnOver) {
        // 默认 dir=-1（经底盘后侧翻，头朝底盘前时头后部着地）；
        // 当头朝底盘后(>120°)，或头朝侧方(60°..120°)且底盘前半边更贴地(pitch<0)时，
        // 切为 dir=+1（经底盘前侧翻）并配合云台柔力转向 180°，始终让头后部承力。
        turnover_direction_ = -1;
        if (gimbal.available && gimbal.yaw_valid &&
            std::isfinite(gimbal.rel_yaw_rad)) {
            const double abs_yaw =
                std::abs(std::remainder(gimbal.rel_yaw_rad, kTwoPi));
            if (abs_yaw > 120.0 * kDegToRad) {
                turnover_direction_ = 1;
            } else if (abs_yaw >= 60.0 * kDegToRad && input.pitch < 0.0) {
                turnover_direction_ = 1;
            }
        }
        ResetTurnoverAlignment(input);
    }
}

void RecoveryController::ResetTurnoverAlignment(const ChassisCycleInput &input) {
    const double left = input.leg.left.angle;
    const double difference = std::remainder(input.leg.right.angle - left, kTwoPi);
    turnover_angle_ = std::remainder(left + 0.5 * difference, kTwoPi);
    turnover_aligned_ = false;
}

RecoveryControllerOutput RecoveryController::Update(
    const ChassisCycleInput &input, RecoveryGimbalStatus gimbal) {
    const double dt = std::clamp(input.dt, 0.0005, 0.01);
    phase_elapsed_s_ += dt;
    if (!reference_initialized_) {
        for (Side side : {Side::kLeft, Side::kRight}) {
            leg_length_reference_.Get(side) = input.leg.Get(side).length;
            leg_angle_reference_.Get(side) = input.leg.Get(side).angle;
        }
        reference_initialized_ = true;
    }

    // 回正先更新参考及阶段，再用当前参考求解关节输出。
    UpdatePhase(input, gimbal, dt);
    const bool targets_valid = UpdateJointTargets(input);
    RecoveryControllerOutput output = {};
    output.phase = phase_;
    // Balance takes ownership on the next tick. Keep this tick's valid
    // Recovery torque active while reporting completion.
    output.control.joint_control_active =
        targets_valid && phase_ != RecoveryPhase::kInit &&
        phase_ != RecoveryPhase::kFailed;
    output.request_gimbal_disable = phase_ != RecoveryPhase::kReturn;
    if (targets_valid) {
        for (Side side : {Side::kLeft, Side::kRight}) {
            for (Joint joint : {Joint::kB, Joint::kD}) {
                output.control.joint_torque.Get(side).Get(joint) =
                    ComputeJointTorque(
                        side, joint, joint_target_.Get(side).Get(joint),
                        input.joint_position.Get(side).Get(joint),
                        input.joint_velocity.Get(side).Get(joint), dt);
            }
        }
    }

    output.finished = phase_ == RecoveryPhase::kReturn;
    output.failed = phase_ == RecoveryPhase::kFailed;
    return output;
}

void RecoveryController::UpdatePhase(const ChassisCycleInput &input,
                                     const RecoveryGimbalStatus &gimbal,
                                     double dt) {
    switch (phase_) {
        case RecoveryPhase::kInit: {
            const double accel_g = input.imu.vertical_accel_g;
            const double upright_projection = std::cos(input.pitch) * std::cos(input.roll);
            if (!std::isfinite(accel_g) || !std::isfinite(upright_projection)) {
                EnterPhase(RecoveryPhase::kFailed, input);
            } else if (std::abs(accel_g) < 0.05) {
                // 重使能时气弹簧可能造成瞬时卸载，下一拍重新锁存腿姿态。
                reference_initialized_ = false;
                if (phase_elapsed_s_ >= kRecoveryInitAccelTimeoutMs * 0.001) {
                    EnterPhase(RecoveryPhase::kFailed, input);
                }
            } else if (upright_projection >= kRecoveryTurnoverHoldProjection) {
                const bool upright_short_leg_ready =
                    std::abs(input.pitch) < kRecoveryPitchLimit &&
                    std::abs(input.roll) < kRecoveryRollLimit &&
                    input.leg.left.length <= 0.19 &&
                    input.leg.right.length <= 0.19 &&
                    std::abs(input.leg.left.length - input.leg.right.length) < 0.04 &&
                    std::abs(std::remainder(
                        input.leg.left.angle - input.leg.right.angle, kTwoPi)) <
                        20.0 * kDegToRad &&
                    std::abs(std::remainder(
                        input.leg.left.angle - input.pitch, kTwoPi)) <
                        45.0 * kDegToRad &&
                    std::abs(std::remainder(
                        input.leg.right.angle - input.pitch, kTwoPi)) <
                        45.0 * kDegToRad;
                if (upright_short_leg_ready) {
                    // 短腿直立状态下重使能：跳过 kSwing 避免猛伸腿把车向后蹬翻。
                    EnterPhase(RecoveryPhase::kDrawBack, input);
                } else {
                    // 车体已直立但腿未收短或未归位时跳过翻身，执行预摆和收腿。
                    EnterPhase(gimbal.available ? RecoveryPhase::kYawFront
                                                : RecoveryPhase::kSwing,
                               input);
                }
            } else {
                EnterPhase(RecoveryPhase::kTurnOver, input, gimbal);
            }
            break;
        }
        case RecoveryPhase::kTurnOver:
            UpdateTurnOver(input, gimbal, dt);
            break;
        case RecoveryPhase::kYawFront:
            if (!gimbal.available ||
                (gimbal.aligned && gimbal.safe_for_leg_motion)) {
                EnterPhase(RecoveryPhase::kSwing, input);
            } else if (phase_elapsed_s_ >=
                       static_cast<double>(kRecoveryYawFrontTimeoutMs) * 0.001) {
                EnterPhase(RecoveryPhase::kFailed, input);
            }
            break;
        case RecoveryPhase::kSwing:
            UpdateSwing(input, dt);
            break;
        case RecoveryPhase::kDrawBack:
            UpdateDrawBack(input, dt);
            break;
        case RecoveryPhase::kReturn:
        case RecoveryPhase::kFailed:
            break;
    }
}

void RecoveryController::UpdateTurnOver(const ChassisCycleInput &input,
                                        const RecoveryGimbalStatus &gimbal,
                                        double dt) {
    using namespace chassis_config;
    const double upright_accel_g =
        kRecoveryUprightAccelSign * input.imu.vertical_accel_g;
    const double upright_projection = std::cos(input.pitch) * std::cos(input.roll);
    const double body_rate = std::hypot(input.pitch_rate, input.roll_rate);
    const double settle_rate = kRecoveryTurnoverSettleRateDeg * kDegToRad;
    const bool near_upright = upright_projection >= kRecoveryTurnoverHoldProjection;
    const bool upright_orientation = upright_projection >= kRecoveryTurnoverUprightProjection;
    const bool upright_accel = upright_accel_g > kRecoveryUprightAccelThresholdG;
    const bool upright_detected = upright_orientation && upright_accel;
    if (turnover_upright_hold_ && upright_projection < kRecoveryTurnoverResumeProjection) {
        turnover_upright_hold_ = false;
        ResetTurnoverAlignment(input);
    }
    if (!turnover_upright_hold_ && near_upright && (upright_accel || body_rate > settle_rate)) {
        // Stop advancing the references, retaining the existing leg support.
        turnover_upright_hold_ = true;
    }
    if (!turnover_upright_hold_) {
        for (Side side : {Side::kLeft, Side::kRight}) {
            double &reference = leg_length_reference_.Get(side);
            reference = MoveToward(reference, kRecoveryMaximumLegLength,
                                   kRecoveryExtendLegRate * dt);
        }
        const auto angle_error = [this](double angle) {
            return std::abs(std::remainder(turnover_angle_ - angle, kTwoPi));
        };
        if (!turnover_aligned_) {
            const double step = kRecoveryTurnoverAlignmentRateDeg * kDegToRad * dt;
            for (Side side : {Side::kLeft, Side::kRight}) {
                double &reference = leg_angle_reference_.Get(side);
                reference = MoveTowardAngle(reference, turnover_angle_, step);
            }
            turnover_aligned_ =
                angle_error(leg_angle_reference_.left) < 1e-9 &&
                angle_error(leg_angle_reference_.right) < 1e-9 &&
                std::abs(std::remainder(input.leg.left.angle - input.leg.right.angle,
                                        kTwoPi)) <= kRecoveryTurnoverAlignmentDeg * kDegToRad &&
                angle_error(input.leg.left.angle) <= kRecoveryTurnoverAlignmentDeg * kDegToRad &&
                angle_error(input.leg.right.angle) <= kRecoveryTurnoverAlignmentDeg * kDegToRad;
        } else {
            const double approach = std::clamp((upright_projection - kRecoveryTurnoverSlowProjection) /
                (kRecoveryTurnoverHoldProjection - kRecoveryTurnoverSlowProjection), 0.0, 1.0);
            double rate = std::lerp(kRecoveryTurnoverSweepRateDeg,
                                    kRecoveryTurnoverApproachRateDeg, approach);
            if (gimbal.available && gimbal.yaw_valid &&
                std::isfinite(gimbal.rel_yaw_rad) &&
                phase_elapsed_s_ <
                    static_cast<double>(kRecoveryTurnoverGimbalYieldMaxMs) * 0.001) {
                const double target_yaw =
                    (turnover_direction_ > 0) ? (0.5 * kTwoPi) : 0.0;
                const double yaw_err = std::abs(
                    std::remainder(gimbal.rel_yaw_rad - target_yaw, kTwoPi));
                if (yaw_err > kRecoveryTurnoverGimbalSafeYawDeg * kDegToRad) {
                    rate = std::min(rate, kRecoveryTurnoverGimbalYieldRateDeg);
                }
            }
            // 任一侧跟不上时保持共同目标，避免领先侧继续拉大角差。
            if (angle_error(input.leg.left.angle) <= kRecoveryTurnoverTrackingDeg * kDegToRad &&
                angle_error(input.leg.right.angle) <= kRecoveryTurnoverTrackingDeg * kDegToRad) {
                turnover_angle_ = std::remainder(turnover_angle_ + turnover_direction_ * rate *
                                                 kDegToRad * dt, kTwoPi);
            }
            leg_angle_reference_ = {turnover_angle_, turnover_angle_};
        }
    }
    const bool legs_extended =
        input.leg.left.length > 0.30 && input.leg.right.length > 0.30;
    const bool stopped = !turnover_upright_hold_ && legs_extended &&
                         (std::abs(input.leg.left.angle_rate) <
                              kRecoveryTurnoverStuckSpeedDeg * kDegToRad ||
                          std::abs(input.leg.right.angle_rate) <
                              kRecoveryTurnoverStuckSpeedDeg * kDegToRad);
    turnover_stuck_elapsed_s_ = stopped ? turnover_stuck_elapsed_s_ + dt : 0.0;
    if (turnover_stuck_elapsed_s_ >=
        static_cast<double>(kRecoveryStuckTimeoutMs) * 0.001) {
        turnover_stuck_elapsed_s_ = 0.0;
        if (!turnover_aligned_) {
            // 双腿被车体压住导致居中对齐停滞时，直接进入扫腿阶段释放力矩脱困。
            const double left = input.leg.left.angle;
            const double diff = std::remainder(input.leg.right.angle - left, kTwoPi);
            turnover_angle_ = std::remainder(left + 0.5 * diff, kTwoPi);
            leg_angle_reference_ = {turnover_angle_, turnover_angle_};
            turnover_aligned_ = true;
        } else {
            turnover_direction_ = -turnover_direction_;
            ResetTurnoverAlignment(input);
            if (++turnover_reversals_ > kRecoveryMaximumTurnoverReversals) {
                EnterPhase(RecoveryPhase::kFailed, input);
            }
        }
    }
    upright_elapsed_s_ = upright_detected ? upright_elapsed_s_ + dt : upright_elapsed_s_ * 0.5;
    turnover_settled_elapsed_s_ = upright_orientation && body_rate <= settle_rate
        ? turnover_settled_elapsed_s_ + dt : 0.0;
    if (upright_detected && upright_elapsed_s_ >= kRecoveryUprightHoldMs * 0.001 &&
        turnover_settled_elapsed_s_ >= kRecoveryTurnoverSettleHoldMs * 0.001) {
        // 无云台时跳过云台对齐，仍需先摆腿到起立预备姿态。
        EnterPhase(gimbal.available ? RecoveryPhase::kYawFront
                                    : RecoveryPhase::kSwing,
                   input);
    } else if (phase_elapsed_s_ >=
               static_cast<double>(kRecoveryTurnoverTimeoutMs) * 0.001) {
        EnterPhase(RecoveryPhase::kFailed, input);
    }
}

void RecoveryController::UpdateSwing(const ChassisCycleInput &input,
                                     double dt) {
    using namespace chassis_config;
    bool all_ready = true;
    for (Side side : {Side::kLeft, Side::kRight}) {
        const double swing_target = input.pitch + kRecoverySwingTheta;
        const bool stuck =
            input.leg.Get(side).length > 0.30 &&
            std::abs(input.leg.Get(side).angle_rate) <
                kRecoverySwingStuckSpeedDeg * kDegToRad &&
            std::abs(std::remainder(input.leg.Get(side).angle - swing_target,
                                    kTwoPi)) > 10.0 * kDegToRad;
        swing_stuck_elapsed_s_.Get(side) =
            stuck ? swing_stuck_elapsed_s_.Get(side) + dt : 0.0;
        if (swing_stuck_elapsed_s_.Get(side) >=
            static_cast<double>(kRecoveryStuckTimeoutMs) * 0.001) {
            swing_escape_phase_.Get(side) = SwingEscapePhase::kBackToVertical;
            swing_stuck_elapsed_s_.Get(side) = 0.0;
        }
        if (swing_escape_phase_.Get(side) ==
            SwingEscapePhase::kBackToVertical) {
            leg_length_reference_.Get(side) = MoveToward(
                leg_length_reference_.Get(side), kRecoveryMinimumLegLength,
                kRecoveryEscapeLegRate * dt);
            leg_angle_reference_.Get(side) = MoveTowardAngle(
                leg_angle_reference_.Get(side), input.pitch + 0.5 * kTwoPi,
                kRecoverySwingFinishRateDeg * kDegToRad * dt);
            if (std::abs(std::remainder(
                    input.leg.Get(side).angle - input.pitch - 0.5 * kTwoPi,
                    kTwoPi)) < 10.0 * kDegToRad) {
                swing_escape_phase_.Get(side) = SwingEscapePhase::kToFinal;
            }
        } else {
            leg_length_reference_.Get(side) = MoveToward(
                leg_length_reference_.Get(side), kRecoveryMaximumLegLength,
                kRecoveryExtendLegRate * dt);
            leg_angle_reference_.Get(side) =
                MoveSwingAboveBody(leg_angle_reference_.Get(side), swing_target, dt);
        }
        const bool side_ready =
            std::abs(std::remainder(input.leg.Get(side).angle - swing_target,
                                    kTwoPi)) < 15.0 * kDegToRad;
        all_ready = all_ready && side_ready;
    }
    const bool pose_ready =
        all_ready &&
        std::abs(input.pitch) < kRecoveryPitchLimit + 15.0 * kDegToRad &&
        std::abs(input.roll) < kRecoveryRollLimit + 10.0 * kDegToRad;
    ready_elapsed_s_ = pose_ready ? ready_elapsed_s_ + dt : 0.0;
    if (ready_elapsed_s_ >= static_cast<double>(kRecoveryReadyHoldMs) * 0.001) {
        EnterPhase(RecoveryPhase::kDrawBack, input);
    } else if (phase_elapsed_s_ >=
               static_cast<double>(kRecoverySwingTimeoutMs) * 0.001) {
        EnterPhase(RecoveryPhase::kFailed, input);
    }
}

void RecoveryController::UpdateDrawBack(const ChassisCycleInput &input,
                                        double dt) {
    using namespace chassis_config;
    for (Side side : {Side::kLeft, Side::kRight}) {
        leg_length_reference_.Get(side) = MoveToward(
            leg_length_reference_.Get(side), kRecoveryMinimumLegLength,
            kRecoveryDrawbackLegRate * dt);
        leg_angle_reference_.Get(side) =
            MoveTowardAngle(leg_angle_reference_.Get(side), input.pitch,
                            kRecoveryDrawbackAngleRateDeg * kDegToRad * dt);
    }
    const bool ready =
        std::abs(input.leg.left.length - kRecoveryMinimumLegLength) < 0.05 &&
        std::abs(input.leg.right.length - kRecoveryMinimumLegLength) < 0.05 &&
        std::abs(input.leg.left.length - input.leg.right.length) < 0.04 &&
        std::abs(input.leg.left.angle - input.pitch) < 15.0 * kDegToRad &&
        std::abs(input.leg.right.angle - input.pitch) < 15.0 * kDegToRad &&
        std::abs(input.pitch) < kRecoveryPitchLimit &&
        std::abs(input.roll) < kRecoveryRollLimit;
    ready_elapsed_s_ = ready ? ready_elapsed_s_ + dt : 0.0;
    if (ready_elapsed_s_ >= static_cast<double>(kRecoveryReadyHoldMs) * 0.001) {
        EnterPhase(RecoveryPhase::kReturn, input);
    } else if (phase_elapsed_s_ >=
               static_cast<double>(kRecoveryDrawbackTimeoutMs) * 0.001) {
        EnterPhase(RecoveryPhase::kFailed, input);
    }
}

bool RecoveryController::UpdateJointTargets(const ChassisCycleInput &input) {
    bool all_valid = true;
    for (Side side : {Side::kLeft, Side::kRight}) {
        const LegHardwareMap hardware =
            config_.leg_hardware(side == Side::kRight);
        const double raw_angle =
            RawLegAngle(leg_angle_reference_.Get(side), hardware);
        const double hx = leg_length_reference_.Get(side) * std::sin(raw_angle);
        const double hz =
            -leg_length_reference_.Get(side) * std::cos(raw_angle);
        const double seed1 = target_initialized_.Get(side)
                                 ? joint_target_.Get(side).d
                                 : input.joint_position.Get(side).d;
        const double seed2 = target_initialized_.Get(side)
                                 ? joint_target_.Get(side).b
                                 : input.joint_position.Get(side).b;
        double phi1 = 0.0;
        double phi2 = 0.0;
        if (!InverseKinematics(hx, hz, hardware.kinematic_branch, seed1, seed2,
                               phi1, phi2, config_)) {
            all_valid = false;
            continue;
        }
        joint_target_.Get(side).b = phi2;
        joint_target_.Get(side).d = phi1;
        target_initialized_.Get(side) = true;
    }

    return all_valid && target_initialized_.left && target_initialized_.right;
}

double RecoveryController::ComputeJointTorque(Side side, Joint joint,
                                              double target, double position,
                                              double velocity, double dt) {
    using namespace chassis_config;
    if (!std::isfinite(target) || !std::isfinite(position) ||
        !std::isfinite(velocity)) {
        return 0.0;
    }

    JointPidState &pid = joint_pid_.Get(side).Get(joint);
    const double error = std::remainder(target - position, kTwoPi);
    pid.position_integral = std::clamp(pid.position_integral + error * dt,
                                       -config_.joint_position_max_speed,
                                       config_.joint_position_max_speed);
    const double speed_target = std::clamp(
        config_.joint_position_kp * error +
            kJointPositionKi * pid.position_integral,
        -config_.joint_position_max_speed, config_.joint_position_max_speed);
    const double speed_error = speed_target - velocity;
    pid.speed_integral =
        std::clamp(pid.speed_integral + speed_error * dt,
                   -kJointIntegralTorqueLimit, kJointIntegralTorqueLimit);
    return std::clamp(config_.joint_speed_kp * speed_error +
                          kJointSpeedKi * pid.speed_integral,
                      -kJointTorqueMax, kJointTorqueMax);
}

}  // namespace dust_control::chassis
