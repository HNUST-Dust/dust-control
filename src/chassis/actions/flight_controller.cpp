/* SPDX-License-Identifier: Apache-2.0 */

#include "chassis/actions/flight_controller.h"

#include <algorithm>
#include <cmath>

#include "chassis_config.h"
#include "chassis/leg/leg_vmc.h"
#include "chassis/balance/lqr_action_gain.h"

namespace {
// 本模块使用的固定算法参数，调整时与对应控制逻辑一起审查。
constexpr double kFlightLiftoffForceRatio = 0.2;
constexpr double kFlightLiftoffMaxTheta =
    15.0 * dust_control::chassis::chassis_config::kDegToRad;
constexpr uint32_t kFlightLiftoffHoldMs = 20;
constexpr uint32_t kFlightSpinLiftoffHoldMs = 100;
constexpr double kFlightMaximumLegLength = 0.33;
constexpr double kFlightMaximumLengthMargin = 0.01;
constexpr double kFlightTouchdownRetractSpeed = -0.05;
constexpr double kFlightTouchdownPeakMin = 0.1;
constexpr double kFlightTouchdownPeakDrop = 0.15;
constexpr double kFlightTouchdownLengthMargin = 0.03;
constexpr uint32_t kFlightTouchdownHoldMs = 10;
constexpr double kFlightTouchdownSupportN = 60.0;
constexpr double kFlightTouchdownSupportHoldS = 0.015;
constexpr double kFlightReturnHoldS = 0.015;
constexpr double kFlightReturnMaxTiltDeg = 25.0;
constexpr double kFlightReturnMaxTiltRateDps = 120.0;
constexpr double kFlightGroundSupportN = 25.0;
constexpr double kFlightGroundSupportHoldS = 0.010;
constexpr double kFlightGroundRecoveryWindowS = 0.120;
constexpr double kFlightGroundRecoveryMaxMismatchM = 0.030;
constexpr double kFlightRollKp = 16.0;
constexpr double kFlightRollKd = 15.0;
constexpr double kFlightRollForceLimit = 40.0;
constexpr double kFlightTorqueLimitedRollKd = 140.0;
constexpr double kFlightMinimumSupportAxialForce = 15.0;
constexpr double kStepDownRollPreviewS = 0.040;
constexpr double kStepDownMinRollDeg = 2.0;
constexpr double kStepDownMaxRetractionM = 0.045;
constexpr double kStepDownRetractionRateMps = 0.6;
constexpr double kStepDownExtensionRateMps = 1.2;
constexpr double kFlightRollSupportReleaseN = 30.0;
constexpr uint32_t kFlightTimeoutMs = 1500;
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

bool HasStableLandingAttitude(const ChassisCycleInput &input) {
    const double max_tilt = kFlightReturnMaxTiltDeg * kDegToRad;
    const double max_rate = kFlightReturnMaxTiltRateDps * kDegToRad;
    return std::abs(input.roll) <= max_tilt && std::abs(input.pitch) <= max_tilt &&
           std::abs(input.roll_rate) <= max_rate && std::abs(input.pitch_rate) <= max_rate;
}

void ApplyTorqueLimitedRollForce(const LegKinematics &leg, double requested_force,
                                 double joint_limit, LegVmcOutput &vmc) {
    if (std::abs(vmc.phi1_torque) > joint_limit ||
        std::abs(vmc.phi2_torque) > joint_limit) {
        return;
    }
    const double direction = std::copysign(1.0, requested_force);
    const auto radial_gain = [&](size_t column) {
        return (leg.hx * leg.jacobian[0][column] +
                leg.hz * leg.jacobian[1][column]) / leg.length;
    };
    const double gain_d = radial_gain(0);
    const double gain_b = radial_gain(1);
    double allowed = std::abs(requested_force);
    const auto constrain = [&](double base_torque, double gain) {
        if (std::abs(gain) > 1e-9) {
            const double headroom =
                joint_limit - std::copysign(1.0, direction * gain) * base_torque;
            allowed = std::min(allowed, headroom / std::abs(gain));
        }
    };
    constrain(vmc.phi1_torque, gain_d);
    constrain(vmc.phi2_torque, gain_b);
    if (requested_force < 0.0) {
        allowed = std::min(allowed,
            std::max(0.0, vmc.axial_force - kFlightMinimumSupportAxialForce));
    }
    const double applied = direction * allowed;
    vmc.axial_force += applied;
    vmc.phi1_torque += gain_d * applied;
    vmc.phi2_torque += gain_b * applied;
}
}  // namespace

void FlightController::Reset() {
    phase_ = FlightPhase::kInit;
    liftoff_elapsed_s_ = {};
    flight_elapsed_s_ = 0.0;
    return_ready_elapsed_s_ = 0.0;
    initial_leg_length_ = {};
    theta_reference_ = {};
    peak_extension_speed_ = {};
    touchdown_elapsed_s_ = {};
    touchdown_candidate_ = {};
    touchdown_support_elapsed_s_ = {};
    re_liftoff_elapsed_s_ = {};
    roll_support_elapsed_s_ = {};
    balance_support_elapsed_s_ = {};
    touched_down_ = {};
    ground_recovery_pending_ = false;
    recovered_support_elapsed_s_ = 0.0;
    step_down_support_side_.reset();
}

double FlightController::liftoff_elapsed_s() const {
    return std::max(liftoff_elapsed_s_.left, liftoff_elapsed_s_.right);
}

bool FlightController::UpdateLiftoffDetection(
    const ChassisCycleInput &input,
    const ChassisSupportForceEstimate &support_force, bool detection_enabled) {
    if (!detection_enabled || !support_force.valid) {
        if (detection_enabled) {
            roll_support_elapsed_s_ = {};
        }
        liftoff_elapsed_s_ = {};
        balance_support_elapsed_s_ = {};
        return false;
    }

    const double threshold =
        kFlightLiftoffForceRatio * 0.5 * config_.robot_mass * kGravity;
    const double dt = std::clamp(input.dt, 0.0005, 0.01);
    UpdateRollSupport(input, dt);
    for (Side side : {Side::kLeft, Side::kRight}) {
        const bool trusted_length = config_.IsSupportForceLegLengthTrusted(input.leg.Get(side).length);
        const double force = support_force.filtered_force_n.Get(side);
        const bool unloaded =
            trusted_length &&
            std::abs(input.theta.Get(side)) < kFlightLiftoffMaxTheta &&
            force < threshold;
        double &elapsed = liftoff_elapsed_s_.Get(side);
        elapsed = unloaded ? elapsed + dt : 0.0;
        double &supported = balance_support_elapsed_s_.Get(side);
        supported = trusted_length && std::isfinite(force) && force >= kFlightGroundSupportN
            ? std::min(supported + dt, kFlightGroundSupportHoldS) : 0.0;
    }
    const auto hold_ms = input.remote.fast_spin ? kFlightSpinLiftoffHoldMs
                                                : kFlightLiftoffHoldMs;
    return liftoff_elapsed_s() >= static_cast<double>(hold_ms) * 0.001;
}

void FlightController::UpdateRollSupport(const ChassisCycleInput &input,
                                        double dt) {
    if (!config_.flight_single_support_roll_enabled &&
        !config_.flight_step_down_leg_coordination_enabled) {
        return;
    }
    for (Side side : {Side::kLeft, Side::kRight}) {
        double &elapsed = roll_support_elapsed_s_.Get(side);
        const double threshold = elapsed >= kFlightTouchdownSupportHoldS
            ? kFlightRollSupportReleaseN : kFlightTouchdownSupportN;
        const bool has_support = input.support_force_valid &&
            config_.IsSupportForceLegLengthTrusted(input.leg.Get(side).length) &&
            input.measured_support_force_n.Get(side) >= threshold;
        elapsed = has_support
            ? std::min(elapsed + dt, kFlightTouchdownSupportHoldS)
            : 0.0;
    }
}

bool FlightController::HasValidReturnFeedback(const ChassisCycleInput &input) const {
    if (const auto height_limit = config_.flight_return_max_height_difference_m;
        height_limit && !(input.hip_height_valid &&
            std::abs(input.flat_ground_mismatch_m) <= *height_limit)) {
        return false;
    }
    if (!config_.flight_return_requires_stable_landing) {
        return true;
    }
    const double minimum_support =
        kFlightLiftoffForceRatio * 0.5 * config_.robot_mass * kGravity;
    const auto supports = [&](Side side) {
        return config_.IsSupportForceLegLengthTrusted(input.leg.Get(side).length) &&
               std::isfinite(input.measured_support_force_n.Get(side)) &&
               input.measured_support_force_n.Get(side) >= minimum_support;
    };
    return input.feedback_valid && input.imu_fresh && input.support_force_valid &&
           supports(Side::kLeft) && supports(Side::kRight) &&
           HasStableLandingAttitude(input);
}

bool FlightController::CanReturnToBalance(const ChassisCycleInput &input) const {
    return phase_ == FlightPhase::kReturn &&
           (!config_.flight_return_requires_stable_landing || HasValidReturnFeedback(input));
}

FlightControllerOutput FlightController::Update(
    const ChassisCycleInput &input, bool confirm_touchdown_with_support,
    FlightLandingControl landing) {
    const double dt = std::clamp(input.dt, 0.0005, 0.01);
    const bool entering_air = phase_ == FlightPhase::kInit;
    if (entering_air) {
        initial_leg_length_ = {input.leg.left.length, input.leg.right.length};
        theta_reference_ = {input.theta.left, input.theta.right};
        peak_extension_speed_ = {};
        touchdown_elapsed_s_ = {};
        touchdown_candidate_ = {};
        touchdown_support_elapsed_s_ = {};
        re_liftoff_elapsed_s_ = {};
        touched_down_ = {};
        ground_recovery_pending_ = false;
        const auto hold_ms = input.remote.fast_spin ? kFlightSpinLiftoffHoldMs
                                                    : kFlightLiftoffHoldMs;
        if (confirm_touchdown_with_support && input.feedback_valid && input.imu_fresh &&
            input.support_force_valid && liftoff_elapsed_s() >= hold_ms * 0.001) {
            touched_down_ = {
                balance_support_elapsed_s_.left >= kFlightGroundSupportHoldS,
                balance_support_elapsed_s_.right >= kFlightGroundSupportHoldS};
            const bool left_unloaded = liftoff_elapsed_s_.left >= hold_ms * 0.001;
            const bool right_unloaded = liftoff_elapsed_s_.right >= hold_ms * 0.001;
            ground_recovery_pending_ = left_unloaded != right_unloaded;
        }
        recovered_support_elapsed_s_ = 0.0;
        flight_elapsed_s_ = 0.0;
        phase_ = FlightPhase::kAir;
    }

    if (confirm_touchdown_with_support && phase_ == FlightPhase::kReturn &&
        !CanReturnToBalance(input)) {
        phase_ = FlightPhase::kAir;
        return_ready_elapsed_s_ = 0.0;
    }
    flight_elapsed_s_ += dt;

    FlightControllerOutput output = {};
    output.phase = phase_;
    if (phase_ != FlightPhase::kAir) {
        output.finished = phase_ == FlightPhase::kReturn;
        output.failed = phase_ == FlightPhase::kFailed;
        output.touched_down = touched_down_;
        return output;
    }

    // Balance collected the support sample already on the entry tick.
    if (confirm_touchdown_with_support && !entering_air) {
        UpdateRollSupport(input, dt);
    }
    const double liftoff_threshold =
        kFlightLiftoffForceRatio * 0.5 * config_.robot_mass * kGravity;
    for (Side side : {Side::kLeft, Side::kRight}) {
        const LegKinematics &leg = input.leg.Get(side);
        const bool support_trusted =
            input.support_force_valid &&
            config_.IsSupportForceLegLengthTrusted(leg.length);
        const double support = input.measured_support_force_n.Get(side);
        if (touched_down_.Get(side)) {
            if (confirm_touchdown_with_support) {
                double &elapsed = re_liftoff_elapsed_s_.Get(side);
                elapsed = support_trusted && support < liftoff_threshold
                    ? elapsed + dt : 0.0;
                if (elapsed >= kFlightLiftoffHoldMs * 0.001) {
                    touched_down_.Get(side) = false;
                    touchdown_candidate_.Get(side) = false;
                    touchdown_elapsed_s_.Get(side) = 0.0;
                    touchdown_support_elapsed_s_.Get(side) = 0.0;
                    peak_extension_speed_.Get(side) = 0.0;
                    elapsed = 0.0;
                }
            }
            continue;
        }
        double &peak = peak_extension_speed_.Get(side);
        peak = std::max(peak, leg.length_rate);
        const bool velocity_reversed =
            leg.length_rate < kFlightTouchdownRetractSpeed;
        const bool peak_dropped =
            leg.length <
                (kFlightMaximumLegLength - kFlightTouchdownLengthMargin) &&
            peak > kFlightTouchdownPeakMin &&
            peak - leg.length_rate > kFlightTouchdownPeakDrop;
        double &elapsed = touchdown_elapsed_s_.Get(side);
        elapsed = (velocity_reversed || peak_dropped) ? elapsed + dt : 0.0;
        bool &candidate = touchdown_candidate_.Get(side);
        candidate = candidate ||
                    elapsed >= static_cast<double>(kFlightTouchdownHoldMs) * 0.001;
        if (!candidate) {
            continue;
        }
        double &support_elapsed = touchdown_support_elapsed_s_.Get(side);
        const double touchdown_support = landing.touchdown_support_n.value_or(kFlightTouchdownSupportN);
        support_elapsed = support_trusted && support >= touchdown_support
            ? support_elapsed + dt : 0.0;
        if (!confirm_touchdown_with_support ||
            support_elapsed >= kFlightTouchdownSupportHoldS) {
            touched_down_.Get(side) = true;
        }
    }

    if (ground_recovery_pending_) {
        // Brief unloading on level ground may end without the extension and
        // reversal used to recognize landing on a lower surface.
        ground_recovery_pending_ = !(touched_down_.left && touched_down_.right) &&
            flight_elapsed_s_ <= kFlightGroundRecoveryWindowS;
        const auto supports = [&](Side side) {
            const double force = input.measured_support_force_n.Get(side);
            return config_.IsSupportForceLegLengthTrusted(input.leg.Get(side).length) &&
                std::isfinite(force) && force >= kFlightGroundSupportN;
        };
        const bool supported = ground_recovery_pending_ && input.feedback_valid && input.imu_fresh &&
            input.support_force_valid && input.hip_height_valid && HasStableLandingAttitude(input) &&
            std::abs(input.flat_ground_mismatch_m) <= kFlightGroundRecoveryMaxMismatchM &&
            supports(Side::kLeft) && supports(Side::kRight);
        recovered_support_elapsed_s_ = supported ? recovered_support_elapsed_s_ + dt : 0.0;
        if (recovered_support_elapsed_s_ >= kFlightGroundSupportHoldS) {
            touched_down_ = {true, true};
            ground_recovery_pending_ = false;
        }
    }

    double state_error[kStateCount] = {};
    state_error[kLeftTheta] = input.theta.left - theta_reference_.left;
    state_error[kLeftThetaRate] = input.theta_rate.left;
    state_error[kRightTheta] = input.theta.right - theta_reference_.right;
    state_error[kRightThetaRate] = input.theta_rate.right;
    double gain[kOutputCount][kStateCount] = {};
    EvaluateLqrActionGain(
        0.5 * (input.leg.left.length + input.leg.right.length), gain);
    double actuator[kOutputCount] = {};
    for (size_t row = 0U; row < kOutputCount; ++row) {
        for (size_t column = kLeftTheta; column <= kRightThetaRate; ++column) {
            actuator[row] -= gain[row][column] * state_error[column];
        }
    }

    const auto landing_wheel_torque = [&](Side side, size_t row) {
        if (!touched_down_.Get(side)) {
            return 0.0;
        }
        if (landing.pitch_feedback_scale == 0.0) {
            return actuator[row];
        }
        const double pitch_torque =
            gain[row][8] * input.pitch + gain[row][9] * input.pitch_rate;
        return actuator[row] - landing.pitch_feedback_scale * pitch_torque;
    };
    output.control.physical_wheel_torque.left =
        landing_wheel_torque(Side::kLeft, kLeftWheel);
    output.control.physical_wheel_torque.right =
        landing_wheel_torque(Side::kRight, kRightWheel);

    const bool left_support =
        roll_support_elapsed_s_.left >= kFlightTouchdownSupportHoldS;
    const bool right_support =
        roll_support_elapsed_s_.right >= kFlightTouchdownSupportHoldS;
    const Side high = left_support ? Side::kLeft : Side::kRight;
    const Side low = left_support ? Side::kRight : Side::kLeft;
    SidePair<double> step_down_length_rate;
    const double predicted_roll = input.roll + kStepDownRollPreviewS * input.roll_rate;
    const bool high_side_is_supported = left_support
        ? predicted_roll > kStepDownMinRollDeg * kDegToRad
        : predicted_roll < -kStepDownMinRollDeg * kDegToRad;
    if (confirm_touchdown_with_support &&
        config_.flight_step_down_leg_coordination_enabled && input.imu_fresh &&
        left_support != right_support && high_side_is_supported &&
        !touched_down_.Get(low)) {
        if (step_down_support_side_ != high) {
            step_down_support_side_ = high;
            step_down_length_reference_ = {input.leg.left.length, input.leg.right.length};
            step_down_support_target_ = std::max(
                config_.liftoff_min_leg_length_m,
                input.leg.Get(high).length - kStepDownMaxRetractionM);
        }
        double &high_reference = step_down_length_reference_.Get(high);
        high_reference = std::max(step_down_support_target_,
                                  high_reference - kStepDownRetractionRateMps * dt);
        const double search_limit = std::min(
            config_.liftoff_max_leg_length_m.value_or(kFlightMaximumLegLength),
            kFlightMaximumLegLength - kFlightMaximumLengthMargin);
        double &low_reference = step_down_length_reference_.Get(low);
        const double extension = std::clamp(
            search_limit - low_reference, 0.0, kStepDownExtensionRateMps * dt);
        low_reference += extension;
        step_down_length_rate.Get(low) = extension / dt;
    } else {
        step_down_support_side_.reset();
    }
    double roll_force = 0.0;
    if (confirm_touchdown_with_support && config_.flight_single_support_roll_enabled &&
        input.imu_fresh && left_support != right_support) {
        // Positive roll raises the left side. Extra upward force there increases roll.
        const double kd = config_.flight_roll_use_joint_torque_limit
            ? kFlightTorqueLimitedRollKd : kFlightRollKd;
        roll_force = -kFlightRollKp * input.roll - kd * input.roll_rate;
        if (!config_.flight_roll_use_joint_torque_limit) {
            roll_force = std::clamp(
                roll_force, -kFlightRollForceLimit, kFlightRollForceLimit);
        }
    }

    const auto update_leg = [&](Side side, size_t leg_torque_index) {
        const LegKinematics &leg = input.leg.Get(side);
        const bool touched = touched_down_.Get(side);
        const double target_length = landing.leg_length.value_or(
            step_down_support_side_ ? step_down_length_reference_.Get(side)
                                    : (touched ? initial_leg_length_.Get(side) : leg.length));
        const bool near_maximum =
            leg.length >= kFlightMaximumLegLength - kFlightMaximumLengthMargin;
        const double support_direction = std::max(std::cos(input.theta.Get(side)), 0.5);
        const auto support_weight = touched && landing.grounded_support_weight_fraction
            ? landing.grounded_support_weight_fraction : landing.support_weight_fraction;
        const double support_feedforward = support_weight
            ? *support_weight * config_.robot_mass * kGravity / support_direction
            : (touched ? 0.25 * config_.robot_mass * kGravity / support_direction
                       : (near_maximum ? 0.0 : config_.flight_airborne_push_force));
        const bool left = side == Side::kLeft;
        const double roll_adjustment =
            (left ? left_support : right_support) ? (left ? roll_force : -roll_force)
                                                 : 0.0;
        const bool torque_limited_roll = config_.flight_roll_use_joint_torque_limit &&
                                         roll_adjustment != 0.0;
        const double axial_feedforward =
            support_feedforward + (torque_limited_roll ? 0.0 : roll_adjustment);
        const LegHardwareMap &hardware =
            config_.leg_hardware(side == Side::kRight);
        LegVmcOutput vmc =
            ComputeLegVmc(leg, target_length, axial_feedforward, 0.0,
                          hardware.vmc_torque_sign * actuator[leg_torque_index],
                          leg.length_rate, step_down_length_rate.Get(side), config_);
        if (torque_limited_roll) {
            ApplyTorqueLimitedRollForce(leg, roll_adjustment,
                                        config_.joint_torque_limit, vmc);
        }
        output.control.leg_axial_force.Get(side) = vmc.axial_force;
        output.control.body_on_leg_torque.Get(side) =
            actuator[leg_torque_index];
        JointPair<double> &torque = output.control.joint_torque.Get(side);
        torque.b = std::clamp(vmc.phi2_torque, -config_.joint_torque_limit,
                              config_.joint_torque_limit);
        torque.d = std::clamp(vmc.phi1_torque, -config_.joint_torque_limit,
                              config_.joint_torque_limit);
    };

    update_leg(Side::kLeft, kLeftLegTorque);
    update_leg(Side::kRight, kRightLegTorque);

    bool ready_to_return = touched_down_.left && touched_down_.right;
    if (confirm_touchdown_with_support &&
        (config_.flight_return_max_height_difference_m ||
         config_.flight_return_requires_stable_landing)) {
        const bool stable = ready_to_return && HasValidReturnFeedback(input);
        return_ready_elapsed_s_ = stable ? return_ready_elapsed_s_ + dt : 0.0;
        ready_to_return = return_ready_elapsed_s_ >= kFlightReturnHoldS;
    }
    if (ready_to_return) {
        phase_ = FlightPhase::kReturn;
        output.finished = true;
    } else if (flight_elapsed_s_ >=
               static_cast<double>(kFlightTimeoutMs) * 0.001) {
        phase_ = FlightPhase::kFailed;
        output.failed = true;
    }

    output.phase = phase_;
    output.touched_down = touched_down_;
    output.control.joint_control_active =
        confirm_touchdown_with_support && !output.failed &&
        (!output.finished || config_.flight_return_requires_stable_landing);
    return output;
}

}  // namespace dust_control::chassis
