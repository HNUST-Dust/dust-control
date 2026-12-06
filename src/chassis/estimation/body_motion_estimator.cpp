/* SPDX-License-Identifier: Apache-2.0 */
#include "body_motion_estimator.h"

#include <Eigen/Core>
#include <cmath>
#include <stdexcept>

namespace dust_control::chassis {
namespace {
using Vector = Eigen::Matrix<double, 3, 1>;
using Matrix = Eigen::Matrix<double, 3, 3>;
using Row = Eigen::Matrix<double, 1, 3>;

void Correct(Vector& state, Matrix& covariance, const Row& observation,
             double measurement, double variance) {
    const Vector gain =
        covariance * observation.transpose() /
        ((observation * covariance * observation.transpose())(0, 0) + variance);
    state += gain * (measurement - (observation * state)(0));
    // Joseph form preserves symmetry/positive semidefiniteness under roundoff.
    const Matrix residual = Matrix::Identity() - gain * observation;
    covariance = (residual * covariance * residual.transpose() +
                  variance * gain * gain.transpose())
                     .eval();
    covariance = (0.5 * (covariance + covariance.transpose())).eval();
}
}  // namespace
void ValidateBodyMotionParameters(const BodyMotionParameters& p) {
    for (double value : {p.acceleration_process_noise, p.bias_random_walk_psd,
                         p.wheel_speed_variance, p.acceleration_variance}) {
        if (!std::isfinite(value) || value <= 0.) {
            throw std::invalid_argument(
                "Motion KF variances must be finite and positive");
        }
    }
    ValidateWheelContactParameters(p.contact);
}
BodyMotionEstimator::BodyMotionEstimator(BodyMotionParameters parameters)
    : parameters_(parameters), contact_gate_(parameters.contact) {
    ValidateBodyMotionParameters(parameters_);
}
void BodyMotionEstimator::Reset(double initial_speed_mps) {
    state_ = {.speed = initial_speed_mps};
    covariance_ = {1., 0., 0., 0., 1., 0., 0., 0., 1.};
    contact_gate_.Reset();
    diagnostics_ = {};
}
const BodyMotionState& BodyMotionEstimator::Update(
    const BodyMotionObservation& input) {
    diagnostics_ = {};
    diagnostics_.parameters = parameters_;
    diagnostics_.center_speed_mps = input.center_speed_mps;
    diagnostics_.wheel_valid = input.wheel_valid;
    diagnostics_.support_fraction = input.support_fraction;
    diagnostics_.support_valid = input.support_valid;
    diagnostics_.yaw_valid = input.yaw_valid;
    diagnostics_.acceleration_valid = input.acceleration_valid;
    diagnostics_.acceleration_new_sample = input.acceleration_new_sample;
    diagnostics_.forward_acceleration_mps2 = input.forward_acceleration_mps2;
    diagnostics_.dt_s = input.dt_s;
    const double dt = input.dt_s;
    if (!std::isfinite(dt) || dt <= 0. || dt > .02) {
        return state_;
    }
    Vector state;
    state << state_.speed, state_.acceleration, state_.acceleration_bias;
    Matrix covariance = Eigen::Map<const Matrix>(covariance_.data());
    const bool imu_valid = input.acceleration_valid &&
                           std::isfinite(input.forward_acceleration_mps2);
    Matrix transition = Matrix::Identity();
    transition(0, 1) = dt;
    if (input.decay_unobserved_acceleration && !imu_valid) {
        // Preserve short gaps, but do not integrate stale acceleration
        // indefinitely when it cannot be observed during fast rotation.
        constexpr double kUnobservedAccelerationDecayS = 0.05;
        const double factor = -std::expm1(-dt / kUnobservedAccelerationDecayS);
        transition(0, 1) = kUnobservedAccelerationDecayS * factor;
        transition(1, 1) = 1.0 - factor;
    }
    // One random acceleration increment per cycle: G=[dt²/2,dt,0].
    Vector driving;
    driving << .5 * dt * dt, dt, 0.;
    Matrix process =
        parameters_.acceleration_process_noise * driving * driving.transpose();
    process(2, 2) = dt * parameters_.bias_random_walk_psd;
    state = (transition * state).eval();
    covariance =
        (transition * covariance * transition.transpose() + process).eval();

    if (imu_valid && input.acceleration_new_sample) {
        Correct(state, covariance, (Row() << 0., 1., 1.).finished(),
                input.forward_acceleration_mps2,
                parameters_.acceleration_variance);
        diagnostics_.acceleration_used = true;
    }
    diagnostics_.prior_speed_mps = state[0];
    diagnostics_.prior_speed_variance = covariance(0, 0);
    WheelContactInput contact_input;
    contact_input.center_speed_mps = input.center_speed_mps;
    contact_input.wheel_valid = input.wheel_valid;
    contact_input.support_fraction = input.support_fraction;
    contact_input.support_valid = input.support_valid;
    contact_input.yaw_valid = input.yaw_valid;
    contact_input.predicted_speed_mps = state[0];
    contact_input.dt_s = dt;
    diagnostics_.wheels = contact_gate_.Update(contact_input);

    const bool double_support =
        diagnostics_.wheels[0].status == WheelSpeedStatus::kTrusted &&
        diagnostics_.wheels[1].status == WheelSpeedStatus::kTrusted;
    double speed = .5 * input.center_speed_mps[0] + .5 * input.center_speed_mps[1];
    double measurement_weight = double_support ? 1.0 : 0.0;
    constexpr double kMaxWheelObservationMps = 4.0;
    if (input.landing_wheel_weights) {
        // A single wheel needs a fresh yaw rate to be translated to body-center speed.
        speed = 0.0;
        measurement_weight = 0.0;
        for (size_t side = 0; side < diagnostics_.wheels.size(); ++side) {
            const double sample = input.center_speed_mps[side];
            const double weight = 0.5 * (*input.landing_wheel_weights)[side];
            if (input.yaw_valid && diagnostics_.wheels[side].status == WheelSpeedStatus::kTrusted &&
                std::abs(sample) <= kMaxWheelObservationMps && weight > 0.0) {
                speed += weight * sample;
                measurement_weight += weight;
            }
        }
        if (measurement_weight > 0.0) {
            speed /= measurement_weight;
        }
    }
    // For the default bilateral observation, yaw contributions cancel before the check.
    if (measurement_weight > 0.0 && std::abs(speed) > kMaxWheelObservationMps) {
        for (auto& wheel : diagnostics_.wheels) {
            wheel.status = WheelSpeedStatus::kRejected;
            wheel.confidence = 0.;
            wheel.evidence |= kHardRejection;
        }
    } else if (measurement_weight > 0.0) {
        const double variance = parameters_.wheel_speed_variance / measurement_weight;
        Correct(state, covariance, (Row() << 1., 0., 0.).finished(), speed, variance);
        diagnostics_.fused_wheel_speed_mps = speed;
        diagnostics_.wheel_speed_used = true;
        diagnostics_.wheel_speed_variance = variance;
    }
    if (!state.allFinite() || !covariance.allFinite()) {
        Reset();
        return state_;
    }
    state_.speed = state[0];
    state_.acceleration = state[1];
    state_.acceleration_bias = state[2];
    state_.position += state_.speed * dt;
    Eigen::Map<Matrix>(covariance_.data()) = covariance;
    diagnostics_.valid = true;
    for (int i = 0; i < 3; ++i) {
        diagnostics_.covariance_diagonal[i] = covariance(i, i);
    }
    return state_;
}
}  // namespace dust_control::chassis
