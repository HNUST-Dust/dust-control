/* SPDX-License-Identifier: Apache-2.0 */
#include "chassis/estimation/body_motion_estimator.h"

#include <Eigen/Core>
#include <cassert>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "chassis/balance/balance_controller.h"
#include "chassis/control/chassis_input_reader.h"

namespace c = dust_control::chassis;
namespace {
c::BodyMotionObservation Grounded() {
    c::BodyMotionObservation input;
    input.wheel_valid = {true, true};
    input.support_valid = input.yaw_valid = input.acceleration_valid = true;
    input.support_fraction = {.5, .5};
    return input;
}
void BiasAndAcceleration() {
    c::BodyMotionEstimator estimator;
    auto input = Grounded();
    double speed = 0.;
    double squared_error = 0.;
    for (int k = 0; k < 30000; ++k) {
        const double acceleration = .4 * std::sin(k * .001);
        speed += acceleration * input.dt_s;
        input.center_speed_mps = {speed + .15 * std::sin(k * .9),
                                  speed + .15 * std::sin(k * .9)};
        input.forward_acceleration_mps2 = acceleration + .3;
        const auto state = estimator.Update(input);
        if (k > 20000) {
            squared_error += std::pow(state.speed - speed, 2);
        }
    }
    assert(std::sqrt(squared_error / 9999) < .08);
    const auto state = estimator.Update(input);
    assert(std::abs(state.acceleration_bias - .3) < .08);
    assert(estimator.diagnostics().valid);
}
void AirborneAndLanding() {
    c::BodyMotionEstimator estimator;
    auto input = Grounded();
    for (int k = 0; k < 1000; ++k) {
        estimator.Update(input);
    }
    input.support_fraction = {0., 0.};
    // Wait through contact debounce before testing airborne wheel isolation.
    // During debounce this simplified observer still accepts grounded data.
    for (int k = 0; k < 20; ++k) {
        estimator.Update(input);
    }
    const double before = estimator.diagnostics().covariance_diagonal[0];
    input.center_speed_mps = {20., -30.};
    for (int k = 0; k < 500; ++k) {
        estimator.Update(input);
    }
    assert(!estimator.diagnostics().wheel_speed_used);
    assert(estimator.diagnostics().wheels[0].status ==
           c::WheelSpeedStatus::kAirborne);
    assert(std::abs(estimator.Update(input).speed) < .05);
    assert(estimator.diagnostics().covariance_diagonal[0] > before);
    input.support_fraction = {.5, .5};
    input.center_speed_mps = {0., 0.};
    estimator.Update(input);
    assert(estimator.diagnostics().wheels[0].confidence == 1.);
    assert(estimator.diagnostics().wheel_speed_variance == 10.);
    for (int k = 0; k < 200; ++k) {
        estimator.Update(input);
    }
    assert(estimator.diagnostics().wheels[0].status ==
           c::WheelSpeedStatus::kTrusted);
}
void LandingWheelObservationUsesOnlyRestoredWheels() {
    c::BodyMotionEstimator estimator;
    auto input = Grounded();
    input.center_speed_mps = {1.0, -3.0};
    input.landing_wheel_weights = std::array{0.5, 0.0};

    assert(estimator.Update(input).speed > 0.0);
    assert(estimator.diagnostics().fused_wheel_speed_mps == 1.0);
    assert(estimator.diagnostics().wheel_speed_variance == 40.0);

    input.yaw_valid = false;
    estimator.Update(input);
    assert(!estimator.diagnostics().wheel_speed_used);

    input.yaw_valid = true;
    input.center_speed_mps = {0.5, 1.5};
    input.landing_wheel_weights = std::array{1.0, 1.0};
    estimator.Update(input);
    assert(estimator.diagnostics().fused_wheel_speed_mps == 1.0);
    assert(estimator.diagnostics().wheel_speed_variance == 10.0);
}
void BoundedWheelObservation() {
    c::BodyMotionEstimator estimator;
    auto input = Grounded();
    input.acceleration_valid = false;
    input.center_speed_mps = {4., 0.};
    estimator.Update(input);
    auto diagnostics = estimator.diagnostics();
    assert(diagnostics.wheel_speed_used);
    assert(diagnostics.fused_wheel_speed_mps == 2.);
    assert(diagnostics.wheel_speed_variance == 10.);
    assert(diagnostics.wheels[0].confidence == 1.);
    assert(diagnostics.wheels[1].confidence == 1.);
    assert(!diagnostics.wheels[0].prediction_gate_active);
    auto prediction_only = estimator;
    for (double speed : {40., -40.}) {
        input.center_speed_mps = {speed, speed};
        auto without_wheels = input;
        without_wheels.wheel_valid = {false, false};
        assert(estimator.Update(input).speed ==
               prediction_only.Update(without_wheels).speed);
        assert(!estimator.diagnostics().wheel_speed_used);
        for (const auto& wheel : estimator.diagnostics().wheels) {
            assert(wheel.status == c::WheelSpeedStatus::kRejected);
            assert(wheel.evidence & c::kHardRejection);
            assert(wheel.contact);
        }
    }
    // Loss of EITHER support invalidates the averaged rolling observation.
    input.support_fraction = {0., .5};
    for (int k = 0; k < 10; ++k) {
        estimator.Update(input);
    }
    assert(!estimator.diagnostics().wheel_speed_used);
    input.support_fraction = {.5, .5};
    input.center_speed_mps = {1.6, 1.6};
    estimator.Update(input);
    assert(estimator.diagnostics().wheel_speed_used);
    assert(estimator.diagnostics().wheel_speed_variance == 10.);
    // Yaw is diagnostic only: equal-weight left/right compensation cancels.
    input.yaw_valid = false;
    estimator.Update(input);
    assert(estimator.diagnostics().wheel_speed_used);
    assert(estimator.diagnostics().wheel_speed_variance == 10.);
}
void UnobservedAccelerationDecays() {
    c::BodyMotionEstimator estimator;
    auto input = Grounded();
    input.wheel_valid = {false, false};
    input.forward_acceleration_mps2 = 2.;
    for (int k = 0; k < 100; ++k) {
        estimator.Update(input);
    }
    const auto before = estimator.state();
    assert(before.acceleration > 0.5);
    input.acceleration_valid = false;
    input.decay_unobserved_acceleration = true;
    for (int k = 0; k < 1000; ++k) {
        estimator.Update(input);
    }
    assert(std::abs(estimator.state().acceleration) < 1e-6);
    assert(std::abs(estimator.state().speed - before.speed -
                    0.05 * before.acceleration) < 1e-6);
}
void NoImuAndInvalidInputs() {
    c::BodyMotionEstimator estimator;
    auto input = Grounded();
    input.acceleration_valid = false;
    input.center_speed_mps = {2., 2.};
    for (int k = 0; k < 5000; ++k) {
        estimator.Update(input);
    }
    const auto previous = estimator.Update(input);
    assert(std::abs(previous.speed - 2.) < .1);
    input.dt_s = std::numeric_limits<double>::quiet_NaN();
    assert(estimator.Update(input).position == previous.position);
    assert(!estimator.diagnostics().valid);
    input.dt_s = .001;
    input.center_speed_mps = {std::numeric_limits<double>::quiet_NaN(), 2.};
    assert(std::isfinite(estimator.Update(input).speed));
    assert(!estimator.diagnostics().wheel_speed_used);
    input.center_speed_mps = {2., 2.};
    input.support_valid = false;
    estimator.Update(input);
    assert(!estimator.diagnostics().wheel_speed_used);
    estimator.Reset();
    input = {};
    auto state = estimator.Update(input);
    assert(state.speed == 0. && state.position == 0. &&
           state.acceleration_bias == 0.);
    c::BodyMotionParameters bad;
    bad.wheel_speed_variance = -1.;
    bool threw = false;
    try {
        c::BodyMotionEstimator rejected(bad);
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    assert(threw);
}
void DuplicateImuDoesNotCorrectTwice() {
    c::BodyMotionEstimator with_sample, without_sample;
    c::BodyMotionObservation input;
    input.acceleration_valid = true;
    input.forward_acceleration_mps2 = 1.;
    with_sample.Update(input);
    without_sample.Update(input);
    input.acceleration_new_sample = false;
    with_sample.Update(input);
    input.acceleration_valid = false;
    without_sample.Update(input);
    const auto a = with_sample.diagnostics().covariance_diagonal;
    const auto b = without_sample.diagnostics().covariance_diagonal;
    for (int i = 0; i < 3; ++i) {
        assert(std::abs(a[i] - b[i]) < 1e-12);
    }
    assert(!with_sample.diagnostics().acceleration_used);
}
void ContactHysteresisAndYawCompensation() {
    c::WheelContactGate contact_gate;
    c::WheelContactInput input;
    input.wheel_valid = {true, true};
    input.yaw_valid = input.support_valid = true;
    input.support_fraction = {.5, .5};
    input.center_speed_mps = {.7, .7};
    for (int k = 0; k < 200; ++k) {
        contact_gate.Update(input);
    }
    assert(contact_gate.Update(input)[0].status ==
           c::WheelSpeedStatus::kTrusted);
    input.support_fraction[0] = 0.;
    assert(contact_gate.Update(input)[0].status !=
           c::WheelSpeedStatus::kAirborne);
    input.support_fraction[0] =
        .08;  // dead band does not toggle established contact
    for (int k = 0; k < 20; ++k) {
        contact_gate.Update(input);
    }
    assert(contact_gate.Update(input)[0].status ==
           c::WheelSpeedStatus::kTrusted);
    input.support_fraction[0] = 0.;
    for (int k = 0; k < 10; ++k) {
        contact_gate.Update(input);
    }
    assert(contact_gate.Update(input)[0].status ==
           c::WheelSpeedStatus::kAirborne);
}
void ControlBoundaryAndAccelerationCalibration() {
    c::ChassisConfig config;
    c::BalanceController balance(c::chassis_config::kWheelTorqueLimit, config);
    c::ChassisCycleInput input;
    input.feedback_valid = input.imu_fresh = input.support_force_valid = true;
    input.measured_support_force_n = {60., 60.};
    input.imu.yaw_rate_rad_s = 4.;
    // Pure CCW spin: physical left speed -d*w, right +d*w. Raw motor
    // signs differ; both raw rpm values therefore have the same sign.
    const double rpm =
        config.half_wheel_track * 4. * config.wheel_reduction /
        (config.wheel_radius * c::chassis_config::kRpmToRadPerSec);
    input.wheel_motor_speed_rpm = {rpm, rpm};
    c::ChassisControlOutput output;
    for (int k = 0; k < 200; ++k) {
        balance.Update(input, output);
    }
    assert(std::abs(output.estimated_body_speed) < 1e-10);
    assert(output.motion.estimation.wheels[0].confidence == 1.);
    assert(std::abs(output.motion.estimation.wheels[0].pair_residual_mps) <
           1e-10);

    config.forward_acceleration_axis = 1;
    config.forward_acceleration_sign = 1.;
    c::ChassisInputReader reader({}, config);
    c::ControllerInputs sources;
    sources.imu.valid = true;
    sources.imu.sequence = 1;
    sources.imu.precise_timestamp_us = 1000;
    sources.imu.pitch_deg = 30.;
    sources.imu.accel_g[1] = .5;  // measured static projection on HI91 axis 1
    reader.Read(sources, input, 1000, .001, false);
    assert(input.forward_acceleration_valid);
    assert(std::abs(input.forward_acceleration_mps2) < 1e-6);
    sources.imu.accel_g[1] = .5 + .8 / c::chassis_config::kGravity;
    reader.Read(sources, input, 1000, .001, false);
    assert(std::abs(input.forward_acceleration_mps2 - .8) < 1e-6);
    // Independent dynamic contract: acceleration must have the sign of a
    // known forward-speed increment, including braking and reverse motion.
    for (double pitch_deg : {-15., 0., 15.}) {
        sources.imu.pitch_deg = pitch_deg;
        const double gravity_projection =
            std::sin(pitch_deg * c::chassis_config::kDegToRad);
        for (double delta_speed : {-.08, .08}) {
            constexpr double interval = .1;
            const double expected_acceleration = delta_speed / interval;
            sources.imu.accel_g[1] =
                gravity_projection +
                expected_acceleration / c::chassis_config::kGravity;
            reader.Read(sources, input, 1000, .001, false);
            assert(std::abs(input.forward_acceleration_mps2 * interval -
                            delta_speed) < 1e-6);
        }
    }
    sources.imu.yaw_rate_rad_s = 2.;
    reader.Read(sources, input, 1000, .001, false);
    assert(!input.forward_acceleration_valid);
    c::ChassisInputReader uncalibrated;
    sources.imu.yaw_rate_rad_s = 0.;
    uncalibrated.Read(sources, input, 1000, .001, false);
    assert(!input.forward_acceleration_valid);
}
}  // namespace
int main() {
    Eigen::internal::set_is_malloc_allowed(false);
    BiasAndAcceleration();
    AirborneAndLanding();
    LandingWheelObservationUsesOnlyRestoredWheels();
    BoundedWheelObservation();
    UnobservedAccelerationDecays();
    NoImuAndInvalidInputs();
    DuplicateImuDoesNotCorrectTwice();
    ContactHysteresisAndYawCompensation();
    ControlBoundaryAndAccelerationCalibration();
}
