/* SPDX-License-Identifier: Apache-2.0 */
#include <dust_control/controller.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "chassis/control/chassis_controller.h"

namespace dust_control::control {
namespace {
ChassisOutput Commands(const devices::MotorTargets& targets) {
    const auto convert = [](const devices::MotorTarget& target) -> AxisCommand {
        switch (target.mode) {
            case devices::MotorMode::kTorque: return {AxisCommandMode::kTorque, target.torque_nm};
            case devices::MotorMode::kDisable: return {AxisCommandMode::kDisable};
            case devices::MotorMode::kClearError: return {AxisCommandMode::kClearError};
            case devices::MotorMode::kEnable: return {AxisCommandMode::kEnable};
            case devices::MotorMode::kNone: return {};
        }
        return {};
    };
    return {convert(targets[0]), convert(targets[1]), convert(targets[2]),
            convert(targets[3]), convert(targets[4]), convert(targets[5])};
}
}  // namespace

struct Controller::Impl {
    explicit Impl(const chassis::ChassisConfig& configuration)
        : config(configuration),
          chassis_controller({}, chassis::chassis_config::kWheelTorqueLimit, config) {}
    chassis::ChassisConfig config;
    chassis::InputDeadlines deadlines{};
    chassis::ChassisController chassis_controller;
    std::uint64_t previous_us = 0;
    std::uint32_t sequence = 0;
};

Controller::Controller(const std::string& path)
    : impl_(std::make_unique<Impl>(chassis::LoadChassisConfig(path))) {}
Controller::~Controller() = default;

void Controller::Reset() {
    impl_ = std::make_unique<Impl>(impl_->config);
}

ControlOutput Controller::Tick(const ControlInput& frame) {
    if (frame.now_us <= impl_->previous_us)
        throw std::invalid_argument("Control time must increase; reset before rewinding");
    const auto sequence = impl_->sequence == UINT32_MAX ? 1U : impl_->sequence + 1U;
    chassis::ControllerInputs input{};
    const auto& c = frame.chassis;
    if (const auto& force = c.wheel_ground_force;
        force && std::isfinite(force->left_n) && force->left_n >= 0.0 &&
        std::isfinite(force->right_n) && force->right_n >= 0.0) {
        input.wheel_ground_force_n = {force->left_n, force->right_n};
    }
    const std::array axes{&c.left_wheel, &c.right_wheel, &c.left_b, &c.left_d,
                          &c.right_b, &c.right_d};
    for (std::size_t i = 0; i < axes.size(); ++i) {
        if (!*axes[i]) continue;
        const auto& axis = **axes[i];
        auto& motor = input.motors[i];
        if (axis.sampled_at_us == 0 || axis.sampled_at_us > frame.now_us ||
            !std::isfinite(axis.position_rad) || !std::isfinite(axis.velocity_rad_s) ||
            !std::isfinite(axis.measured_torque_nm.value_or(0.0))) continue;
        motor.valid = true;
        motor.precise_timestamp_us = axis.sampled_at_us;
        motor.position_rad = axis.position_rad;
        motor.velocity_rad_s = axis.velocity_rad_s;
        motor.speed_rpm = axis.velocity_rad_s / chassis::chassis_config::kRpmToRadPerSec;
        motor.torque_nm = axis.measured_torque_nm.value_or(0.0);
        motor.enabled = axis.enabled;
    }
    if (c.imu) {
        const auto& imu = *c.imu;
        const auto& q = imu.world_from_body_wxyz;
        const auto& w = imu.angular_velocity_rad_s;
        const auto& a = imu.specific_force_m_s2;
        const Eigen::Quaterniond orientation(q[0], q[1], q[2], q[3]);
        const auto finite = [](double x) { return std::isfinite(x); };
        if (std::ranges::all_of(w, finite) && std::ranges::all_of(a, finite) &&
            imu.sampled_at_us != 0 && imu.sampled_at_us <= frame.now_us &&
            orientation.coeffs().allFinite() && std::abs(orientation.squaredNorm() - 1.0) < 1e-6) {
            const auto r = orientation.normalized().toRotationMatrix();
            constexpr double deg = chassis::chassis_config::kDegToRad;
            constexpr double g = chassis::chassis_config::kGravity;
            auto& sample = input.imu;
            sample.valid = true;
            sample.sequence = sequence;
            sample.precise_timestamp_us = imu.sampled_at_us;
            sample.pitch_deg = std::atan2(r(2, 0), std::hypot(r(0, 0), r(1, 0))) / deg;
            sample.roll_deg = std::atan2(r(2, 1), r(2, 2)) / deg;
            sample.yaw_deg = std::atan2(r(1, 0), r(0, 0)) / deg;
            sample.pitch_rate_rad_s = -w[1];
            sample.roll_rate_rad_s = w[0];
            sample.yaw_rate_rad_s = w[2];
            sample.accel_g[0] = -a[1] / g;
            sample.accel_g[1] = a[0] / g;
            sample.accel_g[2] = a[2] / g;
            sample.vertical_accel_g = a[2] / g;
        }
    }
    const auto normalized_command = [](double x) { return std::abs(x) <= 1.0; };
    if (const auto& request = frame.chassis_request;
        request && request->sampled_at_us != 0 && request->sampled_at_us <= frame.now_us &&
        frame.now_us - request->sampled_at_us <= impl_->deadlines.remote_us &&
        normalized_command(request->forward) && normalized_command(request->turn) &&
        normalized_command(request->leg_length_rate)) {
        input.remote.sequence = sequence;
        input.remote.robot_enable = request->enable;
        input.remote.run = request->run;
        input.remote.chassis_x = request->forward;
        input.remote.chassis_rotate = request->turn;
        input.remote.fast_spin = request->fast_spin;
        input.remote.leg_length_delta = request->leg_length_rate;
        input.remote.climb_stairs = request->climb_stairs;
        input.remote.jump = request->jump;
    }
    input.remote_disable_pose = !input.remote.robot_enable;

    chassis::ChassisCycleInput observed{};
    const auto output = impl_->chassis_controller.Tick(
        input, frame.now_us, frame.chassis_permission, &observed);
    impl_->previous_us = frame.now_us;
    impl_->sequence = sequence;

    ControlOutput result{};
    result.chassis = Commands(output.motor_targets);
    result.chassis_idle = Commands(output.idle_motor_targets);
    result.observation = {
        static_cast<int>(impl_->chassis_controller.state()), observed.feedback_valid,
        observed.imu_fresh, observed.arm_complete,
        {observed.leg.left.hx, observed.leg.left.hz, observed.leg.right.hx, observed.leg.right.hz},
        {observed.leg.left.angle, observed.leg.right.angle},
        observed.hip_height_valid, observed.hip_height_m, observed.pitch, observed.pitch_rate,
        {observed.theta.left, observed.theta.right},
        output.motion.valid, output.motion.target_speed, output.motion.estimated_speed,
        observed.support_force_valid,
        {observed.raw_support_force_n.left, observed.raw_support_force_n.right},
        {observed.measured_support_force_n.left, observed.measured_support_force_n.right},
        observed.liftoff_elapsed_s,
        output.motion.target_position, output.motion.estimated_position,
        output.motion.unclamped_position_error,
        {observed.longitudinal_leg_force_n.left, observed.longitudinal_leg_force_n.right}};
    if (impl_->chassis_controller.state() == chassis::ChassisControlState::kRecovery) {
        const auto& recovery = impl_->chassis_controller.recovery_controller();
        const auto& reference = recovery.leg_angle_reference();
        result.observation.recovery = RecoveryObservation{
            static_cast<uint8_t>(recovery.phase()), observed.imu.vertical_accel_g,
            recovery.phase_elapsed_s(), recovery.upright_elapsed_s(),
            {reference.left, reference.right},
            {observed.leg.left.angle, observed.leg.right.angle}};
    }
    if (impl_->chassis_controller.state() == chassis::ChassisControlState::kJump) {
        result.observation.jump_phase =
            static_cast<std::uint8_t>(impl_->chassis_controller.jump_phase());
    }
    return result;
}
}  // namespace dust_control::control
