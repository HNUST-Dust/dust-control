/* SPDX-License-Identifier: Apache-2.0 */
#include <array>
#include <cassert>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <string_view>

#include "chassis/balance/balance_controller.h"

namespace chassis = dust_control::chassis;
namespace {
// 同时观察力矩、运动诊断和公开参考，避免为测试暴露私有状态。
std::array<double, 24> Values(const chassis::BalanceController& controller,
                              const chassis::ChassisControlOutput& output) {
    return {output.physical_wheel_torque.left,
            output.physical_wheel_torque.right,
            output.requested_body_on_leg_torque.left,
            output.requested_body_on_leg_torque.right,
            output.body_on_leg_torque.left,
            output.body_on_leg_torque.right,
            output.leg_axial_force.left,
            output.leg_axial_force.right,
            output.joint_torque.left.b,
            output.joint_torque.left.d,
            output.joint_torque.right.b,
            output.joint_torque.right.d,
            output.raw_body_speed,
            output.estimated_body_speed,
            output.measured_turn_wheel_speed,
            output.requested_turn_torque,
            output.allocated_turn_torque,
            output.differential_leg_torque,
            output.roll_reference,
            output.roll_compensation_force,
            controller.target_leg_length(),
            controller.target_yaw_rate(),
            controller.target_yaw_angle(),
            controller.filtered_yaw_rate()};
}

chassis::ChassisCycleInput ResetInput() {
    chassis::ChassisCycleInput input{};
    input.dt = 0.001;
    input.requested_enable = input.remote.run = true;
    input.remote.chassis_x = 0.6;
    input.remote.chassis_rotate = -0.4;
    input.imu.yaw_deg = 179;
    input.imu.yaw_rate_rad_s = 0.3;
    input.wheel_motor_speed_rpm = {120, -90};
    input.leg.left.length = 0.19;
    input.leg.right.length = 0.27;
    input.theta = {0.04, -0.08};
    input.common_theta = 0.12;
    input.pitch = -0.09;
    input.roll = 0.16;
    for (auto side : {chassis::Side::kLeft, chassis::Side::kRight}) {
        auto& leg = input.leg.Get(side);
        leg.jacobian[0][0] = 0.08;
        leg.jacobian[0][1] = -0.06;
        leg.jacobian[1][0] = 0.04;
        leg.jacobian[1][1] = 0.05;
    }
    return input;
}

void ResetContracts() {
    // 完整复位应清除估计；交接参考的连续性由独立用例验证。
    enum class Entry { kHistory, kEnable };
    for (auto entry : {Entry::kHistory, Entry::kEnable}) {
        chassis::ChassisConfig config;
        config.leg_length_ki = 250;
        chassis::BalanceController warm(2.0, config), fresh(2.0, config);
        warm.ResetForEnable();
        fresh.ResetForEnable();
        warm.set_target_leg_length(0.24);
        fresh.set_target_leg_length(0.24);
        auto input = ResetInput();
        for (unsigned i = 0; i < 300; ++i) {
            chassis::ChassisControlOutput output{};
            warm.Update(input, output);
        }
        assert(warm.target_yaw_rate() != 0);
        assert(warm.filtered_yaw_rate() != 0);
        if (entry == Entry::kHistory) {
            warm.Reset();
            assert(warm.target_leg_length() == 0.24);
        } else {
            warm.ResetForEnable();
            fresh.ResetForEnable();
            assert(warm.target_leg_length() == config.default_leg_length);
        }
        assert(warm.target_yaw_rate() == 0);
        assert(warm.target_yaw_angle() == 0);
        assert(warm.filtered_yaw_rate() == 0);
        // 重复同一个入口不应改变结果，随后验证 yaw 从新采样初始化。
        if (entry == Entry::kHistory) {
            warm.Reset();
        } else {
            warm.ResetForEnable();
        }
        input.imu.yaw_deg = -175;
        input.imu.yaw_rate_rad_s = -0.7;
        input.remote.chassis_x = input.remote.chassis_rotate = 0;
        for (unsigned i = 0; i < 20; ++i) {
            chassis::ChassisControlOutput actual{}, expected{};
            warm.Update(input, actual);
            fresh.Update(input, expected);
            assert(Values(warm, actual) == Values(fresh, expected));
            if (i == 0) {
                assert(warm.filtered_yaw_rate() == input.imu.yaw_rate_rad_s);
                assert(std::abs(warm.target_yaw_angle() -
                                input.imu.yaw_deg *
                                    chassis::chassis_config::kDegToRad) <
                       1e-12);
            }
        }
    }
    // 零时长探测让交接姿态不发生渐变，直接验证 Reset 保留非零姿态参考。
    chassis::BalanceController controller;
    auto pose = ResetInput();
    pose.dt = 0;
    pose.requested_enable = pose.remote.run = false;
    controller.SynchronizeReferences(pose);
    chassis::ChassisControlOutput before{};
    controller.Update(pose, before);
    const auto expected = Values(controller, before);
    auto disturbed = pose;
    disturbed.wheel_motor_speed_rpm = {-600, 420};
    disturbed.imu.yaw_deg = -90;
    for (unsigned i = 0; i < 30; ++i) {
        chassis::ChassisControlOutput output{};
        controller.Update(disturbed, output);
    }
    controller.Reset();
    chassis::ChassisControlOutput after{};
    controller.Update(pose, after);
    assert(after.roll_reference == pose.roll);
    assert(expected == Values(controller, after));
}

void LandingNeutralDecelerationPreservesDrivingCommands() {
    chassis::ChassisConfig config;
    config.body_acceleration_limit = 1.6;
    config.jump_landing_neutral_deceleration_mps2 = 3.6;
    chassis::BalanceController jump(3.69, config), flight(3.69, config);
    auto input = ResetInput();
    input.feedback_valid = input.imu_fresh = input.support_force_valid = true;
    input.measured_support_force_n = {60.0, 60.0};
    chassis::ChassisControlOutput jump_output{}, flight_output{};
    for (int i = 0; i < 100; ++i) {
        jump.UpdateMotionEstimation(input, jump_output, true);
        flight.UpdateMotionEstimation(input, flight_output, true);
    }
    jump.ResumeAfterJump(input, 0.0);
    flight.ResumeAfterAction(input, 0.0, true);
    jump.Update(input, jump_output);
    flight.Update(input, flight_output);
    const double initial_speed = std::abs(jump_output.motion.target_speed);
    assert(initial_speed > 0.01);
    assert(jump_output.motion.target_speed == flight_output.motion.target_speed);

    input.remote.chassis_x = 0.0;
    jump.Update(input, jump_output);
    flight.Update(input, flight_output);
    assert(std::abs(initial_speed - std::abs(jump_output.motion.target_speed) - 0.0036) < 1e-8);
    assert(std::abs(initial_speed - std::abs(flight_output.motion.target_speed) - 0.0016) < 1e-8);
}

void LandingPositionFeedbackRampsAfterBuffer() {
    chassis::BalanceController immediate, gradual;
    auto input = ResetInput();
    input.feedback_valid = input.imu_fresh = input.support_force_valid = true;
    input.measured_support_force_n = {60.0, 60.0};
    input.remote.chassis_x = input.remote.chassis_rotate = 0.0;
    input.wheel_motor_speed_rpm = {};
    input.imu.yaw_rate_rad_s = 0.0;
    immediate.ResumeAfterAction(input, 0.12, true);
    gradual.ResumeAfterAction(input, 0.12, true, 0.15);
    chassis::ChassisControlOutput full{}, ramped{};
    double buffered_torque = 0.0;
    double full_step = 0.0;
    for (int tick = 0; tick <= 450; ++tick) {
        immediate.Update(input, full);
        gradual.Update(input, ramped);
        const double before = full.physical_wheel_torque.left;
        const double after = ramped.physical_wheel_torque.left;
        if (tick < 300 || tick == 450) {
            assert(std::abs(after - before) < 1e-8);
        }
        if (tick == 299) {
            buffered_torque = before;
        } else if (tick == 300) {
            full_step = before - buffered_torque;
            assert(std::abs(full_step) > 1e-5);
            assert(std::abs(after - buffered_torque) < 1e-8);
        } else if (tick == 375) {
            assert(std::abs(after - (buffered_torque + 0.5 * full_step)) < 1e-8);
        }
    }
}

// 模拟运动中腾空和落地：对照同输入、不中断的 KF，验证交接没有暗中复位。
void MotionContinuity() {
    chassis::ChassisConfig config;
    config.motion_estimation.acceleration_process_noise = 140.15;
    config.motion_estimation.bias_random_walk_psd = 1e-6;
    config.motion_estimation.wheel_speed_variance = .00084406;
    config.motion_estimation.acceleration_variance = .11021;
    chassis::BalanceController controller(2.0, config), uninterrupted(2.0, config);
    auto input = ResetInput();
    input.feedback_valid = input.imu_fresh = input.support_force_valid = true;
    input.measured_support_force_n = {60, 60};
    input.forward_acceleration_valid = true;
    input.forward_acceleration_mps2 = .2;
    input.remote.chassis_x = input.remote.chassis_rotate = 0;
    chassis::ChassisControlOutput actual{}, expected{};
    const auto same_estimate = [&] {
        assert(actual.motion.valid && expected.motion.valid);
        assert(actual.estimated_body_speed == expected.estimated_body_speed);
        assert(actual.motion.acceleration_mps2 == expected.motion.acceleration_mps2);
        assert(actual.motion.acceleration_bias_mps2 ==
               expected.motion.acceleration_bias_mps2);
        assert(actual.motion.estimated_position == expected.motion.estimated_position);
        assert(actual.motion.estimation.covariance_diagonal ==
               expected.motion.estimation.covariance_diagonal);
    };
    for (unsigned i = 1; i <= 1000; ++i) {
        input.imu.sequence = i;
        controller.UpdateMotionEstimation(input, actual, true);
        uninterrupted.UpdateMotionEstimation(input, expected, true);
    }
    assert(std::abs(actual.estimated_body_speed) > .01);
    assert(std::abs(actual.motion.estimated_position) > .01);
    assert(std::abs(actual.motion.acceleration_bias_mps2) > .01);
    // 进入动作时同步参考也不能重复消费同一帧 IMU。
    controller.SynchronizeReferences(input);
    input.forward_acceleration_mps2 = 60;
    controller.UpdateMotionEstimation(input, actual, false);
    uninterrupted.UpdateMotionEstimation(input, expected, false);
    same_estimate();
    assert(!actual.motion.estimation.acceleration_used);
    // 即使支撑力仍报告接地，空中轮速也不能进入 KF。动作力矩不被改写。
    input.wheel_motor_speed_rpm = {6000, -6000};
    actual.physical_wheel_torque = {.left = .7, .right = -.8};
    actual.joint_torque.left.b = 1.25;
    for (unsigned i = 0; i < 50; ++i) {
        ++input.imu.sequence;
        input.forward_acceleration_mps2 = .5;
        controller.UpdateMotionEstimation(input, actual, false);
        uninterrupted.UpdateMotionEstimation(input, expected, false);
        same_estimate();
        assert(!actual.motion.estimation.wheel_speed_used);
        assert(actual.motion.estimation.acceleration_used);
    }
    assert(actual.physical_wheel_torque.left == .7);
    assert(actual.physical_wheel_torque.right == -.8);
    assert(actual.joint_torque.left.b == 1.25);
    const double landing_position = actual.motion.estimated_position;
    controller.SynchronizeReferences(input);
    controller.SynchronizeReferences(input);
    input.wheel_motor_speed_rpm = {120, -90};
    input.forward_acceleration_mps2 = 20;
    // 落地冲击新帧：同步后应与未重置 KF 完全一致，而非重新分配初始零偏。
    ++input.imu.sequence;
    controller.Update(input, actual);
    uninterrupted.UpdateMotionEstimation(input, expected, true);
    same_estimate();
    assert(actual.motion.estimation.wheel_speed_used);
    assert(actual.motion.target_position == landing_position);
    assert(controller.target_yaw_rate() == 0);
    // 人工重新使能仍执行完整复位。
    controller.ResetForEnable();
    chassis::BalanceController fresh(2.0, config);
    fresh.ResetForEnable();
    controller.Update(input, actual);
    fresh.Update(input, expected);
    same_estimate();
    assert(Values(controller, actual) == Values(fresh, expected));
}

void ImpactProtection() {
    for (const int direction : {-1, 1}) {
        chassis::ChassisConfig config;
        config.forward_acceleration_fusion_enabled = false;
        chassis::BalanceController controller(2.0, config);
        auto input = ResetInput();
        input.feedback_valid = input.imu_fresh = input.support_force_valid = true;
        input.measured_support_force_n = {60, 60};
        input.forward_acceleration_sample_valid = true;
        input.forward_acceleration_valid = true;
        input.remote.chassis_x = direction;
        input.remote.chassis_rotate = 0;
        input.imu.yaw_rate_rad_s = 0;
        // A credible approach can briefly exceed the commanded speed limit.
        const double approach_rpm = 1.3 * config.max_body_speed *
            config.wheel_reduction / (config.wheel_radius * chassis::chassis_config::kRpmToRadPerSec);
        input.wheel_motor_speed_rpm = {-approach_rpm * direction, approach_rpm * direction};
        const auto tick = [&](bool new_imu = true) {
            if (new_imu) {
                ++input.imu.sequence;
                input.imu.precise_timestamp_us += 1000;
            }
            controller.UpdateImpactProtection(input, true);
            chassis::ChassisControlOutput output;
            output.joint_control_active = true;
            controller.Update(input, output);
            return output;
        };

        for (int i = 0; i < 1000; ++i) {
            tick();
        }
        input.forward_acceleration_mps2 = 50.0 * direction;
        for (int i = 0; i < 3; ++i) {
            const auto output = tick();
            assert(direction * output.motion.estimated_speed > 0.4);
            assert(direction * output.motion.target_speed > 0.0);
            assert(!output.motion.estimation.acceleration_used);
        }

        if (direction > 0) {
            input.remote.chassis_x = 0.0;  // Coasting into the wall after releasing the stick.
        }
        input.forward_acceleration_mps2 *= -1;
        assert(direction * tick().motion.target_speed > 0.0);
        for (int i = 0; i < 4; ++i) {
            assert(direction * tick(false).motion.target_speed > 0.0);
        }
        input.imu.yaw_rate_rad_s = 0.8;  // The impact itself yaws the chassis.
        input.forward_acceleration_valid = false;
        const auto before_impact = tick();
        assert(direction * before_impact.motion.target_speed > 0.0);
        const auto impact = tick();
        assert(impact.motion.target_speed == 0.0);
        assert(impact.motion.target_position == impact.motion.estimated_position);
        assert(!impact.motion.estimation.wheel_speed_used);
        assert(!impact.motion.estimation.acceleration_used);
        assert(std::abs(impact.motion.estimated_speed - before_impact.motion.estimated_speed) < 0.1);
        assert(impact.joint_control_active);

        input.forward_acceleration_mps2 = 0.0;
        input.wheel_motor_speed_rpm = {};
        for (int i = 0; i < 120; ++i) {
            assert(tick().motion.target_speed == 0.0);
        }
        const auto blocked = tick();
        assert(blocked.motion.estimation.wheel_speed_used);
        assert(!blocked.motion.estimation.acceleration_used);
        input.remote.chassis_x = -direction;
        assert(direction * tick().motion.target_speed < 0.0);
    }
}

void Run(bool trace, double wheel_budget) {
    chassis::ChassisConfig config;
    config.leg_length_ki = 250.0;
    chassis::BalanceController controller(wheel_budget, config);
    chassis::ChassisCycleInput input{};
    input.feedback_valid = input.imu_fresh = true;
    for (unsigned tick = 0; tick < 3600; ++tick) {
        const double t = tick * 0.001;
        input.dt = tick % 3 == 0 ? 0.002 : 0.001;
        input.requested_enable = tick % 700 < 650;
        input.remote.run = tick % 900 < 800;
        input.remote.chassis_x = std::sin(3 * t);
        input.remote.chassis_rotate = std::cos(5 * t);
        input.remote.leg_length_delta = std::sin(7 * t);
        input.pitch = 0.07 * std::sin(2 * t);
        input.pitch_rate = 0.14 * std::cos(2 * t);
        input.roll = 0.12 * std::sin(t);
        input.common_theta = 0.06 * std::cos(t);
        input.theta = {0.09 * std::sin(t), -0.05 * std::cos(t)};
        input.theta_rate = {0.09 * std::cos(t), 0.05 * std::sin(t)};
        input.wheel_motor_speed_rpm = {180 * std::sin(t), 240 * std::cos(t)};
        input.imu.yaw_deg = std::remainder(175 + 30 * t, 360.0);
        input.imu.yaw_rate_rad_s = 0.3 * std::sin(9 * t);
        for (auto side : {chassis::Side::kLeft, chassis::Side::kRight}) {
            auto& leg = input.leg.Get(side);
            const bool right = side == chassis::Side::kRight;
            leg.length =
                right ? 0.24 + 0.02 * std::cos(t) : 0.19 + 0.03 * std::sin(t);
            leg.length_rate = right ? -0.02 * std::sin(t) : 0.03 * std::cos(t);
            leg.angle_rate = right ? -0.04 : 0.03;
            leg.jacobian[0][0] = right ? -0.07 : 0.08;
            leg.jacobian[0][1] = right ? 0.05 : -0.06;
            leg.jacobian[1][0] = right ? -0.03 : 0.04;
            leg.jacobian[1][1] = right ? -0.06 : 0.05;
        }
        if (tick == 0 || tick == 2400) {
            controller.ResetForEnable();
            assert(controller.target_leg_length() == config.default_leg_length);
            assert(controller.target_yaw_rate() == 0);
            assert(controller.filtered_yaw_rate() == 0);
        } else if (tick == 1200) {
            controller.SynchronizeReferences(input);
            assert(controller.target_leg_length() ==
                   0.5 * (input.leg.left.length + input.leg.right.length));
        } else if (tick == 1600) {
            const double length = controller.target_leg_length();
            controller.Reset();
            assert(controller.target_leg_length() == length);
            assert(controller.target_yaw_angle() == 0);
        } else if (tick == 2800) {
            controller.set_target_leg_length(0.15);
        }
        chassis::ExternalSupportForceCommand support;
        support.left_force_n = 45 + 10 * std::sin(t);
        support.right_force_n = 65 + 8 * std::cos(t);
        const bool external =
            (tick >= 600 && tick < 1000) || (tick >= 1800 && tick < 2100);
        const double previous_length = controller.target_leg_length();
        chassis::ChassisControlOutput output{};
        controller.Update(input, output, external ? &support : nullptr);
        if (!input.requested_enable || !input.remote.run) {
            assert(controller.target_leg_length() == previous_length);
        }
        assert(controller.target_leg_length() >=
               config.min_commanded_leg_length);
        assert(controller.target_leg_length() <=
               config.max_commanded_leg_length);
        if (external) {
            assert(output.roll_compensation_force ==
                   0.5 * (support.left_force_n - support.right_force_n));
        }
        assert(std::abs(output.allocated_turn_torque) <= wheel_budget);
        for (auto side : {chassis::Side::kLeft, chassis::Side::kRight}) {
            const auto& torque = output.joint_torque.Get(side);
            assert(std::isfinite(torque.b) && std::isfinite(torque.d));
            assert(std::abs(torque.b) <= config.joint_torque_limit);
            assert(std::abs(torque.d) <= config.joint_torque_limit);
        }
        if (trace) {
            std::cout << tick << ' ' << wheel_budget;
        }
        for (double value : Values(controller, output)) {
            assert(std::isfinite(value));
            if (trace) {
                std::cout << ' ' << value;
            }
        }
        if (trace) {
            std::cout << '\n';
        }
    }
}
void ConfiguredPostClimbLegLength() {
    chassis::ChassisConfig config;
    config.post_climb_leg_length = 0.235;
    chassis::BalanceController controller(2.0, config);
    auto input = ResetInput();
    input.leg.left.length = input.leg.right.length = 0.20;
    controller.ResumeAfterClimb(input, 0.0);
    for (int tick = 0; tick < 200; ++tick) {
        chassis::ChassisControlOutput output{};
        controller.Update(input, output);
    }
    assert(controller.target_leg_length() == 0.235);
}

void FastSpinYawDerating() {
    const chassis::ChassisConfig config;
    const auto check = [&](bool fast_spin, double command, double left_deg, double right_deg,
                           double expected_scale) {
        chassis::BalanceController controller(2.0, config);
        auto input = ResetInput();
        input.remote.fast_spin = fast_spin;
        input.remote.chassis_rotate = command;
        input.theta = {left_deg * std::numbers::pi / 180.0,
                       right_deg * std::numbers::pi / 180.0};
        chassis::ChassisControlOutput output{};
        const auto settle_ticks = static_cast<int>(std::ceil(
            config.max_yaw_rate() / (config.yaw_acceleration_limit() * input.dt)));
        for (int tick = 0; tick <= settle_ticks; ++tick) {
            controller.Update(input, output);
        }
        const double expected = -command * config.max_yaw_rate() * expected_scale;
        assert(std::abs(controller.target_yaw_rate() - expected) < 1e-9);
        if (expected_scale < 1.0) {
            const double yaw = input.imu.yaw_deg * std::numbers::pi / 180.0;
            assert(std::abs(controller.target_yaw_angle() - yaw) < 1e-9);
        }
    };
    check(true, 1.0, 5.0, 0.0, 1.0);
    check(true, 1.0, 8.5, 0.0, 0.5);
    check(true, -1.0, 0.0, 8.5, 0.5);
    check(true, 1.0, 12.0, 0.0, 0.0);
    check(true, 1.0, -15.0, 0.0, 0.0);
    check(true, 1.0, -176.0, 175.5, 0.5);
    check(false, 1.0, 15.0, 0.0, 1.0);
}

void SingleSupportRollFeedback() {
    chassis::ChassisConfig config;
    config.single_support_roll_force_limit = 40.0;
    auto input = ResetInput();
    input.feedback_valid = input.imu_fresh = input.support_force_valid = true;
    input.measured_support_force_n = {0.0, 70.0};
    input.roll = input.roll_rate = 0.0;
    const auto update = [&](const chassis::ChassisCycleInput& sample) {
        chassis::BalanceController controller(2.0, config);
        chassis::ChassisControlOutput output{};
        output.joint_control_active = true;
        controller.Update(sample, output);
        assert(output.joint_control_active);
        assert(!output.lqr.height_control_active);
        return output;
    };
    const auto baseline = update(input);
    input.roll = -0.02;
    const auto angle = update(input);
    input.roll = 0.0;
    input.roll_rate = -0.2;
    const auto rate = update(input);
    for (const auto& output : {angle, rate}) {
        assert(output.roll_compensation_force > 0.0);
        assert(output.leg_axial_force.left > baseline.leg_axial_force.left);
        assert(output.leg_axial_force.right < baseline.leg_axial_force.right);
        assert(output.physical_wheel_torque.left == 0.0);
    }
    input.roll_rate = -5.0;
    assert(update(input).roll_compensation_force == 40.0);
    input.measured_support_force_n = {70.0, 70.0};
    assert(update(input).roll_compensation_force == 0.0);
}
}  // namespace
int main(int argc, char** argv) {
    const bool trace = argc == 2 && std::string_view(argv[1]) == "--trace";
    std::cout << std::setprecision(17);
    ResetContracts();
    MotionContinuity();
    LandingPositionFeedbackRampsAfterBuffer();
    LandingNeutralDecelerationPreservesDrivingCommands();
    ImpactProtection();
    ConfiguredPostClimbLegLength();
    FastSpinYawDerating();
    SingleSupportRollFeedback();
    Run(trace, 0.0);
    Run(trace, 2.0);
}
