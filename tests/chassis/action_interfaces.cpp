/* SPDX-License-Identifier: Apache-2.0 */
#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <string_view>

#include "chassis/chassis_types.h"
#include "chassis/actions/climb_stairs_controller.h"
#include "chassis/actions/flight_controller.h"
#include "chassis/actions/jump_controller.h"
#include "chassis/actions/recovery_controller.h"

namespace chassis = dust_control::chassis;
namespace {
void SetPose(chassis::ChassisCycleInput& input, double left_length,
             double right_length, double left_angle, double right_angle,
             const chassis::ChassisConfig& config = {}) {
    for (auto side : {chassis::Side::kLeft, chassis::Side::kRight}) {
        const bool right = side == chassis::Side::kRight;
        const auto hardware = config.leg_hardware(right);
        const double length = right ? right_length : left_length;
        const double angle = right ? right_angle : left_angle;
        const double raw_angle =
            hardware.leg_angle_offset + hardware.leg_coordinate_sign * angle;
        double d = 0, b = 0;
        bool solved = false;
        for (int seed_d = -3; seed_d <= 3 && !solved; ++seed_d) {
            for (int seed_b = -3; seed_b <= 3 && !solved; ++seed_b) {
                solved = chassis::InverseKinematics(
                    length * std::sin(raw_angle), -length * std::cos(raw_angle),
                    hardware.kinematic_branch, seed_d, seed_b, d, b, config);
            }
        }
        assert(solved);
        input.joint_position.Get(side) = {b, d};
        auto& leg = input.leg.Get(side);
        assert(chassis::ComputeLegKinematics(
            d, b, 0, 0, hardware.kinematic_branch, leg, config));
        leg.angle = hardware.leg_coordinate_sign *
                    std::remainder(leg.angle - hardware.leg_angle_offset,
                                   chassis::chassis_config::kTwoPi);
    }
}
void CheckControl(const chassis::ChassisControlOutput& control) {
    assert(control.physical_wheel_torque.left == 0);
    assert(control.physical_wheel_torque.right == 0);
    for (const auto& target : control.motor_targets) {
        assert(target.mode == dust_control::devices::MotorMode::kNone);
    }
    for (auto side : {chassis::Side::kLeft, chassis::Side::kRight}) {
        for (auto joint : {chassis::Joint::kB, chassis::Joint::kD}) {
            assert(std::isfinite(control.joint_torque.Get(side).Get(joint)));
        }
    }
}
void Trace(bool trace, int action, int phase, bool finished, bool failed,
           bool gimbal_disable, const chassis::ChassisControlOutput& control) {
    if (trace) {
        std::cout << action << ' ' << phase << ' ' << finished << ' ' << failed
                  << ' ' << gimbal_disable << ' '
                  << control.joint_control_active << ' '
                  << control.joint_torque.left.b << ' '
                  << control.joint_torque.left.d << ' '
                  << control.joint_torque.right.b << ' '
                  << control.joint_torque.right.d << '\n';
    }
}
void RecoveryPaths(bool trace) {
    std::array<bool, 7> visited{};
    enum class Scenario {
        kUpright,
        kGimbal,
        kInvalidAcceleration,
        kTurnoverTimeout,
        kDrawbackTimeout,
        kTurnoverStuck,
        kSwingTimeout,
        kSwingEscape
    };
    for (auto scenario :
         {Scenario::kUpright, Scenario::kGimbal, Scenario::kInvalidAcceleration,
          Scenario::kTurnoverTimeout, Scenario::kDrawbackTimeout,
          Scenario::kTurnoverStuck, Scenario::kSwingTimeout,
          Scenario::kSwingEscape}) {
        chassis::RecoveryController recovery;
        chassis::ChassisCycleInput input{};
        input.pitch = 0.03;
        input.roll = -0.02;
        if (scenario == Scenario::kUpright) {
            SetPose(input, 0.20, 0.25, 0.48, -0.32);
        } else {
            SetPose(input, 0.18, 0.22, 0.05, -0.06);
        }
        chassis::RecoveryGimbalStatus gimbal;
        gimbal.available = scenario == Scenario::kGimbal ||
                           (scenario == Scenario::kSwingTimeout ||
                            scenario == Scenario::kSwingEscape);
        gimbal.aligned = gimbal.safe_for_leg_motion = false;
        bool terminal = false;
        unsigned swing_ticks = 0;
        visited[size_t(recovery.phase())] = true;
        for (unsigned tick = 0; tick < 8500; ++tick) {
            input.imu.vertical_accel_g = 1;
            if (scenario == Scenario::kInvalidAcceleration) {
                input.imu.vertical_accel_g = 0;
            } else if (scenario == Scenario::kTurnoverTimeout ||
                       scenario == Scenario::kTurnoverStuck ||
                       (gimbal.available && tick < 30)) {
                input.imu.vertical_accel_g = -1;
            }
            if (scenario == Scenario::kUpright && tick >= 60) {
                if (recovery.phase() == chassis::RecoveryPhase::kSwing) {
                    SetPose(input, 0.31, 0.31, input.pitch + 1.45,
                            tick < 120 ? -0.32 : input.pitch + 1.45);
                } else {
                    SetPose(input, 0.15, 0.15, input.pitch, input.pitch);
                }
            }
            input.roll = input.imu.vertical_accel_g < 0.0
                ? chassis::chassis_config::kTwoPi * 0.5 : -0.02;
            if (scenario == Scenario::kTurnoverStuck) {
                SetPose(input, 0.33, 0.33, 0, 0);
            }
            if (gimbal.available) {
                gimbal.aligned = gimbal.safe_for_leg_motion = tick >= 80;
                if (recovery.phase() == chassis::RecoveryPhase::kSwing) {
                    ++swing_ticks;
                    double angle = input.pitch + 1.45;
                    double length = 0.33;
                    if (scenario == Scenario::kSwingTimeout ||
                        (scenario == Scenario::kSwingEscape &&
                         swing_ticks < 650)) {
                        angle = 0;
                    } else if (scenario == Scenario::kSwingEscape &&
                               swing_ticks < 700) {
                        angle =
                            input.pitch + chassis::chassis_config::kTwoPi * 0.5;
                        length = 0.15;
                    }
                    SetPose(input, length, length, angle, angle);
                } else if (recovery.phase() ==
                           chassis::RecoveryPhase::kDrawBack) {
                    SetPose(input, 0.15, 0.15, input.pitch, input.pitch);
                }
            }
            const auto result = recovery.Update(input, gimbal);
            if (scenario == Scenario::kUpright && tick < 169) {
                assert(result.phase == chassis::RecoveryPhase::kSwing);
                if (tick == 1) {
                    const auto &target = recovery.leg_angle_reference();
                    assert(target.left > 0.48 && target.right < -0.32);
                }
            }
            CheckControl(result.control);
            visited[size_t(result.phase)] = true;
            assert(result.phase == recovery.phase());
            assert(result.request_gimbal_disable ==
                   (result.phase != chassis::RecoveryPhase::kReturn));
            assert(result.finished ==
                   (result.phase == chassis::RecoveryPhase::kReturn));
            assert(result.failed ==
                   (result.phase == chassis::RecoveryPhase::kFailed));
            Trace(trace, int(scenario), int(result.phase), result.finished,
                  result.failed, result.request_gimbal_disable, result.control);
            if (result.finished || result.failed) {
                assert(!result.failed || !result.control.joint_control_active);
                assert(result.finished == ((scenario == Scenario::kUpright ||
                                            scenario == Scenario::kGimbal) ||
                                           scenario == Scenario::kSwingEscape));
                terminal = true;
                break;
            }
        }
        assert(terminal);
        recovery.Reset();
        assert(recovery.phase() == chassis::RecoveryPhase::kInit);
    }
    assert(std::all_of(visited.begin(), visited.end(),
                       [](bool value) { return value; }));
}

void RecoveryTurnoverBrakingAndSwing() {
    using chassis::chassis_config::kDegToRad;
    chassis::RecoveryController recovery;
    chassis::ChassisCycleInput input{};
    input.dt = 0.001;
    input.roll = 180.0 * kDegToRad;
    input.imu.vertical_accel_g = -1.0;
    SetPose(input, 0.25, 0.25, -1.5, -1.5);
    assert(recovery.Update(input).phase == chassis::RecoveryPhase::kTurnOver);
    recovery.Update(input);
    const double start = recovery.leg_angle_reference().left;
    recovery.Update(input);
    const double sweep = recovery.leg_angle_reference().left;
    assert(std::abs(sweep - start + 220.0 * kDegToRad * input.dt) < 1e-9);
    assert(sweep == recovery.leg_angle_reference().right);

    input.roll = 70.0 * kDegToRad;
    input.imu.vertical_accel_g = 0.3;
    SetPose(input, 0.25, 0.25, sweep, sweep);
    recovery.Update(input);
    const double approach_rate = -(recovery.leg_angle_reference().left - sweep) /
                                 (kDegToRad * input.dt);
    assert(approach_rate > 70.0 && approach_rate < 220.0);

    input.roll = 15.0 * kDegToRad;
    input.roll_rate = 180.0 * kDegToRad;
    input.imu.vertical_accel_g = 1.0;
    const double held_reference = recovery.leg_angle_reference().left;
    for (int i = 0; i < 120; ++i) {
        assert(recovery.Update(input).phase == chassis::RecoveryPhase::kTurnOver);
        assert(recovery.leg_angle_reference().left == held_reference);
    }
    input.roll_rate = 0.0;
    for (int i = 1; i <= 25; ++i) {
        const auto result = recovery.Update(input);
        assert(result.phase == (i == 25 ? chassis::RecoveryPhase::kSwing
                                         : chassis::RecoveryPhase::kTurnOver));
    }
    const double swing_start = recovery.leg_angle_reference().left;
    recovery.Update(input);
    assert(std::abs(recovery.leg_angle_reference().left - swing_start +
                    220.0 * kDegToRad * input.dt) < 1e-9);
}
void ClimbPaths(bool trace) {
    std::array<bool, 5> visited{};
    enum class Scenario { kSuccess, kMotion1Timeout, kMotion2Timeout };
    for (auto scenario : {Scenario::kSuccess, Scenario::kMotion1Timeout,
                          Scenario::kMotion2Timeout}) {
        chassis::ClimbStairsController climb;
        chassis::ChassisCycleInput input{};
        input.pitch = 0.03;
        SetPose(input, 0.18, 0.22, 0.05, -0.06);
        bool terminal = false;
        visited[size_t(climb.phase())] = true;
        for (unsigned tick = 0; tick < 1500; ++tick) {
            if (scenario != Scenario::kMotion1Timeout && tick >= 40) {
                if (climb.phase() == chassis::ClimbStairsPhase::kMotion1) {
                    SetPose(input, 0.33, 0.33, input.pitch + 1.45,
                            input.pitch + 1.45);
                } else if (scenario == Scenario::kSuccess &&
                           climb.phase() ==
                               chassis::ClimbStairsPhase::kMotion2) {
                    SetPose(input, 0.15, 0.15, input.pitch, input.pitch);
                }
            }
            const auto result = climb.Update(input);
            CheckControl(result.control);
            visited[size_t(result.phase)] = true;
            assert(result.phase == climb.phase());
            assert(result.finished ==
                   (result.phase == chassis::ClimbStairsPhase::kReturn));
            assert(result.failed ==
                   (result.phase == chassis::ClimbStairsPhase::kFailed));
            Trace(trace, 20 + int(scenario), int(result.phase), result.finished,
                  result.failed, false, result.control);
            if (result.finished || result.failed) {
                assert(!result.control.joint_control_active);
                assert(result.finished == (scenario == Scenario::kSuccess));
                terminal = true;
                break;
            }
        }
        assert(terminal);
        climb.Reset();
        assert(climb.phase() == chassis::ClimbStairsPhase::kInit);
    }
    assert(std::all_of(visited.begin(), visited.end(),
                       [](bool value) { return value; }));
}
void JumpTakeoffWheelFeedforward() {
    const auto thrust = [](double feedforward, double initial_pitch,
                           double initial_pitch_rate, double length,
                           std::optional<double> stationary_feedforward = std::nullopt,
                           double wheel_motor_rpm = 0.0, double command = 0.0) {
        chassis::ChassisConfig config;
        config.jump_thrust_pitch_wheel_feedforward_nm = feedforward;
        config.jump_stationary_thrust_pitch_wheel_feedforward_nm = stationary_feedforward;
        chassis::JumpController jump(config);
        chassis::ChassisCycleInput input{};
        input.pitch = initial_pitch;
        input.pitch_rate = initial_pitch_rate;
        input.wheel_motor_speed_rpm = {wheel_motor_rpm, wheel_motor_rpm};
        input.remote.chassis_x = command;
        SetPose(input, 0.15, 0.15, 0.0, 0.0, config);
        assert(jump.Update(input).phase == chassis::JumpPhase::kThrust);
        input.pitch = input.pitch_rate = 0.0;
        SetPose(input, length, length, 0.0, 0.0, config);
        return jump.Update(input).control;
    };
    const auto check = [&](double pitch, double pitch_rate, double length, double expected) {
        const auto base = thrust(0.0, pitch, pitch_rate, length);
        const auto trial = thrust(-1.2, pitch, pitch_rate, length);
        for (auto side : {chassis::Side::kLeft, chassis::Side::kRight}) {
            assert(std::abs(trial.physical_wheel_torque.Get(side) -
                            base.physical_wheel_torque.Get(side) - expected) < 1e-9);
            assert(trial.joint_torque.Get(side).b == base.joint_torque.Get(side).b);
            assert(trial.joint_torque.Get(side).d == base.joint_torque.Get(side).d);
        }
    };
    check(0.0, 0.0, 0.220, 0.0);
    check(0.0, 0.0, 0.280, -1.2);
    check(0.1, 0.0, 0.280, 0.0);
    check(0.0, 0.3, 0.280, 0.0);

    const auto general = thrust(-1.2, 0.0, 0.0, 0.280).physical_wheel_torque;
    const auto stopped = thrust(-1.2, 0.0, 0.0, 0.280, -1.5).physical_wheel_torque;
    const auto rolling = thrust(-1.2, 0.0, 0.0, 0.280, -1.5, 300.0).physical_wheel_torque;
    const auto driving = thrust(-1.2, 0.0, 0.0, 0.280, -1.5, 0.0, 0.6).physical_wheel_torque;
    for (auto side : {chassis::Side::kLeft, chassis::Side::kRight}) {
        assert(std::abs(stopped.Get(side) - general.Get(side) + 0.3) < 1e-9);
        assert(rolling.Get(side) == general.Get(side));
        assert(driving.Get(side) == general.Get(side));
    }
}

void JumpLandingSupportGate() {
    chassis::ChassisConfig config;
    config.liftoff_min_leg_length_m = 0.186;
    config.flight_return_requires_stable_landing = true;
    chassis::FlightController jump_landing(config);
    chassis::FlightController grounded_landing(config);
    chassis::FlightController normal_flight(config);
    const chassis::FlightLandingControl landing{
        .leg_length = 0.210, .pitch_feedback_scale = 0.0,
        .support_weight_fraction = 0.50, .touchdown_support_n = 45.0};
    auto grounded_control = landing;
    grounded_control.grounded_support_weight_fraction = 0.60;
    chassis::ChassisCycleInput input{};
    input.dt = 0.001;
    input.feedback_valid = input.imu_fresh = input.support_force_valid = true;

    const auto sample = [&](double right_length, double right_force) {
        SetPose(input, 0.205, right_length, 0.0, 0.0, config);
        input.leg.left.length_rate = input.leg.right.length_rate = -0.1;
        input.measured_support_force_n = {50.0, right_force};
    };
    sample(0.181, 50.0);
    bool left_touchdown_confirmed = false;
    for (int i = 0; i < 40; ++i) {
        const auto baseline = jump_landing.Update(input, true, landing);
        const auto adjusted = grounded_landing.Update(input, true, grounded_control);
        assert(!baseline.finished && !adjusted.finished);
        assert(!adjusted.touched_down.right);
        assert(adjusted.control.leg_axial_force.right == baseline.control.leg_axial_force.right);
        if (adjusted.touched_down.left) {
            left_touchdown_confirmed = true;
            assert(adjusted.control.leg_axial_force.left > baseline.control.leg_axial_force.left);
        } else {
            assert(adjusted.control.leg_axial_force.left == baseline.control.leg_axial_force.left);
        }
    }
    assert(left_touchdown_confirmed);
    sample(0.205, 20.0);
    for (int i = 0; i < 40; ++i) {
        assert(!jump_landing.Update(input, true, landing).finished);
    }
    sample(0.205, 50.0);
    for (int i = 0; i < 14; ++i) {
        const auto result = jump_landing.Update(input, true, landing);
        assert(!result.finished && !result.touched_down.right);
    }
    bool returned = false;
    for (int i = 0; i < 32; ++i) {
        returned |= jump_landing.Update(input, true, landing).finished;
        assert(!normal_flight.Update(input, true).finished);
    }
    assert(returned);
}

void ConfiguredJumpExitLengths() {
    chassis::ChassisConfig config;
    config.jump_thrust_exit_leg_length = 0.320;
    config.jump_air_retract_leg_length = 0.190;
    chassis::JumpController jump(config);
    chassis::ChassisCycleInput input{};
    input.dt = 0.001;
    SetPose(input, 0.15, 0.15, 0.0, 0.0, config);
    assert(jump.Update(input).phase == chassis::JumpPhase::kThrust);
    SetPose(input, 0.321, 0.319, 0.0, 0.0, config);
    assert(jump.Update(input).phase == chassis::JumpPhase::kThrust);
    SetPose(input, 0.321, 0.321, 0.0, 0.0, config);
    assert(jump.Update(input).phase == chassis::JumpPhase::kAirRetract);
    SetPose(input, 0.190, 0.175, 0.0, 0.0, config);
    for (int tick = 0; tick < 100; ++tick) {
        assert(jump.Update(input).phase == chassis::JumpPhase::kAirRetract);
    }
    SetPose(input, 0.190, 0.190, 0.0, 0.0, config);
    for (int tick = 0; tick < 99; ++tick) {
        assert(jump.Update(input).phase == chassis::JumpPhase::kAirRetract);
    }
    assert(jump.Update(input).phase == chassis::JumpPhase::kAir);
}

void JumpPaths(bool trace) {
    std::array<bool, 7> visited{};
    enum class Scenario {
        kSuccess,
        kThrustTimeout,
        kRetractTimeout,
        kAirTimeout,
        kTotalTimeout
    };
    for (auto scenario : {Scenario::kSuccess, Scenario::kThrustTimeout,
                          Scenario::kRetractTimeout, Scenario::kAirTimeout,
                          Scenario::kTotalTimeout}) {
        chassis::JumpController jump;
        chassis::ChassisCycleInput input{};
        input.pitch = 0.03;
        input.theta = {0.05, -0.04};
        input.theta_rate = {0.02, -0.03};
        input.imu.yaw_deg = 175;
        unsigned thrust_ticks = 0, air_ticks = 0;
        bool terminal = false;
        visited[size_t(jump.phase())] = true;
        for (unsigned tick = 0; tick < 2200; ++tick) {
            const auto phase = jump.phase();
            if (phase == chassis::JumpPhase::kInit ||
                phase == chassis::JumpPhase::kPreCompress) {
                const double length =
                    scenario == Scenario::kTotalTimeout || tick < 20 ? 0.22
                                                                     : 0.15;
                SetPose(input, length, length, 0.05, -0.04);
            } else if (phase == chassis::JumpPhase::kThrust) {
                ++thrust_ticks;
                const double length =
                    scenario == Scenario::kThrustTimeout ||
                            (scenario == Scenario::kTotalTimeout &&
                             thrust_ticks < 250)
                        ? 0.22
                        : 0.335;
                SetPose(input, length, length, 0.05, -0.04);
            } else if (phase == chassis::JumpPhase::kAirRetract) {
                const double length =
                    scenario == Scenario::kRetractTimeout ? 0.24 : 0.16;
                SetPose(input, length, length, 0.05, -0.04);
            } else if (phase == chassis::JumpPhase::kAir) {
                ++air_ticks;
                SetPose(input, 0.20, 0.21, 0.05, -0.04);
                input.leg.left.length_rate = input.leg.right.length_rate =
                    scenario == Scenario::kSuccess ? -0.1 : 0.0;
                input.feedback_valid = input.imu_fresh = true;
                input.support_force_valid = true;
                // A leg can retract in the air. Give it no ground reaction at first.
                if (scenario == Scenario::kSuccess && air_ticks > 30) {
                    input.measured_support_force_n = {60.0, 60.0};
                }
            }
            const auto result = jump.Update(input);
            if (phase == chassis::JumpPhase::kAir &&
                scenario == Scenario::kSuccess && air_ticks <= 30) {
                assert(result.phase == chassis::JumpPhase::kAir);
            }
            visited[size_t(result.phase)] = true;
            assert(result.phase == jump.phase());
            assert(result.finished ==
                   (result.phase == chassis::JumpPhase::kReturn));
            assert(result.failed ==
                   (result.phase == chassis::JumpPhase::kFailed));
            if (phase == chassis::JumpPhase::kInit ||
                phase == chassis::JumpPhase::kPreCompress) {
                assert(result.precompress_leg_length.has_value());
                assert(!result.control.bypass_gas_spring_compensation);
            } else {
                assert(!result.precompress_leg_length.has_value());
                assert(result.control.bypass_gas_spring_compensation ==
                       (phase == chassis::JumpPhase::kThrust));
            }
            if (phase != chassis::JumpPhase::kAir) {
                assert(!result.control.joint_control_active);
            }
            for (double value : {result.control.physical_wheel_torque.left,
                                 result.control.physical_wheel_torque.right,
                                 result.control.body_on_leg_torque.left,
                                 result.control.body_on_leg_torque.right,
                                 result.control.leg_axial_force.left,
                                 result.control.leg_axial_force.right}) {
                assert(std::isfinite(value));
            }
            Trace(trace, 30 + int(scenario), int(result.phase), result.finished,
                  result.failed, false, result.control);
            if (trace) {
                std::cout << "jump "
                          << result.precompress_leg_length.has_value() << ' '
                          << result.precompress_leg_length.value_or(0) << ' '
                          << result.control.bypass_gas_spring_compensation
                          << ' ' << result.control.physical_wheel_torque.left
                          << ' ' << result.control.physical_wheel_torque.right
                          << ' ' << result.control.body_on_leg_torque.left
                          << ' ' << result.control.body_on_leg_torque.right
                          << ' ' << result.control.leg_axial_force.left << ' '
                          << result.control.leg_axial_force.right << '\n';
            }
            if (result.finished || result.failed) {
                assert(result.finished == (scenario == Scenario::kSuccess));
                if (scenario == Scenario::kAirTimeout) {
                    assert(air_ticks >= 1500);
                }
                if (scenario == Scenario::kTotalTimeout) {
                    assert(air_ticks < 1500 && tick >= 1999);
                }
                terminal = true;
                break;
            }
        }
        assert(terminal);
        jump.Reset();
        assert(jump.phase() == chassis::JumpPhase::kInit);
        SetPose(input, 0.15, 0.15, 0.05, -0.04);
        const auto restarted = jump.Update(input);
        assert(restarted.phase == chassis::JumpPhase::kThrust);
        assert(restarted.precompress_leg_length.has_value());
    }
    assert(std::all_of(visited.begin(), visited.end(),
                       [](bool value) { return value; }));
}

void JointMapping(bool trace) {
    chassis::ChassisConfig config;
    config.joint_position_kp = 0;
    chassis::ChassisCycleInput input{};
    input.imu.vertical_accel_g = 1;
    SetPose(input, 0.18, 0.22, 0.05, -0.06, config);
    input.joint_velocity = {{0.1, -0.2}, {0.3, -0.4}};
    chassis::RecoveryController recovery(config);
    chassis::ClimbStairsController climb(config);
    const chassis::RecoveryGimbalStatus gimbal{};
    const auto recovery_result = recovery.Update(input, gimbal);
    const auto climb_result = climb.Update(input);
    for (const auto& control :
         {recovery_result.control, climb_result.control}) {
        assert(control.joint_control_active);
        CheckControl(control);
        for (auto side : {chassis::Side::kLeft, chassis::Side::kRight}) {
            for (auto joint : {chassis::Joint::kB, chassis::Joint::kD}) {
                const double expected =
                    -config.joint_speed_kp *
                    input.joint_velocity.Get(side).Get(joint);
                assert(std::abs(control.joint_torque.Get(side).Get(joint) -
                                expected) < 1e-12);
            }
        }
        Trace(trace, 40, 0, false, false, false, control);
    }
}
void FlightLiftoff() {
    chassis::FlightController flight;
    chassis::ChassisCycleInput input{};
    input.dt = 0.001;
    input.leg.left.length = input.leg.right.length = 0.24;
    chassis::ChassisSupportForceEstimate force{};
    force.valid = true;

    for (int tick = 0; tick < 40; ++tick) {
        force.filtered_force_n = tick % 2 == 0
            ? chassis::SidePair<double>{0.0, 80.0}
            : chassis::SidePair<double>{80.0, 0.0};
        assert(!flight.UpdateLiftoffDetection(input, force, true));
    }

    for (bool fast_spin : {false, true}) {
        flight.Reset();
        input.remote.fast_spin = fast_spin;
        force.filtered_force_n = fast_spin
            ? chassis::SidePair<double>{80.0, 0.0}
            : chassis::SidePair<double>{0.0, 80.0};
        const int hold_ticks = fast_spin ? 100 : 20;
        for (int tick = 1; tick <= hold_ticks; ++tick) {
            assert(flight.UpdateLiftoffDetection(input, force, true) ==
                   (tick == hold_ticks));
        }
    }

    flight.Reset();
    input.remote.fast_spin = false;
    force.filtered_force_n = {0.0, 80.0};
    constexpr double deg = chassis::chassis_config::kDegToRad;
    input.theta = {14.0 * deg, 30.0 * deg};
    for (int tick = 0; tick < 19; ++tick) {
        assert(!flight.UpdateLiftoffDetection(input, force, true));
    }
    for (double angle : {15.0, -15.0, -16.0}) {
        input.theta.left = angle * deg;
        assert(!flight.UpdateLiftoffDetection(input, force, true));
        assert(flight.liftoff_elapsed_s() == 0.0);
    }
    input.theta.left = -14.0 * deg;
    for (int tick = 1; tick <= 20; ++tick) {
        assert(flight.UpdateLiftoffDetection(input, force, true) == (tick == 20));
    }
}
void FlightTouchdown() {
    chassis::ChassisConfig config;
    config.liftoff_max_leg_length_m = 0.305;
    chassis::FlightController flight(config);
    chassis::ChassisCycleInput input{};
    input.dt = 0.001;
    input.support_force_valid = true;
    SetPose(input, 0.294, 0.310, 0.0, 0.0, config);
    input.leg.left.length_rate = input.leg.right.length_rate = -0.10;
    for (int tick = 0; tick < 10; ++tick) {
        const auto result = flight.Update(input, true);
        assert(!result.touched_down.left && !result.touched_down.right);
    }
    input.leg.left.length_rate = input.leg.right.length_rate = 0.0;
    input.measured_support_force_n = {60.0, 90.0};
    for (int tick = 1; tick <= 15; ++tick) {
        const auto result = flight.Update(input, true);
        assert(result.touched_down.left == (tick == 15));
        assert(!result.touched_down.right && !result.finished);
    }
    SetPose(input, 0.294, 0.300, 0.0, 0.0, config);
    for (int tick = 1; tick <= 15; ++tick) {
        const auto result = flight.Update(input, true);
        assert(result.touched_down.right == (tick == 15));
        assert(result.finished == (tick == 15));
    }
}

void FlightSupportHandoff() {
    chassis::ChassisConfig config;
    config.liftoff_min_leg_length_m = 0.186;
    config.flight_return_requires_stable_landing = true;
    config.flight_return_max_height_difference_m = 0.030;
    enum class Scenario { kFlat, kStepDown, kNearLimit };
    for (const auto scenario : {Scenario::kFlat, Scenario::kStepDown, Scenario::kNearLimit}) {
        const bool step_down = scenario == Scenario::kStepDown;
        const bool near_limit = scenario == Scenario::kNearLimit;
        chassis::FlightController flight(config);
        chassis::ChassisCycleInput input{};
        input.dt = 0.001;
        input.feedback_valid = input.imu_fresh = input.support_force_valid = true;
        input.hip_height_valid = true;
        SetPose(input, near_limit ? 0.182 : 0.24, 0.24, 0.0, 0.0, config);
        input.measured_support_force_n = {48.0, 0.0};
        input.theta_rate.left = 0.2;
        chassis::ChassisSupportForceEstimate support{};
        support.valid = true;
        support.filtered_force_n = input.measured_support_force_n;
        for (int tick = 1; tick <= 20; ++tick) {
            assert(flight.UpdateLiftoffDetection(input, support, true) == (tick == 20));
        }

        const auto entry = flight.Update(input, true);
        assert(entry.touched_down.left == !near_limit && !entry.touched_down.right);
        assert((std::abs(entry.control.physical_wheel_torque.left) > 0.0) == !near_limit);
        assert(entry.control.physical_wheel_torque.right == 0.0);
        for (int tick = 0; tick < 20; ++tick) {
            const auto result = flight.Update(input, true);
            assert(result.touched_down.left == !near_limit && !result.touched_down.right);
            assert(!result.finished);
        }

        input.flat_ground_mismatch_m = step_down ? 0.10 : 0.0;
        input.measured_support_force_n.right = 40.0;
        if (near_limit) {
            for (int tick = 0; tick < 10; ++tick) {
                const auto result = flight.Update(input, true);
                assert(!result.touched_down.left && !result.touched_down.right);
            }
            SetPose(input, 0.24, 0.24, 0.0, 0.0, config);
        }
        for (int tick = 1; tick <= 10; ++tick) {
            const auto result = flight.Update(input, true);
            assert(result.touched_down.right == (!step_down && tick == 10));
            assert(!result.finished);
        }
        if (step_down) {
            // A wheel on a different level takes the regular touchdown route.
            input.leg.right.length_rate = -0.10;
            input.measured_support_force_n.right = 75.0;
            for (int tick = 0; tick < 30; ++tick) {
                assert(!flight.Update(input, true).finished);
            }
            assert(flight.touched_down().right);
            input.flat_ground_mismatch_m = 0.0;
        }
        for (int tick = 0; tick < 15; ++tick) {
            flight.Update(input, true);
        }
        assert(flight.CanReturnToBalance(input));
    }
}

void FlightReLiftoff() {
    chassis::ChassisConfig config;
    chassis::FlightController flight(config);
    chassis::ChassisCycleInput input{};
    input.dt = 0.001;
    input.support_force_valid = true;
    input.measured_support_force_n = {70.0, 0.0};
    SetPose(input, 0.25, 0.25, 0.0, 0.0, config);
    input.leg.left.length_rate = -0.1;
    for (int tick = 0; tick < 30; ++tick) {
        flight.Update(input, true);
    }
    assert(flight.touched_down().left);
    input.leg.left.length_rate = 0.0;
    input.theta.left = 0.10;
    input.measured_support_force_n.left = 0.0;
    for (int tick = 1; tick < 20; ++tick) {
        assert(flight.Update(input, true).touched_down.left);
    }
    input.measured_support_force_n.left = 70.0;
    assert(flight.Update(input, true).touched_down.left);
    input.measured_support_force_n.left = 0.0;
    chassis::FlightControllerOutput result{};
    for (int tick = 1; tick <= 20; ++tick) {
        result = flight.Update(input, true);
        assert(result.touched_down.left == (tick < 20));
    }
    assert(result.control.physical_wheel_torque.left == 0.0);
    assert(result.control.leg_axial_force.left == config.flight_airborne_push_force);
    input.measured_support_force_n.left = 70.0;
    for (int tick = 0; tick < 20; ++tick) {
        assert(!flight.Update(input, true).touched_down.left);
    }
    input.leg.left.length_rate = -0.10;
    for (int tick = 0; tick < 30; ++tick) {
        flight.Update(input, true);
    }
    assert(flight.touched_down().left);
}

void FlightReturnHeightDifference() {
    chassis::ChassisConfig config;
    config.flight_return_max_height_difference_m = 0.030;
    chassis::FlightController flight(config);
    chassis::ChassisCycleInput input{};
    input.dt = 0.001;
    input.hip_height_valid = input.support_force_valid = true;
    input.flat_ground_mismatch_m = 0.220;
    input.measured_support_force_n = {80.0, 80.0};
    SetPose(input, 0.25, 0.25, 0.0, 0.0, config);
    input.leg.left.length_rate = input.leg.right.length_rate = -0.10;
    for (int tick = 0; tick < 30; ++tick) {
        assert(!flight.Update(input, true).finished);
    }
    assert(flight.touched_down().left && flight.touched_down().right);
    input.flat_ground_mismatch_m = -0.005;
    for (int tick = 0; tick < 10; ++tick) {
        assert(!flight.Update(input, true).finished);
    }
    input.hip_height_valid = false;
    assert(!flight.Update(input, true).finished);
    input.hip_height_valid = true;
    for (int tick = 1; tick <= 15; ++tick) {
        assert(flight.Update(input, true).finished == (tick == 15));
    }
}

void FlightReturnStableLanding() {
    chassis::ChassisConfig config;
    config.flight_return_requires_stable_landing = true;
    config.flight_return_max_height_difference_m = 0.030;
    config.liftoff_max_leg_length_m = 0.305;
    chassis::FlightController flight(config);
    chassis::ChassisCycleInput input{};
    input.dt = 0.001;
    input.feedback_valid = input.imu_fresh = input.support_force_valid = true;
    input.hip_height_valid = true;
    input.measured_support_force_n = {75.0, 75.0};
    input.roll = 3.0;
    SetPose(input, 0.25, 0.25, 0.0, 0.0, config);
    input.leg.left.length_rate = input.leg.right.length_rate = -0.10;
    for (int tick = 0; tick < 40; ++tick) {
        assert(!flight.Update(input, true).finished);
    }
    assert(flight.touched_down().left && flight.touched_down().right);
    input.roll = 0.0;
    const auto check_blocked = [&] {
        for (int tick = 0; tick < 15; ++tick) {
            assert(!flight.Update(input, true).finished);
        }
    };
    input.pitch = 0.50;
    check_blocked();
    input.pitch = 0.0;
    input.roll_rate = 2.2;
    check_blocked();
    input.roll_rate = 0.0;
    input.pitch_rate = -2.2;
    check_blocked();
    input.pitch_rate = 0.0;
    input.support_force_valid = false;
    check_blocked();
    input.support_force_valid = true;
    SetPose(input, 0.25, 0.31, 0.0, 0.0, config);
    check_blocked();
    SetPose(input, 0.25, 0.25, 0.0, 0.0, config);
    for (int tick = 0; tick < 10; ++tick) {
        assert(!flight.Update(input, true).finished);
    }
    input.measured_support_force_n.right = 0.0;
    assert(!flight.Update(input, true).finished);
    assert(flight.touched_down().right);
    input.measured_support_force_n.right = 75.0;
    for (int tick = 1; tick <= 15; ++tick) {
        const auto result = flight.Update(input, true);
        assert(result.finished == (tick == 15));
        assert(result.control.joint_control_active);
    }
    assert(flight.CanReturnToBalance(input));
    input.measured_support_force_n.right = 0.0;
    assert(!flight.CanReturnToBalance(input));
    assert(flight.Update(input, true).phase == chassis::FlightPhase::kAir);
    input.measured_support_force_n.right = 75.0;
    for (int tick = 1; tick <= 15; ++tick) {
        assert(flight.Update(input, true).finished == (tick == 15));
    }
}

void FlightRollDamping() {
    chassis::ChassisConfig config;
    chassis::FlightController baseline(config);
    config.flight_single_support_roll_enabled = true;
    chassis::FlightController damped(config);
    chassis::ChassisCycleInput input{};
    input.dt = 0.001;
    input.imu_fresh = input.support_force_valid = true;
    input.roll_rate = 2.0;
    input.measured_support_force_n = {70.0, 0.0};
    SetPose(input, 0.25, 0.25, 0.0, 0.0, config);
    chassis::ChassisSupportForceEstimate support{};
    support.valid = true;
    support.filtered_force_n = input.measured_support_force_n;
    for (int tick = 0; tick < 15; ++tick) {
        damped.UpdateLiftoffDetection(input, support, true);
    }
    const std::array support_n{70.0, 45.0, 29.0, 45.0};
    const std::array expected_correction_n{-30.0, -30.0, 0.0, 0.0};
    for (size_t tick = 0; tick < support_n.size(); ++tick) {
        input.measured_support_force_n.left = support_n[tick];
        const auto reference = baseline.Update(input, true);
        const auto result = damped.Update(input, true);
        const double correction = result.control.leg_axial_force.left -
                                  reference.control.leg_axial_force.left;
        assert(std::abs(correction - expected_correction_n[tick]) < 1e-9);
        assert(result.control.leg_axial_force.right ==
               reference.control.leg_axial_force.right);
        CheckControl(result.control);
    }
}
void FlightStepDownLegCoordination() {
    chassis::ChassisConfig config;
    config.liftoff_max_leg_length_m = 0.305;
    chassis::FlightController baseline(config);
    config.flight_step_down_leg_coordination_enabled = true;
    chassis::FlightController coordinated(config);
    chassis::ChassisCycleInput input{};
    input.dt = 0.001;
    input.imu_fresh = input.support_force_valid = true;
    input.roll_rate = -2.0;
    input.measured_support_force_n = {0.0, 70.0};
    SetPose(input, 0.25, 0.25, 0.0, 0.0, config);
    chassis::ChassisSupportForceEstimate support{};
    support.valid = true;
    support.filtered_force_n = input.measured_support_force_n;
    for (int tick = 0; tick < 15; ++tick) {
        coordinated.UpdateLiftoffDetection(input, support, true);
    }
    for (int tick = 0; tick < 10; ++tick) {
        const auto reference = baseline.Update(input, true).control;
        const auto result = coordinated.Update(input, true).control;
        assert(result.leg_axial_force.left > reference.leg_axial_force.left);
        assert(result.leg_axial_force.right < reference.leg_axial_force.right);
        CheckControl(result);
    }
    input.roll_rate = 0.0;
    const auto reference = baseline.Update(input, true).control;
    const auto result = coordinated.Update(input, true).control;
    assert(result.leg_axial_force.left == reference.leg_axial_force.left);
    assert(result.leg_axial_force.right == reference.leg_axial_force.right);
}

void FlightTorqueLimitedRoll() {
    chassis::ChassisConfig config;
    config.flight_single_support_roll_enabled = true;
    config.flight_roll_use_joint_torque_limit = true;
    chassis::FlightController flight(config);
    chassis::ChassisCycleInput input{};
    input.dt = 0.001;
    input.imu_fresh = input.support_force_valid = true;
    input.measured_support_force_n = {70.0, 0.0};
    SetPose(input, 0.25, 0.25, 0.0, 0.0, config);
    chassis::ChassisSupportForceEstimate support{};
    support.valid = true;
    support.filtered_force_n = input.measured_support_force_n;
    for (int tick = 0; tick < 15; ++tick) {
        flight.UpdateLiftoffDetection(input, support, true);
    }
    input.roll_rate = -5.0;
    const auto increase = flight.Update(input, true).control;
    const auto& joint = increase.joint_torque.left;
    assert(std::abs(std::max(std::abs(joint.b), std::abs(joint.d)) -
                    config.joint_torque_limit) < 1e-9);
    assert(increase.leg_axial_force.left > config.force_limit);
    CheckControl(increase);

    input.roll_rate = 5.0;
    const auto decrease = flight.Update(input, true).control;
    assert(std::abs(decrease.leg_axial_force.left - 15.0) < 1e-9);
    assert(increase.leg_axial_force.right == decrease.leg_axial_force.right);
    CheckControl(decrease);
}
}  // namespace
int main(int argc, char** argv) {
    if (argc == 2 && std::string_view(argv[1]) == "--flight-liftoff") {
        FlightLiftoff();
        FlightTouchdown();
        FlightSupportHandoff();
        FlightReLiftoff();
        FlightReturnHeightDifference();
        FlightReturnStableLanding();
        FlightRollDamping();
        FlightStepDownLegCoordination();
        FlightTorqueLimitedRoll();
        return 0;
    }
    const bool trace = argc == 2 && std::string_view(argv[1]) == "--trace";
    std::cout << std::setprecision(17);
    RecoveryTurnoverBrakingAndSwing();
    {
        // 短腿直立重使能：应直接进入 kDrawBack 而不经过 kSwing 猛伸腿。
        using chassis::chassis_config::kDegToRad;
        chassis::RecoveryController recovery;
        chassis::ChassisCycleInput input{};
        input.dt = 0.001;
        input.imu.vertical_accel_g = 1.0;
        input.pitch = 10.4 * kDegToRad;
        input.roll = 0.1 * kDegToRad;
        SetPose(input, 0.156, 0.155, -19.5 * kDegToRad, -20.5 * kDegToRad);
        const auto first = recovery.Update(input);
        assert(first.phase == chassis::RecoveryPhase::kDrawBack);
        for (int tick = 0; tick < 80; ++tick) {
            if (tick >= 20) {
                SetPose(input, 0.15, 0.15, input.pitch, input.pitch);
            }
            const auto step = recovery.Update(input);
            assert(step.phase != chassis::RecoveryPhase::kSwing);
            if (step.finished) {
                break;
            }
        }
        assert(recovery.phase() == chassis::RecoveryPhase::kReturn);
    }
    {
        // 翻倒后双腿叉开压在车底导致对齐卡死时，应突破对齐死锁并推进扫腿参考角。
        using chassis::chassis_config::kDegToRad;
        chassis::RecoveryController recovery;
        chassis::ChassisCycleInput input{};
        input.dt = 0.001;
        input.imu.vertical_accel_g = -0.7;
        input.pitch = -42.0 * kDegToRad;
        input.roll = -143.0 * kDegToRad;
        SetPose(input, 0.335, 0.332, 108.5 * kDegToRad, 121.6 * kDegToRad);
        const double mid = 115.05 * kDegToRad;
        for (int tick = 0; tick < 700; ++tick) {
            const auto step = recovery.Update(input);
            assert(step.phase == chassis::RecoveryPhase::kTurnOver);
        }
        assert(std::remainder(recovery.leg_angle_reference().left - mid,
                              chassis::chassis_config::kTwoPi) < -10.0 * kDegToRad);
    }
    {
        // 头朝底盘侧方且 pitch<0 时，翻身选 dir=+1（经前侧翻配合头转180°）并限速等待云台避让。
        using chassis::chassis_config::kDegToRad;
        chassis::RecoveryController recovery;
        chassis::ChassisCycleInput input{};
        input.dt = 0.001;
        input.roll = 148.0 * kDegToRad;
        input.pitch = -45.0 * kDegToRad;
        input.imu.vertical_accel_g = -0.6;
        SetPose(input, 0.33, 0.33, 1.5, 1.5);
        chassis::RecoveryGimbalStatus gimbal{true, false, false, true, 90.0 * kDegToRad};
        assert(recovery.Update(input, gimbal).phase == chassis::RecoveryPhase::kTurnOver);
        assert(recovery.turnover_direction() == 1);
        recovery.Update(input, gimbal);
        const double start = recovery.leg_angle_reference().left;
        recovery.Update(input, gimbal);
        const double delta = recovery.leg_angle_reference().left - start;
        assert(std::abs(delta - 110.0 * kDegToRad * input.dt) < 1e-9);

        // 头朝侧方但 pitch>=0 时，翻身选 dir=-1（经后侧翻配合头转0°）并同样限速等待避让。
        recovery.Reset();
        input.pitch = 45.0 * kDegToRad;
        assert(recovery.Update(input, gimbal).phase == chassis::RecoveryPhase::kTurnOver);
        assert(recovery.turnover_direction() == -1);
        recovery.Update(input, gimbal);
        const double start_neg = recovery.leg_angle_reference().left;
        recovery.Update(input, gimbal);
        const double delta_neg = recovery.leg_angle_reference().left - start_neg;
        assert(std::abs(delta_neg + 110.0 * kDegToRad * input.dt) < 1e-9);

        // 即使超过 6s 限速超时，只要云台仍横在侧向，防撞护栏仍必须阻挡大腿扫入 >=95° 干涉区。
        recovery.Reset();
        input.roll = 180.0 * kDegToRad;
        input.pitch = 60.0 * kDegToRad;
        input.imu.vertical_accel_g = -0.5;
        SetPose(input, 0.33, 0.33, 29.0 * kDegToRad, 29.0 * kDegToRad);
        for (int tick = 0; tick < 7000; ++tick) {
            const auto res = recovery.Update(input, gimbal);
            assert(res.phase == chassis::RecoveryPhase::kTurnOver);
            const double ref_l = recovery.leg_angle_reference().left;
            assert(std::abs(ref_l) <= 96.0 * kDegToRad);
            SetPose(input, 0.33, 0.33, ref_l, ref_l);
            input.leg.left.angle_rate = 1.0;
            input.leg.right.angle_rate = 1.0;
        }
    }
    {
        // kYawFront 在云台未对齐时必须阻塞摆腿，超时 3s 安全进入 kFailed。
        chassis::RecoveryController recovery;
        chassis::ChassisCycleInput input{};
        input.dt = 0.001;
        input.imu.vertical_accel_g = 1.0;
        SetPose(input, 0.33, 0.33, 0.0, 0.0);
        chassis::RecoveryGimbalStatus gimbal{true, false, false, false, 0.0};
        for (int tick = 0; tick < 3050; ++tick) {
            const auto step = recovery.Update(input, gimbal);
            assert(step.phase != chassis::RecoveryPhase::kSwing);
            if (step.failed) break;
        }
        assert(recovery.phase() == chassis::RecoveryPhase::kFailed);
    }
    RecoveryPaths(trace);
    ClimbPaths(trace);
    JointMapping(trace);
    ConfiguredJumpExitLengths();
    JumpLandingSupportGate();
    JumpTakeoffWheelFeedforward();
    JumpPaths(trace);
}
