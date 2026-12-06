/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include <array>
#include <cmath>

#include "chassis_types.h"
#include "chassis/leg/leg_joint_coordinates.h"
#include "chassis/leg/leg_kinematics.h"

namespace dust_control::chassis {

// 上安装点 P 与 AG 刚性连接，包含沿 A→G 的分量和有符号法向分量。
// P = (upper_along_ag/AG) * G + (upper_offset/AG) * (-Gz, Gx)。
// 下安装点 Q = G + (lower_distance/GH) * (H-G)。
// 伸长弹簧产生广义力矩 +F * d|Q-P|/dq。
// 按原始运动学列顺序 [D, B] 返回方向相反的电机补偿力矩。
inline std::array<double, 2> ComputeGasSpringCompensation(
    const LegKinematics& leg, double phi_d, double ag, double gh,
    double upper_along_ag, double upper_offset, double lower_distance, double force) {
    if (!std::isfinite(phi_d) || !std::isfinite(ag) || !std::isfinite(gh) ||
        !std::isfinite(upper_along_ag) || !std::isfinite(upper_offset) ||
        !std::isfinite(lower_distance) || !std::isfinite(force) ||
        ag <= 0.0 || gh <= 0.0 || lower_distance < 0.0 ||
        lower_distance > gh || force <= 0.0) {
        return {};
    }

    const double ratio = lower_distance / gh;
    const double coefficient = 1.0 - ratio - upper_along_ag / ag;
    const double normal_ratio = upper_offset / ag;
    const double gx = ag * std::cos(phi_d);
    const double gz = -ag * std::sin(phi_d);
    const double sx = coefficient * gx + ratio * leg.hx + normal_ratio * gz;
    const double sz = coefficient * gz + ratio * leg.hz - normal_ratio * gx;
    const double length = std::hypot(sx, sz);
    if (!std::isfinite(length) || length < 1.0e-6) {
        return {};
    }

    std::array<double, 2> torque{};
    for (size_t column = 0U; column < 2U; ++column) {
        const double dx =
            ratio * leg.jacobian[0][column] +
            (column == 0U ? coefficient * gz - normal_ratio * gx : 0.0);
        const double dz =
            ratio * leg.jacobian[1][column] -
            (column == 0U ? coefficient * gx + normal_ratio * gz : 0.0);
        torque[column] = -force * (sx * dx + sz * dz) / length;
        if (!std::isfinite(torque[column])) {
            return {};
        }
    }

    return torque;
}

// 共享几何参数映射；结果为 [B, D] 顺序的电机反向补偿力矩，
// 使用原始运动学坐标，不使用估计器的传感器极性。
inline JointPair<double> ConfiguredGasSpringCompensation(
    Side side, const ChassisCycleInput& input,
    const ChassisConfig& config = {}) {
    using namespace chassis_config;
    const double force = side == Side::kLeft ? config.gas_spring_left_force
                                             : config.gas_spring_right_force;
    const double offset = side == Side::kLeft
                              ? config.gas_spring_left_upper_offset
                              : config.gas_spring_right_upper_offset;
    const auto torque = ComputeGasSpringCompensation(
        input.leg.Get(side),
        JointDLinkAngle(input.joint_position.Get(side).d, config),
        config.length_ag, config.length_gh, config.gas_spring_upper_along_ag,
        offset, config.gas_spring_lower_distance, force);
    return {torque[1], torque[0]};
}

}  // namespace dust_control::chassis
