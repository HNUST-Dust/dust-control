/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

#include "gimbal_interfaces.hpp"

namespace dust_control::gimbal {

// 摩擦轮（M3508 / C620）与拨盘（M2006 / C610）速度闭环参数。
// 基于实机 1 kHz 辨识与 103 颗连发过球数据整定：
//   - 摩擦轮 3508：K_acc ≈ 4.53 (rpm/s)/cnt，空载前馈 b ≈ 0.055 cnt/rpm
//   - 拨盘 2006：  K_acc ≈ 20.5 (rpm/s)/cnt，空载前馈 b ≈ 0.090 cnt/rpm
// 运行态采用：速度前馈 + 积分分离/条件抗饱和 PI + 边界层平滑滑模（sat）
//             + 左右摩擦轮交叉耦合转速同步；
// 使能态下摇杆回中采用纯比例阻尼主动零速制动（单调无反向回弹，低于死区归零防发热）。
struct FrictionFeederConfig {
    // 摩擦轮目标转速（电机转子 RPM；60 mm 轮径下 7000 RPM 对应线速度 ~22.0 m/s，兼顾 24 V 反电动势回速余量）。
    double friction_target_rpm = 7000.0;
    // 拨盘目标转速（M2006 电机转子 RPM；总减速比 36*2.5=90:1，9 颗/圈 -> 15000 RPM 对应 25 Hz 拨球）。
    double feeder_target_rpm = 15000.0;
    // 旋转方向符号（左摩擦轮顺时针、右摩擦轮逆时针、拨盘正向逆时针）。
    double friction_left_sign = 1.0;
    double friction_right_sign = -1.0;
    double feeder_sign = 1.0;

    // 摩擦轮（M3508 / C620）高刚度抗扰 + 平滑左右同步参数：
    //   integral_zone=120、ki=40 抑制高频积分抬高过冲；kp=25 加快 7000 RPM 下过球尾段回速。
    double friction_kp = 22.0;
    double friction_ki = 25.0;
    double friction_kd = 0.06;
    double friction_kd_lpf_hz = 45.0;
    double friction_kff = 0.055;
    double friction_smc_k = 450.0;
    double friction_smc_phi = 150.0;
    double friction_k_sync = 5.0;
    double friction_sync_limit = 2000.0;
    double friction_integral_zone_rpm = 80.0;
    double friction_i_limit = 3500.0;
    int16_t friction_max_current = 15000;
    int16_t friction_brake_max_current = 6000;

    // 拨盘（M2006 / C610）PI + 前馈 + 平滑滑模参数：
    double feeder_kp = 4.0;
    double feeder_ki = 60.0;
    double feeder_kff = 0.090;
    double feeder_smc_k = 350.0;
    double feeder_smc_phi = 150.0;
    double feeder_integral_zone_rpm = 600.0;
    double feeder_i_limit = 3500.0;
    int16_t feeder_max_current = 8000;
    int16_t feeder_brake_max_current = 5000;

    // 拨盘卡球堵转检测与自动反转解卡参数：
    //   总减速比 36*2.5=90:1，拨盘 9 颗/圈 -> 拨盘 1 颗球角度（40°）= 10.0 圈 M2006 转子。
    bool feeder_anti_jam_enabled = true;
    double feeder_total_gear_ratio = 90.0;
    double feeder_balls_per_rev = 9.0;
    // 堵转判定条件：同向转速 < 800 RPM 且同向实测电流 >= 4500（DJI 原值，实测卡球堵转 ~8000），
    // 持续 100 ms 触发（正常启动 < 25 ms 即冲过 2000 RPM，不误触发）。
    double feeder_jam_speed_rpm = 800.0;
    int16_t feeder_jam_current_threshold = 4500;
    double feeder_jam_detect_time_s = 0.10;
    // 触发后自动反转 1 颗小球角度（10 圈转子），反转转速 6000 RPM（力矩足、约 110~130 ms 完成）。
    double feeder_unjam_balls = 1.0;
    double feeder_unjam_speed_rpm = 6000.0;
    double feeder_unjam_timeout_s = 0.30;
    double feeder_unjam_cooldown_s = 0.10;

    // 主动制动停稳死区：|RPM| <= stop_deadband_rpm 后释放为 0 电流。
    double stop_deadband_rpm = 25.0;
};

struct FrictionFeederOutput {
    int16_t friction_left_current = 0;
    int16_t friction_right_current = 0;
    int16_t feeder_current = 0;
    double friction_left_target_rpm = 0.0;
    double friction_right_target_rpm = 0.0;
    double feeder_target_rpm = 0.0;
    bool feeder_unjamming = false;
    bool active = false;
};

// 摩擦轮与拨盘速度闭环控制器（PI + 前馈 + 平滑滑模 + 左右轮交叉耦合同步 + 主动零速制动 + 拨盘堵转自动反转解卡）：
// 失能、遥控超时或对应电机反馈失效时自动清零积分并输出 0 电流。
class FrictionFeederController {
   public:
    explicit FrictionFeederController(FrictionFeederConfig config = {})
        : config_(config) {}

    void Reset() {
        friction_left_i_ = 0.0;
        friction_right_i_ = 0.0;
        friction_left_d_.Reset();
        friction_right_d_.Reset();
        feeder_i_ = 0.0;
        ResetAntiJam();
    }

    FrictionFeederOutput Update(bool remote_fresh,
                                const input::RemoteInputState& remote,
                                const GimbalMotorState& friction_left,
                                const GimbalMotorState& friction_right,
                                const GimbalMotorState& feeder, double dt_s,
                                bool external_fire_request = false) {
        FrictionFeederOutput out{};
        const bool gimbal_enabled = remote.robot_enable || remote.gimbal_enable;
        if (!remote_fresh || !gimbal_enabled ||
            !(dt_s > 0.0 && std::isfinite(dt_s))) {
            Reset();
            return out;
        }

        const bool want_friction = remote.friction_wheel;
        int feeder_dir = remote.plucker > 0.5F    ? 1
                         : remote.plucker < -0.5F ? -1
                                                  : 0;
        if (feeder_dir == 0 && external_fire_request && want_friction) {
            feeder_dir = 1;
        }
        bool braking = false;

        if (want_friction) {
            out.friction_left_target_rpm =
                config_.friction_left_sign * config_.friction_target_rpm;
            out.friction_right_target_rpm =
                config_.friction_right_sign * config_.friction_target_rpm;

            // 仅当左右两轮反馈同时新鲜有效时启用交叉耦合转速同步项，防止单轮掉线拖偏另一轮。
            double sync_mag = 0.0;
            if (config_.friction_k_sync > 0.0 && friction_left.fresh &&
                friction_left.feedback.valid && friction_right.fresh &&
                friction_right.feedback.valid &&
                std::isfinite(friction_left.feedback.speed_rpm) &&
                std::isfinite(friction_right.feedback.speed_rpm)) {
                const double v_left =
                    config_.friction_left_sign * friction_left.feedback.speed_rpm;
                const double v_right = config_.friction_right_sign *
                                       friction_right.feedback.speed_rpm;
                sync_mag = std::clamp(
                    config_.friction_k_sync * (v_right - v_left),
                    -config_.friction_sync_limit, config_.friction_sync_limit);
            }

            out.friction_left_current = ComputeControl(
                friction_left, out.friction_left_target_rpm,
                config_.friction_kp, config_.friction_ki, config_.friction_kff,
                config_.friction_smc_k, config_.friction_smc_phi,
                config_.friction_left_sign * sync_mag,
                config_.friction_integral_zone_rpm, config_.friction_i_limit,
                config_.friction_max_current, dt_s, friction_left_i_,
                config_.friction_kd, config_.friction_kd_lpf_hz,
                &friction_left_d_);
            out.friction_right_current = ComputeControl(
                friction_right, out.friction_right_target_rpm,
                config_.friction_kp, config_.friction_ki, config_.friction_kff,
                config_.friction_smc_k, config_.friction_smc_phi,
                -config_.friction_right_sign * sync_mag,
                config_.friction_integral_zone_rpm, config_.friction_i_limit,
                config_.friction_max_current, dt_s, friction_right_i_,
                config_.friction_kd, config_.friction_kd_lpf_hz,
                &friction_right_d_);
        } else {
            friction_left_i_ = 0.0;
            friction_right_i_ = 0.0;
            friction_left_d_.Reset();
            friction_right_d_.Reset();
            bool left_braking = false;
            bool right_braking = false;
            out.friction_left_current = ComputeBrake(
                friction_left, config_.friction_kp,
                config_.friction_brake_max_current, config_.stop_deadband_rpm,
                left_braking);
            out.friction_right_current = ComputeBrake(
                friction_right, config_.friction_kp,
                config_.friction_brake_max_current, config_.stop_deadband_rpm,
                right_braking);
            braking = braking || left_braking || right_braking;
        }

        if (feeder_dir != 0) {
            const bool feeder_valid =
                feeder.fresh && feeder.feedback.valid &&
                std::isfinite(feeder.feedback.speed_rpm);
            if (!feeder_valid) {
                feeder_i_ = 0.0;
                ResetAntiJam();
            } else {
                // 若操作手主动切换拨盘方向，立即中止当前解卡并按新方向响应。
                if (unjam_active_ && feeder_dir != unjam_source_dir_) {
                    ResetAntiJam();
                    feeder_i_ = 0.0;
                }

                if (unjam_active_) {
                    const double rev_sign =
                        -static_cast<double>(unjam_source_dir_) *
                        config_.feeder_sign;
                    const double rev_rpm = rev_sign * feeder.feedback.speed_rpm;
                    if (rev_rpm > 0.0) {
                        unjam_turned_rev_ += (rev_rpm / 60.0) * dt_s;
                    }
                    unjam_elapsed_s_ += dt_s;

                    const double target_rev =
                        (config_.feeder_balls_per_rev > 0.0 &&
                         config_.feeder_total_gear_ratio > 0.0 &&
                         config_.feeder_unjam_balls > 0.0)
                            ? (config_.feeder_unjam_balls *
                               config_.feeder_total_gear_ratio /
                               config_.feeder_balls_per_rev)
                            : 0.0;
                    const bool angle_done = unjam_turned_rev_ >= target_rev;
                    const bool timed_out =
                        config_.feeder_unjam_timeout_s > 0.0 &&
                        unjam_elapsed_s_ >= config_.feeder_unjam_timeout_s;
                    if (angle_done || timed_out) {
                        unjam_active_ = false;
                        unjam_source_dir_ = 0;
                        unjam_turned_rev_ = 0.0;
                        unjam_elapsed_s_ = 0.0;
                        unjam_cooldown_s_ =
                            std::max(0.0, config_.feeder_unjam_cooldown_s);
                        feeder_i_ = 0.0;
                    }
                } else if (config_.feeder_anti_jam_enabled &&
                           config_.feeder_jam_detect_time_s > 0.0 &&
                           config_.feeder_unjam_balls > 0.0) {
                    if (unjam_cooldown_s_ > 0.0) {
                        unjam_cooldown_s_ =
                            std::max(0.0, unjam_cooldown_s_ - dt_s);
                        jam_detect_timer_ = 0.0;
                    } else {
                        const double cmd_sign =
                            static_cast<double>(feeder_dir) *
                            config_.feeder_sign;
                        const double dir_rpm =
                            cmd_sign * feeder.feedback.speed_rpm;
                        const double dir_cur =
                            cmd_sign *
                            static_cast<double>(feeder.feedback.raw_current);
                        if (dir_rpm < config_.feeder_jam_speed_rpm &&
                            dir_cur >= static_cast<double>(
                                           config_.feeder_jam_current_threshold)) {
                            jam_detect_timer_ += dt_s;
                            if (jam_detect_timer_ >=
                                config_.feeder_jam_detect_time_s) {
                                unjam_active_ = true;
                                unjam_source_dir_ = feeder_dir;
                                unjam_turned_rev_ = 0.0;
                                unjam_elapsed_s_ = 0.0;
                                jam_detect_timer_ = 0.0;
                                feeder_i_ = 0.0;
                            }
                        } else {
                            jam_detect_timer_ = 0.0;
                        }
                    }
                } else {
                    jam_detect_timer_ = 0.0;
                }
            }

            if (unjam_active_) {
                out.feeder_unjamming = true;
                out.feeder_target_rpm =
                    -static_cast<double>(unjam_source_dir_) *
                    config_.feeder_sign * config_.feeder_unjam_speed_rpm;
            } else {
                out.feeder_target_rpm =
                    static_cast<double>(feeder_dir) * config_.feeder_sign *
                    config_.feeder_target_rpm;
            }
            out.feeder_current = ComputeControl(
                feeder, out.feeder_target_rpm, config_.feeder_kp,
                config_.feeder_ki, config_.feeder_kff, config_.feeder_smc_k,
                config_.feeder_smc_phi, 0.0, config_.feeder_integral_zone_rpm,
                config_.feeder_i_limit, config_.feeder_max_current, dt_s,
                feeder_i_);
        } else {
            feeder_i_ = 0.0;
            ResetAntiJam();
            bool feeder_braking = false;
            out.feeder_current = ComputeBrake(
                feeder, config_.feeder_kp, config_.feeder_brake_max_current,
                config_.stop_deadband_rpm, feeder_braking);
            braking = braking || feeder_braking;
        }

        out.active = want_friction || feeder_dir != 0 || braking;
        return out;
    }

   private:
    void ResetAntiJam() {
        unjam_active_ = false;
        unjam_source_dir_ = 0;
        jam_detect_timer_ = 0.0;
        unjam_turned_rev_ = 0.0;
        unjam_elapsed_s_ = 0.0;
        unjam_cooldown_s_ = 0.0;
    }

    static int16_t ComputeBrake(const GimbalMotorState& motor, double kp,
                                int16_t brake_max_current,
                                double stop_deadband_rpm, bool& braking) {
        braking = false;
        if (!motor.fresh || !motor.feedback.valid ||
            !std::isfinite(motor.feedback.speed_rpm) ||
            std::abs(motor.feedback.speed_rpm) <= stop_deadband_rpm) {
            return 0;
        }
        braking = true;
        const double limit =
            static_cast<double>(std::max<int16_t>(0, brake_max_current));
        const double raw =
            std::clamp(-kp * motor.feedback.speed_rpm, -limit, limit);
        return static_cast<int16_t>(std::lround(raw));
    }

    struct SpeedDerivState {
        double last_rpm = 0.0;
        double accel_lpf = 0.0;
        bool primed = false;
        void Reset() {
            last_rpm = 0.0;
            accel_lpf = 0.0;
            primed = false;
        }
    };

    static int16_t ComputeControl(const GimbalMotorState& motor,
                                  double target_rpm, double kp, double ki,
                                  double kff, double smc_k, double smc_phi,
                                  double u_sync, double integral_zone_rpm,
                                  double i_limit, int16_t max_current,
                                  double dt_s, double& integral,
                                  double kd = 0.0, double kd_lpf_hz = 80.0,
                                  SpeedDerivState* d_state = nullptr) {
        if (!motor.fresh || !motor.feedback.valid ||
            !std::isfinite(motor.feedback.speed_rpm)) {
            integral = 0.0;
            if (d_state != nullptr) {
                d_state->Reset();
            }
            return 0;
        }
        const double error = target_rpm - motor.feedback.speed_rpm;
        const double u_ff = kff * target_rpm;
        const double u_p = kp * error;
        const double u_smc =
            (smc_k > 0.0 && smc_phi > 0.0)
                ? smc_k * std::clamp(error / smc_phi, -1.0, 1.0)
                : 0.0;
        // 预测性转速微分阻尼：跌速瞬间正向补力、高速回拉过 7000 RPM 前提前刹车去过冲。
        double u_d = 0.0;
        if (kd > 0.0 && d_state != nullptr) {
            if (!d_state->primed) {
                d_state->last_rpm = motor.feedback.speed_rpm;
                d_state->accel_lpf = 0.0;
                d_state->primed = true;
            } else {
                const double raw_accel =
                    (motor.feedback.speed_rpm - d_state->last_rpm) / dt_s;
                d_state->last_rpm = motor.feedback.speed_rpm;
                constexpr double kTwoPi = 6.28318530717958647692;
                const double alpha =
                    kd_lpf_hz > 0.0
                        ? (kTwoPi * kd_lpf_hz * dt_s) /
                              (1.0 + kTwoPi * kd_lpf_hz * dt_s)
                        : 1.0;
                d_state->accel_lpf += alpha * (raw_accel - d_state->accel_lpf);
                u_d = std::clamp(-kd * d_state->accel_lpf, -1800.0, 1800.0);
            }
        }
        const double limit =
            static_cast<double>(std::max<int16_t>(0, max_current));

        // 积分分离 + 条件抗饱和：仅在接近目标且输出未向误差同向饱和时积分。
        const double pre_sat = u_ff + u_p + u_d + u_smc + u_sync + integral;
        const bool sat_pos = pre_sat >= limit && error > 0.0;
        const bool sat_neg = pre_sat <= -limit && error < 0.0;
        if (std::abs(error) <= integral_zone_rpm && !sat_pos && !sat_neg) {
            integral =
                std::clamp(integral + ki * error * dt_s, -i_limit, i_limit);
        }

        const double raw = std::clamp(
            u_ff + u_p + u_d + u_smc + u_sync + integral, -limit, limit);
        return static_cast<int16_t>(std::lround(raw));
    }

    const FrictionFeederConfig config_;
    double friction_left_i_ = 0.0;
    double friction_right_i_ = 0.0;
    SpeedDerivState friction_left_d_{};
    SpeedDerivState friction_right_d_{};
    double feeder_i_ = 0.0;
    bool unjam_active_ = false;
    int unjam_source_dir_ = 0;
    double jam_detect_timer_ = 0.0;
    double unjam_turned_rev_ = 0.0;
    double unjam_elapsed_s_ = 0.0;
    double unjam_cooldown_s_ = 0.0;
};

}  // namespace dust_control::gimbal
