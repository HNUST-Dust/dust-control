/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

#include "gimbal_interfaces.hpp"

namespace dust_control::gimbal {

// 单轴 2-DOF LQR + 延迟对齐速度 LESO + 高通编码器扭转阻尼配置。
struct GimbalLqiAxisConfig {
    double kp = 22.0;
    double kd = 0.80;            // IMU 陀螺仪主阻尼 (N*m*s/rad)
    double ki = 8.0;             // 小积分项，与 LESO 互补保证零位置静差
    double max_tau_nm = 5.0;     // 电机总力矩限幅 (N*m)
    double max_tau_i_nm = 0.8;   // 位置积分项最大力矩贡献 (N*m)
    double int_band_rad = 0.087; // 积分分离阈值（约 5 deg）
    double int_bleed = 0.99;
    double motor_sign = 1.0;
    double b_ff = 0.10;          // 粘性阻尼速度前馈 (N*m*s/rad)
    double fc_ff = 0.0;          // 推杆起步库仑摩擦前馈 (N*m, 仅由 ref_vel 驱动防静止颤振)

    // 带通编码器扭转阻尼（3.5 ~ 35/40 Hz：<2 ms 零延迟主动阻尼 8~25 Hz 同步带与过球反冲，
    // 阻断底盘小陀螺直流分量，同时滚降 50~117 Hz 高频噪声）。
    double kd_enc_hp = 0.0;      // 带通编码器阻尼增益 (N*m*s/rad)
    double enc_hp_fc_hz = 3.5;   // 一阶高通截止频率 (Hz)
    double enc_lp_fc_hz = 40.0;  // 一阶低通截止频率 (Hz), 0=关闭

    // IMU 陀螺仪通道二阶陷波器（专用于消除 11 ms 延迟在 25 Hz 拨球频率处造成的负阻尼自激，
    // 仅作用于 kd*imu_rate 通道，不影响 0~10 Hz 跟踪与小陀螺动态能力）。
    double imu_notch_hz = 0.0;   // 陷波中心频率 (Hz), 0=关闭
    double imu_notch_q = 2.0;    // 品质因数 Q
    double imu_notch_depth_db = -24.0;

    // 延迟对齐线性扩张状态观测器（Velocity LESO）：
    // 用滞后 leso_delay_steps 拍的实际限幅力矩对齐 HI13R4 内部滤波延迟；
    // 静止停稳时冻结更新，避免把静摩擦误估成扰动引发停后 Stick-Slip 二次微动。
    double inertia_kgm2 = 0.020; // 辨识等效转动惯量 J (kg*m^2)
    double b_nom = 0.10;         // 辨识名义阻尼 b (N*m*s/rad)
    double leso_bw_hz = 0.0;     // 观测器带宽 f_o (Hz), 0=关闭
    double leso_max_tau_nm = 1.5;// 扰动估计力矩限幅 (N*m)
    size_t leso_delay_steps = 13U;
    double static_err_deadband_rad = 0.0044;  // 静止防爬行死区（约 0.25 deg）
    double static_vel_thresh_rad_s = 0.06;    // 静止速度判据 (rad/s)
};

// 二轴云台高阶控制器配置（实机 0.5-60 Hz 扫频辨识 + HI13R4 PROFILE=4 校验）：
//   - Pitch (+X)：J_p=0.0218, b_p=0.094, f_c=0.05, 延迟 14.2 ms
//     HPF-Enc(0.30 @3.5Hz) + LESO(3.0Hz 防静摩擦爬行) + LQR(24/0.80/10)
//   - Yaw   (+Z)：J_y=0.0185, b_y=0.041, f_c=0.33, 同步带 f_ar=8.8 Hz, 延迟 ~13.4 ms
//     HPF-Enc(0.35 @3.5Hz) + LESO(3.0Hz 防静摩擦爬行) + LQR(24/0.70/10) + fc_ff=0.22
struct GimbalLqiConfig {
    GimbalLqiAxisConfig yaw{
        20.0,   // kp (黄金阻尼比 zeta~0.72)
        0.88,   // kd (IMU, 带 25 Hz 陷波消除 25 Hz 负阻尼)
        14.0,   // ki (死区外加速反冲恢复，死区内冻结防微动)
        5.0,    // max_tau_nm
        0.8,    // max_tau_i_nm
        0.087,  // int_band_rad
        0.99,   // int_bleed
        1.0,    // motor_sign
        0.08,   // b_ff
        0.16,   // fc_ff
        0.45,   // kd_enc_hp (带通编码器阻尼：25 Hz 正阻尼提升 +63%)
        3.5,    // enc_hp_fc_hz
        40.0,   // enc_lp_fc_hz (滚降 50~117 Hz 噪声)
        25.0,   // imu_notch_hz
        2.0,    // imu_notch_q
        -24.0,  // imu_notch_depth_db
        0.0185, // inertia_kgm2
        0.10,   // b_nom
        3.0,    // leso_bw_hz
        1.5,    // leso_max_tau_nm
        13U,    // leso_delay_steps (13 ms @ 1 kHz)
        0.0044, // static_err_deadband_rad (~0.25 deg)
        0.06    // static_vel_thresh_rad_s
    };
    GimbalLqiAxisConfig pitch{
        20.0,   // kp (黄金阻尼比 zeta~0.72)
        0.96,   // kd (IMU, 带 25 Hz 陷波把 25 Hz 从负阻尼翻转为纯正阻尼)
        14.0,   // ki
        5.0,    // max_tau_nm
        0.8,    // max_tau_i_nm
        0.087,  // int_band_rad
        0.99,   // int_bleed
        1.0,    // motor_sign
        0.10,   // b_ff
        0.0,    // fc_ff
        0.40,   // kd_enc_hp
        3.5,    // enc_hp_fc_hz
        35.0,   // enc_lp_fc_hz
        25.0,   // imu_notch_hz
        2.0,    // imu_notch_q
        -24.0,  // imu_notch_depth_db
        0.0218, // inertia_kgm2
        0.10,   // b_nom
        3.0,    // leso_bw_hz
        1.5,    // leso_max_tau_nm
        14U,    // leso_delay_steps (14 ms @ 1 kHz)
        0.0035, // static_err_deadband_rad (~0.20 deg)
        0.06    // static_vel_thresh_rad_s
    };

    // 实机扫频辨识重力前馈（R^2=0.960）：tau_g(theta) = -0.703*cos(theta) - 0.159*sin(theta)
    double pitch_gravity_cos_nm = -0.703;
    double pitch_gravity_sin_nm = -0.159;

    // Pitch 软件限位（IMU 俯仰角弧度，距实测硬限位 [-23.9°, +32.5°] 各留 ~3° 缓冲）。
    double pitch_min_rad = -0.36;
    double pitch_max_rad = 0.50;

    // 遥控器速率映射（右推摇杆顺时针为 -yaw，详见 docs/REMOTE_KEYMAP.md）。
    double rc_deadband = 0.06;
    double rc_yaw_rate_rad_s = 1.8;
    double rc_pitch_rate_rad_s = 1.2;
    double rc_yaw_sign = -1.0;
    double rc_pitch_sign = 1.0;

    // 目标阶跃清零积分阈值（rad），防止模式/自瞄大幅切目标引发积分突跳。
    double target_jump_reset_rad = 0.35;
};

struct GimbalLqiOutput {
    DmAxisCommand pitch{};
    DmAxisCommand yaw{};
    double pitch_target_rad = 0.0;
    double yaw_target_rad = 0.0;
    double pitch_torque_nm = 0.0;
    double yaw_torque_nm = 0.0;
    double pitch_integral_nm = 0.0;
    double yaw_integral_nm = 0.0;
    double pitch_leso_nm = 0.0;
    double yaw_leso_nm = 0.0;
    bool active = false;
};

// 二轴云台高阶控制器（重力前馈 + 2-DOF LQR + 延迟对齐速度 LESO + 高通编码器扭转阻尼）。
class GimbalLqiController {
   public:
    explicit GimbalLqiController(GimbalLqiConfig config = {})
        : config_(config) {}

    static double WrapAngleRad(double angle) {
        constexpr double kPi = 3.14159265358979323846;
        constexpr double kTwoPi = 6.28318530717958647692;
        double wrapped = std::fmod(angle + kPi, kTwoPi);
        if (wrapped < 0.0) {
            wrapped += kTwoPi;
        }
        return wrapped - kPi;
    }

    void Reset() {
        armed_ = false;
        yaw_ref_rad_ = 0.0;
        pitch_ref_rad_ = 0.0;
        yaw_state_.Reset();
        pitch_state_.Reset();
    }

    // 使用遥控器速率增量更新内部参考角，并计算 DM4310 使能/纯力矩指令。
    GimbalLqiOutput UpdateFromRemote(bool remote_fresh,
                                     const input::RemoteInputState& remote,
                                     bool imu_fresh,
                                     const devices::ImuSample& imu,
                                     const GimbalMotorState& pitch_motor,
                                     const GimbalMotorState& yaw_motor,
                                     double dt_s) {
        GimbalLqiOutput out{};
        const bool gimbal_enabled = remote.robot_enable || remote.gimbal_enable;
        if (!remote_fresh || !gimbal_enabled || !imu_fresh || !imu.valid ||
            !(dt_s > 0.0 && std::isfinite(dt_s))) {
            Reset();
            return out;
        }

        constexpr double kDegToRad = 0.01745329251994329577;
        const double yaw_rad =
            WrapAngleRad(static_cast<double>(imu.yaw_deg) * kDegToRad);
        const double pitch_rad =
            static_cast<double>(imu.pitch_deg) * kDegToRad;
        const double yaw_rate = static_cast<double>(imu.yaw_rate_rad_s);
        const double pitch_rate = static_cast<double>(imu.pitch_rate_rad_s);
        if (!std::isfinite(yaw_rad) || !std::isfinite(pitch_rad) ||
            !std::isfinite(yaw_rate) || !std::isfinite(pitch_rate)) {
            Reset();
            return out;
        }

        if (!armed_) {
            yaw_ref_rad_ = yaw_rad;
            pitch_ref_rad_ = std::clamp(pitch_rad, config_.pitch_min_rad,
                                        config_.pitch_max_rad);
            yaw_state_.Reset();
            pitch_state_.Reset();
            armed_ = true;
        }

        const double stick_yaw = ApplyDeadband(
            static_cast<double>(remote.yaw_angle), config_.rc_deadband);
        const double stick_pitch = ApplyDeadband(
            static_cast<double>(remote.pitch_angle), config_.rc_deadband);
        const double ref_yaw_vel =
            config_.rc_yaw_sign * stick_yaw * config_.rc_yaw_rate_rad_s;
        const double ref_pitch_vel =
            config_.rc_pitch_sign * stick_pitch * config_.rc_pitch_rate_rad_s;

        double eff_yaw_ref_vel = 0.0;
        if (yaw_motor.fresh && yaw_motor.feedback.enabled) {
            yaw_ref_rad_ = WrapAngleRad(yaw_ref_rad_ + ref_yaw_vel * dt_s);
            eff_yaw_ref_vel = ref_yaw_vel;
        } else {
            yaw_ref_rad_ = yaw_rad;
            yaw_state_.Reset();
        }
        double eff_pitch_ref_vel = 0.0;
        if (pitch_motor.fresh && pitch_motor.feedback.enabled) {
            const double next_pitch_ref = pitch_ref_rad_ + ref_pitch_vel * dt_s;
            pitch_ref_rad_ = std::clamp(next_pitch_ref, config_.pitch_min_rad,
                                        config_.pitch_max_rad);
            const bool clamped_hi =
                (pitch_ref_rad_ >= config_.pitch_max_rad - 1e-9) &&
                (ref_pitch_vel > 0.0);
            const bool clamped_lo =
                (pitch_ref_rad_ <= config_.pitch_min_rad + 1e-9) &&
                (ref_pitch_vel < 0.0);
            eff_pitch_ref_vel = (clamped_hi || clamped_lo) ? 0.0 : ref_pitch_vel;
        } else {
            pitch_ref_rad_ = std::clamp(pitch_rad, config_.pitch_min_rad,
                                        config_.pitch_max_rad);
            pitch_state_.Reset();
        }

        return ComputeAxes(yaw_rad, yaw_rate, yaw_ref_rad_, eff_yaw_ref_vel,
                           pitch_rad, pitch_rate, pitch_ref_rad_,
                           eff_pitch_ref_vel, pitch_motor, yaw_motor, dt_s);
    }

    // 显式目标角/角速度入口（用于自瞄 2-DOF 与系统辨识/单元测试）。
    GimbalLqiOutput UpdateTarget(bool enabled, bool imu_fresh,
                                 const devices::ImuSample& imu,
                                 const GimbalMotorState& pitch_motor,
                                 const GimbalMotorState& yaw_motor,
                                 double yaw_ref_rad, double pitch_ref_rad,
                                 double yaw_ref_vel, double pitch_ref_vel,
                                 double dt_s) {
        GimbalLqiOutput out{};
        if (!enabled || !imu_fresh || !imu.valid ||
            !(dt_s > 0.0 && std::isfinite(dt_s))) {
            Reset();
            return out;
        }
        constexpr double kDegToRad = 0.01745329251994329577;
        const double yaw_rad =
            WrapAngleRad(static_cast<double>(imu.yaw_deg) * kDegToRad);
        const double pitch_rad =
            static_cast<double>(imu.pitch_deg) * kDegToRad;
        const double yaw_rate = static_cast<double>(imu.yaw_rate_rad_s);
        const double pitch_rate = static_cast<double>(imu.pitch_rate_rad_s);
        if (!std::isfinite(yaw_rad) || !std::isfinite(pitch_rad) ||
            !std::isfinite(yaw_rate) || !std::isfinite(pitch_rate)) {
            Reset();
            return out;
        }
        const double clamped_pitch_ref =
            std::clamp(pitch_ref_rad, config_.pitch_min_rad,
                       config_.pitch_max_rad);
        const double wrapped_yaw_ref = WrapAngleRad(yaw_ref_rad);
        if (!armed_) {
            armed_ = true;
            yaw_state_.Reset();
            pitch_state_.Reset();
        } else {
            if (std::abs(WrapAngleRad(wrapped_yaw_ref - yaw_ref_rad_)) >
                config_.target_jump_reset_rad) {
                yaw_state_.int_e = 0.0;
            }
            if (std::abs(clamped_pitch_ref - pitch_ref_rad_) >
                config_.target_jump_reset_rad) {
                pitch_state_.int_e = 0.0;
            }
        }
        yaw_ref_rad_ = wrapped_yaw_ref;
        pitch_ref_rad_ = clamped_pitch_ref;
        return ComputeAxes(yaw_rad, yaw_rate, yaw_ref_rad_, yaw_ref_vel,
                           pitch_rad, pitch_rate, pitch_ref_rad_, pitch_ref_vel,
                           pitch_motor, yaw_motor, dt_s);
    }

    // 底盘恢复/翻身期间的编码器柔顺回中模式（不依赖世界 IMU，无积分饱和，保护电机）：
    //   - kSoftAlignLow  : 翻倒可能压地，Yaw 极小力矩(±1.2 N·m)温和拉向正前方，Pitch 纯软阻尼(±0.8 N·m)；
    //   - kSoftAlignReady: 机身已正立准备摆腿，Yaw 温和回中(±2.2 N·m)锁定正前方，Pitch 轻柔水平(±1.8 N·m)。
    GimbalLqiOutput UpdateSoftRecoveryAlign(bool remote_fresh,
                                            const input::RemoteInputState& remote,
                                            GimbalRecoveryAlignMode mode,
                                            double yaw_zero_rad,
                                            double yaw_sign,
                                            const GimbalMotorState& pitch_motor,
                                            const GimbalMotorState& yaw_motor) {
        Reset();  // 始终复位 LQI 积分与 LESO，退出恢复瞬间无冲击重锁 IMU 姿态。
        GimbalLqiOutput out{};
        if (!remote_fresh || !remote.robot_enable) {
            return out;
        }
        const bool low_torque =
            (mode == GimbalRecoveryAlignMode::kSoftAlignLow ||
             mode == GimbalRecoveryAlignMode::kSoftAlignLowRear);
        const double yaw_target_offset =
            (mode == GimbalRecoveryAlignMode::kSoftAlignLowRear) ? M_PI : 0.0;
        const double yaw_kp = low_torque ? 6.0 : 6.0;
        const double yaw_kd = low_torque ? 0.30 : 0.35;
        const double yaw_lim = low_torque ? 2.8 : 2.2;
        const double sign_y = (yaw_sign < 0.0) ? -1.0 : 1.0;

        if (yaw_motor.fresh && yaw_motor.feedback.valid) {
            if (yaw_motor.feedback.enabled) {
                const double err_y = WrapAngleRad(
                    sign_y * (yaw_motor.feedback.position_rad - yaw_zero_rad) -
                    yaw_target_offset);
                const double vel_y = sign_y * yaw_motor.feedback.velocity_rad_s;
                const double tau_y = std::clamp(-(yaw_kp * err_y + yaw_kd * vel_y),
                                                -yaw_lim, yaw_lim);
                const double motor_tau = sign_y * tau_y;
                out.yaw.mode = devices::MotorMode::kTorque;
                out.yaw.torque_nm = static_cast<float>(motor_tau);
                out.yaw_torque_nm = motor_tau;
                out.yaw_target_rad =
                    WrapAngleRad(yaw_zero_rad + sign_y * yaw_target_offset);
                out.active = true;
            } else if (yaw_motor.control_status == 0U) {
                out.yaw.mode = devices::MotorMode::kEnable;
                out.active = true;
            } else {
                out.yaw.mode = devices::MotorMode::kDisable;
            }
        } else {
            out.yaw.mode = devices::MotorMode::kDisable;
        }

        if (pitch_motor.fresh && pitch_motor.feedback.valid) {
            if (pitch_motor.feedback.enabled) {
                const double sign_p = config_.pitch.motor_sign;
                const double pos_p = sign_p * pitch_motor.feedback.position_rad;
                const double vel_p = sign_p * pitch_motor.feedback.velocity_rad_s;
                double tau_p = 0.0;
                if (low_torque) {
                    // 翻倒/翻身期：将枪管向底盘方向可靠压过 13.05° 过中死点并轻顶机械限位
                    // （实机 IMU 抬头为正，目标 -0.45 rad ≈ -25.8°，略超 -23.9° 限位），
                    // 使云台后框承力时产生自锁正向力矩，保持测速模块 SM01 离地 +67 mm 余量。
                    constexpr double kLowTorquePitchTuckRad = -0.45;
                    const double err_p = pos_p - kLowTorquePitchTuckRad;
                    tau_p = std::clamp(-(14.0 * err_p + 0.40 * vel_p), -4.5, 4.5);
                } else {
                    const double tau_g =
                        config_.pitch_gravity_cos_nm * std::cos(pos_p) +
                        config_.pitch_gravity_sin_nm * std::sin(pos_p);
                    tau_p = std::clamp(-(5.0 * pos_p + 0.35 * vel_p) + tau_g,
                                       -1.8, 1.8);
                }
                const double motor_tau = sign_p * tau_p;
                out.pitch.mode = devices::MotorMode::kTorque;
                out.pitch.torque_nm = static_cast<float>(motor_tau);
                out.pitch_torque_nm = motor_tau;
                out.pitch_target_rad = 0.0;
                out.active = true;
            } else if (pitch_motor.control_status == 0U) {
                out.pitch.mode = devices::MotorMode::kEnable;
                out.active = true;
            } else {
                out.pitch.mode = devices::MotorMode::kDisable;
            }
        } else {
            out.pitch.mode = devices::MotorMode::kDisable;
        }
        return out;
    }

    const GimbalLqiConfig& config() const {
        return config_;
    }

   private:
    static constexpr size_t kDelayRingSize = 32U;

    struct AxisRuntimeState {
        double int_e = 0.0;          // 位置积分状态 (rad*s)
        double enc_vel_lp_hi = 0.0;  // 编码器高频低通状态（35~40 Hz 滚降）
        double enc_vel_lpf = 0.0;    // 编码器低频低通状态（3.5 Hz 高通提取）
        bool enc_primed = false;

        // IMU 陀螺仪二阶陷波器（Direct Form II Transposed）
        double notch_z1 = 0.0;
        double notch_z2 = 0.0;
        bool notch_primed = false;

        // 延迟对齐速度 LESO 状态：z1=估计角速度 (rad/s), z2=估计外部扰动力矩 (N*m)
        double z1_omega = 0.0;
        double z2_tau_d = 0.0;
        bool leso_primed = false;
        std::array<double, kDelayRingSize> u_eff_ring{};
        size_t ring_head = 0U;

        void Reset() {
            int_e = 0.0;
            enc_vel_lp_hi = 0.0;
            enc_vel_lpf = 0.0;
            enc_primed = false;
            notch_z1 = 0.0;
            notch_z2 = 0.0;
            notch_primed = false;
            z1_omega = 0.0;
            z2_tau_d = 0.0;
            leso_primed = false;
            u_eff_ring.fill(0.0);
            ring_head = 0U;
        }
    };

    static double ApplyDeadband(double value, double deadband) {
        if (!std::isfinite(value) || std::abs(value) <= deadband) {
            return 0.0;
        }
        const double denom = std::max(1e-6, 1.0 - deadband);
        const double mag = std::clamp((std::abs(value) - deadband) / denom, 0.0,
                                      1.0);
        return value >= 0.0 ? mag : -mag;
    }

    static double UpdateAxisControl(const GimbalLqiAxisConfig& axis,
                                    double err_rad, double imu_rate,
                                    double enc_rate, double ref_vel,
                                    double tau_known_ff, double tau_track_ff,
                                    bool at_soft_limit, double dt_s,
                                    AxisRuntimeState& st,
                                    double& integral_comp_nm,
                                    double& leso_comp_nm) {
        constexpr double kTwoPi = 6.28318530717958647692;
        if (at_soft_limit) {
            st.int_e = 0.0;
            st.z2_tau_d *= 0.95;
        }

        // 静止停稳判定：速度低于静摩擦阈值且无目标速率，用于防止速度 LESO 与静摩擦产生 Stick-Slip 二次微动。
        const bool is_static =
            (std::abs(imu_rate) < axis.static_vel_thresh_rad_s) &&
            (!std::isfinite(enc_rate) ||
             std::abs(enc_rate) < axis.static_vel_thresh_rad_s) &&
            (std::abs(ref_vel) < axis.static_vel_thresh_rad_s);
        const bool in_static_deadband =
            is_static && (std::abs(err_rad) < axis.static_err_deadband_rad);

        // 1. 更新延迟对齐速度 LESO（运动/动态扰动时全速工作；静止卡在静摩擦时冻结 z2 防止 Stick-Slip 爬行）
        if (axis.leso_bw_hz > 0.0 && axis.inertia_kgm2 > 1e-5) {
            if (!st.leso_primed) {
                st.z1_omega = imu_rate;
                st.z2_tau_d = 0.0;
                st.u_eff_ring.fill(0.0);
                st.ring_head = 0U;
                st.leso_primed = true;
            } else {
                const size_t delay =
                    std::min<size_t>(axis.leso_delay_steps, kDelayRingSize - 1U);
                const size_t read_idx =
                    (st.ring_head + kDelayRingSize - delay) % kDelayRingSize;
                const double u_delayed = st.u_eff_ring[read_idx];

                const double wo = kTwoPi * axis.leso_bw_hz;
                const double beta1 = 2.0 * wo;
                const double beta2 = wo * wo;
                const double e_w = imu_rate - st.z1_omega;

                // J * dw/dt = u_delayed - b_nom * z1 + z2_tau_d
                const double dz1 =
                    (u_delayed - axis.b_nom * st.z1_omega + st.z2_tau_d) /
                        axis.inertia_kgm2 +
                    beta1 * e_w;
                const double dz2 = axis.inertia_kgm2 * beta2 * e_w;
                st.z1_omega += dz1 * dt_s;
                if (!at_soft_limit && !is_static) {
                    st.z2_tau_d =
                        std::clamp(st.z2_tau_d + dz2 * dt_s,
                                   -axis.leso_max_tau_nm, axis.leso_max_tau_nm);
                } else if (is_static) {
                    // 静止时仅保持观测速度同步，z2 冻结（若刚从运动停下，缓慢向 0 泄放运动期摩擦残余）
                    st.z1_omega = imu_rate;
                    if (!in_static_deadband) {
                        st.z2_tau_d *= 0.992;
                    }
                }
            }
        } else {
            st.z2_tau_d = 0.0;
        }

        // 2. 带通编码器扭转阻尼（3.5 ~ 35/40 Hz：阻断底盘小陀螺直流 + 保留 25 Hz 零延迟正阻尼 + 滚降 50~117 Hz 噪声）
        double w_enc_hp = 0.0;
        if (axis.kd_enc_hp > 0.0 && std::isfinite(enc_rate)) {
            if (!st.enc_primed) {
                st.enc_vel_lp_hi = enc_rate;
                st.enc_vel_lpf = enc_rate;
                st.enc_primed = true;
            } else {
                double enc_clean = enc_rate;
                if (axis.enc_lp_fc_hz > 0.0) {
                    const double w_hi = kTwoPi * axis.enc_lp_fc_hz;
                    const double a_hi = (w_hi * dt_s) / (1.0 + w_hi * dt_s);
                    st.enc_vel_lp_hi += a_hi * (enc_rate - st.enc_vel_lp_hi);
                    enc_clean = st.enc_vel_lp_hi;
                }
                if (axis.enc_hp_fc_hz > 0.0) {
                    const double w_lo = kTwoPi * axis.enc_hp_fc_hz;
                    const double a_lo = (w_lo * dt_s) / (1.0 + w_lo * dt_s);
                    st.enc_vel_lpf += a_lo * (enc_clean - st.enc_vel_lpf);
                } else {
                    st.enc_vel_lpf = 0.0;
                }
                w_enc_hp = enc_clean - st.enc_vel_lpf;
            }
        }

        // 2.5 IMU 陀螺仪 25 Hz 二阶陷波器（仅滤除 25 Hz 负阻尼相移段，0~10 Hz 动态跟踪几乎零损耗）
        double imu_rate_filt = imu_rate;
        if (axis.imu_notch_hz > 0.0 && axis.imu_notch_q > 0.1 &&
            axis.imu_notch_hz * dt_s < 0.45) {
            constexpr double kPi = 3.14159265358979323846;
            const double k = std::tan(kPi * axis.imu_notch_hz * dt_s);
            const double k2 = k * k;
            const double depth =
                std::pow(10.0, axis.imu_notch_depth_db / 20.0);
            const double inv_q = 1.0 / axis.imu_notch_q;
            const double norm = 1.0 / (1.0 + k * inv_q + k2);
            const double b0 = (1.0 + k * depth * inv_q + k2) * norm;
            const double b1 = 2.0 * (k2 - 1.0) * norm;
            const double b2 = (1.0 - k * depth * inv_q + k2) * norm;
            const double a1 = b1;
            const double a2 = (1.0 - k * inv_q + k2) * norm;
            if (!st.notch_primed) {
                st.notch_z2 = (b2 - a2) * imu_rate;
                st.notch_z1 = (b1 - a1) * imu_rate + st.notch_z2;
                st.notch_primed = true;
                imu_rate_filt = imu_rate;
            } else {
                imu_rate_filt = b0 * imu_rate + st.notch_z1;
                st.notch_z1 = b1 * imu_rate - a1 * imu_rate_filt + st.notch_z2;
                st.notch_z2 = b2 * imu_rate - a2 * imu_rate_filt;
            }
        }

        // 3. 合成控制律：LQR 反馈 + 带通编码器阻尼 - LESO 扰动抵消 + 重力/速度/起步摩擦前馈
        const double vel_err_imu = imu_rate_filt - ref_vel;
        const double tau_dist_comp = -axis.ki * st.int_e - st.z2_tau_d;
        const double tau_raw =
            -(axis.kp * err_rad + axis.kd * vel_err_imu +
              axis.kd_enc_hp * w_enc_hp) +
            tau_dist_comp + tau_known_ff + tau_track_ff;

        const double max_tau = std::max(0.0, axis.max_tau_nm);
        const double tau_cmd = std::clamp(tau_raw, -max_tau, max_tau);

        // 4. 将本拍实际限幅后的净力矩（扣除已知静态重力前馈与轨迹前馈）写入延迟环形缓冲区
        st.u_eff_ring[st.ring_head] = tau_cmd - tau_known_ff;
        st.ring_head = (st.ring_head + 1U) % kDelayRingSize;

        // 5. 小位置积分抗饱和更新（4 层保护 + 静止死区冻结防微动）
        if (!at_soft_limit && !in_static_deadband && axis.ki > 0.0 &&
            axis.max_tau_i_nm > 0.0) {
            const bool sat_pos_windup = (tau_raw > max_tau) && (err_rad < 0.0);
            const bool sat_neg_windup = (tau_raw < -max_tau) && (err_rad > 0.0);
            if (std::abs(err_rad) < axis.int_band_rad) {
                if (!sat_pos_windup && !sat_neg_windup) {
                    st.int_e += err_rad * dt_s;
                    const double max_int = axis.max_tau_i_nm / axis.ki;
                    st.int_e = std::clamp(st.int_e, -max_int, max_int);
                }
            } else {
                st.int_e *= axis.int_bleed;
            }
        }

        integral_comp_nm = -axis.ki * st.int_e;
        leso_comp_nm = -st.z2_tau_d;
        return tau_cmd;
    }

    GimbalLqiOutput ComputeAxes(double yaw_rad, double yaw_rate,
                                double yaw_ref, double yaw_ref_vel,
                                double pitch_rad, double pitch_rate,
                                double pitch_ref, double pitch_ref_vel,
                                const GimbalMotorState& pitch_motor,
                                const GimbalMotorState& yaw_motor,
                                double dt_s) {
        GimbalLqiOutput out{};
        out.yaw_target_rad = yaw_ref;
        out.pitch_target_rad = pitch_ref;

        // Pitch 轴状态机
        if (pitch_motor.fresh && pitch_motor.feedback.valid) {
            if (pitch_motor.feedback.enabled) {
                const double err_p = pitch_rad - pitch_ref;
                const double tau_g =
                    config_.pitch_gravity_cos_nm * std::cos(pitch_rad) +
                    config_.pitch_gravity_sin_nm * std::sin(pitch_rad);
                const double tau_track_p =
                    config_.pitch.b_ff * pitch_ref_vel +
                    config_.pitch.fc_ff * std::tanh(pitch_ref_vel / 0.15);
                const double enc_vel_p =
                    config_.pitch.motor_sign * pitch_motor.feedback.velocity_rad_s;
                const bool at_limit =
                    (pitch_ref >= config_.pitch_max_rad - 1e-6 && err_p < 0.0) ||
                    (pitch_ref <= config_.pitch_min_rad + 1e-6 && err_p > 0.0);
                double int_p = 0.0;
                double leso_p = 0.0;
                const double tau_p = UpdateAxisControl(
                    config_.pitch, err_p, pitch_rate, enc_vel_p, pitch_ref_vel,
                    tau_g, tau_track_p, at_limit, dt_s, pitch_state_, int_p,
                    leso_p);
                const double motor_tau = config_.pitch.motor_sign * tau_p;
                out.pitch.mode = devices::MotorMode::kTorque;
                out.pitch.torque_nm = static_cast<float>(motor_tau);
                out.pitch_torque_nm = motor_tau;
                out.pitch_integral_nm = int_p;
                out.pitch_leso_nm = leso_p;
                out.active = true;
            } else if (pitch_motor.control_status == 0U) {
                pitch_state_.Reset();
                out.pitch.mode = devices::MotorMode::kEnable;
                out.active = true;
            } else {
                pitch_state_.Reset();
                out.pitch.mode = devices::MotorMode::kDisable;
            }
        } else {
            pitch_state_.Reset();
            out.pitch.mode = devices::MotorMode::kDisable;
        }

        // Yaw 轴状态机
        if (yaw_motor.fresh && yaw_motor.feedback.valid) {
            if (yaw_motor.feedback.enabled) {
                const double err_y = WrapAngleRad(yaw_rad - yaw_ref);
                const double tau_track_y =
                    config_.yaw.b_ff * yaw_ref_vel +
                    config_.yaw.fc_ff * std::tanh(yaw_ref_vel / 0.15);
                const double enc_vel_y =
                    config_.yaw.motor_sign * yaw_motor.feedback.velocity_rad_s;
                double int_y = 0.0;
                double leso_y = 0.0;
                const double tau_y = UpdateAxisControl(
                    config_.yaw, err_y, yaw_rate, enc_vel_y, yaw_ref_vel, 0.0,
                    tau_track_y, false, dt_s, yaw_state_, int_y, leso_y);
                const double motor_tau = config_.yaw.motor_sign * tau_y;
                out.yaw.mode = devices::MotorMode::kTorque;
                out.yaw.torque_nm = static_cast<float>(motor_tau);
                out.yaw_torque_nm = motor_tau;
                out.yaw_integral_nm = int_y;
                out.yaw_leso_nm = leso_y;
                out.active = true;
            } else if (yaw_motor.control_status == 0U) {
                yaw_state_.Reset();
                out.yaw.mode = devices::MotorMode::kEnable;
                out.active = true;
            } else {
                yaw_state_.Reset();
                out.yaw.mode = devices::MotorMode::kDisable;
            }
        } else {
            yaw_state_.Reset();
            out.yaw.mode = devices::MotorMode::kDisable;
        }

        return out;
    }

    const GimbalLqiConfig config_;
    bool armed_ = false;
    double yaw_ref_rad_ = 0.0;
    double pitch_ref_rad_ = 0.0;
    AxisRuntimeState yaw_state_{};
    AxisRuntimeState pitch_state_{};
};

}  // namespace dust_control::gimbal
