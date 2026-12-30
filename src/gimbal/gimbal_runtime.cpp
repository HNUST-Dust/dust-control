/* SPDX-License-Identifier: Apache-2.0 */
#include "gimbal_runtime.hpp"

#include <pthread.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

#include "concurrency/realtime_loop.hpp"
#include "hardware/motors/dji_protocol.h"
#include "hardware/motors/dm_protocol.h"
#include "vision_shm_port.hpp"

namespace dust_control::gimbal {
namespace {

constexpr double kRpmToRadPerSec = 0.10471975511965977;

bool IsFresh(bool valid, uint64_t sample_us, uint64_t now_us,
             uint64_t freshness_us) {
    if (!valid || sample_us == 0U) {
        return false;
    }
    const uint64_t age_us =
        now_us >= sample_us ? (now_us - sample_us) : (sample_us - now_us);
    return age_us < freshness_us;
}

GimbalMotorState DecodeDm(const RawCanFrame& raw,
                          const protocols::DmMitRange& range, uint64_t now_us,
                          uint64_t freshness_us) {
    GimbalMotorState out{};
    out.sequence = raw.sequence;
    if (!raw.valid) {
        return out;
    }
    protocols::DmMotorFeedbackNormal decoded{};
    if (protocols::DecodeDmFeedbackNormal(raw.bytes.data(), 8, &decoded) != 0) {
        return out;
    }
    out.feedback.precise_timestamp_us = raw.sample_us;
    out.feedback.valid = true;
    out.feedback.position_rad = protocols::DmFeedbackPosition(decoded, range);
    out.feedback.velocity_rad_s = protocols::DmFeedbackVelocity(decoded, range);
    out.feedback.torque_nm = protocols::DmFeedbackTorque(decoded, range);
    out.feedback.enabled = decoded.control_status == 1U;
    out.control_status = decoded.control_status;
    out.temperature_c = static_cast<uint8_t>(
        std::clamp(decoded.mos_temperature, 0.0F, 255.0F));
    out.fresh = IsFresh(true, raw.sample_us, now_us, freshness_us);
    return out;
}

GimbalMotorState DecodeDji(const RawCanFrame& raw, uint64_t now_us,
                           uint64_t freshness_us) {
    GimbalMotorState out{};
    out.sequence = raw.sequence;
    if (!raw.valid) {
        return out;
    }
    protocols::DjiMotorFeedback decoded{};
    if (protocols::DecodeDjiFeedback(raw.bytes.data(), 8, &decoded) != 0) {
        return out;
    }
    out.feedback.precise_timestamp_us = raw.sample_us;
    out.feedback.valid = true;
    out.feedback.raw_current = decoded.current;
    out.feedback.speed_rpm = static_cast<double>(decoded.omega);
    out.feedback.velocity_rad_s = out.feedback.speed_rpm * kRpmToRadPerSec;
    out.feedback.position_rad =
        static_cast<double>(decoded.encoder) * (6.283185307179586 / 8192.0);
    out.raw_encoder = decoded.encoder;
    out.temperature_c = decoded.temperature;
    out.fresh = IsFresh(true, raw.sample_us, now_us, freshness_us);
    return out;
}

std::array<uint8_t, 8> EncodeDmAxis(const DmAxisCommand& cmd,
                                    const protocols::DmMitRange& range) {
    std::array<uint8_t, 8> bytes{};
    using devices::MotorMode;
    if (cmd.mode == MotorMode::kTorque) {
        const bool finite = std::isfinite(cmd.position_rad) &&
                            std::isfinite(cmd.velocity_rad_s) &&
                            std::isfinite(cmd.kp) && std::isfinite(cmd.kd) &&
                            std::isfinite(cmd.torque_nm);
        if (finite) {
            protocols::DmMitCommand mit{cmd.position_rad, cmd.velocity_rad_s,
                                        cmd.kp, cmd.kd, cmd.torque_nm};
            if (protocols::PackDmMitCommand(&mit, &range, bytes.data()) == 0) {
                return bytes;
            }
        }
        (void)protocols::GetDmControlCommandFrame(
            protocols::DmControlCommand::kExit, bytes.data());
        return bytes;
    }
    auto special = protocols::DmControlCommand::kExit;
    if (cmd.mode == MotorMode::kEnable) {
        special = protocols::DmControlCommand::kEnter;
    } else if (cmd.mode == MotorMode::kClearError) {
        special = protocols::DmControlCommand::kClearError;
    }
    (void)protocols::GetDmControlCommandFrame(special, bytes.data());
    return bytes;
}

std::array<uint8_t, 8> EncodeDjiPair(int16_t slot0, int16_t slot1,
                                     int16_t limit) {
    std::array<uint8_t, 8> bytes{};
    const int lim = static_cast<int>(limit);
    const int16_t currents[4] = {
        static_cast<int16_t>(std::clamp<int>(slot0, -lim, lim)),
        static_cast<int16_t>(std::clamp<int>(slot1, -lim, lim)),
        0,
        0,
    };
    (void)protocols::EncodeDjiCurrentFrame0x200(currents, bytes.data());
    return bytes;
}

}  // namespace

GimbalRuntime::GimbalRuntime(concurrency::ThreadOptions thread)
    : GimbalRuntime(GimbalRuntimeOptions{thread}, GimbalDevices{}) {}

GimbalRuntime::GimbalRuntime(GimbalRuntimeOptions options,
                             GimbalDevices devices)
    : options_(options),
      devices_(std::move(devices)),
      friction_feeder_(options_.friction_feeder),
      gimbal_lqi_(options_.gimbal_lqi) {
    concurrency::ValidateThreadOptions(options_.thread);
}

GimbalRuntime::~GimbalRuntime() {
    Stop();
}

void GimbalRuntime::Start() {
    const std::lock_guard lock(mutex_);
    if (started_ || stop_) {
        throw std::logic_error("gimbal runtime cannot be restarted");
    }
    started_ = true;
    worker_ = std::thread([this] { Run(); });
}

void GimbalRuntime::Stop() {
    {
        const std::lock_guard lock(mutex_);
        stop_ = true;
    }
    changed_.notify_all();
    if (worker_.joinable()) {
        worker_.join();
    }
    if (devices_.can_port) {
        devices_.can_port->ClearCommands();
    }
    finished_ = true;
}

void GimbalRuntime::SetCommand(const GimbalCommand& command, uint64_t now_ns) {
    const std::lock_guard lock(command_mutex_);
    command_ = command;
    command_updated_ns_ = now_ns;
    command_valid_ = true;
}

void GimbalRuntime::ClearCommand() {
    const std::lock_guard lock(command_mutex_);
    command_ = {};
    command_valid_ = false;
}

void GimbalRuntime::StepOnce(uint64_t now_ns) {
    const uint64_t now_us = now_ns / 1000ULL;
    const double dt_s =
        (last_step_ns_ > 0 && now_ns > last_step_ns_)
            ? std::clamp(double(now_ns - last_step_ns_) * 1e-9, 1e-4, 0.05)
            : 0.001;
    last_step_ns_ = now_ns;

    GimbalState next{};
    next.monotonic_ns = now_ns;
    next.sequence = ++state_sequence_;
    next.output_enabled = options_.enable_output;

    if (devices_.can_port) {
        RawCanFrame raw{};
        if (devices_.can_port->ReadPitchFeedback(raw)) {
            next.pitch = DecodeDm(raw, options_.pitch_range, now_us,
                                  options_.feedback_freshness_us);
        }
        raw = {};
        if (devices_.can_port->ReadYawFeedback(raw)) {
            next.yaw = DecodeDm(raw, options_.yaw_range, now_us,
                                options_.feedback_freshness_us);
        }
        raw = {};
        if (devices_.can_port->ReadFrictionLeftFeedback(raw)) {
            next.friction_left =
                DecodeDji(raw, now_us, options_.feedback_freshness_us);
        }
        raw = {};
        if (devices_.can_port->ReadFrictionRightFeedback(raw)) {
            next.friction_right =
                DecodeDji(raw, now_us, options_.feedback_freshness_us);
        }
        raw = {};
        if (devices_.can_port->ReadFeederFeedback(raw)) {
            next.feeder =
                DecodeDji(raw, now_us, options_.feedback_freshness_us);
        }
    }
    if (devices_.gimbal_imu) {
        next.gimbal_imu = devices_.gimbal_imu->Read();
        next.gimbal_imu_fresh =
            IsFresh(next.gimbal_imu.valid, next.gimbal_imu.precise_timestamp_us,
                    now_us, options_.imu_freshness_us);
    }
    if (devices_.onboard_imu) {
        next.onboard_imu = devices_.onboard_imu->Read();
    }
    if (devices_.read_remote || devices_.remote) {
        next.remote = devices_.read_remote ? devices_.read_remote()
                                           : devices_.remote->Read();
        if (next.remote.remote.sequence != 0U &&
            next.remote.remote.sequence != last_remote_sequence_) {
            last_remote_sequence_ = next.remote.remote.sequence;
            last_remote_update_us_ = now_us;
        }
        next.remote_fresh =
            last_remote_sequence_ != 0U && now_us >= last_remote_update_us_ &&
            (now_us - last_remote_update_us_) <= options_.remote_freshness_us;
    }

    bool vision_command_is_new = false;
    if (devices_.vision_port) {
        if (next.gimbal_imu_fresh && next.gimbal_imu.valid) {
            VisionFeedbackState fb{};
            fb.q_wxyz = Hi91ImuToVisionQuaternionWxyz(next.gimbal_imu);
            fb.yaw_vel_rad_s = next.gimbal_imu.yaw_rate_rad_s;
            fb.pitch_vel_rad_s = next.gimbal_imu.pitch_rate_rad_s;
            fb.bullet_speed_mps = options_.vision_default_bullet_speed_mps;
            fb.enemy_color = options_.vision_enemy_color;
            devices_.vision_port->PublishFeedback(fb);
        }
        VisionAimCommand sampled{};
        if (devices_.vision_port->ReadCommand(sampled) &&
            sampled.sequence != 0U &&
            sampled.sequence != last_vision_sequence_) {
            last_vision_sequence_ = sampled.sequence;
            last_vision_update_ns_ = now_ns;
            latest_vision_command_ = sampled;
            vision_command_is_new = true;
        }
        next.vision_command_fresh =
            last_vision_sequence_ != 0U && now_ns >= last_vision_update_ns_ &&
            (now_ns - last_vision_update_ns_) <=
                options_.vision_command_timeout_ns;
        if (next.vision_command_fresh) {
            next.vision_command_mode =
                static_cast<uint8_t>(latest_vision_command_.mode);
            next.vision_command_sequence = latest_vision_command_.sequence;
            next.vision_delta_yaw_rad =
                static_cast<double>(latest_vision_command_.delta_yaw_rad);
            next.vision_delta_pitch_rad =
                static_cast<double>(latest_vision_command_.delta_pitch_rad);
        }
    }

    if (devices_.can_port) {
        GimbalCommand active_cmd{};
        bool have_fresh_cmd = false;
        {
            const std::lock_guard lock(command_mutex_);
            if (command_valid_ && now_ns >= command_updated_ns_ &&
                (now_ns - command_updated_ns_) < options_.command_timeout_ns) {
                active_cmd = command_;
                have_fresh_cmd = true;
            }
        }
        const bool startup_ok =
            !options_.startup_ready || options_.startup_ready->load();
        if (options_.enable_output && startup_ok && have_fresh_cmd) {
            friction_feeder_.Reset();
            gimbal_lqi_.Reset();
            vision_target_initialized_ = false;
            const auto pitch_bytes =
                EncodeDmAxis(active_cmd.pitch, options_.pitch_range);
            const auto yaw_bytes =
                EncodeDmAxis(active_cmd.yaw, options_.yaw_range);
            const auto friction_bytes = EncodeDjiPair(
                active_cmd.friction_left_current,
                active_cmd.friction_right_current, kFrictionCurrentLimit);
            const auto feeder_bytes = EncodeDjiPair(
                active_cmd.feeder_current, 0, kFeederCurrentLimit);
            (void)devices_.can_port->SendPitchCommand(pitch_bytes, now_ns);
            (void)devices_.can_port->SendYawCommand(yaw_bytes, now_ns);
            (void)devices_.can_port->SendFrictionCommand(friction_bytes,
                                                         now_ns);
            (void)devices_.can_port->SendFeederCommand(feeder_bytes, now_ns);
            next.pitch_torque_command = active_cmd.pitch.torque_nm;
            next.yaw_torque_command = active_cmd.yaw.torque_nm;
            next.friction_left_command = active_cmd.friction_left_current;
            next.friction_right_command = active_cmd.friction_right_current;
            next.feeder_command = active_cmd.feeder_current;
            next.output_active = true;
        } else if (options_.enable_output && startup_ok &&
                   (options_.enable_remote_friction_feeder ||
                    options_.enable_remote_gimbal_lqi)) {
            const GimbalRecoveryDirective recovery_dir =
                devices_.read_recovery_directive
                    ? devices_.read_recovery_directive()
                    : GimbalRecoveryDirective{};
            const bool in_soft_recovery =
                recovery_dir.mode != GimbalRecoveryAlignMode::kNormal;

            const bool gimbal_enabled =
                next.remote_fresh &&
                (next.remote.remote.robot_enable ||
                 next.remote.remote.gimbal_enable);
            const bool fire_authorized =
                !in_soft_recovery && gimbal_enabled &&
                (next.remote.remote.auth_shoot ||
                 next.remote.remote.pc_shoot_control);
            const bool vision_aim_requested =
                !in_soft_recovery && gimbal_enabled &&
                next.remote.remote.auto_aim && next.gimbal_imu_fresh &&
                next.gimbal_imu.valid && next.vision_command_fresh &&
                latest_vision_command_.mode != VisionCommandMode::kRelease;
            // NUC 自瞄程序在线（vision_command_fresh==true）时听自瞄火控信号（mode==2）；
            // NUC 自瞄程序未启动或超时断流时，允许发弹开启则直接发弹（摩擦轮须已开启）。
            const bool vision_fire_allowed =
                fire_authorized &&
                (next.vision_command_fresh
                     ? (vision_aim_requested &&
                        latest_vision_command_.mode ==
                            VisionCommandMode::kAimAndFire)
                     : true);
            next.vision_aim_active = vision_aim_requested;
            next.vision_fire_allowed = vision_fire_allowed;

            FrictionFeederOutput ff{};
            if (options_.enable_remote_friction_feeder && !in_soft_recovery) {
                ff = friction_feeder_.Update(
                    next.remote_fresh, next.remote.remote, next.friction_left,
                    next.friction_right, next.feeder, dt_s,
                    vision_fire_allowed);
            } else {
                friction_feeder_.Reset();
            }

            GimbalLqiOutput lqi{};
            if (options_.enable_remote_gimbal_lqi) {
                if (in_soft_recovery) {
                    vision_target_initialized_ = false;
                    lqi = gimbal_lqi_.UpdateSoftRecoveryAlign(
                        next.remote_fresh, next.remote.remote,
                        recovery_dir.mode, recovery_dir.yaw_zero_rad,
                        recovery_dir.yaw_sign, next.pitch, next.yaw);
                } else if (vision_aim_requested) {
                    if (!vision_target_initialized_ || vision_command_is_new) {
                        constexpr double kDegToRad = 0.01745329251994329577;
                        const double imu_yaw_rad =
                            GimbalLqiController::WrapAngleRad(
                                static_cast<double>(next.gimbal_imu.yaw_deg) *
                                kDegToRad);
                        const double imu_pitch_rad =
                            static_cast<double>(next.gimbal_imu.pitch_deg) *
                            kDegToRad;
                        vision_target_yaw_rad_ =
                            GimbalLqiController::WrapAngleRad(
                                imu_yaw_rad +
                                static_cast<double>(
                                    latest_vision_command_.delta_yaw_rad));
                        vision_target_pitch_rad_ = std::clamp(
                            imu_pitch_rad +
                                static_cast<double>(
                                    latest_vision_command_.delta_pitch_rad),
                            gimbal_lqi_.config().pitch_min_rad,
                            gimbal_lqi_.config().pitch_max_rad);
                        vision_target_initialized_ = true;
                    }
                    lqi = gimbal_lqi_.UpdateTarget(
                        true, next.gimbal_imu_fresh, next.gimbal_imu,
                        next.pitch, next.yaw, vision_target_yaw_rad_,
                        vision_target_pitch_rad_,
                        static_cast<double>(
                            latest_vision_command_.yaw_vel_rad_s),
                        static_cast<double>(
                            latest_vision_command_.pitch_vel_rad_s),
                        dt_s);
                } else {
                    vision_target_initialized_ = false;
                    lqi = gimbal_lqi_.UpdateFromRemote(
                        next.remote_fresh, next.remote.remote,
                        next.gimbal_imu_fresh, next.gimbal_imu, next.pitch,
                        next.yaw, dt_s);
                }
            } else {
                vision_target_initialized_ = false;
                gimbal_lqi_.Reset();
            }

            if (ff.active || lqi.active) {
                const auto pitch_bytes =
                    EncodeDmAxis(lqi.pitch, options_.pitch_range);
                const auto yaw_bytes =
                    EncodeDmAxis(lqi.yaw, options_.yaw_range);
                const auto friction_bytes = EncodeDjiPair(
                    ff.friction_left_current, ff.friction_right_current,
                    kFrictionCurrentLimit);
                const auto feeder_bytes = EncodeDjiPair(
                    ff.feeder_current, 0, kFeederCurrentLimit);
                (void)devices_.can_port->SendPitchCommand(pitch_bytes, now_ns);
                (void)devices_.can_port->SendYawCommand(yaw_bytes, now_ns);
                (void)devices_.can_port->SendFrictionCommand(friction_bytes,
                                                             now_ns);
                (void)devices_.can_port->SendFeederCommand(feeder_bytes,
                                                           now_ns);
                next.gimbal_lqi_active = lqi.active;
                next.pitch_target_rad = lqi.pitch_target_rad;
                next.yaw_target_rad = lqi.yaw_target_rad;
                next.pitch_torque_command = lqi.pitch_torque_nm;
                next.yaw_torque_command = lqi.yaw_torque_nm;
                next.pitch_integral_nm =
                    lqi.pitch_integral_nm + lqi.pitch_leso_nm;
                next.yaw_integral_nm = lqi.yaw_integral_nm + lqi.yaw_leso_nm;
                next.friction_left_command = ff.friction_left_current;
                next.friction_right_command = ff.friction_right_current;
                next.feeder_command = ff.feeder_current;
                next.output_active = true;
            } else {
                devices_.can_port->ClearCommands();
                next.output_active = false;
            }
        } else {
            friction_feeder_.Reset();
            gimbal_lqi_.Reset();
            vision_target_initialized_ = false;
            devices_.can_port->ClearCommands();
            next.output_active = false;
        }
    }

    published_state_.Publish(next);
}

void GimbalRuntime::Run() {
    pthread_setname_np(pthread_self(), "dust-gimbal");
    try {
        if (!concurrency::ConfigureThread(options_.thread, error_)) {
            finished_ = true;
            return;
        }
        std::unique_lock lock(mutex_);
        if (!devices_.can_port && !devices_.gimbal_imu &&
            !devices_.onboard_imu && !devices_.remote &&
            !devices_.read_remote && !devices_.vision_port) {
            changed_.wait(lock, [this] { return stop_; });
        } else {
            auto next_wake = std::chrono::steady_clock::now();
            while (!stop_) {
                lock.unlock();
                StepOnce(realtime::MonotonicTimeNs());
                lock.lock();
                next_wake += std::chrono::milliseconds(1);
                const auto now_tp = std::chrono::steady_clock::now();
                if (next_wake < now_tp) {
                    next_wake = now_tp;
                }
                changed_.wait_until(lock, next_wake, [this] { return stop_; });
            }
        }
    } catch (const std::exception& exception) {
        error_ = exception.what();
    }
    if (devices_.can_port) {
        devices_.can_port->ClearCommands();
    }
    finished_ = true;
}

}  // namespace dust_control::gimbal
