/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include <atomic>
#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>

#include "concurrency/priority_mutex.hpp"
#include "concurrency/published_snapshot.hpp"
#include "friction_feeder_controller.hpp"
#include "gimbal_interfaces.hpp"
#include "gimbal_lqi_controller.hpp"

namespace dust_control::gimbal {

struct GimbalRuntimeOptions {
    concurrency::ThreadOptions thread{};
    bool enable_output = false;
    bool enable_remote_friction_feeder = true;
    bool enable_remote_gimbal_lqi = true;
    const std::atomic<bool>* startup_ready = nullptr;
    uint64_t command_timeout_ns = 20'000'000ULL;
    uint64_t vision_command_timeout_ns = 100'000'000ULL;
    uint64_t feedback_freshness_us = 10'000ULL;
    uint64_t imu_freshness_us = 50'000ULL;
    uint64_t remote_freshness_us = 1'000'000ULL;
    float vision_default_bullet_speed_mps = 0.0F;
    uint8_t vision_enemy_color = 0U;
    protocols::DmMitRange pitch_range = kDefaultDm4310MitRange;
    protocols::DmMitRange yaw_range = kDefaultDm4310MitRange;
    FrictionFeederConfig friction_feeder{};
    GimbalLqiConfig gimbal_lqi{};
};

// 云台（俯仰/偏航）与摩擦轮/拨盘运行时。
// 默认保持只读观测与安全空闲；enable_output=true 且启动就绪后：
//   - 若外部提交新鲜 GimbalCommand 则优先执行；
//   - 否则按遥控器状态并行运行云台重力前馈 + 3 维 LQI（需新鲜 HI91 姿态）与摩擦轮/拨盘闭环。
class GimbalRuntime {
   public:
    explicit GimbalRuntime(concurrency::ThreadOptions thread = {});
    GimbalRuntime(GimbalRuntimeOptions options, GimbalDevices devices);
    ~GimbalRuntime();
    void Start();
    void Stop();
    bool finished() const {
        return finished_.load();
    }
    // 仅在 finished() 或 Stop() 后读取。
    const std::string& error() const {
        return error_;
    }
    GimbalState state() const {
        return published_state_.Read();
    }
    void SetCommand(const GimbalCommand& command, uint64_t now_ns);
    void ClearCommand();
    void StepOnce(uint64_t now_ns);

   private:
    void Run();

    GimbalRuntimeOptions options_{};
    GimbalDevices devices_{};
    FrictionFeederController friction_feeder_{};
    GimbalLqiController gimbal_lqi_{};
    concurrency::PublishedSnapshot<GimbalState> published_state_{};
    concurrency::PriorityMutex command_mutex_;
    GimbalCommand command_{};
    uint64_t command_updated_ns_ = 0;
    bool command_valid_ = false;
    uint64_t state_sequence_ = 0;
    uint64_t last_step_ns_ = 0;
    uint32_t last_remote_sequence_ = 0;
    uint64_t last_remote_update_us_ = 0;
    uint32_t last_vision_sequence_ = 0U;
    uint64_t last_vision_update_ns_ = 0U;
    VisionAimCommand latest_vision_command_{};
    bool vision_target_initialized_ = false;
    double vision_target_yaw_rad_ = 0.0;
    double vision_target_pitch_rad_ = 0.0;
    std::mutex mutex_;
    std::condition_variable changed_;
    std::thread worker_;
    std::atomic<bool> finished_{false};
    bool started_ = false;
    bool stop_ = false;
    std::string error_;
};

}  // namespace dust_control::gimbal
