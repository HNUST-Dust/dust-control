/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include <array>
#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <span>
#include <string>
#include <thread>

#include "concurrency/priority_mutex.hpp"
#include "concurrency/published_snapshot.hpp"
#include "concurrency/thread.hpp"
#include "ui_interfaces.hpp"

namespace dust_control::ui {

// VT03 图传双向串口与 UI 业务线程接口运行时。
class UiRuntime {
   public:
    explicit UiRuntime(concurrency::ThreadOptions thread = {},
                       std::shared_ptr<Vt03Port> vt03_port = nullptr);
    ~UiRuntime();
    void Start();
    void Stop();
    bool finished() const {
        return finished_.load();
    }
    // 仅在 finished() 或 Stop() 后读取。
    const std::string& error() const {
        return error_;
    }

    // 线程安全 VT03 收发与链路状态接口。
    bool TakeRxFrame(Vt03Frame& out);
    bool SendFrame(std::span<const uint8_t> bytes);
    // 支持超过 48 B 的上层载荷，按 48 B 切片顺序入队发送。
    bool SendBytes(std::span<const uint8_t> bytes);
    Vt03LinkState link_state() const {
        return link_state_.Read();
    }

    // 单步轮询入口（供工作线程与离线单元测试共用）。
    void StepOnce();

   private:
    static constexpr size_t kRxRingCapacity = 32;
    void Run();
    void PublishStateLocked();

    const concurrency::ThreadOptions thread_;
    std::shared_ptr<Vt03Port> vt03_port_;
    concurrency::PublishedSnapshot<Vt03LinkState> link_state_;
    mutable concurrency::PriorityMutex io_mutex_;
    std::array<Vt03Frame, kRxRingCapacity> rx_ring_{};
    size_t rx_head_ = 0, rx_count_ = 0;
    uint64_t rx_packets_ = 0, rx_bytes_ = 0, rx_dropped_ = 0;
    uint64_t tx_queued_total_ = 0;

    std::mutex mutex_;
    std::condition_variable changed_;
    bool started_ = false;
    bool stop_ = false;
    std::atomic<bool> finished_{false};
    std::string error_;
    std::thread worker_;
};

}  // namespace dust_control::ui
