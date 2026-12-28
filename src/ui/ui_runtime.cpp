/* SPDX-License-Identifier: Apache-2.0 */
#include "ui_runtime.hpp"

#include <pthread.h>

#include <algorithm>
#include <chrono>
#include <stdexcept>

namespace dust_control::ui {

UiRuntime::UiRuntime(concurrency::ThreadOptions thread,
                     std::shared_ptr<Vt03Port> vt03_port)
    : thread_(thread), vt03_port_(std::move(vt03_port)) {
    concurrency::ValidateThreadOptions(thread_);
    if (vt03_port_) {
        const std::lock_guard lock(io_mutex_);
        PublishStateLocked();
    }
}

UiRuntime::~UiRuntime() {
    Stop();
}

void UiRuntime::Start() {
    const std::lock_guard lock(mutex_);
    if (started_ || stop_) {
        throw std::logic_error("ui runtime cannot be restarted");
    }
    started_ = true;
    worker_ = std::thread([this] { Run(); });
}

void UiRuntime::Stop() {
    {
        const std::lock_guard lock(mutex_);
        stop_ = true;
    }
    changed_.notify_all();
    if (worker_.joinable()) {
        worker_.join();
    }
    finished_ = true;
}

bool UiRuntime::TakeRxFrame(Vt03Frame& out) {
    const std::lock_guard lock(io_mutex_);
    if (!rx_count_) {
        return false;
    }
    out = rx_ring_[rx_head_];
    rx_head_ = (rx_head_ + 1) % kRxRingCapacity;
    --rx_count_;
    return true;
}

bool UiRuntime::SendFrame(std::span<const uint8_t> bytes) {
    if (!vt03_port_ || bytes.empty() || bytes.size() > Vt03Frame::kMaxTxBytes) {
        return false;
    }
    if (!vt03_port_->QueueTx(bytes)) {
        const std::lock_guard lock(io_mutex_);
        PublishStateLocked();
        return false;
    }
    const std::lock_guard lock(io_mutex_);
    ++tx_queued_total_;
    PublishStateLocked();
    return true;
}

bool UiRuntime::SendBytes(std::span<const uint8_t> bytes) {
    if (!vt03_port_ || bytes.empty()) {
        return false;
    }
    size_t offset = 0;
    while (offset < bytes.size()) {
        const size_t chunk =
            std::min(Vt03Frame::kMaxTxBytes, bytes.size() - offset);
        if (!SendFrame(bytes.subspan(offset, chunk))) {
            return false;
        }
        offset += chunk;
    }
    return true;
}

void UiRuntime::PublishStateLocked() {
    Vt03LinkState state{};
    if (vt03_port_) {
        state = vt03_port_->ReadTxStatus();
        state.connected = true;
    }
    state.rx_packets = rx_packets_;
    state.rx_bytes = rx_bytes_;
    state.rx_dropped = rx_dropped_;
    state.tx_queued_total = tx_queued_total_;
    link_state_.Publish(state);
}

void UiRuntime::StepOnce() {
    if (!vt03_port_) {
        return;
    }
    Vt03Frame frame{};
    const std::lock_guard lock(io_mutex_);
    for (size_t i = 0; i < kRxRingCapacity && vt03_port_->TakeRx(frame); ++i) {
        if (rx_count_ == kRxRingCapacity) {
            rx_head_ = (rx_head_ + 1) % kRxRingCapacity;
            --rx_count_;
            ++rx_dropped_;
        }
        const size_t tail = (rx_head_ + rx_count_) % kRxRingCapacity;
        rx_ring_[tail] = frame;
        ++rx_count_;
        ++rx_packets_;
        rx_bytes_ += frame.length;
    }
    PublishStateLocked();
}

void UiRuntime::Run() {
    pthread_setname_np(pthread_self(), "dust-ui");
    try {
        if (!concurrency::ConfigureThread(thread_, error_)) {
            finished_ = true;
            return;
        }
        std::unique_lock lock(mutex_);
        if (!vt03_port_) {
            changed_.wait(lock, [this] { return stop_; });
        } else {
            auto next_wake = std::chrono::steady_clock::now();
            while (!stop_) {
                lock.unlock();
                StepOnce();
                lock.lock();
                next_wake += std::chrono::milliseconds(5);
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
    finished_ = true;
}

}  // namespace dust_control::ui
