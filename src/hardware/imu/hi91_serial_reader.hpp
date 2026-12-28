/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string>
#include <thread>

#include "hardware/imu/hi91_imu.hpp"

namespace dust_control::devices {

// 独立线程读取串口 HI91（82 字节 5A A5 4C 00）二进制帧并发布到 Hi91Imu 无锁快照。
class Hi91SerialReader {
   public:
    static constexpr size_t kFrameBytes = 82U;

    explicit Hi91SerialReader(std::string device_path,
                              uint32_t baud_rate = 921600U,
                              int cpu_affinity = -1);
    ~Hi91SerialReader();

    Hi91SerialReader(const Hi91SerialReader&) = delete;
    Hi91SerialReader& operator=(const Hi91SerialReader&) = delete;

    // 校验 82 字节 HI91 帧（帧头/长度/tag/CRC-16 XMODEM）并解析物理量。
    static bool ParseFrame(const uint8_t* frame, size_t length,
                           Hi91Measurement& out,
                           uint32_t* device_time_ms = nullptr);

    // 打开串口并启动独立读取线程；设备不可用时返回 false 并记录 error()。
    bool Start();
    void Stop();

    bool running() const {
        return running_.load();
    }
    uint64_t frames_received() const {
        return frames_received_.load();
    }
    uint64_t crc_errors() const {
        return crc_errors_.load();
    }
    const std::string& error() const {
        return error_;
    }
    const Hi91Imu& imu() const {
        return imu_;
    }

   private:
    void Run();

    std::string device_path_;
    uint32_t baud_rate_ = 921600U;
    int cpu_affinity_ = -1;
    int fd_ = -1;
    std::atomic<bool> stop_{false};
    std::atomic<bool> running_{false};
    std::atomic<uint64_t> frames_received_{0U};
    std::atomic<uint64_t> crc_errors_{0U};
    std::string error_;
    Hi91Imu imu_;
    std::thread worker_;
};

}  // namespace dust_control::devices
