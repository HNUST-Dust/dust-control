/* SPDX-License-Identifier: Apache-2.0 */
#include "hardware/imu/hi91_serial_reader.hpp"

#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <vector>

namespace dust_control::devices {
namespace {

uint16_t Crc16Xmodem(const uint8_t* frame) {
    uint16_t crc = 0U;
    for (size_t i = 0U; i < Hi91SerialReader::kFrameBytes; ++i) {
        if (i == 4U || i == 5U) {
            continue;
        }
        crc ^= static_cast<uint16_t>(static_cast<uint16_t>(frame[i]) << 8U);
        for (unsigned bit = 0U; bit < 8U; ++bit) {
            crc = static_cast<uint16_t>((crc << 1U) ^
                                        ((crc & 0x8000U) != 0U ? 0x1021U : 0U));
        }
    }
    return crc;
}

float ReadFloatLe(const uint8_t* ptr) {
    float value = 0.0F;
    std::memcpy(&value, ptr, sizeof(value));
    return value;
}

uint32_t ReadUint32Le(const uint8_t* ptr) {
    uint32_t value = 0U;
    std::memcpy(&value, ptr, sizeof(value));
    return value;
}

uint64_t MonotonicTimeUs() {
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1'000'000ULL +
           static_cast<uint64_t>(ts.tv_nsec) / 1000ULL;
}

bool ToSpeedConstant(uint32_t baud_rate, speed_t& out) {
    switch (baud_rate) {
        case 115200U:
            out = B115200;
            return true;
        case 230400U:
            out = B230400;
            return true;
        case 460800U:
            out = B460800;
            return true;
        case 921600U:
            out = B921600;
            return true;
        default:
            return false;
    }
}

}  // namespace

Hi91SerialReader::Hi91SerialReader(std::string device_path, uint32_t baud_rate,
                                   int cpu_affinity)
    : device_path_(std::move(device_path)),
      baud_rate_(baud_rate),
      cpu_affinity_(cpu_affinity) {}

Hi91SerialReader::~Hi91SerialReader() {
    Stop();
}

bool Hi91SerialReader::ParseFrame(const uint8_t* frame, size_t length,
                                  Hi91Measurement& out,
                                  uint32_t* device_time_ms) {
    if (frame == nullptr || length < kFrameBytes) {
        return false;
    }
    if (frame[0] != 0x5AU || frame[1] != 0xA5U || frame[2] != 76U ||
        frame[3] != 0U || frame[6] != 0x91U) {
        return false;
    }
    const uint16_t rx_crc = static_cast<uint16_t>(
        static_cast<uint16_t>(frame[4]) |
        static_cast<uint16_t>(static_cast<uint16_t>(frame[5]) << 8U));
    if (rx_crc != Crc16Xmodem(frame)) {
        return false;
    }
    Hi91Measurement parsed{};
    for (size_t i = 0U; i < 3U; ++i) {
        parsed.accel_g[i] = ReadFloatLe(frame + 18U + 4U * i);
        parsed.gyro_dps[i] = ReadFloatLe(frame + 30U + 4U * i);
    }
    parsed.roll_deg = ReadFloatLe(frame + 54U);
    parsed.pitch_deg = ReadFloatLe(frame + 58U);
    parsed.yaw_deg = ReadFloatLe(frame + 62U);
    for (size_t i = 0U; i < 4U; ++i) {
        parsed.quat_wxyz[i] = ReadFloatLe(frame + 66U + 4U * i);
    }
    parsed.quat_valid = true;
    out = parsed;
    if (device_time_ms != nullptr) {
        *device_time_ms = ReadUint32Le(frame + 14U);
    }
    return true;
}

bool Hi91SerialReader::Start() {
    if (running_.load() || worker_.joinable()) {
        return true;
    }
    error_.clear();
    if (device_path_.empty()) {
        error_ = "empty HI91 serial device path";
        return false;
    }
    speed_t speed = B921600;
    if (!ToSpeedConstant(baud_rate_, speed)) {
        error_ = "unsupported HI91 serial baud rate: " +
                 std::to_string(baud_rate_);
        return false;
    }
    const int fd = ::open(device_path_.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        error_ = "failed to open " + device_path_ + ": " + std::strerror(errno);
        return false;
    }
    termios tio{};
    if (tcgetattr(fd, &tio) != 0) {
        error_ = "tcgetattr failed: " + std::string(std::strerror(errno));
        ::close(fd);
        return false;
    }
    cfmakeraw(&tio);
    cfsetispeed(&tio, speed);
    cfsetospeed(&tio, speed);
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cc[VMIN] = 1;
    tio.c_cc[VTIME] = 0;
    if (tcsetattr(fd, TCSANOW, &tio) != 0) {
        error_ = "tcsetattr failed: " + std::string(std::strerror(errno));
        ::close(fd);
        return false;
    }
    tcflush(fd, TCIFLUSH);

    imu_.Reset();
    fd_ = fd;
    stop_.store(false);
    running_.store(true);
    worker_ = std::thread([this] { Run(); });
    return true;
}

void Hi91SerialReader::Stop() {
    stop_.store(true);
    if (worker_.joinable()) {
        worker_.join();
    }
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
    running_.store(false);
}

void Hi91SerialReader::Run() {
    pthread_setname_np(pthread_self(), "dust-hi91-tty");
    if (cpu_affinity_ >= 0) {
        const long nprocs = ::sysconf(_SC_NPROCESSORS_ONLN);
        if (nprocs > 0 && cpu_affinity_ < nprocs) {
            cpu_set_t cpus{};
            CPU_ZERO(&cpus);
            CPU_SET(static_cast<unsigned>(cpu_affinity_), &cpus);
            (void)pthread_setaffinity_np(pthread_self(), sizeof(cpus), &cpus);
        }
    }
    std::vector<uint8_t> buffer;
    buffer.reserve(4096U);
    uint8_t chunk[512]{};

    while (!stop_.load()) {
        pollfd pfd{};
        pfd.fd = fd_;
        pfd.events = POLLIN;
        const int ready = ::poll(&pfd, 1, 20);
        if (ready <= 0) {
            continue;
        }
        if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
            error_ = "HI91 serial port disconnected";
            break;
        }
        if ((pfd.revents & POLLIN) == 0) {
            continue;
        }
        const ssize_t n = ::read(fd_, chunk, sizeof(chunk));
        if (n <= 0) {
            if (n < 0 && (errno == EAGAIN || errno == EINTR)) {
                continue;
            }
            continue;
        }
        const uint64_t sample_us = MonotonicTimeUs();
        buffer.insert(buffer.end(), chunk, chunk + n);

        size_t pos = 0U;
        while (pos + kFrameBytes <= buffer.size()) {
            if (buffer[pos] != 0x5AU || buffer[pos + 1U] != 0xA5U ||
                buffer[pos + 2U] != 76U || buffer[pos + 3U] != 0U) {
                ++pos;
                continue;
            }
            Hi91Measurement measurement{};
            if (ParseFrame(buffer.data() + pos, kFrameBytes, measurement)) {
                if (imu_.Consume(measurement, sample_us)) {
                    frames_received_.fetch_add(1U);
                }
                pos += kFrameBytes;
            } else {
                crc_errors_.fetch_add(1U);
                ++pos;
            }
        }
        if (pos > 0U) {
            buffer.erase(buffer.begin(),
                         buffer.begin() + static_cast<std::ptrdiff_t>(pos));
        }
        if (buffer.size() > 4096U) {
            buffer.clear();
        }
    }
    running_.store(false);
}

}  // namespace dust_control::devices
