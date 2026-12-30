/* SPDX-License-Identifier: Apache-2.0 */
#include "vision_shm_port.hpp"

#include <fcntl.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <cmath>
#include <cstring>
#include <new>
#include <stdexcept>
#include <system_error>
#include <utility>

namespace dust_control::gimbal {
namespace {

[[noreturn]] void ThrowErrno(const char* operation) {
    throw std::system_error(errno, std::generic_category(), operation);
}

class FileLock {
   public:
    explicit FileLock(int fd) : fd_(fd) {
        while (flock(fd_, LOCK_EX) < 0) {
            if (errno != EINTR) {
                ThrowErrno("flock");
            }
        }
    }

    ~FileLock() {
        flock(fd_, LOCK_UN);
    }

   private:
    int fd_;
};

template <typename T>
void StoreSlot(vision_shm_wire::Slot<T>& slot, const T& value) {
    const uint32_t seq = __atomic_load_n(&slot.seq, __ATOMIC_RELAXED);
    __atomic_store_n(&slot.seq, seq + 1U, __ATOMIC_SEQ_CST);
    std::memcpy(&slot.data, &value, sizeof(T));
    uint32_t next = seq + 2U;
    if (next == 0U) {
        next = 2U;  // 0 保留表示“尚未写入”
    }
    __atomic_store_n(&slot.seq, next, __ATOMIC_RELEASE);
}

template <typename T>
bool LoadSlot(const vision_shm_wire::Slot<T>& slot, T& value,
              uint32_t& sequence) {
    for (int attempt = 0; attempt < 4; ++attempt) {
        const uint32_t first = __atomic_load_n(&slot.seq, __ATOMIC_ACQUIRE);
        if ((first & 1U) != 0U) {
            continue;
        }
        if (first == 0U) {
            return false;
        }
        std::memcpy(&value, &slot.data, sizeof(T));
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        const uint32_t second = __atomic_load_n(&slot.seq, __ATOMIC_ACQUIRE);
        if (first == second) {
            sequence = first;
            return true;
        }
    }
    return false;
}

bool NormalizeQuat(const std::array<float, 4>& in, std::array<float, 4>& out) {
    double norm_sq = 0.0;
    for (float c : in) {
        if (!std::isfinite(c)) {
            return false;
        }
        norm_sq += static_cast<double>(c) * static_cast<double>(c);
    }
    if (!(norm_sq > 1e-12)) {
        return false;
    }
    const double inv = 1.0 / std::sqrt(norm_sq);
    for (size_t i = 0; i < 4U; ++i) {
        out[i] = static_cast<float>(static_cast<double>(in[i]) * inv);
    }
    return true;
}

}  // namespace

bool IsValidVisionShmName(const std::string& name) {
    return name.size() >= 2U && name[0] == '/' &&
           name.find('/', 1U) == std::string::npos &&
           name.find('\0') == std::string::npos;
}

std::array<float, 4> Hi91ImuToVisionQuaternionWxyz(
    const devices::ImuSample& imu) {
    if (imu.quat_valid) {
        // q_zyx = q_Rz(+pi/2) * q_hi91 * q_Rz(-pi/2) = (w, -y, x, z)
        const std::array<float, 4> rotated{imu.quat_wxyz[0], -imu.quat_wxyz[2],
                                           imu.quat_wxyz[1], imu.quat_wxyz[3]};
        std::array<float, 4> normalized{};
        if (NormalizeQuat(rotated, normalized)) {
            return normalized;
        }
    }

    // 回退路径：无原生四元数时按 Rz(yaw) * Ry(pitch) * Rx(-roll) 构造 zyx_neg_x 四元数。
    constexpr double kDegToRad = 0.01745329251994329577;
    const double half_yaw = 0.5 * static_cast<double>(imu.yaw_deg) * kDegToRad;
    const double half_pitch =
        0.5 * static_cast<double>(imu.pitch_deg) * kDegToRad;
    const double half_roll =
        -0.5 * static_cast<double>(imu.roll_deg) * kDegToRad;
    const double cy = std::cos(half_yaw);
    const double sy = std::sin(half_yaw);
    const double cp = std::cos(half_pitch);
    const double sp = std::sin(half_pitch);
    const double cr = std::cos(half_roll);
    const double sr = std::sin(half_roll);

    const std::array<float, 4> raw{
        static_cast<float>(cy * cp * cr + sy * sp * sr),
        static_cast<float>(cy * cp * sr - sy * sp * cr),
        static_cast<float>(cy * sp * cr + sy * cp * sr),
        static_cast<float>(sy * cp * cr - cy * sp * sr),
    };
    std::array<float, 4> normalized{1.0F, 0.0F, 0.0F, 0.0F};
    (void)NormalizeQuat(raw, normalized);
    return normalized;
}

ShmVisionPort::ShmVisionPort(std::string shm_name, uint32_t shm_mode)
    : name_(std::move(shm_name)) {
    if (!IsValidVisionShmName(name_)) {
        throw std::invalid_argument("expected POSIX shared-memory /name");
    }

    fd_ = shm_open(name_.c_str(), O_RDWR | O_CREAT,
                   static_cast<mode_t>(shm_mode));
    if (fd_ < 0) {
        ThrowErrno("shm_open");
    }

    try {
        FileLock lock(fd_);
        if (fchmod(fd_, static_cast<mode_t>(shm_mode)) < 0) {
            ThrowErrno("fchmod");
        }
        struct stat info{};
        if (fstat(fd_, &info) < 0) {
            ThrowErrno("fstat");
        }
        if (static_cast<size_t>(info.st_size) !=
            sizeof(vision_shm_wire::Region)) {
            if (ftruncate(fd_, sizeof(vision_shm_wire::Region)) < 0) {
                ThrowErrno("ftruncate");
            }
        }
        void* memory = mmap(nullptr, sizeof(vision_shm_wire::Region),
                            PROT_READ | PROT_WRITE, MAP_SHARED, fd_, 0);
        if (memory == MAP_FAILED) {
            ThrowErrno("mmap");
        }
        region_ = static_cast<vision_shm_wire::Region*>(memory);
        new (region_) vision_shm_wire::Region{};
        region_->version = vision_shm_wire::kVersion;
    } catch (...) {
        if (region_ != nullptr) {
            munmap(region_, sizeof(vision_shm_wire::Region));
            region_ = nullptr;
        }
        shm_unlink(name_.c_str());
        close(fd_);
        fd_ = -1;
        throw;
    }
}

ShmVisionPort::~ShmVisionPort() {
    if (region_ != nullptr) {
        munmap(region_, sizeof(vision_shm_wire::Region));
        region_ = nullptr;
    }
    if (!name_.empty()) {
        shm_unlink(name_.c_str());
    }
    if (fd_ >= 0) {
        close(fd_);
        fd_ = -1;
    }
}

void ShmVisionPort::PublishFeedback(const VisionFeedbackState& state) {
    if (region_ == nullptr) {
        return;
    }
    std::array<float, 4> q{};
    if (!NormalizeQuat(state.q_wxyz, q) ||
        !std::isfinite(state.yaw_vel_rad_s) ||
        !std::isfinite(state.pitch_vel_rad_s)) {
        return;
    }
    vision_shm_wire::RobotToVision wire{};
    for (size_t i = 0; i < 4U; ++i) {
        wire.q[i] = q[i];
    }
    wire.yaw_vel = state.yaw_vel_rad_s;
    wire.pitch_vel = state.pitch_vel_rad_s;
    wire.bullet_speed =
        (std::isfinite(state.bullet_speed_mps) && state.bullet_speed_mps > 0.0F)
            ? state.bullet_speed_mps
            : 0.0F;
    wire.bullet_count = state.bullet_count;
    wire.enemy_color = state.enemy_color;
    wire.reserved = 0U;
    StoreSlot(region_->robot_to_vision, wire);
}

bool ShmVisionPort::ReadCommand(VisionAimCommand& out) const {
    if (region_ == nullptr) {
        return false;
    }
    vision_shm_wire::VisionCommand wire{};
    uint32_t seq = 0U;
    if (!LoadSlot(region_->vision_to_robot, wire, seq)) {
        return false;
    }
    if (wire.mode > 2U || !std::isfinite(wire.yaw) ||
        !std::isfinite(wire.yaw_vel) || !std::isfinite(wire.yaw_acc) ||
        !std::isfinite(wire.pitch) || !std::isfinite(wire.pitch_vel) ||
        !std::isfinite(wire.pitch_acc)) {
        return false;
    }
    out.mode = static_cast<VisionCommandMode>(wire.mode);
    out.delta_yaw_rad = wire.yaw;
    out.yaw_vel_rad_s = wire.yaw_vel;
    out.yaw_acc_rad_s2 = wire.yaw_acc;
    out.delta_pitch_rad = wire.pitch;
    out.pitch_vel_rad_s = wire.pitch_vel;
    out.pitch_acc_rad_s2 = wire.pitch_acc;
    out.sequence = seq;
    return true;
}

}  // namespace dust_control::gimbal
