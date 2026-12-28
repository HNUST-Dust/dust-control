/* SPDX-License-Identifier: Apache-2.0 */
#include "session.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <mutex>
#include <stdexcept>

#include "device_pdo.hpp"
#include "wire.hpp"

namespace dust_control::host {
namespace dw = ethercat::device;
namespace ds = ethercat::sensor;
namespace pdo = ethercat::pdo;
namespace profiles = ethercat::profiles;
namespace w = ethercat::wire;

EthercatSession::EthercatSession(const ethercat::AdapterPdoLayout& layout,
                                 const devices::MotorConfig& motors)
    : protocol_(layout.protocol),
      transmitter_(layout.protocol),
      motors_(motors),
      motor_encoder_(motors),
      decode_motors_(std::any_of(motors.present.begin(), motors.present.end(),
                                 [](bool present) { return present; })) {
    if (layout.rx.bytes != profiles::RxBytesFor(protocol_) ||
        layout.tx.bytes != profiles::TxBytesFor(protocol_) ||
        layout.layout_signature != profiles::SignatureFor(protocol_) ||
        layout.cycle_time_us != pdo::kCycleTimeUs) {
        throw std::invalid_argument("Adapter PDO layout mismatch");
    }
    if (decode_motors_) {
        if (protocol_ == ethercat::AdapterProtocol::kDta1) {
            throw std::invalid_argument(
                "DTA1 adapter does not host chassis leg motors");
        }
        const auto tx_routes = profiles::ChassisTxRoutesFor(protocol_);
        const auto rx_routes = profiles::RxRoutesFor(protocol_);
        for (size_t idx = 0; idx < tx_routes.size(); ++idx) {
            const auto& tx = tx_routes[idx];
            const auto& rx = rx_routes[idx];
            bool found = false;
            for (size_t i = 0; i < motors.present.size(); ++i) {
                found |= motors.present[i] &&
                         motors.addresses[i].bus == tx.bus &&
                         motors.addresses[i].command_id == tx.command &&
                         motors.addresses[i].feedback_id == rx.feedback;
            }
            if (!found) {
                throw std::invalid_argument("Adapter motor route mismatch");
            }
        }
    }
}

bool EthercatSession::SetAuxCanCommand(uint8_t bus, uint16_t id,
                                       const std::array<uint8_t, 8>& bytes,
                                       uint64_t now_ns) {
    size_t aux_index = kAuxCommandSlots;
    if (protocol_ == ethercat::AdapterProtocol::kDta1) {
        const auto routes = profiles::TxRoutesFor(protocol_);
        for (size_t i = 0; i < routes.size(); ++i) {
            if (routes[i].bus == bus && routes[i].command == id) {
                aux_index = i;
                break;
            }
        }
    } else if (protocol_ == ethercat::AdapterProtocol::kDta2) {
        const auto routes = profiles::TxRoutesFor(protocol_);
        for (size_t i = profiles::kDta2ChassisSlots; i < routes.size(); ++i) {
            if (routes[i].bus == bus && routes[i].command == id) {
                aux_index = i - profiles::kDta2ChassisSlots;
                break;
            }
        }
    }
    if (aux_index >= kAuxCommandSlots) {
        return false;
    }
    const std::lock_guard lock(aux_mutex_);
    auto& slot = aux_commands_[aux_index];
    slot.bytes = bytes;
    slot.updated_ns = now_ns;
    ++slot.version;
    slot.valid = true;
    return true;
}

void EthercatSession::ClearAuxCanCommands() {
    const std::lock_guard lock(aux_mutex_);
    for (auto& slot : aux_commands_) {
        if (slot.valid) {
            slot.valid = false;
            ++slot.version;
        }
    }
}

bool EthercatSession::TakeVt03Rx(Vt03Packet& packet) {
    const std::lock_guard lock(vt03_mutex_);
    if (!vt03_rx_count_) {
        return false;
    }
    packet = vt03_rx_ring_[vt03_rx_head_];
    vt03_rx_head_ = (vt03_rx_head_ + 1) % kVt03QueueCapacity;
    --vt03_rx_count_;
    return true;
}

bool EthercatSession::QueueVt03Tx(std::span<const uint8_t> bytes) {
    if (protocol_ != ethercat::AdapterProtocol::kDta1 || bytes.empty() ||
        bytes.size() > ds::kChunkBytes) {
        return false;
    }
    Vt03TxState snapshot{};
    {
        const std::lock_guard lock(vt03_mutex_);
        if (vt03_tx_count_ >= kVt03QueueCapacity) {
            ++vt03_tx_dropped_;
            snapshot = {uint32_t(vt03_tx_count_ + (vt03_tx_inflight_ ? 1 : 0)),
                        vt03_tx_acked_seq_,
                        vt03_tx_completed_,
                        vt03_tx_dropped_,
                        vt03_tx_queue_full_,
                        vt03_tx_busy_};
            vt03_tx_state_.Publish(snapshot);
            return false;
        }
        const size_t tail =
            (vt03_tx_head_ + vt03_tx_count_) % kVt03QueueCapacity;
        auto& entry = vt03_tx_ring_[tail];
        entry.data.fill(0);
        std::copy(bytes.begin(), bytes.end(), entry.data.begin());
        entry.length = uint8_t(bytes.size());
        ++vt03_tx_count_;
        snapshot = {uint32_t(vt03_tx_count_ + (vt03_tx_inflight_ ? 1 : 0)),
                    vt03_tx_acked_seq_,
                    vt03_tx_completed_,
                    vt03_tx_dropped_,
                    vt03_tx_queue_full_,
                    vt03_tx_busy_};
    }
    vt03_tx_state_.Publish(snapshot);
    return true;
}

void EthercatSession::PrepareReconnect(uint64_t now_ns) {
    transmitter_.Suspend(now_ns);
    discovered_ = active_ = false;
    state_ = {};
    motors_.Reset();
    remote_.Reset();
    imu_.Reset();
    onboard_imu_.Reset();
    aux_can_feedback_.Publish({});
    ClearAuxCanCommands();
    {
        const std::lock_guard lock(vt03_mutex_);
        vt03_rx_head_ = vt03_rx_count_ = 0;
        vt03_tx_head_ = vt03_tx_count_ = 0;
        vt03_tx_inflight_ = false;
        vt03_tx_inflight_seq_ = 0;
        vt03_tx_next_seq_ = 1;
        vt03_tx_acked_seq_ = 0;
        vt03_tx_completed_ = 0;
        vt03_tx_queue_full_ = false;
        vt03_tx_busy_ = false;
    }
    vt03_tx_state_.Publish({});
}

bool EthercatSession::FailInput(const char* reason) {
    transmitter_.Fail(reason);
    return false;
}

std::array<uint8_t, 8> EthercatSession::ResolveAuxPayload(
    size_t aux_index, const std::array<uint8_t, 8>& idle, uint64_t now_ns,
    uint64_t& version_out) {
    constexpr uint64_t kAuxLeaseNs = uint64_t(kCommandTimeoutUs) * 1000ULL;
    const std::lock_guard lock(aux_mutex_);
    const auto& slot = aux_commands_[aux_index];
    version_out = slot.version;
    if (slot.valid && now_ns >= slot.updated_ns &&
        now_ns - slot.updated_ns < kAuxLeaseNs) {
        return slot.bytes;
    }
    return idle;
}

void EthercatSession::DecodeOnboardImu(const uint8_t* data, uint64_t now_ns,
                                       bool& ok) {
    // 板载页只有 28 字节；其余传输区不属于该页，解码前在本地补零。
    ds::Page board_page{};
    std::copy_n(data, pdo::kOnboardImuBytes, board_page.begin());
    if (!board_page[0]) {
        return;
    }
    ds::Fragment view{};
    if (!ds::Decode(board_page.data(), board_page.size(), view) ||
        view.kind != ds::Kind::ImuCompact) {
        ok = FailInput("Adapter invalid onboard IMU page");
        return;
    }
    if (!state_.have_imu || w::Newer(view.sequence, state_.imu_sequence)) {
        const float temperature =
            std::bit_cast<float>(w::U32(view.data.data() + 12));
        if (!std::isfinite(temperature)) {
            ok = FailInput("Adapter invalid IMU temperature");
            return;
        }
        std::array<int16_t, 3> accel{}, gyro{};
        for (size_t axis = 0; axis < 3; ++axis) {
            accel[axis] = w::I16Be(view.data.data() + axis * 2);
            gyro[axis] = w::I16Be(view.data.data() + 6 + axis * 2);
        }
        onboard_imu_.Consume(accel, gyro, temperature, view.sequence,
                             now_ns / 1000);
        state_.imu_sequence = view.sequence;
        state_.have_imu = true;
    }
}

void EthercatSession::DecodeHi91(const uint8_t* sensor, uint64_t now_ns,
                                 bool& ok) {
    const auto sequence = w::U32(sensor + 1);
    if (!state_.have_hi91 || sequence != state_.hi91_sequence) {
        if (state_.have_hi91 && !w::Newer(sequence, state_.hi91_sequence)) {
            ok = FailInput("Adapter HI91 sequence regressed");
            return;
        }
        const auto* fields = sensor + pdo::kHi91FieldsOffset;
        auto read_float = [fields](size_t offset) {
            return std::bit_cast<float>(w::U32(fields + offset));
        };
        devices::Hi91Measurement sample{};
        for (size_t axis = 0; axis < 3; ++axis) {
            sample.accel_g[axis] = read_float(axis * 4);
            sample.gyro_dps[axis] = read_float(12 + axis * 4);
        }
        sample.roll_deg = read_float(24);
        sample.pitch_deg = read_float(28);
        sample.yaw_deg = read_float(32);
        imu_.Consume(sample, now_ns / 1000);
        state_.hi91_sequence = sequence;
        state_.have_hi91 = true;
    }
}

void EthercatSession::DecodeSbus(const uint8_t* sensor, uint64_t now_ns,
                                 bool& ok) {
    ds::Fragment view{};
    if (!ds::Decode(sensor, pdo::kHi91Bytes, view) ||
        view.kind != ds::Kind::Sbus) {
        ok = FailInput("Adapter invalid SBUS page");
        return;
    }
    if (!state_.have_sbus || w::Newer(view.sequence, state_.sbus_ack)) {
        if (view.discontinuity) {
            remote_.Discontinuity();
        }
        remote_.Consume({view.data.data(), view.length}, now_ns / 1000);
        state_.sbus_ack = view.sequence;
        state_.have_sbus = true;
        state_.ack_repeats = 2;
    } else if (view.sequence == state_.sbus_ack) {
        state_.ack_repeats = 2;
    }
}

void EthercatSession::DecodeVt03Rx(const uint8_t* page, uint64_t now_ns,
                                   bool& ok) {
    if (!page[0]) {
        return;
    }
    ds::Fragment frag{};
    if (!ds::DecodeFragment(page, ds::kBytes, frag) ||
        frag.kind != ds::Kind::Vt03) {
        ok = FailInput("DTA1 invalid VT03 RX page");
        return;
    }
    if (state_.have_vt03_ack && frag.sequence == state_.vt03_ack_seq &&
        frag.offset == state_.vt03_ack_offset) {
        return;
    }
    if (frag.offset == 0) {
        if (state_.have_vt03_ack &&
            !w::Newer(frag.sequence, state_.vt03_ack_seq)) {
            return;
        }
        state_.vt03_rx_assembly = {};
        state_.vt03_rx_assembly.sequence = frag.sequence;
        state_.vt03_rx_assembly.capture_us = frag.capture_us;
        state_.vt03_rx_assembly.discontinuity = frag.discontinuity;
        state_.vt03_rx_expected_offset = 0;
        state_.vt03_rx_assembling = true;
    } else if (!state_.vt03_rx_assembling ||
               frag.sequence != state_.vt03_rx_assembly.sequence ||
               frag.offset != state_.vt03_rx_expected_offset) {
        ok = FailInput("DTA1 out-of-order VT03 RX fragment");
        return;
    }
    std::copy_n(frag.data.begin(), frag.length,
                state_.vt03_rx_assembly.data.begin() + frag.offset);
    state_.vt03_rx_expected_offset = uint8_t(frag.offset + frag.length);
    state_.vt03_ack_seq = frag.sequence;
    state_.vt03_ack_offset = frag.offset;
    state_.have_vt03_ack = true;
    if (frag.last) {
        state_.vt03_rx_assembly.length = state_.vt03_rx_expected_offset;
        state_.vt03_rx_assembly.receive_us = now_ns / 1000;
        state_.vt03_rx_assembling = false;
        const std::lock_guard lock(vt03_mutex_);
        if (vt03_rx_count_ == kVt03QueueCapacity) {
            vt03_rx_head_ = (vt03_rx_head_ + 1) % kVt03QueueCapacity;
            --vt03_rx_count_;
        }
        const size_t tail =
            (vt03_rx_head_ + vt03_rx_count_) % kVt03QueueCapacity;
        vt03_rx_ring_[tail] = state_.vt03_rx_assembly;
        ++vt03_rx_count_;
    }
}

void EthercatSession::DecodeVt03TxStatus(const uint8_t* status) {
    if (status[0] != ds::kVt03TxStatusKind) {
        return;
    }
    const uint8_t flags = status[1];
    const uint32_t acked = w::U32(status + 2);
    const uint32_t completed = w::U32(status + 6);
    Vt03TxState snapshot{};
    {
        const std::lock_guard lock(vt03_mutex_);
        if (vt03_tx_inflight_ && acked == vt03_tx_inflight_seq_) {
            vt03_tx_inflight_ = false;
        }
        vt03_tx_acked_seq_ = acked;
        vt03_tx_completed_ = completed;
        vt03_tx_queue_full_ = (flags & ds::kVt03TxFlagQueueFull) != 0;
        vt03_tx_busy_ = (flags & ds::kVt03TxFlagBusy) != 0;
        snapshot = {uint32_t(vt03_tx_count_ + (vt03_tx_inflight_ ? 1 : 0)),
                    vt03_tx_acked_seq_,
                    vt03_tx_completed_,
                    vt03_tx_dropped_,
                    vt03_tx_queue_full_,
                    vt03_tx_busy_};
    }
    vt03_tx_state_.Publish(snapshot);
}

void EthercatSession::EncodeAdapter1UartCtrl(std::span<uint8_t> image) {
    uint8_t ack_flags = 0;
    if (state_.have_sbus) {
        ack_flags |= ds::kRxAckFlagDbus;
        w::Put32(image.data() + profiles::kDta1RxAckOffset + 2,
                 state_.sbus_ack);
    }
    if (state_.have_vt03_ack) {
        ack_flags |= ds::kRxAckFlagVt03;
        image[profiles::kDta1RxAckOffset + 1] = state_.vt03_ack_offset;
        w::Put32(image.data() + profiles::kDta1RxAckOffset + 6,
                 state_.vt03_ack_seq);
    }
    image[profiles::kDta1RxAckOffset] = ack_flags;

    bool send_tx = false;
    uint32_t tx_seq = 0;
    Vt03TxEntry item{};
    Vt03TxState snapshot{};
    bool publish_state = false;
    {
        const std::lock_guard lock(vt03_mutex_);
        if (!vt03_tx_inflight_ && vt03_tx_count_ > 0) {
            vt03_tx_inflight_item_ = vt03_tx_ring_[vt03_tx_head_];
            vt03_tx_head_ = (vt03_tx_head_ + 1) % kVt03QueueCapacity;
            --vt03_tx_count_;
            vt03_tx_inflight_seq_ = vt03_tx_next_seq_;
            vt03_tx_next_seq_ =
                (vt03_tx_next_seq_ == UINT32_MAX) ? 1U : vt03_tx_next_seq_ + 1U;
            vt03_tx_inflight_ = true;
            publish_state = true;
            snapshot = {uint32_t(vt03_tx_count_ + 1),
                        vt03_tx_acked_seq_,
                        vt03_tx_completed_,
                        vt03_tx_dropped_,
                        vt03_tx_queue_full_,
                        vt03_tx_busy_};
        }
        if (vt03_tx_inflight_) {
            send_tx = true;
            tx_seq = vt03_tx_inflight_seq_;
            item = vt03_tx_inflight_item_;
        }
    }
    if (publish_state) {
        vt03_tx_state_.Publish(snapshot);
    }
    if (send_tx) {
        ds::Page page{};
        if (ds::EncodeVt03Tx(tx_seq, item.data.data(), item.length, page)) {
            std::copy(page.begin(), page.end(),
                      image.begin() + profiles::kDta1Vt03TxOffset);
        }
    }
}

bool EthercatSession::Receive(std::span<const uint8_t> image, uint64_t now,
                              uint64_t session) {
    if (image.size() != profiles::TxBytesFor(protocol_)) {
        return FailInput("Adapter TxPDO length mismatch");
    }
    const auto rx_routes = profiles::RxRoutesFor(protocol_);
    const auto* p = image.data();
    remote_.PollTimeout(now / 1000);
    if (p[0] == uint8_t(dw::Type::Ready) || p[0] == uint8_t(dw::Type::Status)) {
        dw::View view{};
        if (!dw::DecodeSlot(dw::Direction::Tx, p, dw::kBytes, rx_routes.size(),
                            view)) {
            return FailInput("Adapter invalid status");
        }
        if (ds::Get32(view.payload.data()) != uint32_t(session)) {
            return true;
        }
        if (view.type == dw::Type::Ready) {
            if (active_) {
                return FailInput("Adapter session regressed; restart required");
            }
            discovered_ = true;
        } else {
            if (view.payload[4] == 3) {
                transmitter_.Fail("Adapter slave protected (reason=" +
                                  std::to_string(unsigned(view.payload[5])) +
                                  ")");
                return false;
            }
            if (view.payload[4] == 2) {
                discovered_ = active_ = true;
            } else if (active_) {
                return FailInput("Adapter session lost");
            }
        }
        return true;
    }
    if (!active_) {
        return true;
    }

    bool aux_updated = false;
    for (size_t i = 0; i < rx_routes.size(); ++i) {
        const auto* record = p + i * dw::kBytes;
        if (std::all_of(record, record + dw::kBytes,
                        [](uint8_t value) { return value == 0; })) {
            continue;
        }
        dw::View view{};
        if (!dw::DecodeSlot(dw::Direction::Tx, record, dw::kBytes,
                            rx_routes.size(), view) ||
            unsigned(view.type) != unsigned(dw::Type::MotorFirst) + i) {
            return FailInput("Adapter invalid motor page");
        }
        if (state_.have_motor[i] && state_.motor_sequence[i] == view.sequence) {
            continue;
        }
        state_.have_motor[i] = true;
        state_.motor_sequence[i] = view.sequence;
        const auto& route = rx_routes[i];
        if (protocol_ == ethercat::AdapterProtocol::kDta1) {
            state_.aux_snapshot.count = rx_routes.size();
            state_.aux_snapshot.frames[i] = {route.bus, route.feedback,
                                             view.payload, now / 1000,
                                             view.sequence, true};
            aux_updated = true;
        } else if (protocol_ == ethercat::AdapterProtocol::kDta2 &&
                   i >= profiles::kDta2ChassisSlots) {
            const size_t aux_idx = i - profiles::kDta2ChassisSlots;
            state_.aux_snapshot.count =
                rx_routes.size() - profiles::kDta2ChassisSlots;
            state_.aux_snapshot.frames[aux_idx] = {route.bus, route.feedback,
                                                   view.payload, now / 1000,
                                                   view.sequence, true};
            aux_updated = true;
        } else if (decode_motors_) {
            motors_.Consume(route.bus, route.feedback, view.payload, now / 1000,
                            true);
        }
    }
    if (aux_updated) {
        aux_can_feedback_.Publish(state_.aux_snapshot);
    }

    bool ok = true;
    if (protocol_ == ethercat::AdapterProtocol::kDta1) {
        DecodeOnboardImu(p + profiles::kDta1OnboardImuOffset, now, ok);
        if (!ok) return false;
        const auto* sbus = p + profiles::kDta1SbusOffset;
        if (sbus[0]) {
            DecodeSbus(sbus, now, ok);
            if (!ok) return false;
        }
        DecodeVt03Rx(p + profiles::kDta1Vt03RxOffset, now, ok);
        if (!ok) return false;
        DecodeVt03TxStatus(p + profiles::kDta1Vt03TxStatusOffset);
    } else if (protocol_ == ethercat::AdapterProtocol::kDta2) {
        DecodeOnboardImu(p + profiles::kDta2OnboardImuOffset, now, ok);
        if (!ok) return false;
        const auto* sensor = p + profiles::kDta2Hi91Offset;
        if (sensor[0] == pdo::kHi91PageType) {
            DecodeHi91(sensor, now, ok);
            if (!ok) return false;
        } else if (sensor[0]) {
            return FailInput("DTA2 invalid HI91 page");
        }
    } else {
        DecodeOnboardImu(p + pdo::kOnboardImuOffset, now, ok);
        if (!ok) return false;
        const auto* sensor = p + pdo::kHi91Offset;
        if (sensor[0] == pdo::kHi91PageType) {
            DecodeHi91(sensor, now, ok);
            if (!ok) return false;
        } else if (sensor[0]) {
            DecodeSbus(sensor, now, ok);
            if (!ok) return false;
        }
    }
    return true;
}

bool EthercatSession::Encode(std::span<uint8_t> image, uint64_t now,
                             uint64_t session, uint32_t flags) {
    const size_t rx_bytes = profiles::RxBytesFor(protocol_);
    if (image.size() != rx_bytes || !uint32_t(session)) {
        return FailInput("Adapter invalid output/session");
    }
    std::fill(image.begin(), image.end(), 0);
    if (flags != w::kStop && flags != w::kDiscover && flags != w::kArm) {
        return FailInput("Adapter invalid control flags");
    }

    if (flags == w::kArm && active_ && transmitter_.communication_ready()) {
        if (protocol_ == ethercat::AdapterProtocol::kDta1) {
            const auto tx_routes = profiles::TxRoutesFor(protocol_);
            const bool has_producer = transmitter_.registered();
            EthercatTransmitter::Batch batch;
            if (has_producer && !transmitter_.ReadBatch(now, batch)) {
                return FailInput("DTA1 motor command expired");
            }
            if (has_producer && batch.valid &&
                (!state_.have_command ||
                 batch.sequence != state_.command_source_sequence)) {
                if (batch.count != tx_routes.size()) {
                    return FailInput("DTA1 requires two CAN0 commands");
                }
                std::array<bool, 2> seen{};
                ++state_.sequence;
                for (size_t i = 0; i < batch.count; ++i) {
                    const auto& frame = batch.frames[i];
                    const auto route = std::find_if(
                        tx_routes.begin(), tx_routes.end(),
                        [&](const auto& value) {
                            return value.bus == frame.bus &&
                                   value.command == frame.id;
                        });
                    if (route == tx_routes.end()) {
                        return FailInput("DTA1 unknown CAN route");
                    }
                    const auto index = size_t(route - tx_routes.begin());
                    if (seen[index]) {
                        return FailInput("DTA1 duplicate CAN command");
                    }
                    seen[index] = true;
                    dw::Record record{};
                    dw::EncodeSlot(index, state_.sequence, frame.bytes, record,
                                   tx_routes.size());
                    std::copy(record.begin(), record.end(),
                              state_.held.begin() + index * dw::kBytes);
                }
                state_.have_command = true;
                state_.command_source_sequence = batch.sequence;
                state_.last_idle_tx_ns = now;
            } else if (!has_producer) {
                std::array<uint64_t, 2> versions{};
                std::array<std::array<uint8_t, 8>, 2> payloads{};
                for (size_t i = 0; i < tx_routes.size(); ++i) {
                    payloads[i] = ResolveAuxPayload(i, tx_routes[i].safe_idle,
                                                    now, versions[i]);
                }
                const bool refresh_due =
                    !state_.have_command || now < state_.last_idle_tx_ns ||
                    now - state_.last_idle_tx_ns >= kIdleRefreshPeriodNs;
                if (refresh_due) {
                    ++state_.sequence;
                    for (size_t i = 0; i < tx_routes.size(); ++i) {
                        dw::Record record{};
                        dw::EncodeSlot(i, state_.sequence, payloads[i], record,
                                       tx_routes.size());
                        std::copy(record.begin(), record.end(),
                                  state_.held.begin() + i * dw::kBytes);
                        state_.applied_aux_version[i] = versions[i];
                    }
                    state_.have_command = true;
                    state_.last_idle_tx_ns = now;
                }
            }
            if (state_.have_command) {
                std::copy_n(state_.held.begin(), tx_routes.size() * dw::kBytes,
                            image.begin());
                EncodeAdapter1UartCtrl(image);
                return true;
            }
        } else if (protocol_ == ethercat::AdapterProtocol::kDta2) {
            const auto tx_routes = profiles::TxRoutesFor(protocol_);
            const auto chassis_routes = profiles::ChassisTxRoutesFor(protocol_);
            const bool has_producer = transmitter_.registered();
            EthercatTransmitter::Batch batch;
            if (has_producer && !transmitter_.ReadBatch(now, batch)) {
                return FailInput("DTA2 motor command expired");
            }
            if (has_producer && batch.valid &&
                (!state_.have_command ||
                 batch.sequence != state_.command_source_sequence)) {
                if (batch.count != chassis_routes.size()) {
                    return FailInput("DTA2 requires six chassis motor commands");
                }
                std::array<bool, 6> seen{};
                ++state_.sequence;
                for (size_t i = 0; i < batch.count; ++i) {
                    const auto& frame = batch.frames[i];
                    const auto route = std::find_if(
                        chassis_routes.begin(), chassis_routes.end(),
                        [&](const auto& value) {
                            return value.bus == frame.bus &&
                                   value.command == frame.id;
                        });
                    if (route == chassis_routes.end()) {
                        return FailInput("DTA2 unknown CAN route");
                    }
                    const auto index = size_t(route - chassis_routes.begin());
                    if (seen[index]) {
                        return FailInput("DTA2 duplicate motor command");
                    }
                    seen[index] = true;
                    dw::Record record{};
                    dw::EncodeSlot(index, state_.sequence, frame.bytes, record,
                                   tx_routes.size());
                    std::copy(record.begin(), record.end(),
                              state_.held.begin() + index * dw::kBytes);
                }
                for (size_t i = profiles::kDta2ChassisSlots;
                     i < tx_routes.size(); ++i) {
                    const size_t aux_idx = i - profiles::kDta2ChassisSlots;
                    uint64_t ver = 0;
                    const auto payload = ResolveAuxPayload(
                        aux_idx, tx_routes[i].safe_idle, now, ver);
                    state_.applied_aux_version[aux_idx] = ver;
                    dw::Record record{};
                    dw::EncodeSlot(i, state_.sequence, payload, record,
                                   tx_routes.size());
                    std::copy(record.begin(), record.end(),
                              state_.held.begin() + i * dw::kBytes);
                }
                state_.have_command = true;
                state_.command_source_sequence = batch.sequence;
                state_.last_idle_tx_ns = now;
                std::copy_n(state_.held.begin(), rx_bytes, image.begin());
                return true;
            }
            if (!has_producer) {
                std::array<uint64_t, 2> versions{};
                std::array<std::array<uint8_t, 8>, 2> aux_payloads{};
                for (size_t aux_idx = 0; aux_idx < kAuxCommandSlots;
                     ++aux_idx) {
                    const auto& route =
                        tx_routes[profiles::kDta2ChassisSlots + aux_idx];
                    aux_payloads[aux_idx] = ResolveAuxPayload(
                        aux_idx, route.safe_idle, now, versions[aux_idx]);
                }
                const bool refresh_due =
                    !state_.have_command || now < state_.last_idle_tx_ns ||
                    now - state_.last_idle_tx_ns >= kIdleRefreshPeriodNs;
                if (refresh_due) {
                    ++state_.sequence;
                    for (size_t i = 0; i < profiles::kDta2ChassisSlots; ++i) {
                        dw::Record record{};
                        dw::EncodeSlot(i, state_.sequence,
                                       tx_routes[i].safe_idle, record,
                                       tx_routes.size());
                        std::copy(record.begin(), record.end(),
                                  state_.held.begin() + i * dw::kBytes);
                    }
                    for (size_t aux_idx = 0; aux_idx < kAuxCommandSlots;
                         ++aux_idx) {
                        const size_t slot =
                            profiles::kDta2ChassisSlots + aux_idx;
                        dw::Record record{};
                        dw::EncodeSlot(slot, state_.sequence,
                                       aux_payloads[aux_idx], record,
                                       tx_routes.size());
                        std::copy(record.begin(), record.end(),
                                  state_.held.begin() + slot * dw::kBytes);
                        state_.applied_aux_version[aux_idx] = versions[aux_idx];
                    }
                    state_.have_command = true;
                    state_.last_idle_tx_ns = now;
                }
            }
            if (state_.have_command) {
                std::copy_n(state_.held.begin(), rx_bytes, image.begin());
                return true;
            }
        } else {
            // Legacy DTG1
            EthercatTransmitter::Batch batch;
            if (!transmitter_.ReadBatch(now, batch)) {
                return FailInput("DTG1 motor command expired");
            }
            if (batch.valid &&
                (!state_.have_command ||
                 batch.sequence != state_.command_source_sequence)) {
                if (batch.count != pdo::kRoutes.size()) {
                    return FailInput("DTG1 requires six motor commands");
                }
                std::array<bool, 6> seen{};
                ++state_.sequence;
                for (size_t i = 0; i < batch.count; ++i) {
                    const auto& frame = batch.frames[i];
                    const auto route =
                        std::find_if(pdo::kRoutes.begin(), pdo::kRoutes.end(),
                                     [&](const auto& value) {
                                         return value.bus == frame.bus &&
                                                value.command == frame.id;
                                     });
                    if (route == pdo::kRoutes.end()) {
                        return FailInput("DTG1 unknown CAN route");
                    }
                    const auto index = size_t(route - pdo::kRoutes.begin());
                    if (seen[index]) {
                        return FailInput("DTG1 duplicate motor command");
                    }
                    seen[index] = true;
                    dw::Record record{};
                    dw::EncodeMotor(dw::Device(index), state_.sequence,
                                    frame.bytes, record);
                    std::copy(record.begin(), record.end(),
                              state_.held.begin() + index * dw::kBytes);
                }
                state_.have_command = true;
                state_.command_source_sequence = batch.sequence;
                std::copy_n(state_.held.begin(), rx_bytes, image.begin());
                return true;
            }
            if (state_.have_command && !state_.ack_repeats) {
                std::copy_n(state_.held.begin(), rx_bytes, image.begin());
                return true;
            }
        }
    }

    dw::Payload payload{};
    w::Put32(payload.data(), uint32_t(session));
    payload[5] = (protocol_ == ethercat::AdapterProtocol::kDtg1 &&
                  state_.ack_repeats)
                     ? 2
                     : 0;
    payload[6] = 8 | 16 | 32 | 64;
    payload[7] = 8 | 16 | (2 << 5);
    const auto type = flags == w::kStop       ? dw::Type::Stop
                      : flags == w::kDiscover ? dw::Type::Discover
                                              : dw::Type::Arm;
    const auto record = dw::Encode(type, ++state_.sequence, payload);
    std::copy(record.begin(), record.end(), image.begin());
    if (protocol_ == ethercat::AdapterProtocol::kDtg1) {
        w::Put32(image.data() + 14, state_.sbus_ack);
        if (state_.ack_repeats) {
            --state_.ack_repeats;
        }
    } else if (protocol_ == ethercat::AdapterProtocol::kDta1 &&
               flags == w::kArm && active_) {
        // Keep bytes [10..19] zero for Adapter 1 control frames; carry UART
        // ACK/TX in [20..89] while Active.
        EncodeAdapter1UartCtrl(image);
    }
    return true;
}
}  // namespace dust_control::host
