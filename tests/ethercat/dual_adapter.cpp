/* SPDX-License-Identifier: Apache-2.0 */
#include <algorithm>
#include <array>
#include <bit>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <vector>

#include "concurrency/realtime_loop.hpp"
#include "hardware/ethercat/device_pdo.hpp"
#include "hardware/ethercat/session.hpp"
#include "hardware/ethercat/wire.hpp"

namespace ec = dust_control::ethercat;
namespace host = dust_control::host;
namespace devices = dust_control::devices;
namespace dw = dust_control::ethercat::device;
namespace ds = dust_control::ethercat::sensor;
namespace profiles = dust_control::ethercat::profiles;
namespace w = dust_control::ethercat::wire;

namespace {
void PutFloat(uint8_t* bytes, float value) {
    w::Put32(bytes, std::bit_cast<uint32_t>(value));
}

devices::MotorConfig Adapter2ChassisMotors() {
    devices::MotorConfig cfg{};
    cfg.present.fill(true);
    cfg.adapters.fill("adapter2");
    cfg.protocols = {
        devices::MotorProtocol::kDji, devices::MotorProtocol::kDji,
        devices::MotorProtocol::kDm,  devices::MotorProtocol::kDm,
        devices::MotorProtocol::kDm,  devices::MotorProtocol::kDm,
    };
    // left_wheel, right_wheel, left_joint_b, left_joint_d, right_joint_b, right_joint_d
    cfg.addresses[0] = {1, 0x200, 0x201, 0};
    cfg.addresses[1] = {3, 0x200, 0x201, 0};
    cfg.addresses[2] = {1, 0x000, 0x010, 0};
    cfg.addresses[3] = {1, 0x003, 0x013, 0};
    cfg.addresses[4] = {3, 0x001, 0x011, 0};
    cfg.addresses[5] = {3, 0x002, 0x012, 0};
    cfg.freshness_us.fill(3000);
    cfg.wheel_command_sign = {-1.0, 1.0};
    devices::ValidateMotorConfig(cfg);
    return cfg;
}

void TestAdapter1Session() {
    ec::PdoConfig config;
    config.cycle_time_us = 125;
    config.adapters["adapter1"] = {0, 0, 3415, 0x44544131U,
                                   ec::AdapterProtocol::kDta1};
    const auto layout = ec::BuildPdoLayout(config).adapters.at("adapter1");
    assert(layout.rx.bytes == 90 && layout.tx.bytes == 190 &&
           layout.layout_signature == 0x44544131U);
    assert(layout.startup_values[2] == 3 && layout.startup_values[3] == 0 &&
           layout.startup_values[4] == 0 && layout.startup_values[5] == 0 &&
           layout.startup_values[18] == 1);

    host::EthercatSession session(layout);
    session.transmitter().SealRegistration();

    constexpr uint32_t nonce = 101;
    const uint64_t t0 = dust_control::realtime::MonotonicTimeNs();
    std::array<uint8_t, 190> input{};
    std::array<uint8_t, 90> output{};

    // Handshake: Ready -> Arm -> Status(Active)
    dw::Payload token{};
    ds::Put32(token.data(), nonce);
    auto ready = dw::Encode(dw::Type::Ready, 1, token);
    std::copy(ready.begin(), ready.end(), input.begin());
    assert(session.Receive(input, t0, nonce));
    assert(session.discovered() && !session.active());
    assert(session.Encode(output, t0, nonce, w::kArm));
    assert(output[0] == uint8_t(dw::Type::Arm));

    token[4] = 2;
    auto status = dw::Encode(dw::Type::Status, 2, token);
    std::copy(status.begin(), status.end(), input.begin());
    assert(session.Receive(input, t0 + 125000, nonce));
    assert(session.active());
    session.Activate(t0 + 125000);

    // Without any producer registered, DTA1 emits safe-idle CAN0 heartbeat.
    assert(session.Encode(output, t0 + 250000, nonce, w::kArm));
    dw::View slot0{}, slot1{};
    assert(dw::DecodeSlot(dw::Direction::Rx, output.data(), 10, 2, slot0));
    assert(dw::DecodeSlot(dw::Direction::Rx, output.data() + 10, 10, 2, slot1));
    assert(slot0.type == dw::Type::MotorFirst);
    assert(unsigned(slot1.type) == unsigned(dw::Type::MotorFirst) + 1);
    assert(slot0.sequence == slot1.sequence);
    assert(slot0.payload == profiles::kZeroCurrent);
    assert(slot1.payload == profiles::kDmDisable);
    const uint8_t first_seq = slot0.sequence;

    // Within < 1 ms, sequence holds steady (no 8 kHz CAN spam).
    assert(session.Encode(output, t0 + 500000, nonce, w::kArm));
    assert(output[1] == first_seq);

    // After 1 ms, sequence increments to keep firmware command lease alive.
    assert(session.Encode(output, t0 + 1300000, nonce, w::kArm));
    assert(output[1] == uint8_t(first_seq + 1));

    // Aux CAN command override + automatic safe-idle expiry after 20 ms.
    const std::array<uint8_t, 8> pitch_cmd{1, 2, 3, 4, 5, 6, 7, 8};
    assert(!session.SetAuxCanCommand(2, 0x005, pitch_cmd, t0 + 2400000));
    assert(session.SetAuxCanCommand(0, 0x004, pitch_cmd, t0 + 2400000));
    assert(session.Encode(output, t0 + 2400000, nonce, w::kArm));
    assert(dw::DecodeSlot(dw::Direction::Rx, output.data() + 10, 10, 2, slot1));
    assert(slot1.payload == pitch_cmd);
    // Expired after 20 ms -> reverts to kDmDisable.
    assert(session.Encode(output, t0 + 23000000, nonce, w::kArm));
    assert(dw::DecodeSlot(dw::Direction::Rx, output.data() + 10, 10, 2, slot1));
    assert(slot1.payload == profiles::kDmDisable);

    // Receive CAN0 feedback (3 slots) + Onboard IMU + DBUS + VT03 2-chunk RX.
    input.fill(0);
    dw::Record fb{};
    assert(dw::EncodeSlot(0, 7, {0x11, 0x22, 0, 0, 0, 0, 0, 0}, fb, 3));
    std::copy(fb.begin(), fb.end(), input.begin());
    assert(dw::EncodeSlot(1, 8, {0x33, 0x44, 0, 0, 0, 0, 0, 0}, fb, 3));
    std::copy(fb.begin(), fb.end(), input.begin() + 10);
    assert(dw::EncodeSlot(2, 9, {0x55, 0x66, 0, 0, 0, 0, 0, 0}, fb, 3));
    std::copy(fb.begin(), fb.end(), input.begin() + 20);

    // Onboard IMU @30
    std::array<uint8_t, 16> imu_payload{};
    PutFloat(imu_payload.data() + 12, 31.25F);
    ds::Page imu_page{};
    assert(ds::Encode(ds::Kind::ImuCompact, 3, 500, false, imu_payload.data(),
                      imu_payload.size(), imu_page));
    std::copy_n(imu_page.begin(), 28,
                input.begin() + profiles::kDta1OnboardImuOffset);

    // DBUS @60
    std::array<uint8_t, 25> sbus{};
    sbus[0] = 0x0f;
    ds::Page sbus_page{};
    assert(ds::Encode(ds::Kind::Sbus, 12, 600, false, sbus.data(), sbus.size(),
                      sbus_page));
    std::copy(sbus_page.begin(), sbus_page.end(),
              input.begin() + profiles::kDta1SbusOffset);

    // VT03 70-byte packet: chunk 0 (offset 0, 48 B)
    std::array<uint8_t, 70> vt03_raw{};
    for (size_t i = 0; i < vt03_raw.size(); ++i) {
        vt03_raw[i] = uint8_t(0xa0U + i);
    }
    ds::Page vt03_p0{};
    assert(ds::Encode(ds::Kind::Vt03, 5, 700, false, vt03_raw.data(),
                      vt03_raw.size(), vt03_p0, 0));
    std::copy(vt03_p0.begin(), vt03_p0.end(),
              input.begin() + profiles::kDta1Vt03RxOffset);

    assert(session.Receive(input, t0 + 23000000, nonce));
    const auto aux = session.aux_can_feedback();
    assert(aux.count == 3);
    assert(aux.frames[0].valid && aux.frames[0].bus == 0 &&
           aux.frames[0].id == 0x201 && aux.frames[0].bytes[0] == 0x11);
    assert(aux.frames[1].valid && aux.frames[1].id == 0x202 &&
           aux.frames[1].bytes[0] == 0x33);
    assert(aux.frames[2].valid && aux.frames[2].id == 0x014 &&
           aux.frames[2].bytes[0] == 0x55);
    assert(session.onboard_imu().Read().temperature_c == 31.25F);
    assert(session.wfly_sbus_decoder().Read().remote.sequence == 1);

    // Incomplete VT03 packet must not be popped yet.
    host::Vt03Packet pkt{};
    assert(!session.TakeVt03Rx(pkt));

    // Queue a VT03 TX payload and verify parallel RX ACK + VT03 TX page.
    const std::array<uint8_t, 6> tx_msg{0xde, 0xad, 0xbe, 0xef, 0x01, 0x02};
    assert(session.QueueVt03Tx(tx_msg));
    assert(session.Encode(output, t0 + 23125000, nonce, w::kArm));
    // Parallel RX ACK @20: DBUS seq=12, VT03 seq=5 offset=0.
    assert(output[profiles::kDta1RxAckOffset] ==
           (ds::kRxAckFlagDbus | ds::kRxAckFlagVt03));
    assert(output[profiles::kDta1RxAckOffset + 1] == 0);
    assert(w::U32(output.data() + profiles::kDta1RxAckOffset + 2) == 12U);
    assert(w::U32(output.data() + profiles::kDta1RxAckOffset + 6) == 5U);
    // VT03 TX @30: seq=1, len=6
    uint32_t tx_seq = 0;
    const uint8_t* tx_ptr = nullptr;
    size_t tx_len = 0;
    assert(ds::DecodeVt03Tx(output.data() + profiles::kDta1Vt03TxOffset,
                            ds::kBytes, tx_seq, tx_ptr, tx_len));
    assert(tx_seq == 1 && tx_len == tx_msg.size() &&
           std::equal(tx_msg.begin(), tx_msg.end(), tx_ptr));

    // Deliver VT03 RX chunk 1 (offset 48, 22 B, last) + VT03 TX status ACK seq=1.
    input.fill(0);
    ds::Page vt03_p1{};
    assert(ds::Encode(ds::Kind::Vt03, 5, 700, false, vt03_raw.data(),
                      vt03_raw.size(), vt03_p1, 48));
    std::copy(vt03_p1.begin(), vt03_p1.end(),
              input.begin() + profiles::kDta1Vt03RxOffset);
    auto* tx_st = input.data() + profiles::kDta1Vt03TxStatusOffset;
    tx_st[0] = ds::kVt03TxStatusKind;
    tx_st[1] = ds::kVt03TxFlagBusy;
    w::Put32(tx_st + 2, 1U);
    w::Put32(tx_st + 6, 1U);
    assert(session.Receive(input, t0 + 23250000, nonce));
    assert(session.TakeVt03Rx(pkt));
    assert(pkt.sequence == 5 && pkt.length == vt03_raw.size() &&
           std::equal(vt03_raw.begin(), vt03_raw.end(), pkt.data.begin()));
    const auto tx_state = session.vt03_tx_state();
    assert(tx_state.queued == 0 && tx_state.acked_sequence == 1 &&
           tx_state.completed == 1 && tx_state.slave_busy);

    // Next Encode clears VT03 TX page and updates VT03 RX ACK offset to 48.
    assert(session.Encode(output, t0 + 23375000, nonce, w::kArm));
    assert(output[profiles::kDta1RxAckOffset + 1] == 48);
    assert(output[profiles::kDta1Vt03TxOffset] == 0);

    // Stop frame keeps bytes [10..89] zero.
    assert(session.Encode(output, t0 + 23500000, nonce, w::kStop));
    assert(output[0] == uint8_t(dw::Type::Stop));
    assert(std::all_of(output.begin() + 10, output.end(),
                       [](uint8_t b) { return b == 0; }));
}

void TestAdapter2Session() {
    ec::PdoConfig config;
    config.cycle_time_us = 125;
    config.adapters["adapter2"] = {0, 1, 3415, 0x44544132U,
                                   ec::AdapterProtocol::kDta2};
    const auto layout = ec::BuildPdoLayout(config).adapters.at("adapter2");
    assert(layout.rx.bytes == 80 && layout.tx.bytes == 170 &&
           layout.layout_signature == 0x44544132U);
    assert(layout.startup_values[2] == 0 && layout.startup_values[3] == 3 &&
           layout.startup_values[4] == 2 && layout.startup_values[5] == 3 &&
           layout.startup_values[18] == 1);

    const auto motors = Adapter2ChassisMotors();
    host::EthercatSession session(layout, motors);

    const auto chassis_routes =
        profiles::ChassisTxRoutesFor(ec::AdapterProtocol::kDta2);
    assert(chassis_routes.size() == 6);
    std::array<host::CanCommandGroup, 6> groups{};
    std::array<devices::CanFrame, 6> frames{};
    for (size_t i = 0; i < 6; ++i) {
        groups[i] = {chassis_routes[i].bus, chassis_routes[i].command};
        frames[i] = {groups[i].bus, groups[i].id, {uint8_t(0x20 + i)}};
    }
    assert(session.transmitter().ConfigureCan(groups, 20000000));
    session.transmitter().SealRegistration();

    constexpr uint32_t nonce = 202;
    const uint64_t now = dust_control::realtime::MonotonicTimeNs();
    std::array<uint8_t, 170> input{};
    std::array<uint8_t, 80> output{};

    dw::Payload token{};
    ds::Put32(token.data(), nonce);
    token[4] = 2;
    const auto status = dw::Encode(dw::Type::Status, 1, token);
    std::copy(status.begin(), status.end(), input.begin());
    assert(session.Receive(input, now, nonce));
    assert(session.active());
    session.Activate(now);

    // Submit 6 leg frames -> DTA2 encodes 8 slots (6 chassis + 2 safe-idle aux).
    assert(session.transmitter().SubmitCan(frames, 1, now));
    assert(session.Encode(output, now, nonce, w::kArm));
    for (size_t i = 0; i < 8; ++i) {
        dw::View rec{};
        assert(dw::DecodeSlot(dw::Direction::Rx, output.data() + i * 10, 10, 8,
                              rec));
        assert(unsigned(rec.type) == unsigned(dw::Type::MotorFirst) + i);
        assert(rec.sequence == output[1]);
        if (i < 6) {
            assert(rec.payload == frames[i].bytes);
        } else if (i == 6) {
            assert(rec.payload == profiles::kDmDisable);
        } else {
            assert(rec.payload == profiles::kZeroCurrent);
        }
    }

    // Override yaw (CAN2 0x005) and feeder (CAN2 0x200) aux commands.
    const std::array<uint8_t, 8> yaw_cmd{0xaa, 1, 2, 3, 4, 5, 6, 7};
    const std::array<uint8_t, 8> feed_cmd{0xbb, 0, 0, 0, 0, 0, 0, 0};
    const uint64_t now2 = dust_control::realtime::MonotonicTimeNs();
    assert(session.SetAuxCanCommand(2, 0x005, yaw_cmd, now2));
    assert(session.SetAuxCanCommand(2, 0x200, feed_cmd, now2));
    assert(session.transmitter().SubmitCan(frames, 2, now2));
    assert(session.Encode(output, now2, nonce, w::kArm));
    dw::View rec6{}, rec7{};
    assert(dw::DecodeSlot(dw::Direction::Rx, output.data() + 60, 10, 8, rec6));
    assert(dw::DecodeSlot(dw::Direction::Rx, output.data() + 70, 10, 8, rec7));
    assert(rec6.payload == yaw_cmd && rec7.payload == feed_cmd);

    // Receive CAN2 aux feedback (slots 6..7) + Onboard IMU @80 + HI91 @110.
    input.fill(0);
    dw::Record fb{};
    assert(dw::EncodeSlot(6, 11, {0x91, 0x92, 0, 0, 0, 0, 0, 0}, fb, 8));
    std::copy(fb.begin(), fb.end(), input.begin() + 60);
    assert(dw::EncodeSlot(7, 12, {0x93, 0x94, 0, 0, 0, 0, 0, 0}, fb, 8));
    std::copy(fb.begin(), fb.end(), input.begin() + 70);

    std::array<uint8_t, 16> imu_payload{};
    PutFloat(imu_payload.data() + 12, 28.5F);
    ds::Page imu_page{};
    assert(ds::Encode(ds::Kind::ImuCompact, 4, 900, false, imu_payload.data(),
                      imu_payload.size(), imu_page));
    std::copy_n(imu_page.begin(), 28,
                input.begin() + profiles::kDta2OnboardImuOffset);

    auto* hi91 = input.data() + profiles::kDta2Hi91Offset;
    hi91[0] = ec::pdo::kHi91PageType;
    w::Put32(hi91 + 1, 7U);
    auto* fields = hi91 + ec::pdo::kHi91FieldsOffset;
    PutFloat(fields + 8, 1.0F);
    PutFloat(fields + 24, -2.5F);
    PutFloat(fields + 28, 3.5F);
    PutFloat(fields + 32, 4.5F);

    assert(session.Receive(input, now + 2000000, nonce));
    const auto aux = session.aux_can_feedback();
    assert(aux.count == 2);
    assert(aux.frames[0].valid && aux.frames[0].bus == 2 &&
           aux.frames[0].id == 0x015 && aux.frames[0].bytes[0] == 0x91);
    assert(aux.frames[1].valid && aux.frames[1].bus == 2 &&
           aux.frames[1].id == 0x201 && aux.frames[1].bytes[0] == 0x93);
    assert(session.onboard_imu().Read().temperature_c == 28.5F);
    const auto hi = session.hi91_imu().Read();
    assert(hi.valid && hi.roll_deg == -2.5F && hi.pitch_deg == 3.5F &&
           hi.yaw_deg == 4.5F);

    // PrepareReconnect resets aux snapshots and session state cleanly.
    session.PrepareReconnect(now + 3000000);
    assert(!session.active() && !session.discovered() &&
           session.aux_can_feedback().count == 0 &&
           session.hi91_imu().Read().sequence == 0);
}
}  // namespace

int main() {
    TestAdapter1Session();
    TestAdapter2Session();
}
