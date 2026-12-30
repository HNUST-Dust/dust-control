/* SPDX-License-Identifier: Apache-2.0 */
#include <algorithm>
#include <array>
#include <atomic>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <thread>
#include <vector>

#include "concurrency/realtime_loop.hpp"
#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <cstring>
#include <limits>

#include "gimbal/gimbal_runtime.hpp"
#include "gimbal/vision_shm_port.hpp"
#include "hardware/imu/hi91_serial_reader.hpp"
#include "hardware/ethercat/device_pdo.hpp"
#include "hardware/ethercat/session.hpp"
#include "hardware/ethercat/wire.hpp"
#include "hardware/motors/dji_protocol.h"
#include "hardware/motors/dm_protocol.h"
#include "ui/ui_runtime.hpp"

namespace ec = dust_control::ethercat;
namespace host = dust_control::host;
namespace devices = dust_control::devices;
namespace gimbal = dust_control::gimbal;
namespace ui = dust_control::ui;
namespace dw = dust_control::ethercat::device;
namespace ds = dust_control::ethercat::sensor;
namespace profiles = dust_control::ethercat::profiles;
namespace w = dust_control::ethercat::wire;
namespace proto = dust_control::protocols;

namespace {

bool CopyAux(const host::EthercatSession& session, uint8_t bus, uint16_t id,
             gimbal::RawCanFrame& out) {
    const auto snap = session.aux_can_feedback();
    for (size_t i = 0; i < snap.count && i < snap.frames.size(); ++i) {
        const auto& f = snap.frames[i];
        if (f.valid && f.bus == bus && f.id == id) {
            out = {f.bus, f.id, f.bytes, f.sample_us, f.sequence, true};
            return true;
        }
    }
    return false;
}

class SessionGimbalPort final : public gimbal::GimbalCanPort {
   public:
    SessionGimbalPort(host::EthercatSession& dta1, host::EthercatSession& dta2)
        : dta1_(dta1), dta2_(dta2) {}
    bool ReadPitchFeedback(gimbal::RawCanFrame& out) const override {
        return CopyAux(dta1_, 0, 0x014, out);
    }
    bool ReadYawFeedback(gimbal::RawCanFrame& out) const override {
        return CopyAux(dta2_, 2, 0x015, out);
    }
    bool ReadFrictionLeftFeedback(gimbal::RawCanFrame& out) const override {
        return CopyAux(dta1_, 0, 0x201, out);
    }
    bool ReadFrictionRightFeedback(gimbal::RawCanFrame& out) const override {
        return CopyAux(dta1_, 0, 0x202, out);
    }
    bool ReadFeederFeedback(gimbal::RawCanFrame& out) const override {
        return CopyAux(dta2_, 2, 0x201, out);
    }
    bool SendPitchCommand(const std::array<uint8_t, 8>& bytes,
                          uint64_t now_ns) override {
        return dta1_.SetAuxCanCommand(0, 0x004, bytes, now_ns);
    }
    bool SendYawCommand(const std::array<uint8_t, 8>& bytes,
                        uint64_t now_ns) override {
        return dta2_.SetAuxCanCommand(2, 0x005, bytes, now_ns);
    }
    bool SendFrictionCommand(const std::array<uint8_t, 8>& bytes,
                             uint64_t now_ns) override {
        return dta1_.SetAuxCanCommand(0, 0x200, bytes, now_ns);
    }
    bool SendFeederCommand(const std::array<uint8_t, 8>& bytes,
                           uint64_t now_ns) override {
        return dta2_.SetAuxCanCommand(2, 0x200, bytes, now_ns);
    }
    void ClearCommands() override {
        dta1_.ClearAuxCanCommands();
        dta2_.ClearAuxCanCommands();
    }

   private:
    host::EthercatSession& dta1_;
    host::EthercatSession& dta2_;
};

class SessionVt03Port final : public ui::Vt03Port {
   public:
    explicit SessionVt03Port(host::EthercatSession& dta1) : dta1_(dta1) {}
    bool TakeRx(ui::Vt03Frame& out) override {
        host::Vt03Packet pkt{};
        if (!dta1_.TakeVt03Rx(pkt)) return false;
        out.sequence = pkt.sequence;
        out.capture_us = pkt.capture_us;
        out.receive_us = pkt.receive_us;
        out.length = pkt.length;
        out.discontinuity = pkt.discontinuity;
        out.data = pkt.data;
        return true;
    }
    bool QueueTx(std::span<const uint8_t> bytes) override {
        return dta1_.QueueVt03Tx(bytes);
    }
    ui::Vt03LinkState ReadTxStatus() const override {
        const auto st = dta1_.vt03_tx_state();
        ui::Vt03LinkState out{};
        out.tx_pending = st.queued;
        out.tx_acked_sequence = st.acked_sequence;
        out.tx_completed = st.completed;
        out.tx_dropped = st.dropped;
        out.slave_queue_full = st.slave_queue_full;
        out.slave_busy = st.slave_busy;
        out.connected = true;
        return out;
    }

   private:
    host::EthercatSession& dta1_;
};

std::array<uint8_t, 8> MakeDjiFeedback(uint16_t enc, int16_t rpm, int16_t cur,
                                       uint8_t temp) {
    return {uint8_t(enc >> 8),
            uint8_t(enc & 0xff),
            uint8_t(uint16_t(rpm) >> 8),
            uint8_t(uint16_t(rpm) & 0xff),
            uint8_t(uint16_t(cur) >> 8),
            uint8_t(uint16_t(cur) & 0xff),
            temp,
            0};
}

std::array<uint8_t, 8> MakeDmFeedback(uint8_t status, uint16_t angle,
                                      uint16_t omega, uint16_t torque,
                                      uint8_t mos_temp, uint8_t rotor_temp) {
    return {uint8_t((status & 0x0f) << 4),
            uint8_t(angle >> 8),
            uint8_t(angle & 0xff),
            uint8_t(omega >> 4),
            uint8_t(((omega & 0x0f) << 4) | ((torque >> 8) & 0x0f)),
            uint8_t(torque & 0xff),
            mos_temp,
            rotor_temp};
}

std::array<uint8_t, 25> PackSbusFrame(uint16_t ch0, uint16_t ch1, uint16_t ch2,
                                      uint16_t ch3, uint16_t ch4, uint16_t ch5,
                                      bool failsafe = false) {
    std::array<uint16_t, 16> ch{};
    ch.fill(1024);
    ch[0] = ch0;
    ch[1] = ch1;
    ch[2] = ch2;
    ch[3] = ch3;
    ch[4] = ch4;
    ch[5] = ch5;
    std::array<uint8_t, 25> bytes{};
    bytes[0] = 0x0f;
    for (size_t i = 0; i < ch.size(); ++i) {
        for (size_t bit = 0; bit < 11; ++bit) {
            if (ch[i] & (1U << bit)) {
                const size_t offset = i * 11 + bit;
                bytes[1 + offset / 8] |= uint8_t(1U << (offset % 8));
            }
        }
    }
    bytes[23] = failsafe ? 0x08U : 0x00U;
    bytes[24] = 0x00;
    return bytes;
}

void ActivateSession(host::EthercatSession& session, size_t tx_bytes,
                     uint64_t now_ns, uint32_t nonce) {
    std::vector<uint8_t> input(tx_bytes, 0);
    dw::Payload token{};
    ds::Put32(token.data(), nonce);
    token[4] = 2;
    const auto status = dw::Encode(dw::Type::Status, 1, token);
    std::copy(status.begin(), status.end(), input.begin());
    assert(session.Receive(input, now_ns, nonce));
    assert(session.active());
    session.Activate(now_ns);
}

void TestGimbalInterfaces() {
    ec::PdoConfig config;
    config.cycle_time_us = 125;
    config.adapters["adapter1"] = {0, 0, 3415, 0x44544131U,
                                   ec::AdapterProtocol::kDta1};
    config.adapters["adapter2"] = {0, 1, 3415, 0x44544132U,
                                   ec::AdapterProtocol::kDta2};
    const auto layout = ec::BuildPdoLayout(config);

    host::EthercatSession dta1(layout.adapters.at("adapter1"));
    host::EthercatSession dta2(layout.adapters.at("adapter2"));
    dta1.transmitter().SealRegistration();
    dta2.transmitter().SealRegistration();

    const uint64_t t0 = dust_control::realtime::MonotonicTimeNs();
    constexpr uint32_t nonce = 303;
    ActivateSession(dta1, 190, t0, nonce);
    ActivateSession(dta2, 170, t0, nonce);

    // Feed live CAN feedback into DTA1 (friction L/R + pitch) and DTA2 (yaw + feeder).
    std::array<uint8_t, 190> in1{};
    dw::Record rec{};
    assert(dw::EncodeSlot(0, 1, MakeDjiFeedback(2048, 3000, 1200, 42), rec, 3));
    std::copy(rec.begin(), rec.end(), in1.begin());
    assert(dw::EncodeSlot(1, 2, MakeDjiFeedback(4096, -3000, -1100, 43), rec, 3));
    std::copy(rec.begin(), rec.end(), in1.begin() + 10);
    assert(dw::EncodeSlot(2, 3, MakeDmFeedback(1, 32768, 2048, 2048, 35, 38),
                          rec, 3));
    std::copy(rec.begin(), rec.end(), in1.begin() + 20);
    assert(dta1.Receive(in1, t0 + 1000000, nonce));

    std::array<uint8_t, 170> in2{};
    assert(dw::EncodeSlot(6, 4, MakeDmFeedback(0, 49152, 2048, 2048, 33, 36),
                          rec, 8));
    std::copy(rec.begin(), rec.end(), in2.begin() + 60);
    assert(dw::EncodeSlot(7, 5, MakeDjiFeedback(1024, 500, 300, 31), rec, 8));
    std::copy(rec.begin(), rec.end(), in2.begin() + 70);
    assert(dta2.Receive(in2, t0 + 1000000, nonce));

    // 1. Default output-disabled mode: decodes all 5 motors, blocks commands.
    auto port = std::make_shared<SessionGimbalPort>(dta1, dta2);
    std::atomic<bool> startup_ready{false};
    gimbal::GimbalRuntimeOptions opts{};
    opts.enable_output = false;
    opts.startup_ready = &startup_ready;
    gimbal::GimbalDevices devs{port, &dta1.onboard_imu(),
                               &dta1.wfly_sbus_decoder(), nullptr, {}, nullptr, {}};
    gimbal::GimbalRuntime readonly_rt(opts, devs);

    gimbal::GimbalCommand cmd{};
    cmd.pitch.mode = devices::MotorMode::kEnable;
    cmd.yaw.mode = devices::MotorMode::kEnable;
    cmd.friction_left_current = 2000;
    cmd.friction_right_current = -2000;
    cmd.feeder_current = 1500;
    readonly_rt.SetCommand(cmd, t0 + 2000000);
    readonly_rt.StepOnce(t0 + 2000000);

    const auto st = readonly_rt.state();
    assert(!st.output_enabled && !st.output_active);
    assert(st.friction_left.fresh && st.friction_left.raw_encoder == 2048 &&
           st.friction_left.feedback.speed_rpm == 3000.0 &&
           st.friction_left.temperature_c == 42);
    assert(st.friction_right.fresh && st.friction_right.raw_encoder == 4096 &&
           st.friction_right.feedback.speed_rpm == -3000.0);
    assert(st.pitch.fresh && st.pitch.feedback.enabled &&
           st.pitch.control_status == 1 && st.pitch.temperature_c == 35);
    assert(st.yaw.fresh && !st.yaw.feedback.enabled &&
           st.yaw.control_status == 0 && st.yaw.feedback.position_rad > 5.0);
    assert(st.feeder.fresh && st.feeder.raw_encoder == 1024 &&
           st.feeder.feedback.speed_rpm == 500.0);

    // Verify EthercatSession still emits safe-idle frames when output is disabled.
    std::array<uint8_t, 90> out1{};
    std::array<uint8_t, 80> out2{};
    assert(dta1.Encode(out1, t0 + 2000000, nonce, w::kArm));
    assert(dta2.Encode(out2, t0 + 2000000, nonce, w::kArm));
    dw::View v{};
    assert(dw::DecodeSlot(dw::Direction::Rx, out1.data(), 10, 2, v) &&
           v.payload == profiles::kZeroCurrent);
    assert(dw::DecodeSlot(dw::Direction::Rx, out1.data() + 10, 10, 2, v) &&
           v.payload == profiles::kDmDisable);
    assert(dw::DecodeSlot(dw::Direction::Rx, out2.data() + 60, 10, 8, v) &&
           v.payload == profiles::kDmDisable);
    assert(dw::DecodeSlot(dw::Direction::Rx, out2.data() + 70, 10, 8, v) &&
           v.payload == profiles::kZeroCurrent);

    // 2. Output enabled, startup_ready gated, then active command encoding + clamping.
    opts.enable_output = true;
    gimbal::GimbalRuntime active_rt(opts, devs);
    cmd.pitch = {devices::MotorMode::kTorque, 0.0F, 0.0F, 0.0F, 0.0F, 1.5F};
    cmd.yaw = {devices::MotorMode::kEnable, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F};
    cmd.friction_left_current = 20000;   // Clamped to 16384
    cmd.friction_right_current = -20000; // Clamped to -16384
    cmd.feeder_current = 12000;          // Clamped to 10000
    active_rt.SetCommand(cmd, t0 + 3000000);
    // Blocked while startup_ready == false.
    active_rt.StepOnce(t0 + 3000000);
    assert(!active_rt.state().output_active);

    // Allowed once startup_ready == true.
    startup_ready.store(true);
    active_rt.StepOnce(t0 + 4000000);
    assert(active_rt.state().output_active);
    assert(dta1.Encode(out1, t0 + 4000000, nonce, w::kArm));
    assert(dta2.Encode(out2, t0 + 4000000, nonce, w::kArm));

    // Check C620 friction wheels (slot 0 = +16384, slot 1 = -16384).
    const int16_t exp_fric[4] = {16384, -16384, 0, 0};
    std::array<uint8_t, 8> exp_fric_bytes{};
    assert(proto::EncodeDjiCurrentFrame0x200(exp_fric, exp_fric_bytes.data()) == 0);
    assert(dw::DecodeSlot(dw::Direction::Rx, out1.data(), 10, 2, v) &&
           v.payload == exp_fric_bytes);

    // Check DM4310 pitch MIT torque frame (non-disable).
    assert(dw::DecodeSlot(dw::Direction::Rx, out1.data() + 10, 10, 2, v) &&
           v.payload != profiles::kDmDisable);

    // Check DM4310 yaw kEnable frame (FF..FC).
    std::array<uint8_t, 8> exp_enable{};
    assert(proto::GetDmControlCommandFrame(proto::DmControlCommand::kEnter,
                                           exp_enable.data()) == 0);
    assert(dw::DecodeSlot(dw::Direction::Rx, out2.data() + 60, 10, 8, v) &&
           v.payload == exp_enable);

    // Check C610 feeder (slot 0 = +10000).
    const int16_t exp_feed[4] = {10000, 0, 0, 0};
    std::array<uint8_t, 8> exp_feed_bytes{};
    assert(proto::EncodeDjiCurrentFrame0x200(exp_feed, exp_feed_bytes.data()) == 0);
    assert(dw::DecodeSlot(dw::Direction::Rx, out2.data() + 70, 10, 8, v) &&
           v.payload == exp_feed_bytes);

    // After 20 ms without new SetCommand, automatically reverts to safe-idle.
    active_rt.StepOnce(t0 + 25000000);
    assert(!active_rt.state().output_active);
    assert(dta1.Encode(out1, t0 + 25000000, nonce, w::kArm));
    assert(dw::DecodeSlot(dw::Direction::Rx, out1.data(), 10, 2, v) &&
           v.payload == profiles::kZeroCurrent);
    assert(dw::DecodeSlot(dw::Direction::Rx, out1.data() + 10, 10, 2, v) &&
           v.payload == profiles::kDmDisable);

    // Threaded lifecycle starts & stops cleanly.
    active_rt.Start();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    assert(!active_rt.finished());
    active_rt.Stop();
    assert(active_rt.finished() && active_rt.error().empty());
}

void TestRemoteFrictionFeederControl() {
    ec::PdoConfig config;
    config.cycle_time_us = 125;
    config.adapters["adapter1"] = {0, 0, 3415, 0x44544131U,
                                   ec::AdapterProtocol::kDta1};
    config.adapters["adapter2"] = {0, 1, 3415, 0x44544132U,
                                   ec::AdapterProtocol::kDta2};
    const auto layout = ec::BuildPdoLayout(config);

    host::EthercatSession dta1(layout.adapters.at("adapter1"));
    host::EthercatSession dta2(layout.adapters.at("adapter2"));
    dta1.transmitter().SealRegistration();
    dta2.transmitter().SealRegistration();

    const uint64_t t0 = dust_control::realtime::MonotonicTimeNs();
    constexpr uint32_t nonce = 505;
    ActivateSession(dta1, 190, t0, nonce);
    ActivateSession(dta2, 170, t0, nonce);

    uint32_t sbus_seq = 0;
    uint8_t can_seq = 0;
    auto push_state = [&](uint64_t ts_ns, uint16_t ch0, uint16_t ch1,
                          uint16_t ch2, uint16_t ch3, uint16_t ch4,
                          uint16_t ch5, int16_t fl_rpm, int16_t fr_rpm,
                          int16_t feed_rpm, bool failsafe = false) {
        std::array<uint8_t, 190> in1{};
        dw::Record rec{};
        ++can_seq;
        assert(dw::EncodeSlot(0, can_seq, MakeDjiFeedback(100, fl_rpm, 0, 25),
                              rec, 3));
        std::copy(rec.begin(), rec.end(), in1.begin());
        assert(dw::EncodeSlot(1, can_seq, MakeDjiFeedback(200, fr_rpm, 0, 25),
                              rec, 3));
        std::copy(rec.begin(), rec.end(), in1.begin() + 10);
        const auto sbus =
            PackSbusFrame(ch0, ch1, ch2, ch3, ch4, ch5, failsafe);
        ds::Page sbus_page{};
        assert(ds::Encode(ds::Kind::Sbus, ++sbus_seq, uint32_t(ts_ns / 1000),
                          false, sbus.data(), sbus.size(), sbus_page));
        std::copy(sbus_page.begin(), sbus_page.end(),
                  in1.begin() + profiles::kDta1SbusOffset);
        assert(dta1.Receive(in1, ts_ns, nonce));

        std::array<uint8_t, 170> in2{};
        assert(dw::EncodeSlot(7, can_seq, MakeDjiFeedback(300, feed_rpm, 0, 25),
                              rec, 8));
        std::copy(rec.begin(), rec.end(), in2.begin() + 70);
        assert(dta2.Receive(in2, ts_ns, nonce));
    };

    auto port = std::make_shared<SessionGimbalPort>(dta1, dta2);
    std::atomic<bool> startup_ready{true};
    gimbal::GimbalRuntimeOptions opts{};
    opts.enable_output = true;
    opts.startup_ready = &startup_ready;
    gimbal::GimbalDevices devs{port, &dta1.onboard_imu(),
                               &dta1.wfly_sbus_decoder(), nullptr, {}, nullptr, {}};
    gimbal::GimbalRuntime rt(opts, devs);

    // 1. (ch5=1, ch4=2) -> code (ch5=0, ch4=1): chassis disabled, gimbal+shooter enabled.
    // Right-X (ch0) < 0.5 keeps friction off; Left-X (ch3)=yaw, Left-Y (ch2)=pitch.
    push_state(t0 + 1'000'000, 1200, 1024, 1450, 1450, 1024, 352, 0, 0, 0);
    rt.StepOnce(t0 + 1'000'000);
    auto st = rt.state();
    assert(st.remote_fresh && !st.remote.remote.robot_enable &&
           st.remote.remote.gimbal_enable);
    assert(st.remote.remote.yaw_angle > 0.5F &&
           st.remote.remote.pitch_angle > 0.5F &&
           st.remote.remote.chassis_x == 0.0F);
    assert(!st.remote.remote.friction_wheel && st.remote.remote.plucker == 0.0F);
    assert(!st.output_active && st.friction_left_command == 0 &&
           st.friction_right_command == 0 && st.feeder_command == 0);

    // 2. |msg[0]| >= 0.5 (+side: 1424) turns on friction wheels while chassis stays disabled.
    push_state(t0 + 2'000'000, 1424, 1024, 1024, 1024, 1024, 352, 0, 0, 0);
    rt.StepOnce(t0 + 2'000'000);
    st = rt.state();
    assert(!st.remote.remote.robot_enable && st.remote.remote.gimbal_enable);
    assert(st.remote.remote.friction_wheel && st.output_active);
    assert(st.friction_left_command > 0 && st.friction_right_command < 0);
    assert(st.friction_left_command == -st.friction_right_command);
    assert(st.feeder_command == 0);

    // Verify DM pitch/yaw remain in kDmDisable while friction wheels run (no gimbal IMU).
    std::array<uint8_t, 90> out1{};
    std::array<uint8_t, 80> out2{};
    assert(dta1.Encode(out1, t0 + 2'000'000, nonce, w::kArm));
    assert(dta2.Encode(out2, t0 + 2'000'000, nonce, w::kArm));
    dw::View v{};
    assert(dw::DecodeSlot(dw::Direction::Rx, out1.data() + 10, 10, 2, v) &&
           v.payload == profiles::kDmDisable);
    assert(dw::DecodeSlot(dw::Direction::Rx, out2.data() + 60, 10, 8, v) &&
           v.payload == profiles::kDmDisable);

    // 3. |msg[0]| >= 0.5 (-side: 624) also enables friction in same direction + cross-coupled sync.
    const auto fric_tgt = static_cast<int16_t>(
        std::lround(gimbal::FrictionFeederConfig{}.friction_target_rpm));
    push_state(t0 + 3'000'000, 624, 1024, 1024, 1024, 1024, 352,
               static_cast<int16_t>(fric_tgt - 200),
               static_cast<int16_t>(-fric_tgt), 0);
    rt.StepOnce(t0 + 3'000'000);
    st = rt.state();
    assert(st.remote.remote.friction_wheel && st.friction_left_command > 4000 &&
           st.friction_right_command > 0);

    // 4. Release msg[0], push msg[1] > +0.5 -> feeder runs forward independently.
    push_state(t0 + 4'000'000, 1024, 1450, 1024, 1024, 1024, 352, 0, 0, 0);
    rt.StepOnce(t0 + 4'000'000);
    st = rt.state();
    assert(!st.remote.remote.friction_wheel && st.remote.remote.plucker == 1.0F);
    assert(st.output_active && st.friction_left_command == 0 &&
           st.friction_right_command == 0 && st.feeder_command > 0);

    // 5. Push msg[1] < -0.5 -> feeder runs in reverse.
    push_state(t0 + 5'000'000, 1024, 600, 1024, 1024, 1024, 352, 0, 0, 0);
    rt.StepOnce(t0 + 5'000'000);
    st = rt.state();
    assert(st.remote.remote.plucker == -1.0F && st.output_active &&
           st.feeder_command < 0);

    // 6. Active zero-speed braking when sticks center while gimbal_enable=true.
    push_state(t0 + 6'000'000, 1024, 1024, 1024, 1024, 1024, 352, 3000, -3000, 4800);
    rt.StepOnce(t0 + 6'000'000);
    st = rt.state();
    assert(st.output_active);
    assert(st.friction_left_command == -6000 &&
           st.friction_right_command == 6000 && st.feeder_command == -5000);

    // Once speed enters stop deadband (<= 25 RPM), braking releases to 0 current.
    push_state(t0 + 7'000'000, 1024, 1024, 1024, 1024, 1024, 352, 15, -15, 10);
    rt.StepOnce(t0 + 7'000'000);
    st = rt.state();
    assert(!st.output_active && st.friction_left_command == 0 &&
           st.friction_right_command == 0 && st.feeder_command == 0);

    // 7. Disable pose (ch5=1, ch4=1) -> (0,0) immediately cuts output to 0 even at high speed.
    push_state(t0 + 8'000'000, 1450, 1450, 1450, 1450, 352, 352, 3000, -3000, 4800);
    rt.StepOnce(t0 + 8'000'000);
    st = rt.state();
    assert(st.remote.disable_pose && !st.remote.remote.robot_enable &&
           !st.remote.remote.gimbal_enable && !st.output_active &&
           st.friction_left_command == 0 && st.friction_right_command == 0 &&
           st.feeder_command == 0);

    // 8. (ch5=1, ch4=3) -> (0,2): chassis disabled, gimbal auto_aim + friction + auth_shoot.
    // Without vision running, friction + auth_shoot fires directly!
    push_state(t0 + 9'000'000, 1450, 1450, 1024, 1024, 1696, 352, 7000, -7000, 0);
    rt.StepOnce(t0 + 9'000'000);
    st = rt.state();
    assert(!st.remote.remote.robot_enable && st.remote.remote.gimbal_enable &&
           st.remote.remote.auto_aim && st.remote.remote.friction_wheel &&
           st.remote.remote.auth_shoot);
    assert(st.vision_fire_allowed && st.feeder_command > 0);

    // 9. (ch5=2, ch4=1) -> (1,0): yaw(left_x), chassis_x(left_y), fast_spin(right_x), pitch(right_y).
    push_state(t0 + 10'000'000, 1024, 1450, 1450, 1450, 352, 1024, 0, 0, 0);
    rt.StepOnce(t0 + 10'000'000);
    st = rt.state();
    assert(st.remote.remote.robot_enable && st.remote.remote.gimbal_enable &&
           st.remote.remote.follow_gimbal && !st.remote.remote.fast_spin);
    assert(st.remote.remote.yaw_angle > 0.5F && st.remote.remote.chassis_x > 0.5F &&
           st.remote.remote.pitch_angle > 0.5F);
    push_state(t0 + 11'000'000, 1450, 1450, 1450, 1450, 352, 1024, 0, 0, 0);
    rt.StepOnce(t0 + 11'000'000);
    st = rt.state();
    assert(st.remote.remote.fast_spin && !st.remote.remote.follow_gimbal);

    // 10. (ch5=2, ch4=2) -> (1,1): yaw(left_x), chassis_x(left_y), leg_length(right_x), pitch(right_y).
    push_state(t0 + 12'000'000, 1450, 1450, 1450, 1450, 1024, 1024, 0, 0, 0);
    rt.StepOnce(t0 + 12'000'000);
    st = rt.state();
    assert(st.remote.remote.robot_enable && st.remote.remote.follow_gimbal &&
           st.remote.remote.leg_length_delta > 0.5F &&
           st.remote.remote.pitch_angle > 0.5F);

    // 11. (ch5=2, ch4=3) -> (1,2): yaw, chassis_x, leg_length(right_x), climb_stairs(right_y).
    push_state(t0 + 13'000'000, 1450, 1450, 1450, 1450, 1696, 1024, 0, 0, 0);
    rt.StepOnce(t0 + 13'000'000);
    st = rt.state();
    assert(st.remote.remote.robot_enable && st.remote.remote.follow_gimbal &&
           st.remote.remote.leg_length_delta > 0.5F &&
           st.remote.remote.climb_stairs);

    // 12. (ch5=3, ch4=1) -> (2,0): yaw, chassis_x, fast_spin(right_x), supercap(right_y).
    push_state(t0 + 14'000'000, 1450, 1450, 1450, 1450, 352, 1696, 0, 0, 0);
    rt.StepOnce(t0 + 14'000'000);
    st = rt.state();
    assert(st.remote.remote.robot_enable && st.remote.remote.fast_spin &&
           !st.remote.remote.follow_gimbal && st.remote.remote.supercap);

    // 13. (ch5=3, ch4=2) -> (2,1): independent chassis_rotate(left_x), chassis_x(left_y),
    // auto_aim=true, friction(right_x), auth_shoot(right_y).
    push_state(t0 + 15'000'000, 1450, 1450, 1450, 1450, 1024, 1696, 7000, -7000, 0);
    rt.StepOnce(t0 + 15'000'000);
    st = rt.state();
    assert(st.remote.remote.robot_enable && !st.remote.remote.follow_gimbal &&
           st.remote.remote.chassis_rotate > 0.5F &&
           st.remote.remote.chassis_x > 0.5F && st.remote.remote.auto_aim &&
           st.remote.remote.friction_wheel && st.remote.remote.auth_shoot);

    // 14. (ch5=3, ch4=3) -> (2,2): yaw, chassis_x, jump(right_x), pitch(right_y).
    push_state(t0 + 16'000'000, 1450, 1450, 1450, 1450, 1696, 1696, 0, 0, 0);
    rt.StepOnce(t0 + 16'000'000);
    st = rt.state();
    assert(st.remote.remote.robot_enable && st.remote.remote.follow_gimbal &&
           st.remote.remote.jump && st.remote.remote.pitch_angle > 0.5F);

    // 11. Soft recovery align mode: low-torque ground protection and upright align.
    gimbal::GimbalLqiController soft_ctrl{};
    dust_control::input::RemoteInputState en_rc{};
    en_rc.robot_enable = true;
    gimbal::GimbalMotorState p_mot{}, y_mot{};
    p_mot.fresh = y_mot.fresh = true;
    p_mot.feedback.valid = y_mot.feedback.valid = true;
    p_mot.feedback.enabled = y_mot.feedback.enabled = true;
    y_mot.feedback.position_rad = 1.5;  // ~86 deg misaligned
    y_mot.feedback.velocity_rad_s = 0.0;
    p_mot.feedback.position_rad = 0.5;
    p_mot.feedback.velocity_rad_s = 2.0;
    const auto low = soft_ctrl.UpdateSoftRecoveryAlign(
        true, en_rc, gimbal::GimbalRecoveryAlignMode::kSoftAlignLow,
        0.0, 1.0, p_mot, y_mot);
    assert(low.active && low.yaw.mode == dust_control::devices::MotorMode::kTorque);
    assert(low.yaw_torque_nm < -2.7 && low.yaw_torque_nm >= -2.801);
    assert(low.pitch_torque_nm < -4.4 && low.pitch_torque_nm >= -4.501);
    const auto ready = soft_ctrl.UpdateSoftRecoveryAlign(
        true, en_rc, gimbal::GimbalRecoveryAlignMode::kSoftAlignReady,
        0.0, 1.0, p_mot, y_mot);
    assert(ready.active && ready.yaw_torque_nm < -2.1 && ready.yaw_torque_nm >= -2.201);
    assert(std::abs(ready.pitch_torque_nm) <= 1.801);
}

void TestUiVt03Interfaces() {
    ec::PdoConfig config;
    config.cycle_time_us = 125;
    config.adapters["adapter1"] = {0, 0, 3415, 0x44544131U,
                                   ec::AdapterProtocol::kDta1};
    const auto layout = ec::BuildPdoLayout(config);
    host::EthercatSession dta1(layout.adapters.at("adapter1"));
    dta1.transmitter().SealRegistration();

    const uint64_t t0 = dust_control::realtime::MonotonicTimeNs();
    constexpr uint32_t nonce = 404;
    ActivateSession(dta1, 190, t0, nonce);

    auto vt03_port = std::make_shared<SessionVt03Port>(dta1);
    ui::UiRuntime ui_rt({false, -1, 0}, vt03_port);

    // Feed a 70-byte VT03 RX packet in 2 chunks through DTA1.
    std::array<uint8_t, 70> rx_payload{};
    for (size_t i = 0; i < rx_payload.size(); ++i) {
        rx_payload[i] = uint8_t(i ^ 0x5aU);
    }
    std::array<uint8_t, 190> in1{};
    ds::Page p0{}, p1{};
    assert(ds::Encode(ds::Kind::Vt03, 9, 1234, false, rx_payload.data(),
                      rx_payload.size(), p0, 0));
    std::copy(p0.begin(), p0.end(), in1.begin() + profiles::kDta1Vt03RxOffset);
    assert(dta1.Receive(in1, t0 + 1000000, nonce));
    assert(ds::Encode(ds::Kind::Vt03, 9, 1234, false, rx_payload.data(),
                      rx_payload.size(), p1, 48));
    std::copy(p1.begin(), p1.end(), in1.begin() + profiles::kDta1Vt03RxOffset);
    assert(dta1.Receive(in1, t0 + 1125000, nonce));

    ui_rt.StepOnce();
    ui::Vt03Frame got{};
    assert(ui_rt.TakeRxFrame(got));
    assert(got.sequence == 9 && got.length == rx_payload.size() &&
           std::equal(rx_payload.begin(), rx_payload.end(), got.data.begin()));

    // Send a 100-byte payload via SendBytes -> auto-chunks into 48 + 48 + 4.
    std::array<uint8_t, 100> tx_payload{};
    for (size_t i = 0; i < tx_payload.size(); ++i) {
        tx_payload[i] = uint8_t(0x80U + i);
    }
    assert(ui_rt.SendBytes(tx_payload));

    std::array<uint8_t, 90> out1{};
    const std::array<size_t, 3> expected_lens{48, 48, 4};
    size_t offset = 0;
    for (uint32_t seq = 1; seq <= 3; ++seq) {
        assert(dta1.Encode(out1, t0 + 2000000 + seq * 125000ULL, nonce, w::kArm));
        uint32_t wire_seq = 0;
        const uint8_t* wire_data = nullptr;
        size_t wire_len = 0;
        assert(ds::DecodeVt03Tx(out1.data() + profiles::kDta1Vt03TxOffset,
                                ds::kBytes, wire_seq, wire_data, wire_len));
        assert(wire_seq == seq && wire_len == expected_lens[seq - 1]);
        assert(std::equal(tx_payload.begin() + offset,
                          tx_payload.begin() + offset + wire_len, wire_data));
        offset += wire_len;

        // Slave acknowledges TX block `seq`.
        in1.fill(0);
        auto* tx_st = in1.data() + profiles::kDta1Vt03TxStatusOffset;
        tx_st[0] = ds::kVt03TxStatusKind;
        tx_st[1] = 0;
        w::Put32(tx_st + 2, seq);
        w::Put32(tx_st + 6, seq);
        assert(dta1.Receive(in1, t0 + 2060000 + seq * 125000ULL, nonce));
    }

    ui_rt.StepOnce();
    const auto link = ui_rt.link_state();
    assert(link.connected && link.rx_packets == 1 && link.rx_bytes == 70 &&
           link.tx_queued_total == 3 && link.tx_pending == 0 &&
           link.tx_acked_sequence == 3 && link.tx_completed == 3);

    // Threaded lifecycle starts & stops cleanly.
    ui_rt.Start();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    assert(!ui_rt.finished());
    ui_rt.Stop();
    assert(ui_rt.finished() && ui_rt.error().empty());
}


void TestFeederAntiJam() {
    using dust_control::gimbal::FrictionFeederConfig;
    using dust_control::gimbal::FrictionFeederController;
    using dust_control::gimbal::GimbalMotorState;
    using dust_control::input::RemoteInputState;

    FrictionFeederConfig cfg{};
    assert(std::abs(cfg.feeder_target_rpm - 15000.0) < 1e-6);
    assert(std::abs(cfg.feeder_unjam_balls - 1.0) < 1e-6);

    FrictionFeederController ctrl(cfg);
    RemoteInputState remote{};
    remote.robot_enable = true;
    remote.friction_wheel = false;
    remote.plucker = 1.0F;

    GimbalMotorState fl{}, fr{}, feed{};
    feed.fresh = true;
    feed.feedback.valid = true;

    // 1. 正常启动瞬间高电流短时间不误触发。
    for (int i = 0; i < 20; ++i) {
        feed.feedback.speed_rpm = 0.0;
        feed.feedback.raw_current = 6000;
        const auto out = ctrl.Update(true, remote, fl, fr, feed, 0.001);
        assert(!out.feeder_unjamming);
        assert(out.feeder_current > 0);
    }
    feed.feedback.speed_rpm = 3000.0;
    feed.feedback.raw_current = 2000;
    {
        const auto out = ctrl.Update(true, remote, fl, fr, feed, 0.001);
        assert(!out.feeder_unjamming);
    }

    // 2. 持续低速高流 100 ms -> 判定堵转并切入反转解卡（-6000 RPM）。
    feed.feedback.speed_rpm = 100.0;
    feed.feedback.raw_current = 7500;
    for (int i = 0; i < 95; ++i) {
        const auto out = ctrl.Update(true, remote, fl, fr, feed, 0.001);
        assert(!out.feeder_unjamming);
    }
    bool entered = false;
    for (int i = 0; i < 10; ++i) {
        const auto out = ctrl.Update(true, remote, fl, fr, feed, 0.001);
        if (out.feeder_unjamming) {
            assert(std::abs(out.feeder_target_rpm - (-6000.0)) < 1e-6);
            assert(out.feeder_current < 0);
            entered = true;
            break;
        }
    }
    assert(entered);

    // 3. 反转 1 颗小球角度（拨盘 40° = 10.0 圈电机转子，6000 RPM 下约 100 ms）。
    feed.feedback.speed_rpm = -6000.0;
    feed.feedback.raw_current = -2000;
    for (int i = 0; i < 95; ++i) {
        const auto out = ctrl.Update(true, remote, fl, fr, feed, 0.001);
        assert(out.feeder_unjamming);
        assert(std::abs(out.feeder_target_rpm - (-6000.0)) < 1e-6);
    }
    bool exited = false;
    for (int i = 0; i < 10; ++i) {
        const auto out = ctrl.Update(true, remote, fl, fr, feed, 0.001);
        if (!out.feeder_unjamming) {
            assert(std::abs(out.feeder_target_rpm - 15000.0) < 1e-6);
            assert(out.feeder_current > 0);
            exited = true;
            break;
        }
    }
    assert(exited);

    // 4. 冷却期（100 ms）内过零加速不重复触发。
    feed.feedback.speed_rpm = 0.0;
    feed.feedback.raw_current = 7500;
    for (int i = 0; i < 95; ++i) {
        const auto out = ctrl.Update(true, remote, fl, fr, feed, 0.001);
        assert(!out.feeder_unjamming);
    }

    // 5. 冷却期结束后若继续堵转则再次进入解卡，且反转卡死超时（0.30 s）后自动退出。
    entered = false;
    for (int i = 0; i < 120; ++i) {
        const auto out = ctrl.Update(true, remote, fl, fr, feed, 0.001);
        if (out.feeder_unjamming) {
            entered = true;
            break;
        }
    }
    assert(entered);
    feed.feedback.speed_rpm = 0.0;
    feed.feedback.raw_current = -7500;
    for (int i = 0; i < 295; ++i) {
        const auto out = ctrl.Update(true, remote, fl, fr, feed, 0.001);
        assert(out.feeder_unjamming);
    }
    exited = false;
    for (int i = 0; i < 15; ++i) {
        const auto out = ctrl.Update(true, remote, fl, fr, feed, 0.001);
        if (!out.feeder_unjamming) {
            exited = true;
            break;
        }
    }
    assert(exited);

    // 6. 解卡中途松开摇杆立即中止反转并进入零速制动。
    feed.feedback.speed_rpm = 0.0;
    feed.feedback.raw_current = 7500;
    entered = false;
    for (int i = 0; i < 220; ++i) {
        const auto out = ctrl.Update(true, remote, fl, fr, feed, 0.001);
        if (out.feeder_unjamming) {
            entered = true;
            break;
        }
    }
    assert(entered);
    remote.plucker = 0.0F;
    feed.feedback.speed_rpm = -3000.0;
    const auto stop_out = ctrl.Update(true, remote, fl, fr, feed, 0.001);
    assert(!stop_out.feeder_unjamming);
    assert(stop_out.feeder_current > 0);  // 反向转速的阻尼制动电流为正
}


void TestHi91SerialFrameParser() {
    // Official HiPNUC manual page 8 test vector (82 bytes, COORD 0).
    const std::array<uint8_t, 82> vec = {
        0x5A, 0xA5, 0x4C, 0x00, 0x18, 0x4A, 0x91, 0x08, 0x14, 0x23, 0x09,
        0xA2, 0xC4, 0x47, 0x08, 0x15, 0x1C, 0x00, 0xCC, 0xE8, 0x61, 0xBE,
        0x9A, 0x35, 0x56, 0x3E, 0x65, 0xEA, 0x72, 0x3F, 0x31, 0xD0, 0x7C,
        0xBD, 0x75, 0xDD, 0xC5, 0xBB, 0x6B, 0xD7, 0x24, 0xBC, 0x89, 0x88,
        0xFC, 0x40, 0x01, 0x00, 0x6A, 0x41, 0xAB, 0x2A, 0x70, 0xC2, 0x96,
        0xD4, 0x50, 0x41, 0xED, 0x03, 0x43, 0x41, 0x41, 0xF4, 0xF4, 0xC2,
        0xCC, 0xCA, 0xF8, 0xBE, 0x73, 0x6A, 0x19, 0xBE, 0xF0, 0x00, 0x1C,
        0x3D, 0x8D, 0x37, 0x5C, 0x3F,
    };
    dust_control::devices::Hi91Measurement m{};
    uint32_t dev_ms = 0;
    assert(dust_control::devices::Hi91SerialReader::ParseFrame(
        vec.data(), vec.size(), m, &dev_ms));
    assert(dev_ms == 1840392U);
    assert(std::abs(m.roll_deg - 13.052F) < 0.01F);
    assert(std::abs(m.pitch_deg - 12.188F) < 0.01F);
    assert(std::abs(m.yaw_deg - (-122.477F)) < 0.01F);
    assert(std::abs(m.accel_g[2] - 0.9489F) < 0.002F);
    assert(m.quat_valid);
    assert(std::abs(m.quat_wxyz[0] - (-0.48592F)) < 1e-4F);
    assert(std::abs(m.quat_wxyz[1] - (-0.14982F)) < 1e-4F);
    assert(std::abs(m.quat_wxyz[2] - 0.03809F) < 1e-4F);
    assert(std::abs(m.quat_wxyz[3] - 0.86022F) < 1e-4F);

    // Verify HI91 Z-X-Y quaternion converts cleanly to zyx_neg_x with identical yaw & pitch.
    devices::Hi91Imu imu;
    assert(imu.Consume(m, 1000U));
    const auto sample = imu.Read();
    assert(sample.valid && sample.quat_valid);
    const auto q = gimbal::Hi91ImuToVisionQuaternionWxyz(sample);
    const double w_q = q[0], x_q = q[1], y_q = q[2], z_q = q[3];
    const double r00 = 1.0 - 2.0 * (y_q * y_q + z_q * z_q);
    const double r10 = 2.0 * (x_q * y_q + w_q * z_q);
    const double r20 = 2.0 * (x_q * z_q - w_q * y_q);
    constexpr double kRadToDeg = 57.2957795130823208768;
    const double yaw_zyx_deg = std::atan2(r10, r00) * kRadToDeg;
    const double pitch_zyx_deg = std::asin(std::clamp(-r20, -1.0, 1.0)) * kRadToDeg;
    assert(std::abs(yaw_zyx_deg - static_cast<double>(m.yaw_deg)) < 0.05);
    assert(std::abs(pitch_zyx_deg - static_cast<double>(m.pitch_deg)) < 0.05);

    // Corrupt 1 byte -> CRC must reject.
    auto bad = vec;
    bad[20] ^= 0xFFU;
    assert(!dust_control::devices::Hi91SerialReader::ParseFrame(
        bad.data(), bad.size(), m));
}

void TestGimbalLqiController() {
    using dust_control::devices::ImuSample;
    using dust_control::devices::MotorMode;
    using dust_control::gimbal::GimbalLqiConfig;
    using dust_control::gimbal::GimbalLqiController;
    using dust_control::gimbal::GimbalMotorState;
    using dust_control::input::RemoteInputState;

    GimbalLqiConfig cfg{};
    GimbalLqiController ctrl(cfg);

    RemoteInputState remote{};
    remote.robot_enable = true;

    ImuSample imu{};
    imu.valid = true;
    imu.pitch_deg = 0.0F;
    imu.yaw_deg = 179.0F;
    imu.pitch_rate_rad_s = 0.0F;
    imu.yaw_rate_rad_s = 0.0F;

    GimbalMotorState pitch_m{}, yaw_m{};
    pitch_m.fresh = yaw_m.fresh = true;
    pitch_m.feedback.valid = yaw_m.feedback.valid = true;
    pitch_m.control_status = yaw_m.control_status = 0U;
    pitch_m.feedback.enabled = yaw_m.feedback.enabled = false;

    // 1. Disabled motors first receive kEnable while target tracks current IMU pose bumplessly.
    auto out = ctrl.UpdateFromRemote(true, remote, true, imu, pitch_m, yaw_m, 0.001);
    assert(out.active);
    assert(out.pitch.mode == MotorMode::kEnable);
    assert(out.yaw.mode == MotorMode::kEnable);

    // 2. Once enabled, pure MIT torque mode activates; at horizontal equilibrium pitch outputs gravity FF (-0.672 N*m).
    pitch_m.control_status = yaw_m.control_status = 1U;
    pitch_m.feedback.enabled = yaw_m.feedback.enabled = true;
    out = ctrl.UpdateFromRemote(true, remote, true, imu, pitch_m, yaw_m, 0.001);
    assert(out.pitch.mode == MotorMode::kTorque && out.pitch.kp == 0.0F && out.pitch.kd == 0.0F);
    assert(out.yaw.mode == MotorMode::kTorque && out.yaw.kp == 0.0F && out.yaw.kd == 0.0F);
    assert(std::abs(out.pitch_torque_nm - cfg.pitch_gravity_cos_nm) < 0.02);
    assert(std::abs(out.yaw_torque_nm) < 1e-4);

    // 3. Yaw +-pi wrap handling: ref=+179 deg, imu=-179 deg -> err=+2 deg (+0.0349 rad) -> negative torque.
    imu.yaw_deg = -179.0F;
    out = ctrl.UpdateFromRemote(true, remote, true, imu, pitch_m, yaw_m, 0.001);
    assert(out.yaw_torque_nm < -0.20 && out.yaw_torque_nm > -1.5);

    // 4. Negative feedback on pitch: imu rises above ref (+5 deg) -> stronger negative (downward) torque.
    imu.yaw_deg = 179.0F;
    imu.pitch_deg = 5.0F;
    out = ctrl.UpdateFromRemote(true, remote, true, imu, pitch_m, yaw_m, 0.001);
    assert(out.pitch_torque_nm < cfg.pitch_gravity_cos_nm - 0.30);

    // 5. Integral separation + hard torque clamp + soft-limit reset.
    imu.pitch_deg = 2.0F;  // inside 5 deg band -> integral grows
    for (int i = 0; i < 4000; ++i) {
        out = ctrl.UpdateFromRemote(true, remote, true, imu, pitch_m, yaw_m, 0.001);
    }
    assert(std::abs(out.pitch_integral_nm) <= cfg.pitch.max_tau_i_nm + 1e-5);
    assert(std::abs(out.pitch_integral_nm) > 0.2);

    // Target pegged at top soft limit while IMU is below target (trying to push further up)
    // -> integral immediately resets to 0 to prevent hard-stop windup.
    imu.pitch_deg = 27.0F;
    out = ctrl.UpdateTarget(true, true, imu, pitch_m, yaw_m, 0.0,
                            cfg.pitch_max_rad + 0.1, 0.0, 0.0, 0.001);
    assert(std::abs(out.pitch_integral_nm) < 1e-9);

    // Static stick-slip guard: when stationary (gyro=0, enc=0), LESO freezes at 0 instead of popping stiction.
    assert(std::abs(out.pitch_leso_nm) < 1e-6);

    // Dynamic LESO check: under sustained nonzero disturbance velocity, LESO actively estimates disturbance torque.
    GimbalLqiController ctrl_leso(cfg);
    ImuSample imu_dyn = imu;
    imu_dyn.pitch_deg = 0.0F;
    imu_dyn.yaw_deg = 0.0F;
    imu_dyn.yaw_rate_rad_s = 0.30F;
    GimbalMotorState ym_dyn = yaw_m;
    ym_dyn.feedback.velocity_rad_s = 0.30;
    dust_control::gimbal::GimbalLqiOutput leso_out{};
    for (int i = 0; i < 300; ++i) {
        leso_out = ctrl_leso.UpdateTarget(true, true, imu_dyn, pitch_m, ym_dyn, 0.0, 0.0, 0.0, 0.0, 0.001);
    }
    assert(std::abs(leso_out.yaw_leso_nm) > 0.15);
    assert(std::abs(leso_out.yaw_leso_nm) <= cfg.yaw.leso_max_tau_nm + 1e-5);

    // Fresh controller: 2-DOF velocity + breakaway friction feedforward (with matching encoder & IMU velocity).
    GimbalLqiController ctrl2(cfg);
    imu.pitch_deg = 0.0F;
    imu.yaw_deg = 0.0F;
    imu.pitch_rate_rad_s = 1.0F;
    imu.yaw_rate_rad_s = -1.0F;
    pitch_m.feedback.velocity_rad_s = 1.0;
    yaw_m.feedback.velocity_rad_s = -1.0;
    out = ctrl2.UpdateTarget(true, true, imu, pitch_m, yaw_m, 0.0, 0.0, -1.0, 1.0, 0.001);
    const double exp_yaw_ff = -cfg.yaw.b_ff - cfg.yaw.fc_ff * std::tanh(1.0 / 0.15);
    assert(std::abs(out.yaw_torque_nm - exp_yaw_ff) < 0.02);
    assert(std::abs(out.pitch_torque_nm - (cfg.pitch_gravity_cos_nm + cfg.pitch.b_ff)) < 0.02);

    // HPF encoder torsion damper: step in encoder velocity damps immediately, decays to ~0 under steady chassis spin.
    GimbalLqiController ctrl3(cfg);
    imu.pitch_rate_rad_s = 0.0F;
    imu.yaw_rate_rad_s = 0.0F;
    pitch_m.feedback.velocity_rad_s = 0.0;
    yaw_m.feedback.velocity_rad_s = 0.0;
    (void)ctrl3.UpdateTarget(true, true, imu, pitch_m, yaw_m, 0.0, 0.0, 0.0, 0.0, 0.001);
    yaw_m.feedback.velocity_rad_s = 2.0;  // sudden chassis/motor spin step
    dust_control::gimbal::GimbalLqiOutput step_out{};
    for (int i = 0; i < 6; ++i) {
        step_out = ctrl3.UpdateTarget(true, true, imu, pitch_m, yaw_m, 0.0, 0.0, 0.0, 0.0, 0.001);
    }
    assert(step_out.yaw_torque_nm < -0.5 * cfg.yaw.kd_enc_hp * 2.0);
    // After 800 ms of constant chassis spin, HPF washes out DC encoder velocity (< 5% residual).
    dust_control::gimbal::GimbalLqiOutput steady_out{};
    for (int i = 0; i < 800; ++i) {
        steady_out = ctrl3.UpdateTarget(true, true, imu, pitch_m, yaw_m, 0.0, 0.0, 0.0, 0.0, 0.001);
    }
    assert(std::abs(steady_out.yaw_torque_nm - steady_out.yaw_leso_nm) < 0.05);

    // 5b. Soft recovery rear-pivot align (kSoftAlignLowRear): drives yaw toward pi with <=2.8 Nm
    // and tucks pitch toward chassis stop (-0.45 rad) with <=3.5 Nm.
    {
        GimbalLqiController ctrl_rec(cfg);
        GimbalMotorState ym_rec = yaw_m;
        GimbalMotorState pm_rec = pitch_m;
        ym_rec.feedback.position_rad = 1.57;  // +90 deg -> should push toward +pi (+180 deg)
        ym_rec.feedback.velocity_rad_s = 0.0;
        pm_rec.feedback.velocity_rad_s = 1.0;
        const auto rec_out = ctrl_rec.UpdateSoftRecoveryAlign(
            true, remote, dust_control::gimbal::GimbalRecoveryAlignMode::kSoftAlignLowRear,
            0.0, 1.0, pm_rec, ym_rec);
        assert(rec_out.active);
        assert(rec_out.yaw_torque_nm > 1.0 && rec_out.yaw_torque_nm <= 2.8 + 1e-6);
        assert(std::abs(rec_out.pitch_torque_nm) <= 4.5 + 1e-6);
    }

    // 6. Stale IMU -> immediate safe kDisable.
    out = ctrl.UpdateFromRemote(true, remote, false, imu, pitch_m, yaw_m, 0.001);
    assert(!out.active);
    assert(out.pitch.mode == MotorMode::kDisable && out.yaw.mode == MotorMode::kDisable);
}

}  // namespace

void TestVisionShmPortAndGimbalAutoAim() {
    // 1. Validate POSIX shm owner/peer v3 binary contract & seqlock exchange.
    const std::string shm_name =
        "/dust_vision_test_" + std::to_string(static_cast<long>(getpid()));
    assert(gimbal::IsValidVisionShmName(shm_name));
    assert(!gimbal::IsValidVisionShmName("no_slash"));
    assert(!gimbal::IsValidVisionShmName("/bad/nested"));

    {
        auto vision_port = std::make_shared<gimbal::ShmVisionPort>(shm_name);

        // Open same region as a vision peer (matching Dust_infantry_vision/io/ethercat/mailbox.cpp).
        const int peer_fd = shm_open(shm_name.c_str(), O_RDWR, 0600);
        assert(peer_fd >= 0);
        void* mapped = mmap(nullptr, sizeof(gimbal::vision_shm_wire::Region),
                            PROT_READ | PROT_WRITE, MAP_SHARED, peer_fd, 0);
        assert(mapped != MAP_FAILED);
        auto* region =
            static_cast<gimbal::vision_shm_wire::Region*>(mapped);
        assert(region->version == gimbal::vision_shm_wire::kVersion);

        auto peer_write_cmd = [&](const gimbal::vision_shm_wire::VisionCommand& c) {
            auto& slot = region->vision_to_robot;
            const uint32_t seq = __atomic_load_n(&slot.seq, __ATOMIC_RELAXED);
            __atomic_store_n(&slot.seq, seq + 1U, __ATOMIC_SEQ_CST);
            std::memcpy(&slot.data, &c, sizeof(c));
            uint32_t next = seq + 2U;
            if (next == 0U) {
                next = 2U;
            }
            __atomic_store_n(&slot.seq, next, __ATOMIC_RELEASE);
        };

        // 2. Wire GimbalRuntime with real ShmVisionPort, HI91 IMU, and controllable remote snapshot.
        ec::PdoConfig config;
        config.cycle_time_us = 125;
        config.adapters["adapter1"] = {0, 0, 3415, 0x44544131U,
                                       ec::AdapterProtocol::kDta1};
        config.adapters["adapter2"] = {0, 1, 3415, 0x44544132U,
                                       ec::AdapterProtocol::kDta2};
        const auto layout = ec::BuildPdoLayout(config);
        host::EthercatSession dta1(layout.adapters.at("adapter1"));
        host::EthercatSession dta2(layout.adapters.at("adapter2"));
        dta1.transmitter().SealRegistration();
        dta2.transmitter().SealRegistration();
        const uint64_t t0 = dust_control::realtime::MonotonicTimeNs();
        constexpr uint32_t nonce = 707;
        ActivateSession(dta1, 190, t0, nonce);
        ActivateSession(dta2, 170, t0, nonce);

        uint8_t can_seq = 0;
        auto push_motors = [&](uint64_t ts_ns) {
            ++can_seq;
            std::array<uint8_t, 190> in1{};
            dw::Record rec{};
            assert(dw::EncodeSlot(0, can_seq, MakeDjiFeedback(100, 7000, 0, 30),
                                  rec, 3));
            std::copy(rec.begin(), rec.end(), in1.begin());
            assert(dw::EncodeSlot(1, can_seq, MakeDjiFeedback(200, -7000, 0, 30),
                                  rec, 3));
            std::copy(rec.begin(), rec.end(), in1.begin() + 10);
            assert(dw::EncodeSlot(2, can_seq,
                                  MakeDmFeedback(1, 32768, 2048, 2048, 35, 35),
                                  rec, 3));
            std::copy(rec.begin(), rec.end(), in1.begin() + 20);
            assert(dta1.Receive(in1, ts_ns, nonce));

            std::array<uint8_t, 170> in2{};
            assert(dw::EncodeSlot(6, can_seq,
                                  MakeDmFeedback(1, 32768, 2048, 2048, 35, 35),
                                  rec, 8));
            std::copy(rec.begin(), rec.end(), in2.begin() + 60);
            assert(dw::EncodeSlot(7, can_seq, MakeDjiFeedback(300, 0, 0, 30),
                                  rec, 8));
            std::copy(rec.begin(), rec.end(), in2.begin() + 70);
            assert(dta2.Receive(in2, ts_ns, nonce));
        };

        devices::Hi91Imu gimbal_imu;
        auto push_imu = [&](uint64_t ts_ns, float yaw_deg, float pitch_deg,
                            float yaw_dps, float pitch_dps) {
            devices::Hi91Measurement m{};
            m.yaw_deg = yaw_deg;
            m.pitch_deg = pitch_deg;
            m.gyro_dps[0] = pitch_dps;
            m.gyro_dps[2] = yaw_dps;
            assert(gimbal_imu.Consume(m, ts_ns / 1000ULL));
        };

        devices::RemoteSample current_remote{};
        uint32_t remote_seq = 0;
        auto set_remote = [&](bool enable, bool auto_aim, bool friction,
                              bool auth_shoot) {
            current_remote = {};
            current_remote.remote.source = dust_control::input::kRemoteInputWfly;
            current_remote.remote.robot_enable = enable;
            current_remote.remote.run = enable;
            current_remote.remote.auto_aim = auto_aim;
            current_remote.remote.friction_wheel = friction;
            current_remote.remote.auth_shoot = auth_shoot;
            current_remote.remote.sequence = ++remote_seq;
        };

        gimbal::GimbalRecoveryDirective recovery_dir{};
        auto can_port = std::make_shared<SessionGimbalPort>(dta1, dta2);
        std::atomic<bool> startup_ready{true};
        gimbal::GimbalRuntimeOptions opts{};
        opts.enable_output = true;
        opts.startup_ready = &startup_ready;
        opts.vision_command_timeout_ns = 50'000'000ULL;
        opts.vision_default_bullet_speed_mps = 23.5F;
        opts.vision_enemy_color = 1U;

        gimbal::GimbalDevices devs{};
        devs.can_port = can_port;
        devs.gimbal_imu = &gimbal_imu;
        devs.vision_port = vision_port;
        devs.read_recovery_directive = [&] { return recovery_dir; };
        devs.read_remote = [&] { return current_remote; };
        gimbal::GimbalRuntime rt(opts, devs);

        // Step A: Publish feedback to shm even while auto_aim is false.
        const uint64_t t1 = t0 + 1'000'000ULL;
        push_motors(t1);
        push_imu(t1, 10.0F, 5.0F, 20.0F, -10.0F);
        set_remote(true, false, false, false);
        rt.StepOnce(t1);
        assert(__atomic_load_n(&region->robot_to_vision.seq, __ATOMIC_ACQUIRE) == 2U);
        assert(std::abs(region->robot_to_vision.data.bullet_speed - 23.5F) < 1e-4F);
        assert(region->robot_to_vision.data.enemy_color == 1U);
        assert(!rt.state().vision_aim_active);

        // Step B: Invalid NaN vision command is rejected safely.
        gimbal::vision_shm_wire::VisionCommand bad_cmd{};
        bad_cmd.mode = 1U;
        bad_cmd.yaw = std::numeric_limits<float>::quiet_NaN();
        peer_write_cmd(bad_cmd);
        const uint64_t t2 = t0 + 2'000'000ULL;
        push_motors(t2);
        push_imu(t2, 10.0F, 5.0F, 0.0F, 0.0F);
        set_remote(true, true, true, true);
        rt.StepOnce(t2);
        assert(!rt.state().vision_command_fresh && !rt.state().vision_aim_active);

        // Step C: Valid mode=1 command engages UpdateTarget; repeated ticks with same seq do NOT double-accumulate delta.
        gimbal::vision_shm_wire::VisionCommand aim_cmd{};
        aim_cmd.mode = 1U;
        aim_cmd.yaw = 0.20F;
        aim_cmd.yaw_vel = 0.5F;
        aim_cmd.pitch = 0.10F;
        aim_cmd.pitch_vel = -0.2F;
        peer_write_cmd(aim_cmd);

        const uint64_t t3 = t0 + 3'000'000ULL;
        push_motors(t3);
        push_imu(t3, 10.0F, 5.0F, 0.0F, 0.0F);
        set_remote(true, true, true, false);
        rt.StepOnce(t3);
        const auto st3 = rt.state();
        constexpr double kDegToRad = 0.01745329251994329577;
        const double exp_yaw = 10.0 * kDegToRad + 0.20;
        const double exp_pitch = 5.0 * kDegToRad + 0.10;
        assert(st3.vision_command_fresh && st3.vision_aim_active && !st3.vision_fire_allowed);
        assert(std::abs(st3.yaw_target_rad - exp_yaw) < 1e-4);
        assert(std::abs(st3.pitch_target_rad - exp_pitch) < 1e-4);
        assert(st3.feeder_command == 0);

        // Next tick with same seq and moved IMU must hold latched target (no double-add).
        const uint64_t t4 = t0 + 4'000'000ULL;
        push_motors(t4);
        push_imu(t4, 15.0F, 7.0F, 0.0F, 0.0F);
        set_remote(true, true, true, false);
        rt.StepOnce(t4);
        assert(std::abs(rt.state().yaw_target_rad - exp_yaw) < 1e-4);
        assert(std::abs(rt.state().pitch_target_rad - exp_pitch) < 1e-4);

        // Step D: mode=2 without auth_shoot blocks feeder; with auth_shoot + friction_wheel triggers feeder.
        gimbal::vision_shm_wire::VisionCommand fire_cmd = aim_cmd;
        fire_cmd.mode = 2U;
        peer_write_cmd(fire_cmd);

        const uint64_t t5 = t0 + 5'000'000ULL;
        push_motors(t5);
        push_imu(t5, 15.0F, 7.0F, 0.0F, 0.0F);
        set_remote(true, true, true, false);
        rt.StepOnce(t5);
        assert(rt.state().vision_aim_active && !rt.state().vision_fire_allowed);
        assert(rt.state().feeder_command == 0);

        const uint64_t t6 = t0 + 6'000'000ULL;
        push_motors(t6);
        push_imu(t6, 15.0F, 7.0F, 0.0F, 0.0F);
        set_remote(true, true, true, true);
        rt.StepOnce(t6);
        assert(rt.state().vision_aim_active && rt.state().vision_fire_allowed);
        assert(rt.state().feeder_command > 0);

        // Step E: Soft recovery overrides auto_aim & blocks firing immediately.
        recovery_dir.mode = gimbal::GimbalRecoveryAlignMode::kSoftAlignLow;
        const uint64_t t7 = t0 + 7'000'000ULL;
        push_motors(t7);
        push_imu(t7, 15.0F, 7.0F, 0.0F, 0.0F);
        set_remote(true, true, true, true);
        rt.StepOnce(t7);
        assert(!rt.state().vision_aim_active && !rt.state().vision_fire_allowed);
        assert(rt.state().feeder_command == 0);
        recovery_dir.mode = gimbal::GimbalRecoveryAlignMode::kNormal;

        // Step F: Vision command timeout (> 50 ms without new seq) safely exits auto_aim;
        // because vision is now offline, auth_shoot + friction_wheel triggers direct fire fallback.
        const uint64_t t8 = t5 + 60'000'000ULL;
        push_motors(t8);
        push_imu(t8, 15.0F, 7.0F, 0.0F, 0.0F);
        set_remote(true, true, true, true);
        rt.StepOnce(t8);
        assert(!rt.state().vision_command_fresh && !rt.state().vision_aim_active);
        assert(rt.state().vision_fire_allowed && rt.state().feeder_command > 0);

        // Step G: With vision offline and auth_shoot=false, feeder immediately stops.
        const uint64_t t9 = t8 + 1'000'000ULL;
        push_motors(t9);
        push_imu(t9, 15.0F, 7.0F, 0.0F, 0.0F);
        set_remote(true, true, true, false);
        rt.StepOnce(t9);
        assert(!rt.state().vision_fire_allowed && rt.state().feeder_command == 0);

        // Step H: Vision online again with mode=0 (no target) + auth_shoot=true -> obeys vision (no fire).
        gimbal::vision_shm_wire::VisionCommand release_cmd{};
        release_cmd.mode = 0U;
        peer_write_cmd(release_cmd);
        const uint64_t t10 = t9 + 1'000'000ULL;
        push_motors(t10);
        push_imu(t10, 15.0F, 7.0F, 0.0F, 0.0F);
        set_remote(true, true, true, true);
        rt.StepOnce(t10);
        assert(rt.state().vision_command_fresh && !rt.state().vision_aim_active);
        assert(!rt.state().vision_fire_allowed && rt.state().feeder_command == 0);

        // Step I: Gimbal-only enable (robot_enable=false, gimbal_enable=true) works for auto-aim + fire.
        peer_write_cmd(fire_cmd);
        const uint64_t t11 = t10 + 1'000'000ULL;
        push_motors(t11);
        push_imu(t11, 15.0F, 7.0F, 0.0F, 0.0F);
        current_remote = {};
        current_remote.remote.source = dust_control::input::kRemoteInputWfly;
        current_remote.remote.robot_enable = false;
        current_remote.remote.gimbal_enable = true;
        current_remote.remote.auto_aim = true;
        current_remote.remote.friction_wheel = true;
        current_remote.remote.auth_shoot = true;
        current_remote.remote.sequence = ++remote_seq;
        rt.StepOnce(t11);
        assert(rt.state().vision_aim_active && rt.state().vision_fire_allowed &&
               rt.state().feeder_command > 0);

        munmap(mapped, sizeof(gimbal::vision_shm_wire::Region));
        close(peer_fd);
    }

    // Owner destructor must unlink /dev/shm entry cleanly.
    const int after_fd = shm_open(shm_name.c_str(), O_RDWR, 0600);
    assert(after_fd < 0);
}

int main() {
    TestGimbalInterfaces();
    TestRemoteFrictionFeederControl();
    TestFeederAntiJam();
    TestHi91SerialFrameParser();
    TestGimbalLqiController();
    TestVisionShmPortAndGimbalAutoAim();
    TestUiVt03Interfaces();
}
