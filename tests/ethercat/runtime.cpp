/* SPDX-License-Identifier: Apache-2.0 */
#include <algorithm>
#include <atomic>
#include <cassert>
#include <chrono>
#include <iostream>
#include <thread>

#include "concurrency/realtime_loop.hpp"
#include "../support/motor_fixture.hpp"
#include "dust_control.hpp"
#include "hardware/ethercat/device_pdo.hpp"
#include "hardware/ethercat/master.hpp"
#include "hardware/ethercat/wire.hpp"

namespace ec = dust_control::ethercat;
namespace host = dust_control::host;
namespace dw = ec::device;
namespace w = ec::wire;
using namespace std::chrono_literals;

ec::PdoConfig Config(unsigned count = 1) {
    ec::PdoConfig config;
    for (unsigned i = 0; i < count; ++i) {
        ec::AdapterPdoConfig board;
        board.position = i;
        config.adapters.emplace("board" + std::to_string(i), board);
    }
    return config;
}
void Commands() {
    host::EthercatTransmitter tx;
    std::array<host::CanCommandGroup, 6> groups{};
    std::array<dust_control::devices::CanFrame, 6> frames{};
    for (size_t i = 0; i < groups.size(); ++i) {
        groups[i] = {ec::pdo::kRoutes[i].bus, ec::pdo::kRoutes[i].command};
        frames[i] = {groups[i].bus, groups[i].id, {uint8_t(i)}};
    }
    assert(!tx.ConfigureCan({groups.data(), 5}, 20000000));
    auto bad = groups;
    bad[5] = bad[0];
    assert(!tx.ConfigureCan(bad, 20000000));
    assert(tx.ConfigureCan(groups, 20000000));
    assert(!tx.ConfigureCan(groups, 20000000));
    const auto now = dust_control::realtime::MonotonicTimeNs();
    tx.Activate(now);
    assert(tx.SubmitCan(frames, 1, now));
    assert(!tx.SubmitCan(frames, 1, now));
    assert(!tx.SubmitCan({}, 2, now));
    assert(!tx.SubmitCan(frames, 2, now + 100000000));
    auto duplicate = frames;
    duplicate[5] = duplicate[0];
    assert(!tx.SubmitCan(duplicate, 2, now));
    host::EthercatTransmitter::Batch batch;
    assert(tx.ReadBatch(now + 1000000, batch));
    assert(batch.valid && batch.count == 6 && batch.sequence == 1);
    assert(!tx.ReadBatch(now + 20000000, batch));
    tx.Fail("test stop");
    assert(!tx.SubmitCan(frames, 2, now));
}
void ReconnectCommands() {
    host::EthercatTransmitter tx;
    std::array<host::CanCommandGroup, 6> groups{};
    std::array<dust_control::devices::CanFrame, 6> frames{};
    for (size_t i = 0; i < groups.size(); ++i) {
        groups[i] = {ec::pdo::kRoutes[i].bus, ec::pdo::kRoutes[i].command};
        frames[i] = {groups[i].bus, groups[i].id, {uint8_t(i + 1)}};
    }
    assert(tx.ConfigureCan(groups, 20000000));
    tx.SealRegistration();
    auto now = dust_control::realtime::MonotonicTimeNs();
    tx.Activate(now);
    assert(tx.communication_ready() && tx.generation() == 0);
    assert(tx.SubmitCan(frames, 1, now));
    tx.Suspend(now);
    assert(tx.healthy() && !tx.communication_ready() && tx.generation() == 1);
    host::EthercatTransmitter::Batch batch;
    // A producer running through recovery must not fail, but its targets cannot
    // become a wire batch or survive the transition back to Online.
    assert(tx.SubmitCan(frames, 2, now, 1));
    assert(tx.ReadBatch(now, batch) && !batch.valid);
    now = dust_control::realtime::MonotonicTimeNs();
    tx.Activate(now);
    assert(tx.ReadBatch(now, batch) && !batch.valid);
    assert(tx.SubmitCan(frames, 3, now, 0)); // In-flight old-generation cycle.
    assert(tx.ReadBatch(now, batch) && !batch.valid);
    assert(tx.SubmitCan(frames, 4, now, 1));
    assert(tx.ReadBatch(now, batch) && batch.valid && batch.sequence == 4);
    // Missed a whole outage between control ticks: generation still changes.
    tx.Suspend(now);
    tx.Activate(now);
    assert(tx.generation() == 2);
    assert(tx.SubmitCan(frames, 5, now, 1));
    assert(tx.ReadBatch(now, batch) && !batch.valid);
    tx.Fail("terminal protocol failure");
    assert(!tx.healthy() && !tx.communication_ready());
}

struct Observation {
    std::atomic<unsigned> stops{0}, receives{0}, opens{0}, successful_opens{0};
    std::vector<uint32_t> connection_tokens; // Inspected only after worker join.
    std::atomic<bool> closed{false}, wrong_thread{false}, inject_fault{false};
};
class FakeTransport final : public ec::Transport {
   public:
    FakeTransport(std::shared_ptr<Observation> observation, unsigned fault)
        : observation_(observation), fault_(fault) {}
    bool Open(uint32_t, std::vector<ec::BoardImage>&, std::string& error) override {
        owner_ = std::this_thread::get_id();
        ++observation_->opens;
        if (fault_ == 8 && observation_->opens > 1) {
            error = "injected reopen failure";
            return false;
        }
        ++observation_->successful_opens;
        first_send_ = true;
        armed_ = false;
        nonce_ = 0;
        return true;
    }
    bool Receive(std::vector<ec::BoardImage>& boards, std::string&) override {
        CheckThread();
        const auto cycle = ++observation_->receives;
        const bool inject = observation_->inject_fault.load();
        if (fault_ == 5 && observation_->inject_fault.exchange(false)) {
            std::this_thread::sleep_for(22ms);
        }
        for (auto& board : boards) {
            board.operational = !(fault_ == 6 && inject);
            board.complete = !((fault_ == 1 || fault_ == 7 || fault_ == 8) && inject);
            dw::Payload token{};
            w::Put32(token.data(), nonce_);
            token[4] = fault_ == 4 ? 3 : 2;
            const bool reset = fault_ == 2 && inject;
            const auto record = dw::Encode(
                !armed_ || reset ? dw::Type::Ready : dw::Type::Status,
                uint8_t(cycle), token);
            std::fill(board.input.begin(), board.input.end(), 0);
            std::copy(record.begin(), record.end(), board.input.begin());
            if (fault_ == 3 && inject) {
                board.input[0] = 0xff;  // 活动会话中损坏的电机页。
            }
        }
        if ((fault_ == 1 || fault_ == 6) && inject) observation_->inject_fault = false;
        return true;
    }
    bool Send(const std::vector<ec::BoardImage>& boards,
              std::string&) override {
        CheckThread();
        bool all_stop = true;
        for (const auto& board : boards) {
            dw::View record{};
            assert(dw::Decode(dw::Direction::Rx, board.output.data(),
                              dw::kBytes, record));
            nonce_ = w::U32(record.payload.data());
            assert(nonce_);
            if (first_send_) {
                observation_->connection_tokens.push_back(nonce_);
                first_send_ = false;
            }
            armed_ |= record.type == dw::Type::Arm;
            all_stop &= record.type == dw::Type::Stop;
        }
        if (all_stop) {
            ++observation_->stops;
        }
        return true;
    }
    void Close() override {
        CheckThread();
        observation_->closed = true;
    }

   private:
    void CheckThread() {
        if (owner_ != std::this_thread::get_id()) {
            observation_->wrong_thread = true;
        }
    }
    std::shared_ptr<Observation> observation_;
    unsigned fault_;
    uint32_t nonce_ = 0;
    bool armed_ = false, first_send_ = false;
    std::thread::id owner_;
};
void MasterLifecycle(unsigned count, unsigned fault) {
    const auto config = Config(count);
    const auto layout = ec::BuildPdoLayout(config);
    auto observation = std::make_shared<Observation>();
    std::map<std::string, std::unique_ptr<host::EthercatSession>> sessions;
    ec::EthercatMaster master(
        config, {false, -1, 0},
        std::make_unique<FakeTransport>(observation, fault));
    for (const auto& [name, capacity] : config.adapters) {
        (void)capacity;
        auto session =
            std::make_unique<host::EthercatSession>(layout.adapters.at(name));
        master.Attach(name, *session);
        sessions.emplace(name, std::move(session));
    }
    const bool started = master.Start();
    if (fault == 4) {
        assert(!started && !master.error().empty());
    } else {
        assert(started);
        observation->inject_fault = fault != 0;
        if (fault == 1 || fault == 6 || fault == 7) {
            if (fault == 7) {
                std::this_thread::sleep_for(200ms);
                assert(master.healthy() && master.error().empty());
                assert(master.statistics().connection == ec::ConnectionState::kReconnecting);
                observation->inject_fault = false;
            }
            const auto deadline = std::chrono::steady_clock::now() + 2s;
            while (!master.statistics().reconnect_successes && master.healthy() &&
                   std::chrono::steady_clock::now() < deadline) {
                std::this_thread::sleep_for(1ms);
            }
            assert(master.healthy() && master.error().empty());
            const auto stats = master.statistics();
            assert(stats.pdo_loss_events == 1 && stats.reconnect_successes == 1);
            assert(stats.last_incomplete_mask == (fault == 6 ? 0U : 7U));
            assert(stats.last_nonoperational_mask == (fault == 6 ? 7U : 0U));
            assert(stats.connection == ec::ConnectionState::kOnline);
        } else if (fault) {
            const auto deadline = std::chrono::steady_clock::now() + 1s;
            while (master.healthy() &&
                   std::chrono::steady_clock::now() < deadline) {
                std::this_thread::sleep_for(1ms);
            }
            if (master.healthy() || master.error().empty()) {
                std::cerr << "fault=" << fault << " cycles=" << master.statistics().cycles
                          << " receives=" << observation->receives << " error=" << master.error() << '\n';
            }
            assert(!master.healthy() && !master.error().empty());
        }
    }
    master.Stop();
    assert(observation->closed && !observation->wrong_thread &&
           observation->stops == 25 * observation->successful_opens);
    assert(master.statistics().cycles > 0);
    const auto& tokens = observation->connection_tokens;
    for (size_t i = 1; i < tokens.size(); ++i) assert(tokens[i] != tokens[i - 1]);
    if (fault == 8) {
        assert(master.statistics().reconnect_attempts == 3);
        assert(master.error().find("reconnect exhausted") != std::string::npos);
    }
    for (const auto& [name, session] : sessions) {
        (void)name;
        assert(!session->healthy());
    }
    bool rejected = false;
    try {
        master.Start();
    } catch (const std::logic_error&) {
        rejected = true;
    }
    assert(rejected);
}
void TransientIncompleteTolerance() {
    // Verify consecutive incomplete tolerance: 3 transient cycles do NOT reconnect,
    // while 8 consecutive incomplete cycles DO trigger reconnect.
    struct BurstTransport final : ec::Transport {
        std::atomic<int> drop_remaining{0};
        uint32_t nonce = 0;
        uint32_t cycle = 0;
        bool armed = false;
        bool Open(uint32_t, std::vector<ec::BoardImage>&, std::string&) override {
            armed = false;
            nonce = 0;
            return true;
        }
        bool Receive(std::vector<ec::BoardImage>& boards, std::string&) override {
            ++cycle;
            const int rem = drop_remaining.load();
            const bool drop = rem > 0;
            if (drop) drop_remaining.fetch_sub(1);
            for (auto& board : boards) {
                board.operational = true;
                board.complete = !drop;
                dw::Payload token{};
                w::Put32(token.data(), nonce);
                token[4] = 2;
                const auto record = dw::Encode(
                    !armed ? dw::Type::Ready : dw::Type::Status, uint8_t(cycle), token);
                std::fill(board.input.begin(), board.input.end(), 0);
                std::copy(record.begin(), record.end(), board.input.begin());
            }
            return true;
        }
        bool Send(const std::vector<ec::BoardImage>& boards, std::string&) override {
            for (const auto& board : boards) {
                dw::View record{};
                assert(dw::Decode(dw::Direction::Rx, board.output.data(),
                                  dw::kBytes, record));
                nonce = w::U32(record.payload.data());
                armed |= record.type == dw::Type::Arm;
            }
            return true;
        }
        void Close() override {}
    };
    const auto config = Config(1);
    const auto layout = ec::BuildPdoLayout(config);
    auto transport = std::make_unique<BurstTransport>();
    auto* raw_transport = transport.get();
    ec::EthercatMaster master(config, {false, -1, 0}, std::move(transport), 8U);
    host::EthercatSession session(layout.adapters.at("board0"));
    master.Attach("board0", session);
    assert(master.Start());
    raw_transport->drop_remaining.store(3);
    std::this_thread::sleep_for(10ms);
    auto st = master.statistics();
    assert(st.transient_incomplete_cycles == 3);
    assert(st.pdo_loss_events == 0 && st.reconnect_attempts == 0);
    assert(st.connection == ec::ConnectionState::kOnline);
    raw_transport->drop_remaining.store(8);
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (!master.statistics().reconnect_successes && master.healthy() &&
           std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(1ms);
    }
    st = master.statistics();
    assert(st.pdo_loss_events == 1 && st.reconnect_successes == 1);
    master.Stop();
}
void UnconfiguredHardware() {
    const auto config = Config();
    const auto layout = ec::BuildPdoLayout(config);
    const auto& [name, capacity] = *config.adapters.begin();
    const auto& image = layout.adapters.at(name);
    std::vector<ec::BoardImage> boards{
        {name, capacity, image, std::vector<uint8_t>(image.rx.bytes),
         std::vector<uint8_t>(image.tx.bytes), false, false}};
    auto transport = ec::CreateIghTransport();
    std::string error;
    assert(!transport->Open(0, boards, error));
#if DUST_TEST_IGH
    assert(error.find("nonzero vendor_id") != std::string::npos);
#else
    assert(error.find("IgH support is not built") != std::string::npos);
#endif
    transport->Close();
}
// Run the actual 1 kHz producer through a reconnect that can fit between ticks.
// The receiver keeps publishing "enabled": old permission must not survive.
void OperatorReenable() {
    namespace devices = dust_control::devices;
    namespace chassis = dust_control::chassis;
    const auto motors = dust_control::test::MotorFixture();
    host::EthercatTransmitter transmitter;
    host::MotorCommandEncoder encoder(motors);
    devices::MotorFeedbackDecoder feedback(motors);
    devices::WflySbusDecoder remote;
    devices::Hi91Imu imu;
    chassis::ChassisDevices hardware_devices;
    hardware_devices.motor_adapters.push_back({"base", &feedback, &transmitter,
                                      motors, nullptr, &encoder});
    hardware_devices.remote = &remote;
    hardware_devices.imu = &imu;
    chassis::ChassisRuntimeOptions options;
    options.thread = {false, -1, 0};
    options.enable_output = true;
    chassis::ChassisRuntime runtime(options, motors, {}, hardware_devices);
    transmitter.Activate(dust_control::realtime::MonotonicTimeNs());
    runtime.Start();
    chassis::ChassisObservation latest;
    const auto pump = [&](bool enabled, std::chrono::milliseconds duration,
                           uint64_t forbidden_after = 0) {
        const auto until = std::chrono::steady_clock::now() + duration;
        bool requested = false;
        while (std::chrono::steady_clock::now() < until) {
            std::array<uint16_t, 16> channels;
            channels.fill(1024);
            channels[4] = enabled ? 1024 : 352;
            channels[5] = 352;
            std::array<uint8_t, 25> bytes{};
            bytes[0] = 0x0f;
            for (size_t ch = 0; ch < channels.size(); ++ch) {
                for (size_t bit = 0; bit < 11; ++bit) {
                    if (channels[ch] & (1U << bit)) {
                        const auto offset = ch * 11 + bit;
                        bytes[1 + offset / 8] |= uint8_t(1U << (offset % 8));
                    }
                }
            }
            const auto now = dust_control::realtime::MonotonicTimeNs();
            remote.Consume(bytes, now / 1000);
            devices::Hi91Measurement measurement{};
            measurement.accel_g[2] = 1;
            assert(imu.Consume(measurement, now / 1000));
            while (runtime.TakeObservation(latest)) {
                requested |= latest.input.requested_enable;
                if (forbidden_after && latest.monotonic_ns >= forbidden_after) {
                    assert(!latest.input.requested_enable);
                    for (const auto& target : latest.motor_targets) {
                        assert(target.mode != devices::MotorMode::kEnable);
                        assert(target.torque_nm == 0);
                    }
                }
            }
            assert(!runtime.finished());
            std::this_thread::sleep_for(1ms);
        }
        return requested;
    };
    pump(false, 15ms);
    assert(pump(true, 20ms));
    const auto now = dust_control::realtime::MonotonicTimeNs();
    transmitter.Suspend(now);
    transmitter.Activate(dust_control::realtime::MonotonicTimeNs());
    pump(true, 30ms, now + 2000000);
    assert(!latest.input.requested_enable);
    pump(false, 15ms);
    assert(pump(true, 20ms));
    runtime.Stop();
    assert(runtime.error().empty());
}

void Application(const char* directory) {
    auto cfg = dust_control::app::LoadDustControlConfig(std::string(directory) +
                                                        "/dust_control.yaml");
    cfg.execution = {true, false, false};
    cfg.chassis.thread = cfg.gimbal.thread = cfg.ui.thread = {false, -1, 0};
    dust_control::app::DustControl app(cfg, directory);
    app.Start();
    std::this_thread::sleep_for(8ms);
    assert(!app.finished());
    app.Stop();
    assert(app.finished());
    dust_control::chassis::ChassisObservation sample{};
    uint64_t observations = 0, previous_ns = 0;
    while (app.chassis().TakeObservation(sample)) {
        assert(sample.sequence == ++observations &&
               sample.monotonic_ns > previous_ns);
        assert(sample.simulated);
        previous_ns = sample.monotonic_ns;
    }
    assert(observations > 0);
}
int main(int argc, char** argv) {
    assert(argc == 2);
    Commands();
    ReconnectCommands();
    TransientIncompleteTolerance();
    UnconfiguredHardware();
    MasterLifecycle(1, 0);
    MasterLifecycle(3, 0);
    for (unsigned fault = 1; fault <= 8; ++fault) {
        MasterLifecycle(3, fault);
    }
    OperatorReenable();
    Application(argv[1]);
}
