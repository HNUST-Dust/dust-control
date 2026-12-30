/* SPDX-License-Identifier: Apache-2.0 */
#include "dust_control.hpp"

#include "gimbal/vision_shm_port.hpp"

#include <algorithm>
#include <filesystem>
#include <iostream>
#include <memory>
#include <stdexcept>

namespace dust_control::app {
namespace {

bool CopyAuxFeedback(const host::EthercatSession* session, uint8_t bus,
                     uint16_t id, gimbal::RawCanFrame& out) {
    if (!session) {
        return false;
    }
    const auto snapshot = session->aux_can_feedback();
    for (size_t i = 0; i < snapshot.count && i < snapshot.frames.size(); ++i) {
        const auto& frame = snapshot.frames[i];
        if (frame.valid && frame.bus == bus && frame.id == id) {
            out.bus = frame.bus;
            out.id = frame.id;
            out.bytes = frame.bytes;
            out.sample_us = frame.sample_us;
            out.sequence = frame.sequence;
            out.valid = true;
            return true;
        }
    }
    return false;
}

class EthercatGimbalCanPort final : public gimbal::GimbalCanPort {
   public:
    EthercatGimbalCanPort(host::EthercatSession* dta1,
                          host::EthercatSession* dta2)
        : dta1_(dta1), dta2_(dta2) {}
    bool ReadPitchFeedback(gimbal::RawCanFrame& out) const override {
        return CopyAuxFeedback(dta1_, 0, 0x014, out);
    }
    bool ReadYawFeedback(gimbal::RawCanFrame& out) const override {
        return CopyAuxFeedback(dta2_, 2, 0x015, out);
    }
    bool ReadFrictionLeftFeedback(gimbal::RawCanFrame& out) const override {
        return CopyAuxFeedback(dta1_, 0, 0x201, out);
    }
    bool ReadFrictionRightFeedback(gimbal::RawCanFrame& out) const override {
        return CopyAuxFeedback(dta1_, 0, 0x202, out);
    }
    bool ReadFeederFeedback(gimbal::RawCanFrame& out) const override {
        return CopyAuxFeedback(dta2_, 2, 0x201, out);
    }
    bool SendPitchCommand(const std::array<uint8_t, 8>& bytes,
                          uint64_t now_ns) override {
        return dta1_ && dta1_->SetAuxCanCommand(0, 0x004, bytes, now_ns);
    }
    bool SendYawCommand(const std::array<uint8_t, 8>& bytes,
                        uint64_t now_ns) override {
        return dta2_ && dta2_->SetAuxCanCommand(2, 0x005, bytes, now_ns);
    }
    bool SendFrictionCommand(const std::array<uint8_t, 8>& bytes,
                             uint64_t now_ns) override {
        return dta1_ && dta1_->SetAuxCanCommand(0, 0x200, bytes, now_ns);
    }
    bool SendFeederCommand(const std::array<uint8_t, 8>& bytes,
                           uint64_t now_ns) override {
        return dta2_ && dta2_->SetAuxCanCommand(2, 0x200, bytes, now_ns);
    }
    void ClearCommands() override {
        if (dta1_) {
            dta1_->ClearAuxCanCommands();
        }
        if (dta2_) {
            dta2_->ClearAuxCanCommands();
        }
    }

   private:
    host::EthercatSession* dta1_ = nullptr;
    host::EthercatSession* dta2_ = nullptr;
};

class EthercatVt03Port final : public ui::Vt03Port {
   public:
    explicit EthercatVt03Port(host::EthercatSession* dta1) : dta1_(dta1) {}
    bool TakeRx(ui::Vt03Frame& out) override {
        if (!dta1_) {
            return false;
        }
        host::Vt03Packet pkt{};
        if (!dta1_->TakeVt03Rx(pkt)) {
            return false;
        }
        out.sequence = pkt.sequence;
        out.capture_us = pkt.capture_us;
        out.receive_us = pkt.receive_us;
        out.length = pkt.length;
        out.discontinuity = pkt.discontinuity;
        out.data = pkt.data;
        return true;
    }
    bool QueueTx(std::span<const uint8_t> bytes) override {
        return dta1_ && dta1_->QueueVt03Tx(bytes);
    }
    ui::Vt03LinkState ReadTxStatus() const override {
        ui::Vt03LinkState out{};
        if (!dta1_) {
            return out;
        }
        const auto st = dta1_->vt03_tx_state();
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
    host::EthercatSession* dta1_ = nullptr;
};

}  // namespace

DustControl::DustControl(const std::string& config_directory)
    : DustControl(
          LoadDustControlConfig(
              (std::filesystem::path(config_directory) / "dust_control.yaml")
                  .string()),
          config_directory) {}
DustControl::DustControl(DustControlConfig config,
                         const std::string& config_directory)
    : config_(std::move(config)) {
    ValidateDustControlConfig(config_);
    const std::filesystem::path directory(config_directory);
    if (!directory.empty()) {
        if (config_.chassis.enabled) {
            chassis_config_ = dust_control::chassis::LoadChassisConfig(
                (directory / "chassis_params.yaml").string());
            remote_ = devices::LoadRemoteConfig(
                (directory / "sensors_params.yaml").string());
        }
        imu_ = devices::LoadImuConfig(
            (directory / "sensors_params.yaml").string());
    }
    // 配置先完整加载；此处不申请主站或启动线程。
    if (config_.chassis.enabled) {
        chassis_motors_ = devices::LoadMotorConfig(
            (directory / config_.motors_file).string());
        if (!std::all_of(chassis_motors_.present.begin(),
                         chassis_motors_.present.end(),
                         [](bool value) { return value; })) {
            throw std::invalid_argument(
                "Chassis requires all six named motors");
        }
        for (const auto& owner : chassis_motors_.adapters) {
            if (!config_.pdo.adapters.contains(owner)) {
                throw std::invalid_argument("Unknown motor adapter: " + owner);
            }
            if (!motor_configs_.contains(owner)) {
                motor_configs_.emplace(owner, devices::MotorConfigForAdapter(
                                                  chassis_motors_, owner));
            }
        }
        const auto imu_adapter = !config_.chassis.imu_adapter.empty()
                                     ? config_.chassis.imu_adapter
                                     : config_.chassis.adapter;
        if (!motor_configs_.contains(imu_adapter)) {
            throw std::invalid_argument(
                "Chassis IMU adapter requires a real CAN producer");
        }
    }
    if (!directory.empty()) {
        std::cout << "Configuration loaded: " << directory.string()
                  << std::endl;
    }
}
DustControl::~DustControl() {
    Stop();
}
void DustControl::Start() {
    if (started_ || stopped_) {
        throw std::logic_error("DustControl cannot be restarted");
    }
    started_ = true;
    try {
        CreateAdapters();
        CreateChassis();
        CreateGimbal();
        CreateUi();
        // 先启动底盘；每板就绪后立即收到安全输出，全部成功前禁止使能。
        if (chassis_) {
            chassis_->Start();
        }
        StartAdapters();
        StartModulesFor("");
        if (finished()) {
            throw std::runtime_error("Module startup failed: " + error());
        }
        startup_ready_ = true;
    } catch (...) {
        Stop();
        throw;
    }
}
void DustControl::CreateAdapters() {
    if (config_.execution.simulate) {
        return;
    }
    auto thread = config_.ethercat_thread;
    thread.realtime = config_.execution.realtime;
    master_ = std::make_unique<ethercat::EthercatMaster>(
        config_.pdo, thread, ethercat::CreateIghTransport(), 8U);
    const auto layout = ethercat::BuildPdoLayout(config_.pdo);
    for (const auto& [name, adapter] : config_.pdo.adapters) {
        (void)adapter;
        const auto motors = motor_configs_.find(name);
        auto session = std::make_unique<host::EthercatSession>(
            layout.adapters.at(name), motors != motor_configs_.end()
                                          ? motors->second
                                          : devices::MotorConfig{});
        master_->Attach(name, *session);
        adapters_.try_emplace(name, std::move(session));
    }
}

void DustControl::CreateChassis() {
    if (config_.chassis.enabled) {
        const auto& motors = chassis_motors_;
        chassis::ChassisRuntimeOptions control;
        control.thread = config_.chassis.thread;
        control.thread.realtime = config_.execution.realtime;
        control.enable_output = config_.execution.enable_output;
        control.startup_ready = &startup_ready_;
        chassis::ChassisDevices devices;
        const auto remote_adapter = !config_.chassis.remote_adapter.empty()
                                        ? config_.chassis.remote_adapter
                                        : config_.chassis.adapter;
        const auto imu_adapter = !config_.chassis.imu_adapter.empty()
                                     ? config_.chassis.imu_adapter
                                     : config_.chassis.adapter;
        if (auto* bus = SessionFor(remote_adapter)) {
            devices.remote = &bus->wfly_sbus_decoder();
        }
        if (auto* bus = SessionFor(imu_adapter)) {
            devices.imu = &bus->hi91_imu();
        }
        for (const auto& [name, config] : motor_configs_) {
            if (auto* bus = SessionFor(name)) {
                if (std::any_of(config.present.begin(), config.present.end(),
                                [](bool value) { return value; })) {
                    devices.motor_adapters.push_back(
                        {name, &bus->motor_decoder(), &bus->transmitter(),
                         config, &adapters_.at(name).started,
                         &bus->motor_encoder()});
                }
            }
        }
        devices.read_gimbal_yaw = [this]() -> chassis::GimbalYawObservation {
            if (!gimbal_) {
                return {};
            }
            const auto st = gimbal_->state();
            return {true, st.yaw.fresh && st.yaw.feedback.valid,
                    st.yaw.feedback.position_rad};
        };
        chassis_ = std::make_unique<chassis::ChassisRuntime>(
            control, motors,
            dust_control::chassis::InputDeadlines{
                motors.freshness_us, imu_.freshness_us, remote_.freshness_us},
            std::move(devices), chassis_config_);
    }
}

void DustControl::CreateGimbal() {
    if (!config_.gimbal.enabled) {
        return;
    }
    gimbal::GimbalRuntimeOptions options;
    options.thread = config_.gimbal.thread;
    options.thread.realtime = config_.execution.realtime;
    options.enable_output = config_.execution.enable_output;
    options.startup_ready = &startup_ready_;

    host::EthercatSession* dta1 = nullptr;
    host::EthercatSession* dta2 = nullptr;
    if (auto* bound = SessionFor(config_.gimbal.adapter);
        bound && bound->protocol() == ethercat::AdapterProtocol::kDta1) {
        dta1 = bound;
    }
    for (auto& [name, entry] : adapters_) {
        (void)name;
        if (!dta1 &&
            entry.session->protocol() == ethercat::AdapterProtocol::kDta1) {
            dta1 = entry.session.get();
        }
        if (!dta2 &&
            entry.session->protocol() == ethercat::AdapterProtocol::kDta2) {
            dta2 = entry.session.get();
        }
    }

    gimbal::GimbalDevices devices;
    if (!config_.execution.simulate && !config_.gimbal.imu_device.empty()) {
        // Pin HI91 serial reader to CPU 5 (Core 1, same physical core as xHCI IRQ 147,
        // isolated from EtherCAT on Core 3 = CPU 3/7).
        gimbal_imu_reader_ = std::make_unique<devices::Hi91SerialReader>(
            config_.gimbal.imu_device, config_.gimbal.imu_baud, 5);
        if (gimbal_imu_reader_->Start()) {
            devices.gimbal_imu = &gimbal_imu_reader_->imu();
            std::cout << "Gimbal HI91 IMU ready: " << config_.gimbal.imu_device
                      << " @" << config_.gimbal.imu_baud << std::endl;
        } else {
            std::cerr << "Warning: gimbal HI91 IMU unavailable ("
                      << gimbal_imu_reader_->error()
                      << "); pitch/yaw LQI will remain disabled" << std::endl;
            gimbal_imu_reader_.reset();
        }
    }
    if (dta1 || dta2) {
        devices.can_port = std::make_shared<EthercatGimbalCanPort>(dta1, dta2);
        if (dta1) {
            devices.onboard_imu = &dta1->onboard_imu();
            devices.remote = &dta1->wfly_sbus_decoder();
        }
    }
    devices.read_recovery_directive =
        [this]() -> gimbal::GimbalRecoveryDirective {
            if (!chassis_) {
                return {};
            }
            return {static_cast<gimbal::GimbalRecoveryAlignMode>(
                        chassis_->gimbal_recovery_mode()),
                    chassis_config_.gimbal_follow_yaw_zero_rad,
                    chassis_config_.gimbal_follow_yaw_sign};
        };
    if (!config_.execution.simulate && !config_.gimbal.vision_shm_name.empty()) {
        try {
            devices.vision_port = std::make_shared<gimbal::ShmVisionPort>(
                config_.gimbal.vision_shm_name);
            std::cout << "Gimbal vision shared memory ready: "
                      << config_.gimbal.vision_shm_name << std::endl;
        } catch (const std::exception& exception) {
            std::cerr << "Warning: gimbal vision shared memory unavailable ("
                      << exception.what()
                      << "); vision auto-aim will remain disabled" << std::endl;
        }
    }
    gimbal_ = std::make_unique<gimbal::GimbalRuntime>(options,
                                                      std::move(devices));
}

void DustControl::CreateUi() {
    if (!config_.ui.enabled) {
        return;
    }
    auto thread = config_.ui.thread;
    thread.realtime = config_.execution.realtime;
    std::shared_ptr<ui::Vt03Port> vt03_port;
    if (auto* bus = SessionFor(config_.ui.adapter);
        bus && bus->protocol() == ethercat::AdapterProtocol::kDta1) {
        vt03_port = std::make_shared<EthercatVt03Port>(bus);
    }
    ui_ = std::make_unique<ui::UiRuntime>(thread, std::move(vt03_port));
}

void DustControl::StartAdapters() {
    if (master_ && !master_->Start()) {
        throw std::runtime_error("EtherCAT startup: " + master_->error());
    }
    for (auto& [name, adapter] : adapters_) {
        adapter.started = true;
        std::cout << "EtherCAT adapter " << name << " ready" << std::endl;
    }
    for (const auto& [name, config] : config_.pdo.adapters) {
        (void)config;
        StartModulesFor(name);
    }
}

void DustControl::StartModulesFor(const std::string& adapter) {
    if (gimbal_ && config_.gimbal.adapter == adapter) {
        gimbal_->Start();
    }
    if (ui_ && config_.ui.adapter == adapter) {
        ui_->Start();
    }
}

dust_control::host::EthercatSession* DustControl::SessionFor(
    const std::string& name) {
    const auto found = adapters_.find(name);
    return found == adapters_.end() ? nullptr : found->second.session.get();
}

void DustControl::Stop() {
    startup_ready_ = false;
    // 所有借用者先退出，之后再回收各板的发送与事件线程。
    if (chassis_) {
        chassis_->Stop();
    }
    if (gimbal_) {
        gimbal_->Stop();
    }
    if (gimbal_imu_reader_) {
        gimbal_imu_reader_->Stop();
    }
    if (ui_) {
        ui_->Stop();
    }
    if (master_) {
        master_->Stop();
    }
    stopped_ = true;
}
bool DustControl::finished() const {
    if (stopped_ || (chassis_ && chassis_->finished()) ||
        (gimbal_ && gimbal_->finished()) || (ui_ && ui_->finished())) {
        return true;
    }
    if (master_ && !master_->healthy()) {
        return true;
    }
    for (const auto& [name, adapter] : adapters_) {
        if (adapter.started && !adapter.session->healthy()) {
            return true;
        }
    }
    return false;
}
std::string DustControl::error() const {
    if (master_ && !master_->error().empty()) {
        return "EtherCAT: " + master_->error();
    }
    if (chassis_ && chassis_->finished() && !chassis_->error().empty()) {
        return "chassis: " + chassis_->error();
    }
    if (gimbal_ && gimbal_->finished() && !gimbal_->error().empty()) {
        return "gimbal: " + gimbal_->error();
    }
    if (ui_ && ui_->finished() && !ui_->error().empty()) {
        return "ui: " + ui_->error();
    }
    for (const auto& [name, adapter] : adapters_) {
        if (const auto error = adapter.session->error(); !error.empty()) {
            return "Adapter " + name + ": " + error;
        }
    }
    return {};
}
chassis::ChassisRuntime& DustControl::chassis() {
    if (!chassis_) {
        throw std::logic_error("Chassis is disabled or not started");
    }
    return *chassis_;
}
gimbal::GimbalRuntime& DustControl::gimbal() {
    if (!gimbal_) {
        throw std::logic_error("Gimbal is disabled or not started");
    }
    return *gimbal_;
}
ui::UiRuntime& DustControl::ui() {
    if (!ui_) {
        throw std::logic_error("UI is disabled or not started");
    }
    return *ui_;
}
const dust_control::host::EthercatSession& DustControl::adapter(
    const std::string& name) const {
    return *adapters_.at(name).session;
}
}  // namespace dust_control::app
