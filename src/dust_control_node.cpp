/* SPDX-License-Identifier: Apache-2.0 */
#include "dust_control_node.hpp"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <concurrency/realtime_loop.hpp>
#include <stdexcept>

#include "chassis_telemetry.hpp"

namespace dust_control::ros {
namespace {
constexpr double kStandardGravityMps2 = 9.80665;
constexpr auto kPublicationPeriod = std::chrono::milliseconds(1);
}  // namespace

DustControlNode::DustControlNode(const rclcpp::NodeOptions& options)
    : Node("dust_control", options) {
    // 所有 ROS 实体先于实时控制线程创建；回调不执行 EtherCAT 或电机操作。
    dust_control_ =
        std::make_unique<app::DustControl>(DeclareConfigurationDirectory());
    imu_publisher_ = create_publisher<sensor_msgs::msg::Imu>(
        "~/imu", rclcpp::SensorDataQoS());
    joints_publisher_ = create_publisher<sensor_msgs::msg::JointState>(
        "~/joint_states", rclcpp::SensorDataQoS());
    status_publisher_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
        "~/status", rclcpp::QoS(1));
    telemetry_publisher_ =
        create_publisher<dust_control::msg::ChassisTelemetry>(
            "~/chassis/telemetry", rclcpp::QoS(rclcpp::KeepLast(1))
                                       .best_effort()
                                       .durability_volatile());
    telemetry_samples_publisher_ =
        create_publisher<dust_control::msg::ChassisTelemetry>(
            "~/chassis/telemetry_samples", rclcpp::QoS(rclcpp::KeepLast(256))
                                               .best_effort()
                                               .durability_volatile());
    publication_timer_ = create_wall_timer(kPublicationPeriod,
                                           [this] { PublishObservations(); });
    auxiliary_timer_ = create_wall_timer(std::chrono::milliseconds(10), [this] {
        PublishAuxiliaryObservations();
    });
    lifecycle_timer_ = create_wall_timer(std::chrono::milliseconds(5),
                                         [this] { CheckModuleStatus(); });
    dust_control_->Start();
}

std::string DustControlNode::DeclareConfigurationDirectory() {
    const auto& overrides =
        get_node_parameters_interface()->get_parameter_overrides();
    for (const auto& [name, value] : overrides) {
        (void)value;
        if (name != "config_directory" && name != "use_sim_time") {
            throw std::invalid_argument("Unsupported startup parameter: " +
                                        name);
        }
    }
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    descriptor.description =
        "Directory containing dust_control.yaml and module configuration";
    const auto directory =
        declare_parameter<std::string>(
            "config_directory", (std::filesystem::current_path() / "config").string(), descriptor);
    if (directory.empty()) {
        throw std::invalid_argument("Missing config_directory");
    }
    return directory;
}

DustControlNode::~DustControlNode() {
    Stop();
}

void DustControlNode::Stop() {
    if (dust_control_) {
        dust_control_->Stop();
    }
}

std::string DustControlNode::runtime_error() const {
    return dust_control_ && dust_control_->finished() ? dust_control_->error()
                                                      : std::string{};
}

void DustControlNode::CheckModuleStatus() {
    const auto bus = dust_control_->ethercat_statistics();
    if (bus.pdo_loss_events != last_bus_statistics_.pdo_loss_events) {
        RCLCPP_WARN(get_logger(),
            "EtherCAT PDO lost: event=%llu incomplete_mask=%u nonoperational_mask=%u; reconnecting, output permission revoked",
            static_cast<unsigned long long>(bus.pdo_loss_events),
            bus.last_incomplete_mask, bus.last_nonoperational_mask);
    }
    if (bus.reconnect_attempts != last_bus_statistics_.reconnect_attempts) {
        RCLCPP_WARN(get_logger(), "EtherCAT reconnect attempt total=%llu",
                    static_cast<unsigned long long>(bus.reconnect_attempts));
    }
    if (bus.reconnect_successes != last_bus_statistics_.reconnect_successes) {
        RCLCPP_INFO(get_logger(),
            "EtherCAT communication recovered in %.1f ms; fresh feedback and remote disable/enable required",
            bus.last_recovery_duration_ns / 1e6);
    }
    last_bus_statistics_ = bus;
    if (dust_control_->finished()) {
        if (!dust_control_->error().empty()) {
            RCLCPP_ERROR(get_logger(), "%s", dust_control_->error().c_str());
        }
        rclcpp::shutdown(get_node_base_interface()->get_context());
    }
}

void DustControlNode::PublishObservations() {
    if (dust_control_->finished() ||
        !dust_control_->configuration().chassis.enabled) {
        return;
    }
    chassis::ChassisObservation sample;
    bool available = false;
    const bool record_samples =
        telemetry_samples_publisher_->get_subscription_count() > 0;
    // 限定消费次数，防止生产者持续写入时占满 ROS executor。
    for (size_t count = 0;
         count < chassis::ChassisObservationQueue::kCapacity &&
         dust_control_->chassis().TakeObservation(sample);
         ++count) {
        available = true;
        latest_observation_ = sample;
        have_observation_ = true;
        if (record_samples) {
            telemetry_samples_publisher_->publish(MakeChassisTelemetry(
                sample, now(), dust_control::realtime::MonotonicTimeNs()));
        }
    }
    // 空队列不重复发布新鲜样本；源停更时继续告知观测已经失效。
    const auto monotonic_ns = dust_control::realtime::MonotonicTimeNs();
    if (have_observation_ &&
        (available ||
         monotonic_ns - latest_observation_.monotonic_ns > 200000000)) {
        telemetry_publisher_->publish(
            MakeChassisTelemetry(latest_observation_, now(), monotonic_ns));
    }
}

void DustControlNode::PublishAuxiliaryObservations() {
    if (dust_control_->finished() || !have_observation_) {
        return;
    }
    const auto stamp = now();
    const auto monotonic_ns = dust_control::realtime::MonotonicTimeNs();
    if (monotonic_ns - last_status_ns_ >= 20000000) {
        PublishStatusReport(latest_observation_, stamp);
        last_status_ns_ = monotonic_ns;
    }
    PublishImuSample(latest_observation_.input, stamp);
    PublishJointStates(latest_observation_.input, stamp);
}

void DustControlNode::PublishStatusReport(
    const chassis::ChassisObservation& sample, const rclcpp::Time& stamp) {
    diagnostic_msgs::msg::DiagnosticArray status;
    status.header.stamp = stamp;
    diagnostic_msgs::msg::DiagnosticStatus diagnostic;
    diagnostic.name = get_fully_qualified_name();
    diagnostic.hardware_id =
        dust_control_->configuration().execution.simulate
            ? "simulation"
            : "ethercat:" + dust_control_->configuration().chassis.adapter;
    diagnostic.level = sample.input.feedback_valid && sample.input.imu_fresh &&
                               sample.input.remote_fresh
                           ? diagnostic_msgs::msg::DiagnosticStatus::OK
                           : diagnostic_msgs::msg::DiagnosticStatus::WARN;
    diagnostic.message =
        sample.simulated ? "offline simulation" : "control running";
    const auto append_value = [&diagnostic](const std::string& key,
                                            const std::string& text) {
        diagnostic_msgs::msg::KeyValue entry;
        entry.key = key;
        entry.value = text;
        diagnostic.values.push_back(std::move(entry));
    };
    append_value("control_state", std::to_string(unsigned(sample.state)));
    append_value("output_requested",
                 sample.input.requested_enable ? "true" : "false");
    append_value("motor_stale_mask",
                 std::to_string(sample.input.motor_stale_mask));
    append_value("imu_fresh", sample.input.imu_fresh ? "true" : "false");
    append_value("remote_fresh", sample.input.remote_fresh ? "true" : "false");
    append_value("missed_releases", std::to_string(sample.missed_releases));
    append_value("control_duration_ns",
                 std::to_string(sample.control_duration_ns));
    if (!sample.simulated) {
        const auto bus = dust_control_->ethercat_statistics();
        append_value("ethercat_connection_state", std::to_string(unsigned(bus.connection)));
        append_value("ethercat_pdo_loss_events", std::to_string(bus.pdo_loss_events));
        append_value("ethercat_reconnect_attempts", std::to_string(bus.reconnect_attempts));
        append_value("ethercat_reconnect_successes", std::to_string(bus.reconnect_successes));
        append_value("ethercat_last_loss_ns", std::to_string(bus.last_loss_ns));
        append_value("ethercat_last_recovery_duration_ns", std::to_string(bus.last_recovery_duration_ns));
        append_value("ethercat_last_incomplete_mask", std::to_string(bus.last_incomplete_mask));
        append_value("ethercat_last_nonoperational_mask", std::to_string(bus.last_nonoperational_mask));
        if (bus.connection == ethercat::ConnectionState::kReconnecting) {
            diagnostic.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
            diagnostic.message = "EtherCAT reconnecting; operator re-enable required";
        }
    }
    status.status.push_back(std::move(diagnostic));
    status_publisher_->publish(status);
}

void DustControlNode::PublishImuSample(
    const dust_control::chassis::ChassisCycleInput& input,
    const rclcpp::Time& stamp) {
    if (input.imu_fresh && input.imu.sequence != last_imu_sequence_) {
        const auto monotonic_us =
            dust_control::realtime::MonotonicTimeNs() / 1000;
        const auto sample_us = input.imu.precise_timestamp_us;
        const auto age_ns = monotonic_us >= sample_us
                                ? (monotonic_us - sample_us) * 1000
                                : UINT64_MAX;
        // ROS 仿真时钟尚未启动或回退到零时，不构造负时间戳。
        if (age_ns <= uint64_t(stamp.nanoseconds())) {
            sensor_msgs::msg::Imu imu;
            imu.header.stamp =
                stamp - rclcpp::Duration::from_nanoseconds(int64_t(age_ns));
            imu.header.frame_id = "hi91_link";
            // 未提供验证过的 HI91 到 base_link 变换，不发布机体姿态四元数。
            imu.orientation_covariance[0] = -1;
            imu.angular_velocity.x = input.imu.pitch_rate_rad_s;
            imu.angular_velocity.y = input.imu.roll_rate_rad_s;
            imu.angular_velocity.z = input.imu.yaw_rate_rad_s;
            imu.linear_acceleration.x =
                input.imu.accel_g[0] * kStandardGravityMps2;
            imu.linear_acceleration.y =
                input.imu.accel_g[1] * kStandardGravityMps2;
            imu.linear_acceleration.z =
                input.imu.accel_g[2] * kStandardGravityMps2;
            imu_publisher_->publish(imu);
            last_imu_sequence_ = input.imu.sequence;
        }
    }
}

void DustControlNode::PublishJointStates(
    const dust_control::chassis::ChassisCycleInput& input,
    const rclcpp::Time& stamp) {
    if (input.feedback_valid) {
        sensor_msgs::msg::JointState joints;
        joints.header.stamp = stamp;
        joints.name = {"left_joint_b", "left_joint_d", "right_joint_b",
                       "right_joint_d"};
        joints.position = {
            input.joint_position.left.b, input.joint_position.left.d,
            input.joint_position.right.b, input.joint_position.right.d};
        joints.velocity = {
            input.joint_velocity.left.b, input.joint_velocity.left.d,
            input.joint_velocity.right.b, input.joint_velocity.right.d};
        joints.effort = {input.joint_torque_feedback.left.b,
                         input.joint_torque_feedback.left.d,
                         input.joint_torque_feedback.right.b,
                         input.joint_torque_feedback.right.d};
        joints_publisher_->publish(joints);
    }
}
}  // namespace dust_control::ros
