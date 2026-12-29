/* SPDX-License-Identifier: Apache-2.0 */
#include "chassis_config.h"
#include "yaml_validation.hpp"
namespace dust_control::chassis {
ChassisConfig LoadChassisConfig(const std::string& file) {
    using dust_control::yaml_validation::ValidateKeys;
    const auto root = YAML::LoadFile(file);
    ValidateKeys(root,
                 {"actuator", "balance", "flight", "gas_spring", "hardware",
                  "jump", "mechanics", "safety", "schema_version", "stool",
                  "support_force_estimator", "vmc"},
                 {"motion_estimation"});
    ValidateKeys(root["mechanics"],
                 {"half_wheel_track_m", "joint_b_zero_offset_rad",
                  "joint_d_zero_offset_rad", "leg_geometry_m", "robot_mass_kg",
                  "wheel_radius_m", "wheel_reduction"});
    ValidateKeys(root["mechanics"]["leg_geometry_m"],
                 {"ab", "ad", "ag", "bc", "cd", "gh"});
    ValidateKeys(
        root["balance"],
        {"body_acceleration_limit_mps2", "max_body_speed_mps",
         "max_leg_length_m", "max_turn_wheel_speed_mps", "min_leg_length_m",
         "remote_deadband", "roll_compensation_force_limit_n",
         "roll_compensation_kp_n_per_rad", "theta_bias_deg",
         "turn_acceleration_limit_mps2", "turn_torque_limit_nm"},
        {"lqr", "single_support_roll_force_limit_n", "post_climb_leg_length_m", "gimbal_follow"});
    if (root["balance"]["lqr"]) {
        ValidateKeys(root["balance"]["lqr"],
                     {"roll_sign"});
    }
    if (const auto gf = root["balance"]["gimbal_follow"]) {
        ValidateKeys(gf, {},
                     {"yaw_zero_rad", "yaw_sign", "kp",
                      "max_yaw_rate_rad_s", "deadband_rad"});
    }
    ValidateKeys(root["stool"],
                 {"joint_position_kp", "joint_position_max_speed_rad_s",
                  "joint_speed_kp", "target_leg_length_m"});
    ValidateKeys(root["gas_spring"],
                 {"left_spring_force_n", "left_spring_upper_offset_m",
                  "right_spring_force_n", "right_spring_upper_offset_m",
                  "spring_lower_distance_m"},
                 {"spring_upper_along_ag_m",
                  "left_spring_stiffness_n_per_m",
                  "right_spring_stiffness_n_per_m",
                  "left_spring_reference_length_m",
                  "right_spring_reference_length_m"});
    ValidateKeys(root["support_force_estimator"], {"wheel_mass_kg"});
    ValidateKeys(root["flight"], {"airborne_push_force_n"},
                 {"liftoff_min_leg_length_m", "liftoff_max_leg_length_m",
                  "single_support_roll_enabled", "return_max_height_difference_m",
                  "roll_use_joint_torque_limit", "step_down_leg_coordination_enabled",
                  "return_requires_stable_landing"});
    ValidateKeys(root["jump"], {"thrust_torque_nm"},
                 {"thrust_exit_leg_length_m", "air_retract_leg_length_m", "landing_leg_length_m",
                  "air_retract_rate_tracking",
                  "thrust_pitch_wheel_feedforward_nm",
                  "stationary_thrust_pitch_wheel_feedforward_nm",
                  "precompress_speed_retention", "precompress_high_speed_retention",
                  "landing_pitch_feedback_scale",
                  "stationary_landing_pitch_feedback_scale",
                  "landing_support_weight_fraction", "landing_grounded_support_weight_fraction",
                  "touchdown_support_n", "landing_wheel_ramp_s",
                  "latch_position_at_takeoff", "landing_position_ramp_s",
                  "landing_neutral_deceleration_mps2"});
    ValidateKeys(root["vmc"],
                 {"force_limit_n", "integral_force_limit_n", "leg_length_kd",
                  "leg_length_ki", "leg_length_kp"});
    ValidateKeys(root["actuator"], {"joint_torque_limit_nm"});
    ValidateKeys(root["safety"], {"tilt_cutoff_deg"},
                 {"suspended_wheel_output_disabled"});
    ValidateKeys(root["hardware"], {"left", "right"});
    ValidateKeys(root["hardware"]["left"], {"leg_angle_offset_rad"});
    ValidateKeys(root["hardware"]["right"], {"leg_angle_offset_rad"});
    if (dust_control::yaml_validation::ParseUnsignedInteger(
            root["schema_version"], 2) != 2) {
        throw std::runtime_error("Unsupported chassis schema version");
    }
    ChassisConfig config;
    const auto flight = root["flight"];
    if (const auto difference = flight["return_max_height_difference_m"]) {
        config.flight_return_max_height_difference_m = difference.as<double>();
    }
    if (const auto stable = flight["return_requires_stable_landing"]) {
        config.flight_return_requires_stable_landing = stable.as<bool>();
    }
    if (const auto enabled = flight["single_support_roll_enabled"]) {
        config.flight_single_support_roll_enabled = enabled.as<bool>();
    }
    if (const auto enabled = flight["roll_use_joint_torque_limit"]) {
        config.flight_roll_use_joint_torque_limit = enabled.as<bool>();
    }
    if (const auto enabled = flight["step_down_leg_coordination_enabled"]) {
        config.flight_step_down_leg_coordination_enabled = enabled.as<bool>();
    }
    if (const auto minimum = flight["liftoff_min_leg_length_m"]) {
        config.liftoff_min_leg_length_m = minimum.as<double>();
    }
    if (const auto maximum = flight["liftoff_max_leg_length_m"]) {
        config.liftoff_max_leg_length_m = maximum.as<double>();
    }
    if (const auto node = root["motion_estimation"]) {
        ValidateKeys(
            node, {},
            {"forward_acceleration_axis", "forward_acceleration_sign",
             "forward_acceleration_fusion_enabled",
             "acceleration_max_yaw_rate_rad_s", "acceleration_process_noise",
             "bias_random_walk_psd", "wheel_speed_variance",
             "acceleration_variance", "contact"});
        if (node["forward_acceleration_axis"]) {
            config.forward_acceleration_axis =
                node["forward_acceleration_axis"].as<int>();
        }
        if (const auto enabled = node["forward_acceleration_fusion_enabled"]) {
            config.forward_acceleration_fusion_enabled = enabled.as<bool>();
        }
        const auto read = [](const YAML::Node& mapping, const char* key,
                             double& target) {
            if (mapping[key]) {
                target = mapping[key].as<double>();
            }
        };
        read(node, "forward_acceleration_sign",
             config.forward_acceleration_sign);
        read(node, "acceleration_max_yaw_rate_rad_s",
             config.acceleration_max_yaw_rate);
        auto& motion = config.motion_estimation;
        read(node, "acceleration_process_noise",
             motion.acceleration_process_noise);
        read(node, "bias_random_walk_psd", motion.bias_random_walk_psd);
        read(node, "wheel_speed_variance", motion.wheel_speed_variance);
        read(node, "acceleration_variance", motion.acceleration_variance);
        if (const auto contact = node["contact"]) {
            ValidateKeys(contact, {},
                         {"contact_off_fraction", "contact_on_fraction",
                          "contact_loss_delay_s"});
            auto& p = motion.contact;
            read(contact, "contact_off_fraction", p.contact_off_fraction);
            read(contact, "contact_on_fraction", p.contact_on_fraction);
            read(contact, "contact_loss_delay_s", p.contact_loss_delay_s);
        }
    }
    config.joint_b_zero_offset =
        root["mechanics"]["joint_b_zero_offset_rad"].as<double>();
    config.joint_d_zero_offset =
        root["mechanics"]["joint_d_zero_offset_rad"].as<double>();
    config.wheel_reduction = root["mechanics"]["wheel_reduction"].as<double>();
    config.wheel_radius = root["mechanics"]["wheel_radius_m"].as<double>();
    config.half_wheel_track =
        root["mechanics"]["half_wheel_track_m"].as<double>();
    config.robot_mass = root["mechanics"]["robot_mass_kg"].as<double>();
    config.theta_balance_bias_deg =
        root["balance"]["theta_bias_deg"].as<double>();
    if (root["balance"]["lqr"]) {
        const auto node = root["balance"]["lqr"];
        config.lqr_roll_sign = node["roll_sign"].as<double>();
    }
    if (const auto gf = root["balance"]["gimbal_follow"]) {
        if (gf["yaw_zero_rad"]) {
            config.gimbal_follow_yaw_zero_rad = gf["yaw_zero_rad"].as<double>();
        }
        if (gf["yaw_sign"]) {
            config.gimbal_follow_yaw_sign = gf["yaw_sign"].as<double>();
        }
        if (gf["kp"]) {
            config.gimbal_follow_kp = gf["kp"].as<double>();
        }
        if (gf["max_yaw_rate_rad_s"]) {
            config.gimbal_follow_max_yaw_rate = gf["max_yaw_rate_rad_s"].as<double>();
        }
        if (gf["deadband_rad"]) {
            config.gimbal_follow_deadband_rad = gf["deadband_rad"].as<double>();
        }
    }
    config.remote_deadband = root["balance"]["remote_deadband"].as<double>();
    config.min_commanded_leg_length =
        root["balance"]["min_leg_length_m"].as<double>();
    config.max_commanded_leg_length =
        root["balance"]["max_leg_length_m"].as<double>();
    if (const auto length = root["balance"]["post_climb_leg_length_m"]) {
        config.post_climb_leg_length = length.as<double>();
    }
    config.max_body_speed = root["balance"]["max_body_speed_mps"].as<double>();
    config.body_acceleration_limit =
        root["balance"]["body_acceleration_limit_mps2"].as<double>();
    config.max_turn_wheel_speed =
        root["balance"]["max_turn_wheel_speed_mps"].as<double>();
    config.turn_acceleration_limit =
        root["balance"]["turn_acceleration_limit_mps2"].as<double>();
    config.turn_torque_limit =
        root["balance"]["turn_torque_limit_nm"].as<double>();
    config.roll_compensation_kp =
        root["balance"]["roll_compensation_kp_n_per_rad"].as<double>();
    config.roll_compensation_force_limit =
        root["balance"]["roll_compensation_force_limit_n"].as<double>();
    if (const auto limit = root["balance"]["single_support_roll_force_limit_n"]) {
        config.single_support_roll_force_limit = limit.as<double>();
    }
    config.joint_torque_limit =
        root["actuator"]["joint_torque_limit_nm"].as<double>();
    config.tilt_cutoff_deg = root["safety"]["tilt_cutoff_deg"].as<double>();
    if (const auto value = root["safety"]["suspended_wheel_output_disabled"]) {
        config.suspended_wheel_output_disabled = value.as<bool>();
    }
    config.length_ab = root["mechanics"]["leg_geometry_m"]["ab"].as<double>();
    config.length_bc = root["mechanics"]["leg_geometry_m"]["bc"].as<double>();
    config.length_cd = root["mechanics"]["leg_geometry_m"]["cd"].as<double>();
    config.length_ad = root["mechanics"]["leg_geometry_m"]["ad"].as<double>();
    config.length_ag = root["mechanics"]["leg_geometry_m"]["ag"].as<double>();
    config.length_gh = root["mechanics"]["leg_geometry_m"]["gh"].as<double>();
    config.default_leg_length =
        root["stool"]["target_leg_length_m"].as<double>();
    config.joint_position_kp = root["stool"]["joint_position_kp"].as<double>();
    config.joint_position_max_speed =
        root["stool"]["joint_position_max_speed_rad_s"].as<double>();
    config.joint_speed_kp = root["stool"]["joint_speed_kp"].as<double>();
    config.gas_spring_left_force =
        root["gas_spring"]["left_spring_force_n"].as<double>();
    config.gas_spring_right_force =
        root["gas_spring"]["right_spring_force_n"].as<double>();
    if (const auto k = root["gas_spring"]["left_spring_stiffness_n_per_m"]) {
        config.gas_spring_left_stiffness = k.as<double>();
    }
    if (const auto k = root["gas_spring"]["right_spring_stiffness_n_per_m"]) {
        config.gas_spring_right_stiffness = k.as<double>();
    }
    if (const auto ref =
            root["gas_spring"]["left_spring_reference_length_m"]) {
        config.gas_spring_left_reference_length = ref.as<double>();
    }
    if (const auto ref =
            root["gas_spring"]["right_spring_reference_length_m"]) {
        config.gas_spring_right_reference_length = ref.as<double>();
    }
    // 旧配置把上铰点约束在过 A 的法线上，保留其几何。
    if (const auto upper_along_ag = root["gas_spring"]["spring_upper_along_ag_m"]) {
        config.gas_spring_upper_along_ag = upper_along_ag.as<double>();
    } else {
        config.gas_spring_upper_along_ag = 0.0;
    }
    config.gas_spring_left_upper_offset =
        root["gas_spring"]["left_spring_upper_offset_m"].as<double>();
    config.gas_spring_right_upper_offset =
        root["gas_spring"]["right_spring_upper_offset_m"].as<double>();
    config.gas_spring_lower_distance =
        root["gas_spring"]["spring_lower_distance_m"].as<double>();
    config.support_wheel_mass =
        root["support_force_estimator"]["wheel_mass_kg"].as<double>();
    config.flight_airborne_push_force =
        root["flight"]["airborne_push_force_n"].as<double>();
    config.jump_thrust_torque = root["jump"]["thrust_torque_nm"].as<double>();
    if (const auto exit_length = root["jump"]["thrust_exit_leg_length_m"]) {
        config.jump_thrust_exit_leg_length = exit_length.as<double>();
    }
    if (const auto retract_length = root["jump"]["air_retract_leg_length_m"]) {
        config.jump_air_retract_leg_length = retract_length.as<double>();
    }
    if (const auto landing_length = root["jump"]["landing_leg_length_m"]) {
        config.jump_landing_leg_length = landing_length.as<double>();
    }
    if (const auto feedforward = root["jump"]["thrust_pitch_wheel_feedforward_nm"]) {
        config.jump_thrust_pitch_wheel_feedforward_nm = feedforward.as<double>();
    }
    if (const auto feedforward = root["jump"]["stationary_thrust_pitch_wheel_feedforward_nm"]) {
        config.jump_stationary_thrust_pitch_wheel_feedforward_nm = feedforward.as<double>();
    }
    if (const auto tracking = root["jump"]["air_retract_rate_tracking"]) {
        config.jump_air_retract_rate_tracking = tracking.as<double>();
    }
    if (const auto retention = root["jump"]["precompress_speed_retention"]) {
        config.jump_precompress_speed_retention = retention.as<double>();
    }
    if (const auto retention = root["jump"]["precompress_high_speed_retention"]) {
        config.jump_precompress_high_speed_retention = retention.as<double>();
    }
    if (const auto scale = root["jump"]["landing_pitch_feedback_scale"]) {
        config.jump_landing_pitch_feedback_scale = scale.as<double>();
    }
    if (const auto scale = root["jump"]["stationary_landing_pitch_feedback_scale"]) {
        config.jump_stationary_landing_pitch_feedback_scale = scale.as<double>();
    }
    if (const auto support = root["jump"]["landing_support_weight_fraction"]) {
        config.jump_landing_support_weight_fraction = support.as<double>();
    }
    if (const auto support = root["jump"]["landing_grounded_support_weight_fraction"]) {
        config.jump_landing_grounded_support_weight_fraction = support.as<double>();
    }
    if (const auto latch = root["jump"]["latch_position_at_takeoff"]) {
        config.jump_latch_position_at_takeoff = latch.as<bool>();
    }
    if (const auto deceleration = root["jump"]["landing_neutral_deceleration_mps2"]) {
        config.jump_landing_neutral_deceleration_mps2 = deceleration.as<double>();
    }
    if (const auto ramp = root["jump"]["landing_position_ramp_s"]) {
        config.jump_landing_position_ramp_s = ramp.as<double>();
    }
    if (const auto ramp = root["jump"]["landing_wheel_ramp_s"]) {
        config.jump_landing_wheel_ramp_s = ramp.as<double>();
    }
    if (const auto support = root["jump"]["touchdown_support_n"]) {
        config.jump_touchdown_support_n = support.as<double>();
    }
    config.leg_length_kp = root["vmc"]["leg_length_kp"].as<double>();
    config.leg_length_ki = root["vmc"]["leg_length_ki"].as<double>();
    config.leg_length_kd = root["vmc"]["leg_length_kd"].as<double>();
    config.integral_force_limit =
        root["vmc"]["integral_force_limit_n"].as<double>();
    config.force_limit = root["vmc"]["force_limit_n"].as<double>();
    config.left_leg_angle_offset =
        root["hardware"]["left"]["leg_angle_offset_rad"].as<double>();
    config.right_leg_angle_offset =
        root["hardware"]["right"]["leg_angle_offset_rad"].as<double>();
    ValidateChassisConfig(config);
    return config;
}
}  // namespace dust_control::chassis
