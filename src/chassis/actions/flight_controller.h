/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include "chassis_config.h"
#include "chassis_types.h"

namespace dust_control::chassis {

enum class FlightPhase : uint8_t { kInit = 0U, kAir, kReturn, kFailed };

struct FlightControllerOutput {
    ChassisControlOutput control;
    FlightPhase phase = FlightPhase::kInit;
    SidePair<bool> touched_down;
    bool finished = false;
    bool failed = false;
};

struct FlightLandingControl {
    std::optional<double> leg_length;
    double pitch_feedback_scale = 0.0;
    std::optional<double> support_weight_fraction;
    std::optional<double> touchdown_support_n;
    std::optional<double> grounded_support_weight_fraction{};
};

class FlightController {
   public:
    explicit FlightController(ChassisConfig config = {}) : config_(config) {}
    void Reset();
    bool UpdateLiftoffDetection(
        const ChassisCycleInput &input,
        const ChassisSupportForceEstimate &support_force,
        bool detection_enabled);
    FlightControllerOutput Update(const ChassisCycleInput &input,
                                  bool confirm_touchdown_with_support,
                                  FlightLandingControl landing = {});
    bool CanReturnToBalance(const ChassisCycleInput &input) const;
    double liftoff_elapsed_s() const;
    FlightPhase phase() const {
        return phase_;
    }

    const SidePair<bool> &touched_down() const {
        return touched_down_;
    }

   private:
    void UpdateRollSupport(const ChassisCycleInput &input, double dt);
    bool HasValidReturnFeedback(const ChassisCycleInput &input) const;

    const ChassisConfig config_;
    FlightPhase phase_ = FlightPhase::kInit;
    SidePair<double> liftoff_elapsed_s_;
    double flight_elapsed_s_ = 0.0;
    double return_ready_elapsed_s_ = 0.0;
    SidePair<double> initial_leg_length_;
    SidePair<double> theta_reference_;
    SidePair<double> peak_extension_speed_;
    SidePair<double> touchdown_elapsed_s_;
    SidePair<bool> touchdown_candidate_;
    SidePair<double> touchdown_support_elapsed_s_;
    SidePair<double> re_liftoff_elapsed_s_;
    SidePair<double> roll_support_elapsed_s_;
    SidePair<double> balance_support_elapsed_s_;
    SidePair<bool> touched_down_;
    bool ground_recovery_pending_ = false;
    double recovered_support_elapsed_s_ = 0.0;
    std::optional<Side> step_down_support_side_;
    SidePair<double> step_down_length_reference_;
    double step_down_support_target_ = 0.0;
};

}  // namespace dust_control::chassis
