#pragma once
#include "shift_types.h"
#include "config.h"
#include "input_device.h"
#include "time_source.h"
#include "shift_quality.h"
#include <chrono>
#include <functional>
#include <vector>

namespace ecodrive
{

class CoastingController;
class AdaptiveLearner;
class TripTracker;

class Shifter
{
public:
    Shifter() = default;

    // Called on the engine-off -> engine-running transition. This enables
    // one bounded correction toward the game-selected startup gear without
    // making the session launch preference act as a rolling-speed target.
    void begin_startup_launch_selection() noexcept
    {
        startup_launch_selection_pending_ = true;
    }
    void set_time_source(std::shared_ptr<const TimeSource> time_source)
    {
        time_source_ = time_source ? time_source : default_time_source();
    }

    void on_rpm_tick(float elapsed_updates = 1.0f);

    void on_speed_sample(
        float new_speed,
        float delta,
        float throttle,
        float current_cruise,
        int current_gear,
        float current_rpm,
        const Config& config,
        AdaptiveLearner& learner,
        const std::function<void(const char*)>& logger,
        float elapsed_updates = 1.0f,
        float engine_rpm_limit = 2300.0f,
        const PowertrainContext& context = {});

    void on_brake_sample(float brake, const Config& config, float elapsed_updates = 1.0f);

    void on_cruise_changed(
        float old_cruise,
        float new_cruise,
        const Config& config,
        const std::function<void(const char*)>& logger);

    void update_automatic_shifter(
        InputDevice& input,
        int g,
        float r,
        float s,
        float speed_delta,
        float t,
        float clutch,
        bool cruise,
        float cruise_target,
        bool throttle_active,
        int minimum_gear,
        bool minimum_gear_locked,
        int effective_max_gear,
        const Config& config,
        CoastingController& coasting,
        AdaptiveLearner& learner,
        const std::function<void(const char*)>& logger,
        const PowertrainContext& context = {},
        float elapsed_updates = 1.0f,
        float driver_clutch_input = -1.0f,
        int selected_start_gear = 0,
        float driver_throttle = -1.0f,
        bool driver_throttle_available = false);

    void on_gear_update(
        InputDevice& input,
        int g,
        int previous_gear,
        int effective_max_gear,
        const Config& config,
        CoastingController& coasting,
        AdaptiveLearner& learner,
        TripTracker& tracker,
        const std::function<void(const char*)>& logger,
        float elapsed_updates = 1.0f,
        float current_speed = 0.0f,
        const PowertrainContext& context = {});

    void set_multi_shift_active(bool active, int start_gear, bool priority = false);
    void reset_shift_quality_learning();

    std::vector<ShiftQualityEvaluator::CompletedScore>
    take_completed_quality_scores()
    {
        std::vector<ShiftQualityEvaluator::CompletedScore> completed;
        completed.swap(completed_quality_scores_);
        return completed;
    }

    const std::string& last_trace_decision_code() const noexcept
    {
        return last_trace_decision_code_;
    }
    std::uint64_t trace_decision_sequence() const noexcept
    {
        return trace_decision_sequence_;
    }
    const std::string& last_trace_skip_rejection_code() const noexcept
    {
        return last_trace_skip_rejection_code_;
    }
    std::uint64_t trace_skip_rejection_sequence() const noexcept
    {
        return trace_skip_rejection_sequence_;
    }

    bool is_shift_in_progress() const
    {
        return shift_in_progress_;
    }

    void set_shift_in_progress(bool v)
    {
        shift_in_progress_ = v;
    }

    int requested_gear() const
    {
        return requested_gear_;
    }

    void set_requested_gear(int g)
    {
        requested_gear_ = g;
    }

    ShiftPurpose shift_purpose() const
    {
        return shift_purpose_;
    }

    void set_shift_purpose(ShiftPurpose p)
    {
        shift_purpose_ = p;
    }

    float shift_wait_updates() const
    {
        return shift_wait_updates_;
    }

    void set_shift_wait_updates(float u)
    {
        shift_wait_updates_ = u;
    }

    float post_shift_drive_grace_updates() const
    {
        return post_shift_drive_grace_updates_;
    }

    bool is_multi_shift_active() const
    {
        return multi_shift_active_;
    }

    int multi_shift_start_gear() const
    {
        return multi_shift_start_gear_;
    }

    void set_post_shift_drive_grace_updates(float u)
    {
        post_shift_drive_grace_updates_ = u;
    }

    bool is_brake_active() const;

    void reset();

private:
    bool update_cruise_target_reference(float cruise_target);
    void clear_cruise_economy_rejection_state();
    void reset_multi_upshift_burst_state();
    void record_trace_decision(const char* code);
    void record_trace_skip_rejection(const char* code);

    std::string last_trace_decision_code_;
    std::uint64_t trace_decision_sequence_ = 0;
    std::string last_trace_skip_rejection_code_;
    std::uint64_t trace_skip_rejection_sequence_ = 0;
    bool shift_in_progress_ = false;
    bool multi_shift_active_ = false;
    int multi_shift_start_gear_ = 0;
    bool multi_shift_priority_ = false;
    bool multi_upshift_burst_ = false;
    bool multi_upshift_burst_clutch_owned_ = false;
    bool multi_upshift_fallback_ = false;
    bool multi_upshift_fallback_step_queued_ = false;
    int multi_upshift_last_confirmed_gear_ = 0;
    unsigned multi_upshift_expected_pulses_ = 0;
    std::uint64_t multi_upshift_emitted_press_count_at_start_ = 0;
    int multi_upshift_waiting_target_ = 0;
    float multi_upshift_burst_drain_updates_ = 0.0f;
    float multi_upshift_log_cooldown_updates_ = 0.0f;
    int requested_gear_ = 0;
    ShiftPurpose shift_purpose_ = ShiftPurpose::none;
    float shift_wait_updates_ = 0.0f;
    float standstill_stable_updates_ = 0.0f;
    bool standstill_launch_correction_pending_ = false;
    // A continuous one-second service-brake hold requests recovery toward
    // the selected launch gear, including after brake release at a stop.
    bool brake_launch_gear_pending_ = false;
    float brake_held_updates_ = 0.0f;
    bool brake_downshift_step_pending_ = false;
    bool standstill_neutral_seen_ = false;
    int standstill_launch_gear_ = 0;
    float standstill_launch_grace_updates_ = 0.0f;
    // A Neutral readback during a plugin downshift is treated as a
    // transmission transition for the normal two-second shift window.
    bool brake_downshift_ratio_warning_active_ = false;
    bool brake_neutral_readback_pending_ = false;
    int brake_neutral_last_forward_gear_ = 0;
    float brake_neutral_readback_updates_ = 0.0f;
    bool startup_launch_selection_pending_ = false;
    // Once managed Neutral coasting has restored at crawl speed, preserve its
    // speed-matched gear until the vehicle moves clear of the launch zone.
    bool neutral_coast_launch_suppressed_ = false;

    std::chrono::steady_clock::time_point last_automatic_shift_time_{};



    float brake_downshift_cooldown_updates_ = 0.0f;
    float load_downshift_cooldown_updates_ = 0.0f;
    float retarder_downshift_cooldown_updates_ = 0.0f;
    float load_downshift_upshift_block_updates_ = 0.0f;


    float brake_active_updates_ = 0.0f;

    // FIX: store actual brake value for correct logging.

    // Shared history for the ordinary and early sustained-load downshift.
    float load_downshift_stable_updates_ = 0.0f;
    float load_downshift_reference_speed_ = 0.0f;
    float load_downshift_recovery_speed_gain_ = 0.0f;
    float normal_downshift_stable_updates_ = 0.0f;

    float cruise_economy_cooldown_updates_ = 0.0f;
    float post_neutral_hold_log_updates_ = 0.0f;
    bool post_neutral_hold_logged_ = false;
    float cruise_reference_target_speed_ = 0.0f;
    int cruise_blocked_upshift_gear_ = 0;
    float cruise_blocked_target_speed_ = 0.0f;
    float cruise_block_updates_ = 0.0f;

    float cruise_shift_start_speed_ = 0.0f;
    int cruise_shift_from_gear_ = 0;
    float cruise_shift_start_target_speed_ = 0.0f;
    float cruise_shift_start_throttle_ = 0.0f;
    float cruise_shift_start_rpm_ = 0.0f;
    float cruise_shift_start_grade_ = 0.0f;
    float cruise_shift_start_cargo_mass_kg_ = 0.0f;
    float cruise_shift_start_driver_throttle_ = -1.0f;
    bool cruise_shift_start_driver_throttle_available_ = false;
    int cruise_shift_start_retarder_level_ = 0;
    bool cruise_shift_start_motor_brake_active_ = false;

    // Block cruise-economy upshifts while road speed is persistently falling.
    // Flat speed is not recovery: require a sustained positive trend and
    // material net speed gain before clearing the hold.
    float cruise_speed_loss_updates_ = 0.0f;
    float cruise_speed_recovery_updates_ = 0.0f;
    float cruise_speed_recovery_gain_mps_ = 0.0f;
    bool cruise_speed_loss_hold_ = false;
    float uphill_bad_upshift_cooldown_updates_ = 0.0f;

    float post_shift_drive_grace_updates_ = 0.0f;
    float last_brake_sample_ = 0.0f;
    float last_effective_clutch_ = 0.0f;
    float last_engine_rpm_ = 0.0f;
    float last_driver_clutch_input_ = -1.0f;
    int last_quality_guidance_from_gear_ = 0;
    int last_quality_guidance_to_gear_ = 0;
    int last_quality_guidance_nudge_rpm_ = 0;
    ShiftQualityEvaluator shift_quality_evaluator_{};
    std::vector<ShiftQualityEvaluator::CompletedScore> completed_quality_scores_;
    std::shared_ptr<const TimeSource> time_source_ = default_time_source();
};

}