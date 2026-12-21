#pragma once
#include "shift_types.h"
#include "config.h"
#include "input_device.h"
#include <cstdint>
#include <functional>
#include <string>

namespace ecodrive
{

class CoastingController
{
public:
    CoastingController() = default;

    void on_throttle_sample(
        float sim_throttle,
        float driver_throttle,
        int current_gear,
        bool shift_in_progress,
        const Config& config,
        float elapsed_updates = 1.0f);

    bool should_start_coasting(
        bool manual_driver_wants_drive,
        float grace_updates,
        bool brake_active,
        float sim_throttle,
        int current_gear,
        float current_speed,
        const Config& config,
        const PowertrainContext& context = {},
        bool cruise_active = false) const;

    bool start_coasting(
        int current_gear,
        float current_speed,
        float current_rpm,
        int minimum_gear,
        int effective_max_gear,
        const Config& config,
        const PowertrainContext& context,
        const std::function<void(const char*)>& logger);

    void update_gear_coasting(
        InputDevice& input,
        int current_gear,
        float current_speed,
        float current_rpm,
        int minimum_gear,
        int effective_max_gear,
        float drive_grace_updates,
        const Config& config,
        const std::function<void(const char*)>& logger,
        bool& shift_in_progress,
        int& requested_gear,
        ShiftPurpose& shift_purpose,
        float& shift_wait_updates,
        const PowertrainContext& context = {},
        float elapsed_updates = 1.0f);

    void stop_gear_coasting();

    bool is_in_gear_coasting() const
    {
        return in_gear_coasting_;
    }

    int coast_target_gear() const
    {
        return coast_target_gear_;
    }

    SailingPhase sailing_phase() const noexcept { return sailing_phase_; }
    const std::string& last_sailing_transition_code() const noexcept
    {
        return last_sailing_transition_code_;
    }
    std::uint64_t sailing_transition_sequence() const noexcept
    {
        return sailing_transition_sequence_;
    }
    int last_sailing_phase_from() const noexcept { return last_sailing_phase_from_; }
    int last_sailing_phase_to() const noexcept { return last_sailing_phase_to_; }
    bool is_cruise_sailing() const noexcept
    {
        return sailing_phase_ == SailingPhase::neutral_sailing ||
               sailing_phase_ == SailingPhase::automatic_selection_pending;
    }
    bool is_cruise_sailing_pending() const noexcept
    {
        return sailing_phase_ == SailingPhase::neutral_entry_pending;
    }

    bool is_brake_automatic_handoff() const noexcept
    {
        return sailing_phase_ == SailingPhase::brake_automatic_entry_pending ||
               sailing_phase_ == SailingPhase::brake_automatic ||
               sailing_phase_ == SailingPhase::brake_automatic_return_pending;
    }

    // True while heavy braking has passed the entry gates and its short
    // debounce is accumulating, before the Automatic mode toggle is allowed.
    bool is_brake_automatic_handoff_qualifying() const noexcept
    {
        return brake_automatic_entry_updates_ > 0.0f;
    }

    bool should_start_brake_automatic_handoff(
        float brake_level, float driver_throttle, int current_gear,
        float current_speed, bool shift_in_progress,
        const Config& config, float elapsed_updates = 1.0f);

    bool start_brake_automatic_handoff(
        InputDevice& input, int current_gear, const Config& config,
        const std::function<void(const char*)>& logger);

    void update_brake_automatic_handoff(
        InputDevice& input, float driver_throttle, const Config& config,
        const std::function<void(const char*)>& logger);
    bool cruise_was_active_during_sailing() const { return cruise_active_seen_during_sailing_; }
    bool should_start_cruise_sailing(
        bool shift_in_progress, float drive_grace_updates, bool brake_active,
        float sim_throttle, float driver_throttle, int current_gear,
        float current_speed, float cruise_target_speed, bool cruise_active,
        const Config& config, const PowertrainContext& context) const;
    bool start_cruise_sailing(
        InputDevice& input, int current_gear, float current_speed,
        float current_rpm, float cruise_target_speed, const Config& config,
        const std::function<void(const char*)>& logger);
    // Production entry overload captures the verified transmission ratios
    // used to authorize Neutral for this specific Automatic handoff.
    bool start_cruise_sailing(
        InputDevice& input, int current_gear, float current_speed,
        float current_rpm, float cruise_target_speed, const Config& config,
        const std::function<void(const char*)>& logger,
        const PowertrainContext& context, int effective_max_gear);
    // Drop a cached set if telemetry confirms that the vehicle identity changed.
    void invalidate_cruise_sailing_ratio_snapshot();
    bool should_restore_from_cruise_sailing(
        int current_gear, float current_speed, float driver_throttle,
        float sim_throttle, bool driver_wants_drive, bool cruise_active,
        bool brake_active, const PowertrainContext& context,
        const Config& config = Config{}, float elapsed_updates = 1.0f,
        bool brake_fresh = true, bool retarder_fresh = false,
        bool motor_brake_fresh = false, const char** exit_reason = nullptr,
        bool* opt_in_safety_exit = nullptr,
        bool speed_limit_fresh = false, float speed_delta = 0.0f);
    void observe_cruise_state(bool cruise_active);
    void on_cruise_target_sample(
        float previous_target_speed,
        float target_speed,
        float elapsed_updates);
    void on_neutralize_failed(InputDevice& input);
    // Start near the cruise set speed while filtering only small telemetry noise.
    static constexpr float CRUISE_SAILING_MIN_ENTRY_OVERSPEED_MPS = 0.25f;
    static constexpr float CRUISE_SAILING_MAX_ENTRY_OVERSPEED_MPS = 2.0f;

    // FIX: added optional force_restore for safety restoration from neutral.
    bool should_restore_from_neutral(
        int current_gear,
        float driver_throttle,
        bool driver_wants_drive,
        bool cruise_active,
        const Config& config) const;

    void start_restore_if_needed(
        InputDevice& input,
        int current_gear,
        float speed,
        float driver_throttle,
        bool cruise_active,
        bool driver_wants_drive,
        bool shift_in_progress,
        int minimum_gear,
        int effective_max_gear,
        const Config& config,
        const std::function<void(const char*)>& logger,
        const PowertrainContext& context = {},
        bool force_restore = false,
        bool resume_cruise_on_forced_restore = false,
        const char* restore_reason = nullptr,
        int preferred_takeoff_gear = 0);

    // Feed the latest accepted simulation clutch sample. Restore gear pulses
    // require a new sample after the clutch hold was requested / prior pulse.
    void observe_effective_clutch(float effective_clutch, std::uint64_t sample_sequence);

    void update_restore_logic(
        InputDevice& input,
        int current_gear,
        bool driver_wants_drive,
        int effective_max_gear,
        const Config& config,
        const std::function<void(const char*)>& logger,
        bool& shift_in_progress,
        int& requested_gear,
        ShiftPurpose& shift_purpose,
        float& shift_wait_updates,
        float elapsed_updates = 1.0f);

    // A restore shift timeout is not a driver override. Keep the saved
    // cruise/recovery state and clutch hold, then retry only after a bounded
    // delay and a fresh effective-clutch readback.
    void on_restore_step_timeout(
        InputDevice& input,
        int actual_gear,
        int requested_gear,
        const Config& config,
        const std::function<void(const char*)>& logger);

    // A gear readback arriving after the command timed out may still be its
    // delayed acknowledgement. Accept only the exact pending restore gear.
    bool accept_late_restore_step_acknowledgement(
        int confirmed_gear,
        int effective_max_gear,
        const Config& config,
        const std::function<void(const char*)>& logger);

    // The game may select the speed-matched restore target itself when
    // the sequential gear-up pulse leaves neutral. Accept only that exact
    // prevalidated target and keep the clutch held until a newer readback.
    bool accept_game_selected_restore_target(
        InputDevice& input,
        int confirmed_gear,
        int effective_max_gear,
        float current_speed,
        const PowertrainContext& context,
        const Config& config,
        const std::function<void(const char*)>& logger);

    bool is_restore_retry_exhausted() const
    {
        return restore_retry_exhausted_;
    }

    void on_shift_confirmed(
        InputDevice& input,
        ShiftPurpose purpose,
        int confirmed_gear,
        int effective_max_gear,
        const Config& config,
        const std::function<void(const char*)>& logger);

    void on_manual_override(
        InputDevice& input,
        int confirmed_gear,
        int effective_max_gear,
        const Config& config,
        const std::function<void(const char*)>& logger);

    // During neutral recovery, only a ratio-verified gear whose predicted
    // engine speed is below the configured limit may release the clutch hold.
    // Unsafe or unknown gear readbacks leave recovery latched and the clutch held.
    bool on_manual_override_during_restore(
        InputDevice& input,
        int confirmed_gear,
        int effective_max_gear,
        float current_speed,
        const PowertrainContext& context,
        const Config& config,
        const std::function<void(const char*)>& logger);

    bool is_restore_in_progress() const noexcept
    {
        return sailing_phase_ == SailingPhase::gear_restore ||
               sailing_phase_ == SailingPhase::automatic_selection_pending;
    }

    bool is_automatic_gearbox_handoff() const noexcept
    {
        return sailing_phase_ == SailingPhase::neutral_sailing ||
               sailing_phase_ == SailingPhase::automatic_selection_pending ||
               sailing_phase_ == SailingPhase::sequential_return_pending ||
               is_brake_automatic_handoff();
    }

    // Includes the short cruise-resume/post-neutral tail after the return
    // transemi press is emitted; interruption there still makes mode uncertain.
    bool has_unresolved_gearbox_mode_handoff() const noexcept
    {
        return is_automatic_gearbox_handoff() ||
               sailing_phase_ == SailingPhase::cruise_resume_pending ||
               sailing_phase_ == SailingPhase::post_neutral_recovery;
    }

    // Completes a queued return-to-Sequential only after SCS has actually
    // emitted the transemi press; also retries a blocked cruise-resume action.
    void update_automatic_gearbox_mode(
        InputDevice& input,
        const Config& config,
        const std::function<void(const char*)>& logger);

    // Emits a rate-limited status while the game-side Automatic handoff is
    // pending. This is diagnostic only: it never changes mode or releases
    // a safety hold based on elapsed time.
    void update_automatic_handoff_diagnostics(
        const InputDevice& input,
        int current_gear,
        float current_speed,
        float elapsed_updates,
        const Config& config,
        const std::function<void(const char*)>& logger);

    bool accept_automatic_gear_selection(
        InputDevice& input,
        int confirmed_gear,
        int effective_max_gear,
        float current_speed,
        const PowertrainContext& context,
        const Config& config,
        const std::function<void(const char*)>& logger);

    // Compatibility hooks used by focused controller tests. Production phase
    // changes are made by transaction methods, never by multiple flags.
    void set_restore_in_progress(bool v);

    bool is_cruise_resume_pending() const noexcept
    {
        return sailing_phase_ == SailingPhase::cruise_resume_pending;
    }

    bool is_post_neutral_recovery() const noexcept
    {
        // Preserve the post-neutral safety gate until a queued cruise-resume
        // request has been accepted by SCS.
        return sailing_phase_ == SailingPhase::cruise_resume_pending ||
               sailing_phase_ == SailingPhase::post_neutral_recovery;
    }

    // True only when the current restore/recovery originated from managed
    // cruise Neutral sailing. Its gear is speed/ratio matched, not the
    // session's fixed standstill launch preference.
    bool is_cruise_sailing_recovery() const noexcept
    {
        return cruise_sailing_recovery_;
    }

    void set_post_neutral_recovery(bool v);

    int remembered_gear() const
    {
        return remembered_gear_;
    }

    void set_remembered_gear(int g)
    {
        remembered_gear_ = g;
    }

    float remembered_cruise_speed() const
    {
        return remembered_cruise_speed_;
    }

    void set_remembered_cruise_speed(float s)
    {
        remembered_cruise_speed_ = s;
    }

    int restore_target_gear() const
    {
        return restore_target_gear_;
    }

    int calculate_speed_matched_gear(
        float speed,
        int takeoff_gear,
        int effective_max_gear,
        const PowertrainContext& context = {}) const;

    // A normal telemetry pause/restart may preserve an in-flight Automatic
    // handoff. Input-device inactivity and Input API removal must pass false:
    // unsent commands are discarded and the old transaction is not resumed.
    void reset(bool preserve_automatic_gearbox_handoff = true);

private:
    bool transition_sailing_phase(SailingPhase next, const char* reason_code);
    bool can_start_sailing_from_current_phase() const noexcept;
    void clear_cruise_sailing_ratio_snapshot();

    enum class AutomaticGearRejectionReason : std::uint8_t
    {
        none = 0,
        invalid_gear_or_ratio,
        below_rolling_floor,
        below_configured_minimum,
        above_safe_takeoff_gear,
        predicted_rpm_out_of_range
    };

    bool in_gear_coasting_ = false;
    SailingPhase sailing_phase_ = SailingPhase::idle;
    std::string last_sailing_transition_code_;
    std::uint64_t sailing_transition_sequence_ = 0;
    int last_sailing_phase_from_ = -1;
    int last_sailing_phase_to_ = -1;
    bool cruise_active_seen_during_sailing_ = false;
    bool resume_cruise_after_restore_ = false;
    bool cruise_resume_wait_logged_ = false;
    bool cruise_sailing_recovery_ = false;
    PowertrainContext cruise_sailing_ratio_snapshot_{};
    int cruise_sailing_ratio_snapshot_max_gear_ = 0;
    bool cruise_sailing_ratio_snapshot_valid_ = false;
    bool cruise_sailing_ratio_fallback_logged_ = false;
    bool automatic_gearbox_wait_logged_ = false;
    int automatic_gearbox_rejected_gear_ = 0;
    AutomaticGearRejectionReason automatic_gearbox_rejection_reason_ =
        AutomaticGearRejectionReason::none;
    float automatic_gearbox_wait_updates_ = 0.0f;
    float automatic_gearbox_diagnostic_updates_ = 0.0f;
    std::uint64_t automatic_gearbox_toggle_sequence_ = 0;
    std::uint64_t automatic_gearbox_return_toggle_sequence_ = 0;
    bool automatic_gear_drive_requested_ = false;
    std::uint64_t automatic_gear_drive_press_sequence_ = 0;
    bool restore_clutch_wait_logged_ = false;
    bool restore_retry_exhausted_ = false;

    unsigned restore_failure_count_ = 0;
    int restore_pending_gear_ = 0;
    float restore_retry_delay_updates_ = 0.0f;

    float effective_clutch_readback_ = 0.0f;
    std::uint64_t clutch_sample_sequence_ = 0;
    std::uint64_t restore_last_clutch_sample_sequence_ = 0;

    int remembered_gear_ = 0;
    int coast_target_gear_ = 0;
    int restore_target_gear_ = 0;
    int restore_minimum_gear_ = 0;

    float remembered_cruise_speed_ = 0.0f;
    // Blocks re-entry after cruise set-speed adjustments and successful
    // cruise recovery so the newly resumed setpoint can settle.
    float cruise_sailing_entry_hold_updates_ = 0.0f;
    float neutral_sailing_overspeed_updates_ = 0.0f;
    float neutral_sailing_brake_updates_ = 0.0f;
    float neutral_sailing_retarder_updates_ = 0.0f;
    float neutral_sailing_speed_limit_updates_ = 0.0f;
    float neutral_entry_speed_ = 0.0f;
    float neutral_entry_rpm_ = 0.0f;

    float coast_wait_updates_ = 0.0f;
    float brake_automatic_entry_updates_ = 0.0f;
    std::uint64_t brake_automatic_entry_toggle_sequence_ = 0;
    std::uint64_t brake_automatic_return_toggle_sequence_ = 0;
    bool brake_automatic_return_requested_ = false;
    bool brake_automatic_wait_logged_ = false;
    float restore_wait_updates_ = 0.0f;
    float restore_throttle_updates_ = 0.0f;
    float effective_throttle_zero_updates_ = 0.0f;
};

}