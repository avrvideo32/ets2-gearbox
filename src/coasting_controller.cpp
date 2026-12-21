#include "coasting_controller.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ecodrive
{
namespace
{
constexpr float THROTTLE_RELEASE_THRESHOLD = 0.02f;
constexpr float STANDSTILL_SPEED_THRESHOLD = 0.50f;
constexpr float IN_GEAR_COASTING_MIN_SPEED = 4.5f;
constexpr float NEUTRAL_COASTING_RESTORE_SPEED = 2.5f;
constexpr float RESTORE_THROTTLE_DEBOUNCE_UPDATES = 4.0f;
constexpr float CRUISE_SAILING_ENTRY_HOLD_UPDATES = 180.0f; // 3 seconds at 60 Hz
constexpr float COAST_DOWNSHIFT_RPM_MARGIN = 200.0f;
constexpr float COAST_DOWNSHIFT_FALLBACK_RATIO = 1.20f;
constexpr unsigned MAX_NEUTRAL_RESTORE_FAILURES = 3;
constexpr float NEUTRAL_RESTORE_RETRY_DELAY_UPDATES = 60.0f;
// Low enough to catch a brake takeover after an in-flight coast downshift,
// while still requiring a rolling truck and a forward gear above first.
constexpr float BRAKE_AUTOMATIC_MIN_SPEED_MPS = 2.0f;
constexpr float BRAKE_AUTOMATIC_QUALIFICATION_HOLD_MAX_SPEED_MPS = 5.0f;
constexpr float BRAKE_AUTOMATIC_ENTRY_STABLE_UPDATES = 3.0f;

bool request_gearbox_mode_toggle_until_emitted(
    InputDevice& input,
    std::uint64_t previous_press_count,
    bool& wait_logged,
    const Config& config,
    const std::function<void(const char*)>& logger,
    const char* queued_message,
    const char* waiting_message)
{
    if (input.gearbox_mode_toggle_press_count() > previous_press_count)
        return true;

    const bool queued =
        input.request_command(InputDevice::Command::gearbox_mode_toggle);
    if (!wait_logged && config.shift_logging && logger)
        logger(queued ? queued_message : waiting_message);
    wait_logged = true;
    return false;
}

float safe_coast_landing_rpm_limit(const PowertrainContext& context)
{
    const float limit = std::isfinite(context.rpm_limit) && context.rpm_limit > 500.0f
        ? context.rpm_limit
        : 2300.0f;
    return std::max(800.0f, limit - COAST_DOWNSHIFT_RPM_MARGIN);
}

bool coast_downshift_is_safe(
    int target_gear,
    int source_gear,
    float speed,
    float current_rpm,
    const PowertrainContext& context)
{
    if (target_gear < 1 || target_gear != source_gear - 1 ||
        !std::isfinite(speed))
        return false;

    const float landing_rpm = context.has_ratio_for_gear(target_gear)
        ? context.calculate_engine_rpm(target_gear, speed)
        : (std::isfinite(current_rpm) && current_rpm > 0.0f
            ? current_rpm * COAST_DOWNSHIFT_FALLBACK_RATIO
            : 0.0f);

    return std::isfinite(landing_rpm) &&
           landing_rpm > 0.0f &&
           landing_rpm <= safe_coast_landing_rpm_limit(context);
}

int select_safe_coast_target(
    int current_gear,
    float speed,
    float current_rpm,
    int minimum_gear,
    unsigned requested_steps,
    const PowertrainContext& context)
{
    const int lower_bound = std::clamp(minimum_gear, 1, std::max(1, current_gear));
    const unsigned steps = std::min<unsigned>(
        requested_steps,
        static_cast<unsigned>(std::max(0, current_gear - lower_bound)));

    if (!std::isfinite(speed))
        return current_gear;

    const float rpm_limit = safe_coast_landing_rpm_limit(context);
    int safe_target = current_gear;

    // Evaluate each intermediate gear in order. Exact ratios can support
    // multiple downshifts, but once a ratio is missing, permit only one
    // adjacent conservative estimate and stop rather than skipping a gear.
    for (unsigned step = 1; step <= steps; ++step)
    {
        const int candidate = current_gear - static_cast<int>(step);
        float landing_rpm = 0.0f;

        if (context.has_ratio_for_gear(candidate))
        {
            landing_rpm = context.calculate_engine_rpm(candidate, speed);
        }
        else
        {
            if (step != 1 || !std::isfinite(current_rpm) || current_rpm <= 0.0f)
                break;

            landing_rpm = current_rpm * COAST_DOWNSHIFT_FALLBACK_RATIO;
        }

        if (!std::isfinite(landing_rpm) ||
            landing_rpm <= 0.0f ||
            landing_rpm > rpm_limit)
        {
            break;
        }

        safe_target = candidate;
        if (!context.has_ratio_for_gear(candidate))
            break;
    }

    return safe_target;
}

int rolling_recovery_min_gear(float speed, int takeoff_gear, int effective_max_gear)
{
    const float abs_speed = std::fabs(speed);
    if (abs_speed <= STANDSTILL_SPEED_THRESHOLD)
        return takeoff_gear;

    int minimum = takeoff_gear;
    if (abs_speed >= 4.5f) minimum = std::max(minimum, 2);
    if (abs_speed >= 8.0f) minimum = std::max(minimum, 3);
    if (abs_speed >= 12.0f) minimum = std::max(minimum, 4);
    if (abs_speed >= 17.0f) minimum = std::max(minimum, 5);

    return std::clamp(minimum, takeoff_gear, effective_max_gear);
}
}

bool CoastingController::can_start_sailing_from_current_phase() const noexcept
{
    return sailing_phase_ == SailingPhase::idle ||
           sailing_phase_ == SailingPhase::completed ||
           sailing_phase_ == SailingPhase::aborted ||
           sailing_phase_ == SailingPhase::post_neutral_recovery;
}

bool CoastingController::transition_sailing_phase(SailingPhase next, const char* reason_code)
{
    if (next == sailing_phase_)
        return true;

    bool allowed = false;
    switch (sailing_phase_)
    {
    case SailingPhase::idle:
        allowed = next == SailingPhase::neutral_entry_pending ||
                  next == SailingPhase::gear_restore ||
                  next == SailingPhase::post_neutral_recovery ||
                  next == SailingPhase::brake_automatic_entry_pending;
        break;
    case SailingPhase::neutral_entry_pending:
        allowed = next == SailingPhase::neutral_sailing ||
                  next == SailingPhase::aborted;
        break;
    case SailingPhase::neutral_sailing:
        allowed = next == SailingPhase::automatic_selection_pending ||
                  next == SailingPhase::sequential_return_pending ||
                  next == SailingPhase::aborted;
        break;
    case SailingPhase::gear_restore:
        allowed = next == SailingPhase::cruise_resume_pending ||
                  next == SailingPhase::post_neutral_recovery ||
                  next == SailingPhase::aborted;
        break;
    case SailingPhase::automatic_selection_pending:
        allowed = next == SailingPhase::sequential_return_pending ||
                  next == SailingPhase::aborted;
        break;
    case SailingPhase::sequential_return_pending:
        allowed = next == SailingPhase::cruise_resume_pending ||
                  next == SailingPhase::post_neutral_recovery ||
                  next == SailingPhase::aborted;
        break;
    case SailingPhase::cruise_resume_pending:
        allowed = next == SailingPhase::post_neutral_recovery ||
                  next == SailingPhase::aborted;
        break;
    case SailingPhase::post_neutral_recovery:
        allowed = next == SailingPhase::neutral_entry_pending ||
                  next == SailingPhase::completed ||
                  next == SailingPhase::aborted ||
                  next == SailingPhase::brake_automatic_entry_pending;
        break;
    case SailingPhase::brake_automatic_entry_pending:
        allowed = next == SailingPhase::brake_automatic ||
                  next == SailingPhase::brake_automatic_return_pending ||
                  next == SailingPhase::aborted;
        break;
    case SailingPhase::brake_automatic:
        allowed = next == SailingPhase::brake_automatic_return_pending ||
                  next == SailingPhase::aborted;
        break;
    case SailingPhase::brake_automatic_return_pending:
        allowed = next == SailingPhase::completed ||
                  next == SailingPhase::aborted;
        break;
    case SailingPhase::completed:
        allowed = next == SailingPhase::neutral_entry_pending ||
                  next == SailingPhase::gear_restore ||
                  next == SailingPhase::brake_automatic_entry_pending;
        break;
    case SailingPhase::aborted:
        allowed = next == SailingPhase::idle ||
                  next == SailingPhase::neutral_entry_pending ||
                  next == SailingPhase::gear_restore ||
                  next == SailingPhase::brake_automatic_entry_pending;
        break;
    }

    if (allowed)
    {
        last_sailing_phase_from_ = static_cast<int>(sailing_phase_);
        last_sailing_phase_to_ = static_cast<int>(next);
        last_sailing_transition_code_ =
            reason_code && *reason_code ? reason_code : "sailing.transition.unspecified";
        ++sailing_transition_sequence_;
        sailing_phase_ = next;
        if (next == SailingPhase::neutral_entry_pending ||
            next == SailingPhase::completed ||
            next == SailingPhase::aborted ||
            next == SailingPhase::idle)
        {
            cruise_sailing_recovery_ = false;
        }
    }
    return allowed;
}

void CoastingController::set_restore_in_progress(bool v)
{
    if (v)
    {
        const SailingPhase next = is_cruise_sailing()
            ? SailingPhase::automatic_selection_pending
            : SailingPhase::gear_restore;
        transition_sailing_phase(next, "sailing.restore.requested");
    }
    else if (is_restore_in_progress())
    {
        transition_sailing_phase(SailingPhase::aborted, "sailing.restore.cancelled");
    }
}

void CoastingController::set_post_neutral_recovery(bool v)
{
    if (v)
    {
        transition_sailing_phase(SailingPhase::post_neutral_recovery, "sailing.recovery_gate.enabled");
    }
    else if (sailing_phase_ == SailingPhase::post_neutral_recovery)
    {
        transition_sailing_phase(SailingPhase::completed, "sailing.recovery_gate.cleared");
    }
    // A caller clearing the post-neutral gate must not discard a cruise
    // resume that is still waiting for the input device to accept its key.
}

bool CoastingController::should_start_brake_automatic_handoff(
    float brake_level,
    float driver_throttle,
    int current_gear,
    float current_speed,
    bool shift_in_progress,
    const Config& config,
    float elapsed_updates)
{
    const bool eligible =
        config.brake_automatic_handoff_enabled &&
        can_start_sailing_from_current_phase() &&
        !is_automatic_gearbox_handoff() &&
        !is_restore_in_progress() &&
        !in_gear_coasting_ &&
        current_gear > 1 &&
        std::isfinite(current_speed) &&
        std::fabs(current_speed) >= BRAKE_AUTOMATIC_MIN_SPEED_MPS &&
        std::isfinite(brake_level) &&
        brake_level >= config.brake_automatic_handoff_threshold &&
        std::isfinite(driver_throttle) &&
        driver_throttle >= 0.0f &&
        driver_throttle <= THROTTLE_RELEASE_THRESHOLD;

    if (!eligible)
    {
        brake_automatic_entry_updates_ = 0.0f;
        return false;
    }

    const float elapsed = std::isfinite(elapsed_updates)
        ? std::clamp(elapsed_updates, 0.0f, 300.0f)
        : 0.0f;
    brake_automatic_entry_updates_ = std::min(
        BRAKE_AUTOMATIC_ENTRY_STABLE_UPDATES,
        brake_automatic_entry_updates_ + elapsed);
    // A brake downshift may be in flight on every frame because the
    // sequential brake controller schedules the next step as soon as the
    // previous one is acknowledged. Preserve the elapsed qualification time
    // during that sequence, but only toggle gearbox mode at a clean boundary.
    return brake_automatic_entry_updates_ >=
               BRAKE_AUTOMATIC_ENTRY_STABLE_UPDATES &&
           !shift_in_progress;
}

bool CoastingController::should_hold_gear_for_brake_automatic_handoff(
    float current_speed) const noexcept
{
    return brake_automatic_entry_updates_ > 0.0f &&
           std::isfinite(current_speed) &&
           std::fabs(current_speed) < BRAKE_AUTOMATIC_QUALIFICATION_HOLD_MAX_SPEED_MPS;
}

bool CoastingController::start_brake_automatic_handoff(
    InputDevice& input,
    int current_gear,
    const Config& config,
    const std::function<void(const char*)>& logger)
{
    if (!config.brake_automatic_handoff_enabled ||
        current_gear <= 1 ||
        !can_start_sailing_from_current_phase() ||
        is_automatic_gearbox_handoff() ||
        is_restore_in_progress() ||
        in_gear_coasting_)
        return false;

    remembered_gear_ = current_gear;
    brake_automatic_entry_toggle_sequence_ =
        input.gearbox_mode_toggle_press_count();
    brake_automatic_return_toggle_sequence_ = 0;
    brake_automatic_return_requested_ = false;
    brake_automatic_wait_logged_ = false;
    brake_automatic_entry_updates_ = 0.0f;

    if (!transition_sailing_phase(
            SailingPhase::brake_automatic_entry_pending,
            "brake_automatic.entry.requested"))
        return false;

    request_gearbox_mode_toggle_until_emitted(
        input, brake_automatic_entry_toggle_sequence_,
        brake_automatic_wait_logged_, config, logger,
        "EcoDrive: heavy braking -> queued transemi to Automatic; remain Automatic until throttle is applied.",
        "EcoDrive: heavy-braking Automatic handoff is waiting for the semantic input device.");
    return true;
}

void CoastingController::update_brake_automatic_handoff(
    InputDevice& input,
    float driver_throttle,
    const Config& config,
    const std::function<void(const char*)>& logger)
{
    if (!is_brake_automatic_handoff())
        return;

    if (std::isfinite(driver_throttle) &&
        driver_throttle > THROTTLE_RELEASE_THRESHOLD)
        brake_automatic_return_requested_ = true;

    if (sailing_phase_ == SailingPhase::brake_automatic_entry_pending)
    {
        if (!request_gearbox_mode_toggle_until_emitted(
                input, brake_automatic_entry_toggle_sequence_,
                brake_automatic_wait_logged_, config, logger,
                "EcoDrive: heavy-braking Automatic selection queued.",
                "EcoDrive: heavy-braking Automatic selection waits for the semantic input device."))
            return;

        if (!transition_sailing_phase(
                SailingPhase::brake_automatic,
                "brake_automatic.mode_toggle.emitted"))
            return;

        if (config.shift_logging && logger)
            logger("EcoDrive: Automatic handoff active for braking; Sequential shifting is suspended until driver throttle.");
    }

    if (sailing_phase_ == SailingPhase::brake_automatic &&
        brake_automatic_return_requested_)
    {
        brake_automatic_return_toggle_sequence_ =
            input.gearbox_mode_toggle_press_count();
        brake_automatic_wait_logged_ = false;
        if (!transition_sailing_phase(
                SailingPhase::brake_automatic_return_pending,
                "brake_automatic.sequential_return.requested"))
            return;
    }

    if (sailing_phase_ == SailingPhase::brake_automatic_return_pending)
    {
        if (!request_gearbox_mode_toggle_until_emitted(
                input, brake_automatic_return_toggle_sequence_,
                brake_automatic_wait_logged_, config, logger,
                "EcoDrive: throttle detected -> queued return to Sequential.",
                "EcoDrive: return to Sequential waits for the semantic input device."))
            return;

        transition_sailing_phase(
            SailingPhase::completed,
            "brake_automatic.sequential_return.emitted");
        brake_automatic_entry_updates_ = 0.0f;
        brake_automatic_entry_toggle_sequence_ = 0;
        brake_automatic_return_toggle_sequence_ = 0;
        brake_automatic_return_requested_ = false;
        brake_automatic_wait_logged_ = false;
        if (config.shift_logging && logger)
            logger("EcoDrive: return-to-Sequential keypress emitted after throttle request; EcoDrive shifting may resume.");
    }
}

void CoastingController::on_throttle_sample(float sim_throttle, float driver_throttle, int current_gear, bool shift_in_progress, const Config& config, float elapsed_updates)
{
    const float elapsed = std::max(0.0f, elapsed_updates);
    if (sim_throttle > THROTTLE_RELEASE_THRESHOLD)
        effective_throttle_zero_updates_ = 0.0f;

    if (driver_throttle >= config.restore_throttle && !shift_in_progress)
        restore_throttle_updates_ += elapsed;
    else if (driver_throttle < config.restore_throttle)
        restore_throttle_updates_ = 0;

    if (sim_throttle <= THROTTLE_RELEASE_THRESHOLD && driver_throttle <= THROTTLE_RELEASE_THRESHOLD && !shift_in_progress && current_gear > 0)
        effective_throttle_zero_updates_ += elapsed;
    else
        effective_throttle_zero_updates_ = 0;
}

bool CoastingController::should_start_coasting(
    bool manual_driver_wants_drive,
    float grace_updates,
    bool brake_active,
    float sim_throttle,
    int current_gear,
    float current_speed,
    const Config& config,
    const PowertrainContext& context,
    bool cruise_active) const
{
    if (!config.in_gear_coasting_enabled ||
        in_gear_coasting_ ||
        cruise_active)
    {
        return false;
    }

    if (!std::isfinite(current_speed) || !std::isfinite(sim_throttle))
        return false;

    const float abs_speed = std::fabs(current_speed);
    if (abs_speed < IN_GEAR_COASTING_MIN_SPEED || current_gear <= 1)
        return false;
    if (config.grade_detection_enabled && context.grade_percent > 2.5f)
        return false;
    if (manual_driver_wants_drive || grace_updates > 0 || brake_active)
        return false;
    if (sim_throttle > THROTTLE_RELEASE_THRESHOLD)
        return false;

    return effective_throttle_zero_updates_ >= config.coast_zero_throttle_delay_updates;
}

bool CoastingController::start_coasting(
    int current_gear,
    float current_speed,
    float current_rpm,
    int minimum_gear,
    int effective_max_gear,
    const Config& config,
    const PowertrainContext& context,
    const std::function<void(const char*)>& logger)
{
    if (!config.in_gear_coasting_enabled ||
        current_gear <= 1 ||
        current_gear > effective_max_gear ||
        !std::isfinite(current_speed) ||
        !std::isfinite(current_rpm) ||
        std::fabs(current_speed) < IN_GEAR_COASTING_MIN_SPEED)
    {
        return false;
    }

    const int target = select_safe_coast_target(
        current_gear,
        std::fabs(current_speed),
        current_rpm,
        minimum_gear,
        config.coast_downshift_gears,
        context);

    if (target >= current_gear)
        return false;

    in_gear_coasting_ = true;
    remembered_gear_ = current_gear;
    coast_target_gear_ = target;
    remembered_cruise_speed_ = 0.0f;
    coast_wait_updates_ = 0.0f;

    if (config.shift_logging && logger)
    {
        char message[240];
        std::snprintf(
            message, sizeof(message),
            "EcoDrive: in-gear coast %d -> %d (target, up to %u downshift%s) | speed %.2f m/s",
            current_gear, target, static_cast<unsigned>(current_gear - target),
            current_gear - target == 1 ? "" : "s", std::fabs(current_speed));
        logger(message);
    }

    return true;
}

void CoastingController::update_gear_coasting(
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
    const PowertrainContext& context,
    float elapsed_updates)
{
    if (!in_gear_coasting_)
        return;

    if (current_gear < 1 || current_gear > effective_max_gear)
    {
        stop_gear_coasting();
        return;
    }

    if (current_gear <= coast_target_gear_)
    {
        stop_gear_coasting();
        return;
    }

    if (shift_in_progress || drive_grace_updates > 0.0f)
        return;

    coast_wait_updates_ += std::max(0.0f, elapsed_updates);
    if (coast_wait_updates_ < static_cast<float>(config.restore_wait_updates))
        return;

    const int next_gear = current_gear - 1;
    const int safe_minimum = std::clamp(minimum_gear, 1, effective_max_gear);
    if (next_gear < safe_minimum ||
        !coast_downshift_is_safe(next_gear, current_gear, current_speed, current_rpm, context))
    {
        if (config.shift_logging && logger)
            logger("EcoDrive: in-gear coast stopped; next downshift is not RPM-safe.");
        stop_gear_coasting();
        return;
    }

    if (!input.request_command(InputDevice::Command::gear_down))
        return;

    shift_in_progress = true;
    // Keep the final RPM-safe destination. The initial command remains one
    // adjacent gear-down pulse; Shifter advances after each gear acknowledgement.
    requested_gear = coast_target_gear_;
    shift_purpose = ShiftPurpose::coast_downshift;
    shift_wait_updates = 0.0f;
    coast_wait_updates_ = 0.0f;

    if (config.shift_logging && logger)
    {
        char message[180];
        std::snprintf(
            message, sizeof(message),
            "EcoDrive: COAST downshift sequence request %d -> %d (first step %d)",
            current_gear, coast_target_gear_, next_gear);
        logger(message);
    }
}

void CoastingController::stop_gear_coasting()
{
    in_gear_coasting_ = false;
    coast_target_gear_ = 0;
    coast_wait_updates_ = 0.0f;
}

int CoastingController::calculate_speed_matched_gear(
    float speed,
    int takeoff_gear,
    int effective_max_gear,
    const PowertrainContext& context) const
{
    const int maximum_gear = std::clamp(effective_max_gear, 1, 32);
    const int safe_takeoff_gear = std::clamp(takeoff_gear, 1, maximum_gear);

    // Invalid speed is not a standstill reading. Never convert unavailable
    // telemetry into a first-gear restoration request.
    if (!std::isfinite(speed))
        return 0;

    const float abs_speed = std::fabs(speed);
    if (abs_speed <= NEUTRAL_COASTING_RESTORE_SPEED)
        return safe_takeoff_gear;

    const int rolling_minimum =
        rolling_recovery_min_gear(abs_speed, safe_takeoff_gear, maximum_gear);

    const float configured_limit =
        std::isfinite(context.rpm_limit) && context.rpm_limit > 500.0f
            ? context.rpm_limit
            : 2300.0f;
    constexpr float RESTORE_RPM_SAFETY_MARGIN = 150.0f;
    constexpr float MAX_REENGAGE_RPM = 1700.0f;
    constexpr float TARGET_REENGAGE_RPM = 1250.0f;
    const float safe_landing_rpm_max =
        std::min(MAX_REENGAGE_RPM, configured_limit - RESTORE_RPM_SAFETY_MARGIN);

    if (safe_landing_rpm_max < 500.0f)
        return 0;

    const auto remembered_gear_is_safe = [&]()
    {
        if (remembered_gear_ < rolling_minimum || remembered_gear_ > maximum_gear ||
            !std::isfinite(neutral_entry_speed_) || !std::isfinite(neutral_entry_rpm_) ||
            neutral_entry_speed_ <= 0.5f || neutral_entry_rpm_ <= 0.0f)
            return 0;
        const float estimated_rpm = neutral_entry_rpm_ * (abs_speed / neutral_entry_speed_);
        return std::isfinite(estimated_rpm) && estimated_rpm >= 500.0f &&
            estimated_rpm <= safe_landing_rpm_max ? remembered_gear_ : 0;
    };

    if (!context.has_usable_ratio_data())
        return remembered_gear_is_safe();

    int best_gear = 0;
    float best_diff = 99999.0f;

    // Consider only ratio-backed gears whose predicted landing RPM is both
    // plausible and safely below the configured engine RPM limit.
    for (int gear = maximum_gear; gear >= rolling_minimum; --gear)
    {
        const float landing_rpm = context.calculate_engine_rpm(gear, abs_speed);
        if (!std::isfinite(landing_rpm) ||
            landing_rpm < 500.0f ||
            landing_rpm > safe_landing_rpm_max)
        {
            continue;
        }

        const float diff = std::fabs(landing_rpm - TARGET_REENGAGE_RPM);
        if (diff < best_diff)
        {
            best_diff = diff;
            best_gear = gear;
        }
    }

    return best_gear > 0 ? best_gear : remembered_gear_is_safe();
}

bool CoastingController::should_start_cruise_sailing(
    bool shift_in_progress, float drive_grace_updates, bool brake_active,
    float sim_throttle, float driver_throttle, int current_gear,
    float current_speed, float cruise_target_speed, bool cruise_active,
    const Config& config, const PowertrainContext& context) const
{
    (void)context; // Automatic retarder/engine-brake inputs do not block Neutral sailing.
    constexpr float MIN_SAILING_SPEED_MPS = 8.0f;

    if (!config.cruise_sailing_enabled || shift_in_progress ||
        in_gear_coasting_ || !can_start_sailing_from_current_phase() ||
        cruise_sailing_entry_hold_updates_ > 0.0f || !cruise_active)
        return false;

    if (!std::isfinite(current_speed) || !std::isfinite(cruise_target_speed) ||
        !std::isfinite(sim_throttle) || !std::isfinite(driver_throttle) ||
        cruise_target_speed <= 0.1f)
        return false;

    const float speed = std::fabs(current_speed);
    const float overspeed = speed - cruise_target_speed;
    // The entry window filters set-speed noise. After sailing has begun,
    // overspeed and crossing the saved target do not independently request
    // a gear; the saved target is retained for cruise restoration only.
    if (current_gear <= 1 || speed < MIN_SAILING_SPEED_MPS ||
        overspeed < CRUISE_SAILING_MIN_ENTRY_OVERSPEED_MPS ||
        overspeed > CRUISE_SAILING_MAX_ENTRY_OVERSPEED_MPS)
        return false;

    if (drive_grace_updates > 0.0f || brake_active ||
        driver_throttle > THROTTLE_RELEASE_THRESHOLD ||
        sim_throttle > THROTTLE_RELEASE_THRESHOLD)
        return false;

    // Both physical and effective throttle are freshly observed as released.
    // Cruise sailing begins on this eligible frame; the configured delay
    // remains reserved for ordinary in-gear coasting.
    return true;
}

void CoastingController::clear_cruise_sailing_ratio_snapshot()
{
    cruise_sailing_ratio_snapshot_ = {};
    cruise_sailing_ratio_snapshot_max_gear_ = 0;
    cruise_sailing_ratio_snapshot_valid_ = false;
    cruise_sailing_ratio_fallback_logged_ = false;
}

void CoastingController::invalidate_cruise_sailing_ratio_snapshot()
{
    clear_cruise_sailing_ratio_snapshot();
}

bool CoastingController::start_cruise_sailing(
    InputDevice& input, int current_gear, float current_speed,
    float current_rpm, float cruise_target_speed, const Config& config,
    const std::function<void(const char*)>& logger,
    const PowertrainContext& context, int effective_max_gear)
{
    if (!context.has_complete_forward_ratios(effective_max_gear))
        return false;

    if (!start_cruise_sailing(
            input, current_gear, current_speed, current_rpm,
            cruise_target_speed, config, logger))
        return false;

    // Keep only the fields used for landing-RPM validation. This is a
    // transaction snapshot, not a second live telemetry context.
    cruise_sailing_ratio_snapshot_ = {};
    cruise_sailing_ratio_snapshot_.differential_ratio =
        context.differential_ratio;
    cruise_sailing_ratio_snapshot_.forward_ratios =
        context.forward_ratios;
    cruise_sailing_ratio_snapshot_.wheel_radius = context.wheel_radius;
    cruise_sailing_ratio_snapshot_.rpm_limit = context.rpm_limit;
    cruise_sailing_ratio_snapshot_max_gear_ = effective_max_gear;
    cruise_sailing_ratio_snapshot_valid_ = true;
    cruise_sailing_ratio_fallback_logged_ = false;
    return true;
}

bool CoastingController::start_cruise_sailing(
    InputDevice& input, int current_gear, float current_speed,
    float current_rpm, float cruise_target_speed, const Config& config,
    const std::function<void(const char*)>& logger)
{
    if (!config.cruise_sailing_enabled || current_gear <= 1 ||
        !std::isfinite(current_speed) || !std::isfinite(current_rpm) ||
        !std::isfinite(cruise_target_speed) || std::fabs(current_speed) < 8.0f ||
        cruise_target_speed <= 0.1f || !can_start_sailing_from_current_phase())
        return false;

    const float entry_overspeed = std::fabs(current_speed) - cruise_target_speed;
    if (entry_overspeed < CRUISE_SAILING_MIN_ENTRY_OVERSPEED_MPS ||
        entry_overspeed > CRUISE_SAILING_MAX_ENTRY_OVERSPEED_MPS)
        return false;

    if (!input.request_command(InputDevice::Command::neutral))
        return false;

    // Starting any new sailing transaction drops an older snapshot. The
    // ratio-aware overload captures the new one immediately after this call.
    clear_cruise_sailing_ratio_snapshot();
    remembered_gear_ = current_gear;
    remembered_cruise_speed_ = cruise_target_speed;
    neutral_entry_speed_ = std::fabs(current_speed);
    neutral_entry_rpm_ = current_rpm;
    if (!transition_sailing_phase(SailingPhase::neutral_entry_pending, "sailing.neutral_entry.requested"))
    {
        input.cancel_gear_command();
        return false;
    }
    cruise_active_seen_during_sailing_ = false;
    resume_cruise_after_restore_ = false;
    cruise_resume_wait_logged_ = false;
    neutral_sailing_overspeed_updates_ = 0.0f;
    neutral_sailing_brake_updates_ = 0.0f;
    neutral_sailing_retarder_updates_ = 0.0f;
    neutral_sailing_speed_limit_updates_ = 0.0f;

    if (config.shift_logging && logger)
    {
        char message[240];
        std::snprintf(message, sizeof(message),
            "EcoDrive: cruise sailing requested -> neutral from gear %d | speed %.2f m/s | cruise target %.2f m/s | entry RPM %.0f",
            current_gear, neutral_entry_speed_, remembered_cruise_speed_, neutral_entry_rpm_);
        logger(message);
    }
    return true;
}

bool CoastingController::should_restore_from_cruise_sailing(
    int current_gear, float current_speed, float driver_throttle,
    float sim_throttle, bool driver_wants_drive, bool cruise_active,
    bool brake_active, const PowertrainContext& context,
    const Config& config, float elapsed_updates, bool brake_fresh,
    bool retarder_fresh, bool motor_brake_fresh,
    const char** exit_reason, bool* opt_in_safety_exit,
    bool speed_limit_fresh, float speed_delta)
{
    constexpr float EFFECTIVE_THROTTLE_DEMAND = 0.05f;
    if (exit_reason)
        *exit_reason = nullptr;
    if (opt_in_safety_exit)
        *opt_in_safety_exit = false;

    if (!is_cruise_sailing() || current_gear != 0 || is_restore_in_progress())
    {
        neutral_sailing_overspeed_updates_ = 0.0f;
        neutral_sailing_brake_updates_ = 0.0f;
        neutral_sailing_retarder_updates_ = 0.0f;
        neutral_sailing_speed_limit_updates_ = 0.0f;
        return false;
    }

    if (driver_wants_drive)
    {
        if (exit_reason) *exit_reason = "manual drive request";
        return true;
    }
    if (std::isfinite(driver_throttle) &&
        driver_throttle > THROTTLE_RELEASE_THRESHOLD)
    {
        if (exit_reason) *exit_reason = "driver pedal request";
        return true;
    }
    if (std::isfinite(sim_throttle) &&
        sim_throttle > EFFECTIVE_THROTTLE_DEMAND)
    {
        if (exit_reason) *exit_reason = "cruise-control torque demand";
        return true;
    }
    if (cruise_active_seen_during_sailing_ && !cruise_active)
    {
        if (exit_reason) *exit_reason = "cruise control cancelled";
        return true;
    }

    const float debounce_updates = std::clamp(
        static_cast<float>(config.cruise_sailing_exit_debounce_updates),
        1.0f, 300.0f);
    const float elapsed = std::isfinite(elapsed_updates)
        ? std::clamp(elapsed_updates, 0.0f, 300.0f)
        : 0.0f;
    const auto update_debounce = [elapsed, debounce_updates](
        float& accumulated, bool active)
    {
        accumulated = active
            ? std::min(debounce_updates, accumulated + elapsed)
            : 0.0f;
        return accumulated >= debounce_updates;
    };

    const bool valid_speed = std::isfinite(current_speed) &&
        remembered_cruise_speed_ > 0.1f;
    const float overspeed = valid_speed
        ? std::fabs(current_speed) - remembered_cruise_speed_
        : 0.0f;
    const bool overspeed_active =
        config.cruise_sailing_max_overspeed_mps > 0.0f &&
        valid_speed &&
        overspeed >= config.cruise_sailing_max_overspeed_mps;
    if (update_debounce(neutral_sailing_overspeed_updates_, overspeed_active))
    {
        if (exit_reason) *exit_reason = "downhill overspeed threshold";
        if (opt_in_safety_exit) *opt_in_safety_exit = true;
        return true;
    }

    const bool brake_active_fresh =
        brake_fresh && brake_active;
    if (config.cruise_sailing_exit_on_brake &&
        update_debounce(neutral_sailing_brake_updates_, brake_active_fresh))
    {
        if (exit_reason) *exit_reason = "service brake sustained";
        if (opt_in_safety_exit) *opt_in_safety_exit = true;
        return true;
    }
    if (!config.cruise_sailing_exit_on_brake || !brake_active_fresh)
        neutral_sailing_brake_updates_ = 0.0f;

    const bool retarder_active_fresh =
        (retarder_fresh && context.retarder_level > 0) ||
        (motor_brake_fresh && context.motor_brake_active);
    if (config.cruise_sailing_exit_on_retarder &&
        update_debounce(neutral_sailing_retarder_updates_, retarder_active_fresh))
    {
        if (exit_reason) *exit_reason = "retarder or motor brake sustained";
        if (opt_in_safety_exit) *opt_in_safety_exit = true;
        return true;
    }
    if (!config.cruise_sailing_exit_on_retarder || !retarder_active_fresh)
        neutral_sailing_retarder_updates_ = 0.0f;

    const bool speed_limit_exit_active =
        config.speed_limit_awareness_enabled &&
        config.cruise_sailing_speed_limit_margin_mps > 0.0f &&
        speed_limit_fresh &&
        valid_speed &&
        std::isfinite(context.speed_limit_mps) &&
        context.speed_limit_mps > 0.1f &&
        std::fabs(current_speed) >
            context.speed_limit_mps + config.cruise_sailing_speed_limit_margin_mps &&
        std::isfinite(speed_delta) && speed_delta > 0.0f;
    if (update_debounce(
            neutral_sailing_speed_limit_updates_, speed_limit_exit_active))
    {
        if (exit_reason) *exit_reason = "fresh speed limit exceeded while speed is rising";
        if (opt_in_safety_exit) *opt_in_safety_exit = true;
        return true;
    }

    if (!valid_speed)
        return false;

    // The saved cruise target is only a reference by default. The opt-in
    // overspeed exit above requires a configured margin sustained for the
    // configured debounce; a single spike never requests a gear.
    if (std::fabs(current_speed) <= NEUTRAL_COASTING_RESTORE_SPEED)
    {
        if (exit_reason) *exit_reason = "low-speed safety request";
        return true;
    }
    return false;
}

void CoastingController::observe_cruise_state(bool cruise_active)
{
    if (is_cruise_sailing() && cruise_active)
        cruise_active_seen_during_sailing_ = true;
}

void CoastingController::on_cruise_target_sample(
    float previous_target_speed,
    float target_speed,
    float elapsed_updates)
{
    const float elapsed = std::isfinite(elapsed_updates)
        ? std::max(0.0f, elapsed_updates)
        : 0.0f;

    // Only compare two active setpoints. Neutral sailing itself clears the
    // game's cruise channel to zero; that transition must not erase a pending
    // set-speed debounce.
    if (std::isfinite(previous_target_speed) &&
        std::isfinite(target_speed) &&
        previous_target_speed > 0.1f &&
        target_speed > 0.1f &&
        target_speed < previous_target_speed - 0.1f)
    {
        cruise_sailing_entry_hold_updates_ =
            CRUISE_SAILING_ENTRY_HOLD_UPDATES;
        return;
    }

    cruise_sailing_entry_hold_updates_ = std::max(
        0.0f, cruise_sailing_entry_hold_updates_ - elapsed);
}

void CoastingController::on_neutralize_failed(InputDevice& input)
{
    if (!is_cruise_sailing_pending())
        return;

    input.cancel_gear_command();
    transition_sailing_phase(SailingPhase::aborted, "sailing.neutral_entry.failed");
    cruise_active_seen_during_sailing_ = false;
    resume_cruise_after_restore_ = false;
    cruise_resume_wait_logged_ = false;
    cruise_sailing_recovery_ = false;
    clear_cruise_sailing_ratio_snapshot();
    remembered_cruise_speed_ = 0.0f;
    neutral_entry_speed_ = 0.0f;
    neutral_entry_rpm_ = 0.0f;
    effective_throttle_zero_updates_ = 0.0f;
}

bool CoastingController::should_restore_from_neutral(
    int current_gear,
    float driver_throttle,
    bool driver_wants_drive,
    bool cruise_active,
    const Config& config) const
{
    if (current_gear != 0 || is_restore_in_progress())
        return false;

    const bool direct_throttle_request =
        std::isfinite(driver_throttle) &&
        driver_throttle >= config.restore_throttle;

    // Manual neutral is left alone until the driver asks for power or cruise
    // remains active. This applies at standstill and while rolling.
    return direct_throttle_request || driver_wants_drive || cruise_active;
}

void CoastingController::observe_effective_clutch(
    float effective_clutch,
    std::uint64_t sample_sequence)
{
    if (!std::isfinite(effective_clutch) ||
        effective_clutch < 0.0f || effective_clutch > 1.0f ||
        sample_sequence == 0 ||
        sample_sequence <= clutch_sample_sequence_)
    {
        return;
    }

    effective_clutch_readback_ = effective_clutch;
    clutch_sample_sequence_ = sample_sequence;
}

void CoastingController::start_restore_if_needed(InputDevice& input, int current_gear, float speed, float driver_throttle, bool cruise_active, bool driver_wants_drive, bool shift_in_progress, int minimum_gear, int effective_max_gear, const Config& config, const std::function<void(const char*)>& logger, const PowertrainContext& context, bool force_restore, bool resume_cruise_on_forced_restore, const char* restore_reason, int preferred_takeoff_gear)
{
    if (shift_in_progress || is_restore_in_progress() || current_gear != 0)
        return;

    if (!std::isfinite(speed))
    {
        if (config.shift_logging && logger)
            logger("EcoDrive: neutral recovery deferred; road speed telemetry is invalid.");
        return;
    }

    const float abs_speed = std::fabs(speed);
    const bool has_cruise_memory = remembered_cruise_speed() > 0.10f;
    const bool standstill_takeoff_request = abs_speed <= STANDSTILL_SPEED_THRESHOLD && (driver_throttle > THROTTLE_RELEASE_THRESHOLD || cruise_active);
    const bool low_speed_safety_restore = abs_speed <= NEUTRAL_COASTING_RESTORE_SPEED;
    const bool pedal_restore_request =
        std::isfinite(driver_throttle) &&
        driver_throttle > THROTTLE_RELEASE_THRESHOLD;
    const bool driver_restore_needed =
        pedal_restore_request ||
        (driver_wants_drive &&
         restore_throttle_updates_ >= RESTORE_THROTTLE_DEBOUNCE_UPDATES) ||
        cruise_active;

    if (!force_restore && !driver_restore_needed && !standstill_takeoff_request && !low_speed_safety_restore)
        return;

    // Reaching the saved cruise speed is not an exit condition: the driver
    // remains in Neutral until a pedal/power request. Cruise may be resumed
    // only when the caller explicitly authorizes it for a forced safety exit.
    // This flag is supplied only for a physical-pedal or cruise-torque-demand
    // exit from managed cruise sailing. Keep the legacy resume behavior by
    // default, but allow drivers to return to full manual control instead.
    const bool cruise_resume_requested =
        force_restore && resume_cruise_on_forced_restore &&
        config.cruise_sailing_resume_cruise_after_demand;
    resume_cruise_after_restore_ =
        has_cruise_memory && !cruise_active && cruise_resume_requested;
    cruise_resume_wait_logged_ = false;

    const int safe_max = std::max(1, effective_max_gear);
    const int requested_takeoff =
        preferred_takeoff_gear >= 1 && preferred_takeoff_gear <= safe_max
            ? preferred_takeoff_gear
            : config.takeoff_gear;
    const int takeoff = std::clamp(requested_takeoff, 1, safe_max);
    const int safe_minimum = (minimum_gear >= 1 && minimum_gear <= safe_max) ? minimum_gear : 1;
    const int remembered = (remembered_gear_ >= 1 && remembered_gear_ <= safe_max) ? remembered_gear_ : takeoff;

    const int recovery_minimum = std::max(takeoff, safe_minimum);

    // Takeoff gear is only appropriate at standstill/very low speed. When
    // rolling, use the actual transmission ratios and road speed even when
    // restoring remembered cruise control; a remembered cruise session must
    // never force a first-gear engagement at highway speed.
    if (abs_speed <= NEUTRAL_COASTING_RESTORE_SPEED)
    {
        restore_target_gear_ = recovery_minimum;
    }
    else
    {
        restore_target_gear_ = calculate_speed_matched_gear(
            speed, recovery_minimum, safe_max, context);

        if (restore_target_gear_ < recovery_minimum)
        {
            if (config.shift_logging && logger)
                logger("EcoDrive: neutral recovery deferred; no RPM-safe gear is available at current speed.");
            return;
        }
    }

    restore_target_gear_ =
        std::clamp(restore_target_gear_, recovery_minimum, safe_max);
    restore_minimum_gear_ = recovery_minimum;

    // The phase identifies whether this restore is an Automatic selection
    // transaction or a Sequential, clutch-protected gear restore. Cruise
    // sailing can only enter restore from Neutral sailing, whose handoff
    // ownership is established by the Neutral acknowledgement.
    const bool cruise_sailing_restore = is_cruise_sailing();
    const SailingPhase restore_phase = cruise_sailing_restore
        ? SailingPhase::automatic_selection_pending
        : SailingPhase::gear_restore;
    if (!transition_sailing_phase(restore_phase, "sailing.restore.started"))
        return;
    cruise_sailing_recovery_ = cruise_sailing_restore;

    // Keep the drivetrain disconnected while ETS2 Automatic owns selection.
    input.set_clutch_hold(!is_automatic_gearbox_handoff());
    restore_wait_updates_ = 0;
    restore_throttle_updates_ = 0;
    restore_failure_count_ = 0;
    restore_pending_gear_ = 0;
    restore_retry_delay_updates_ = 0.0f;
    restore_retry_exhausted_ = false;
    // Ignore any clutch sample received before the hold was requested.
    restore_last_clutch_sample_sequence_ = clutch_sample_sequence_;
    restore_clutch_wait_logged_ = false;

    if (config.shift_logging && logger)
    {
        const char* reason = restore_reason;
        if (!reason || !reason[0])
        {
            if (force_restore)
                reason = "forced safety restore";
            else if (driver_restore_needed)
                reason = "driver/power request";
            else if (standstill_takeoff_request)
                reason = "standstill takeoff request";
            else
                reason = "low-speed safety restore";
        }
        char b[320];
        std::snprintf(
            b, sizeof(b),
            "EcoDrive: neutral -> FAST restoring gear %d (remembered %d, speed %.2f m/s) | reason: %s",
            restore_target_gear_, remembered, abs_speed, reason);
        logger(b);
    }
}

void CoastingController::update_restore_logic(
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
    float elapsed_updates)
{
    if (!is_restore_in_progress() || shift_in_progress || restore_retry_exhausted_)
        return;

    if (is_automatic_gearbox_handoff())
    {
        // Once the return toggle has been scheduled, only the mode updater
        // below the telemetry gear callback may complete this phase. Keep
        // suppressing sequential commands until SCS emits the actual press.
        if (sailing_phase_ == SailingPhase::sequential_return_pending)
            return;

        // The initial keypress may be delayed while SCS marks the semantic
        // device inactive (pause/menu). Retry until it is actually delivered.
        if (!request_gearbox_mode_toggle_until_emitted(
                input, automatic_gearbox_toggle_sequence_,
                automatic_gearbox_wait_logged_, config, logger,
                "EcoDrive: transemi -> Automatic queued; waiting for SCS to emit it.",
                "EcoDrive: waiting for the transemi -> Automatic keypress to be delivered."))
            return;

        // transemi selects the gearbox mode, but ETS2 also needs a distinct
        // geardrive command to leave Neutral and select an Automatic forward
        // gear. Request Drive only after recovery starts, never at Neutral
        // entry, and do not start the timeout until SCS emits this input.
        if (!automatic_gear_drive_requested_)
        {
            automatic_gear_drive_press_sequence_ =
                input.gear_drive_press_count();
            if (input.request_command(InputDevice::Command::gear_drive))
            {
                automatic_gear_drive_requested_ = true;
                automatic_gearbox_wait_logged_ = false;
                if (config.shift_logging && logger)
                    logger("EcoDrive: queued geardrive -> Drive for Automatic neutral recovery; waiting for SCS to emit it.");
            }
            else if (!automatic_gearbox_wait_logged_ &&
                     config.shift_logging && logger)
            {
                logger("EcoDrive: geardrive -> Drive waits for the semantic input device to become active.");
                automatic_gearbox_wait_logged_ = true;
            }
            return;
        }

        if (input.gear_drive_press_count() <=
            automatic_gear_drive_press_sequence_)
        {
            if (!automatic_gearbox_wait_logged_ &&
                config.shift_logging && logger)
                logger("EcoDrive: waiting for the geardrive -> Drive keypress to be emitted.");
            automatic_gearbox_wait_logged_ = true;
            return;
        }

        // There is deliberately no timeout here. Keep Automatic in control
        // until telemetry confirms a ratio-verified gear that is safe at the
        // current road speed and above the rolling recovery floor. Requiring
        // the original target here would deadlock if speed changed while ETS2
        // was entering Drive.
        if (!automatic_gearbox_wait_logged_ && config.shift_logging && logger)
            logger("EcoDrive: waiting in Automatic for ETS2 to select a current-speed-safe cruise gear; no sequential gear pulses or plugin clutch hold will be sent.");
        automatic_gearbox_wait_logged_ = true;
        return;
    }

    (void)driver_wants_drive;

    if (restore_target_gear_ < 1 || restore_target_gear_ > effective_max_gear)
    {
        // A temporary metadata/gear-count mismatch must not abort recovery and
        // release the drivetrain while the vehicle may still be rolling.
        if (!restore_clutch_wait_logged_ && config.shift_logging && logger)
            logger("EcoDrive: neutral recovery target is outside the current gear range; clutch hold retained until a valid target or explicit override.");
        restore_clutch_wait_logged_ = true;
        return;
    }

    constexpr float RESTORE_CLUTCH_DISENGAGED_THRESHOLD = 0.95f;
    const bool fresh_clutch_confirmation =
        clutch_sample_sequence_ > restore_last_clutch_sample_sequence_ &&
        std::isfinite(effective_clutch_readback_) &&
        effective_clutch_readback_ >= RESTORE_CLUTCH_DISENGAGED_THRESHOLD;

    if (!fresh_clutch_confirmation)
    {
        if (!restore_clutch_wait_logged_ && config.shift_logging && logger)
            logger("EcoDrive: neutral recovery waiting for a fresh effective clutch readback >= 0.95.");
        restore_clutch_wait_logged_ = true;
        return;
    }
    restore_clutch_wait_logged_ = false;

    if (restore_retry_delay_updates_ > 0.0f)
    {
        restore_retry_delay_updates_ = std::max(
            0.0f, restore_retry_delay_updates_ - std::max(0.0f, elapsed_updates));
        if (restore_retry_delay_updates_ > 0.0f)
            return;
    }

    // The final gear acknowledgement is not enough on its own: require a
    // fresh, still-disengaged clutch sample after that acknowledgement before
    // releasing the clutch hold or resuming cruise.
    if (current_gear >= restore_target_gear_)
    {
        const bool resume_cruise = resume_cruise_after_restore_;
        const SailingPhase completed_phase = resume_cruise
            ? SailingPhase::cruise_resume_pending
            : SailingPhase::post_neutral_recovery;
        if (!transition_sailing_phase(completed_phase, "sailing.restore.confirmed"))
            return;

        restore_target_gear_ = 0;
        restore_wait_updates_ = 0;
        restore_last_clutch_sample_sequence_ = 0;
        restore_pending_gear_ = 0;
        restore_retry_delay_updates_ = 0.0f;
        restore_retry_exhausted_ = false;
        restore_failure_count_ = 0;
        input.set_clutch_hold(false);
        remembered_gear_ = current_gear;

        if (resume_cruise)
            cruise_sailing_entry_hold_updates_ =
                CRUISE_SAILING_ENTRY_HOLD_UPDATES;
        cruise_resume_wait_logged_ = false;
        cruise_active_seen_during_sailing_ = false;
        remembered_cruise_speed_ = 0.0f;
        neutral_entry_speed_ = 0.0f;
        neutral_entry_rpm_ = 0.0f;
        if (resume_cruise)
        {
            // Queue immediately after the final fresh-clutch confirmation so
            // normal gear commands stay blocked even before the next mode
            // updater tick. Keep the phase pending if the input device refuses
            // it; update_automatic_gearbox_mode retries on subsequent frames.
            if (input.request_command(InputDevice::Command::cruise_resume))
            {
                resume_cruise_after_restore_ = false;
                transition_sailing_phase(SailingPhase::post_neutral_recovery, "sailing.post_neutral_recovery.entered");
                cruise_resume_wait_logged_ = false;
                if (config.shift_logging && logger)
                    logger("EcoDrive: safe restoration gear and clutch readback confirmed -> queued cruise resume.");
            }
            else if (!cruise_resume_wait_logged_ &&
                     config.shift_logging && logger)
            {
                logger("EcoDrive: safe restoration complete; cruise resume waits for the semantic input device.");
                cruise_resume_wait_logged_ = true;
            }
        }
        else if (config.shift_logging && logger)
            logger("EcoDrive: gear restoration complete; clutch readback confirmed; cruise resume not required.");
        return;
    }

    restore_wait_updates_ += std::max(0.0f, elapsed_updates);
    if (restore_wait_updates_ < static_cast<float>(config.restore_wait_updates))
        return;

    if (current_gear >= effective_max_gear)
        return;

    // The clutch sample which authorized this pulse is consumed. After the
    // gear acknowledgement, a newer sample is required before the next pulse.
    const int next_gear = current_gear + 1;
    if (input.request_command(InputDevice::Command::gear_up))
    {
        shift_in_progress = true;
        requested_gear = next_gear;
        shift_purpose = ShiftPurpose::restore;
        shift_wait_updates = 0;
        restore_wait_updates_ = static_cast<float>(config.restore_wait_updates);
        restore_pending_gear_ = requested_gear;
        restore_last_clutch_sample_sequence_ = clutch_sample_sequence_;

        if (config.shift_logging && logger)
        {
            char b[220];
            std::snprintf(
                b, sizeof(b),
                "EcoDrive: FAST RESTORE step %d -> %d | RPM-safe target %d | clutch readback %.2f",
                current_gear, requested_gear, restore_target_gear_, effective_clutch_readback_);
            logger(b);
        }
    }
}

void CoastingController::on_restore_step_timeout(
    InputDevice& input,
    int actual_gear,
    int requested_gear,
    const Config& config,
    const std::function<void(const char*)>& logger)
{
    if (!is_restore_in_progress() || requested_gear < 1)
        return;

    // The timed-out button may still have a scheduled release callback, but
    // its queued command is cancelled. Never release the clutch here.
    input.cancel_gear_command();
    input.set_clutch_hold(true);
    restore_pending_gear_ = requested_gear;
    restore_wait_updates_ = 0.0f;
    restore_last_clutch_sample_sequence_ = clutch_sample_sequence_;
    restore_clutch_wait_logged_ = false;
    ++restore_failure_count_;

    if (restore_failure_count_ >= MAX_NEUTRAL_RESTORE_FAILURES)
    {
        restore_retry_exhausted_ = true;
        restore_retry_delay_updates_ = 0.0f;
        if (config.shift_logging && logger)
        {
            char message[240];
            std::snprintf(
                message, sizeof(message),
                "EcoDrive: neutral restore step %d -> %d timed out (%u/%u); automatic retries exhausted, saved target retained and clutch hold remains active. Select a gear manually to take over.",
                actual_gear, requested_gear,
                restore_failure_count_, MAX_NEUTRAL_RESTORE_FAILURES);
            logger(message);
        }
        return;
    }

    restore_retry_exhausted_ = false;
    restore_retry_delay_updates_ = NEUTRAL_RESTORE_RETRY_DELAY_UPDATES;
    if (config.shift_logging && logger)
    {
        char message[240];
        std::snprintf(
            message, sizeof(message),
            "EcoDrive: neutral restore step %d -> %d timed out (%u/%u); recovery state and clutch hold retained. Retry after 1s and a fresh effective-clutch readback.",
            actual_gear, requested_gear,
            restore_failure_count_, MAX_NEUTRAL_RESTORE_FAILURES);
        logger(message);
    }
}

bool CoastingController::accept_late_restore_step_acknowledgement(
    int confirmed_gear,
    int effective_max_gear,
    const Config& config,
    const std::function<void(const char*)>& logger)
{
    if (!is_restore_in_progress() ||
        restore_pending_gear_ < 1 ||
        confirmed_gear != restore_pending_gear_ ||
        confirmed_gear > effective_max_gear)
    {
        return false;
    }

    remembered_gear_ = confirmed_gear;
    restore_pending_gear_ = 0;
    restore_retry_delay_updates_ = 0.0f;
    restore_retry_exhausted_ = false;
    restore_wait_updates_ = 0.0f;
    // This readback may predate the delayed gear acknowledgement. Require a
    // newer sample before another gear command or clutch release.
    restore_last_clutch_sample_sequence_ = clutch_sample_sequence_;
    restore_clutch_wait_logged_ = false;

    if (config.shift_logging && logger)
    {
        char message[192];
        std::snprintf(
            message, sizeof(message),
            "EcoDrive: late restore acknowledgement accepted -> gear %d; recovery remains protected.",
            confirmed_gear);
        logger(message);
    }
    return true;
}

void CoastingController::update_automatic_gearbox_mode(
    InputDevice& input,
    const Config& config,
    const std::function<void(const char*)>& logger)
{
    // Neutral sailing and Automatic selection share one phase family. Retry
    // the mode key until SCS has emitted it; only the Drive stage may then
    // proceed, and Sequential commands remain suppressed.
    if (sailing_phase_ == SailingPhase::neutral_sailing ||
        sailing_phase_ == SailingPhase::automatic_selection_pending)
    {
        request_gearbox_mode_toggle_until_emitted(
            input, automatic_gearbox_toggle_sequence_,
            automatic_gearbox_wait_logged_, config, logger,
            "EcoDrive: transemi -> Automatic queued; waiting for SCS to emit the keypress.",
            "EcoDrive: transemi -> Automatic is waiting for the semantic input device to become active.");
        return;
    }

    if (sailing_phase_ == SailingPhase::sequential_return_pending)
    {
        if (!request_gearbox_mode_toggle_until_emitted(
                input, automatic_gearbox_return_toggle_sequence_,
                automatic_gearbox_wait_logged_, config, logger,
                "EcoDrive: return-to-Sequential keypress queued; waiting for SCS to emit it.",
                "EcoDrive: return-to-Sequential keypress is waiting for the semantic input device to become active."))
            return;

        // The return press has actually been emitted. It is now safe to allow
        // Sequential commands; the input callback will release the key on its
        // next frame before delivering any queued gear input.
        automatic_gearbox_wait_logged_ = false;
        automatic_gearbox_rejected_gear_ = 0;
        automatic_gearbox_rejection_reason_ =
            AutomaticGearRejectionReason::none;
        automatic_gearbox_wait_updates_ = 0.0f;
        automatic_gearbox_diagnostic_updates_ = 0.0f;
        automatic_gear_drive_requested_ = false;
        automatic_gear_drive_press_sequence_ = input.gear_drive_press_count();

        const SailingPhase next_phase = resume_cruise_after_restore_
            ? SailingPhase::cruise_resume_pending
            : SailingPhase::post_neutral_recovery;
        if (!transition_sailing_phase(next_phase, "sailing.automatic_gear.confirmed"))
            return;

        if (config.shift_logging && logger)
            logger("EcoDrive: safe Automatic gear confirmed; return-to-Sequential keypress emitted and phase advanced.");
    }

    // Cruise resume is a delivery phase, not proof that the cruise button was
    // successfully queued. Keep retrying while the input device is blocked.
    if (sailing_phase_ == SailingPhase::cruise_resume_pending &&
        resume_cruise_after_restore_)
    {
        if (input.request_command(InputDevice::Command::cruise_resume))
        {
            resume_cruise_after_restore_ = false;
            cruise_resume_wait_logged_ = false;
            if (transition_sailing_phase(SailingPhase::post_neutral_recovery, "sailing.cruise_resume.queued") &&
                config.shift_logging && logger)
                logger("EcoDrive: Sequential mode restored; cruise resume queued.");
        }
        else if (!cruise_resume_wait_logged_ &&
                 config.shift_logging && logger)
        {
            logger("EcoDrive: cruise resume waits for the semantic input device to become active.");
            cruise_resume_wait_logged_ = true;
        }
    }
}

void CoastingController::update_automatic_handoff_diagnostics(
    const InputDevice& input,
    int current_gear,
    float current_speed,
    float elapsed_updates,
    const Config& config,
    const std::function<void(const char*)>& logger)
{
    if (!is_automatic_gearbox_handoff() ||
        sailing_phase_ == SailingPhase::sequential_return_pending)
    {
        automatic_gearbox_wait_updates_ = 0.0f;
        automatic_gearbox_diagnostic_updates_ = 0.0f;
        return;
    }

    const float elapsed = std::isfinite(elapsed_updates)
        ? std::max(0.0f, elapsed_updates)
        : 0.0f;
    automatic_gearbox_wait_updates_ += elapsed;

    if (!config.shift_logging || !logger)
    {
        automatic_gearbox_diagnostic_updates_ = 0.0f;
        return;
    }

    // 300 60-Hz-equivalent updates is five seconds. The counter uses the
    // same elapsed-time scaling as the rest of the controller.
    constexpr float DIAGNOSTIC_INTERVAL_UPDATES = 300.0f;
    automatic_gearbox_diagnostic_updates_ += elapsed;
    if (automatic_gearbox_diagnostic_updates_ < DIAGNOSTIC_INTERVAL_UPDATES)
        return;

    automatic_gearbox_diagnostic_updates_ -= DIAGNOSTIC_INTERVAL_UPDATES;

    if (is_brake_automatic_handoff())
    {
        const bool automatic_toggle_emitted =
            input.gearbox_mode_toggle_press_count() >
            brake_automatic_entry_toggle_sequence_;
        const bool sequential_toggle_emitted =
            sailing_phase_ == SailingPhase::brake_automatic_return_pending &&
            input.gearbox_mode_toggle_press_count() >
                brake_automatic_return_toggle_sequence_;
        const char* phase =
            sailing_phase_ == SailingPhase::brake_automatic_entry_pending
                ? "waiting_for_Automatic_toggle"
                : (sailing_phase_ == SailingPhase::brake_automatic
                    ? "Automatic_active_until_throttle"
                    : "waiting_for_Sequential_toggle");
        const char* toggle_state =
            sailing_phase_ == SailingPhase::brake_automatic_entry_pending
                ? (automatic_toggle_emitted ? "emitted" :
                   (input.is_gearbox_mode_toggle_pending() ? "queued" : "not_queued"))
                : (sailing_phase_ == SailingPhase::brake_automatic_return_pending
                    ? (sequential_toggle_emitted ? "emitted" :
                       (input.is_gearbox_mode_toggle_pending() ? "queued" : "not_queued"))
                    : "emitted");
        char message[320];
        std::snprintf(
            message, sizeof(message),
            "EcoDrive: braking Automatic handoff | elapsed %.1fs | phase %s | gear %d | speed %.2f m/s | mode toggle %s",
            automatic_gearbox_wait_updates_ / 60.0f,
            phase, current_gear, std::fabs(current_speed), toggle_state);
        logger(message);
        return;
    }

    const bool transemi_emitted =
        input.gearbox_mode_toggle_press_count() >
        automatic_gearbox_toggle_sequence_;
    const bool geardrive_emitted =
        input.gear_drive_press_count() >
        automatic_gear_drive_press_sequence_;

    const char* transemi_state = transemi_emitted
        ? "emitted"
        : (input.is_gearbox_mode_toggle_pending() ? "queued" : "not queued");

    const char* geardrive_state = geardrive_emitted
        ? "emitted"
        : (input.is_gear_drive_pending()
            ? "queued"
            : (automatic_gear_drive_requested_
                ? "requested but not pending"
                : "not requested"));

    const char* phase = !transemi_emitted
        ? "waiting_transemi"
        : (is_restore_in_progress() && !geardrive_emitted
            ? "waiting_geardrive"
            : "waiting_safe_gear");

    const char* rejection_reason = "none";
    switch (automatic_gearbox_rejection_reason_)
    {
    case AutomaticGearRejectionReason::invalid_gear_or_ratio:
        rejection_reason = "invalid gear or missing ratio";
        break;
    case AutomaticGearRejectionReason::below_rolling_floor:
        rejection_reason = "below rolling floor";
        break;
    case AutomaticGearRejectionReason::below_configured_minimum:
        rejection_reason = "below configured minimum";
        break;
    case AutomaticGearRejectionReason::above_safe_takeoff_gear:
        rejection_reason = "above safe takeoff gear";
        break;
    case AutomaticGearRejectionReason::predicted_rpm_out_of_range:
        rejection_reason = "predicted RPM out of range";
        break;
    case AutomaticGearRejectionReason::none:
    default:
        break;
    }

    char rejected_gear[96];
    if (automatic_gearbox_rejected_gear_ > 0)
    {
        std::snprintf(
            rejected_gear, sizeof(rejected_gear),
            "%d (%s)", automatic_gearbox_rejected_gear_, rejection_reason);
    }
    else
    {
        std::snprintf(rejected_gear, sizeof(rejected_gear), "none");
    }

    char message[480];
    std::snprintf(
        message, sizeof(message),
        "EcoDrive: Automatic handoff still waiting | %.1f s | phase=%s | gear=%d speed=%.2f m/s | transemi=%s | geardrive=%s | last rejected=%s | SCS does not expose gearbox-mode readback; key emission is not mode confirmation.",
        automatic_gearbox_wait_updates_ / 60.0f,
        phase,
        current_gear,
        std::fabs(current_speed),
        transemi_state,
        geardrive_state,
        rejected_gear);
    logger(message);
}

bool CoastingController::accept_automatic_gear_selection(
    InputDevice& input,
    int confirmed_gear,
    int effective_max_gear,
    float current_speed,
    const PowertrainContext& context,
    const Config& config,
    const std::function<void(const char*)>& logger)
{
    if (!is_automatic_gearbox_handoff() ||
        is_brake_automatic_handoff() ||
        sailing_phase_ == SailingPhase::sequential_return_pending)
        return false;

    // A cached set is tied to the truck and effective gear limit at Neutral
    // entry. Never accept a newly exposed higher gear than that verified set.
    const bool has_entry_snapshot =
        cruise_sailing_ratio_snapshot_valid_;
    const int validation_maximum_gear = has_entry_snapshot
        ? std::min(effective_max_gear, cruise_sailing_ratio_snapshot_max_gear_)
        : effective_max_gear;
    const PowertrainContext& validation_context = has_entry_snapshot
        ? cruise_sailing_ratio_snapshot_
        : context;

    // Do not mistake a gear selected before the mode key was actually sent
    // for an Automatic gearbox response. on_gear_update retries this check
    // while the handoff remains active.
    if (input.gearbox_mode_toggle_press_count() <=
        automatic_gearbox_toggle_sequence_)
        return false;

    if (confirmed_gear < 1 ||
        confirmed_gear > validation_maximum_gear ||
        !std::isfinite(current_speed) ||
        !validation_context.has_ratio_for_gear(confirmed_gear))
    {
        const auto rejection_reason =
            AutomaticGearRejectionReason::invalid_gear_or_ratio;
        if ((confirmed_gear != automatic_gearbox_rejected_gear_ ||
             rejection_reason != automatic_gearbox_rejection_reason_) &&
            config.shift_logging && logger)
        {
            char message[200];
            std::snprintf(
                message, sizeof(message),
                "EcoDrive: Automatic gearbox selected gear %d, but it is outside the valid range or has no verified ratio; staying in Automatic and waiting.",
                confirmed_gear);
            logger(message);
        }
        automatic_gearbox_rejected_gear_ = confirmed_gear;
        automatic_gearbox_rejection_reason_ = rejection_reason;
        return false;
    }

    // A gear readback cannot complete the handoff merely because it arrived
    // after transemi. ETS2 must also have received the separate geardrive
    // command, otherwise a pre-existing/manual gear could be mistaken for the
    // Automatic transmission's recovery selection.
    // When the plugin has started a protected restore, require proof that
    // its separate Drive request was delivered before treating a readback as
    // the game's recovery selection. An earlier game-selected Drive/gear
    // transition is still valid when no protected restore has started.
    if (is_restore_in_progress() &&
        (!automatic_gear_drive_requested_ ||
         input.gear_drive_press_count() <=
             automatic_gear_drive_press_sequence_))
    {
        return false;
    }

    if (has_entry_snapshot &&
        !context.has_complete_forward_ratios(effective_max_gear) &&
        !cruise_sailing_ratio_fallback_logged_ &&
        config.shift_logging && logger)
    {
        logger("EcoDrive: live transmission ratios disappeared during the Automatic handoff; validating the selected gear against the complete ratio snapshot captured before Neutral.");
        cruise_sailing_ratio_fallback_logged_ = true;
    }

    const float speed = std::fabs(current_speed);
    const int safe_maximum_gear =
        std::clamp(validation_maximum_gear, 1, 32);
    const int safe_takeoff_gear =
        std::clamp(config.takeoff_gear, 1, safe_maximum_gear);
    const int rolling_minimum =
        rolling_recovery_min_gear(
            speed, safe_takeoff_gear, safe_maximum_gear);
    const int configured_minimum =
        is_restore_in_progress() && restore_minimum_gear_ >= 1
            ? restore_minimum_gear_
            : safe_takeoff_gear;
    const int required_minimum =
        std::clamp(
            std::max(configured_minimum, rolling_minimum),
            1, safe_maximum_gear);
    const bool at_standstill =
        speed <= STANDSTILL_SPEED_THRESHOLD;

    // At standstill/crawl speed, allow a verified gear below the active
    // takeoff selection (extra launch leverage), but never a taller gear.
    // Once moving faster than the shared 0.50 m/s threshold, retain the
    // normal rolling minimum and predicted-RPM validation.
    const bool invalid_takeoff_gear =
        at_standstill && confirmed_gear > required_minimum;
    const bool below_rolling_minimum =
        !at_standstill && confirmed_gear < required_minimum;

    if (invalid_takeoff_gear ||
        below_rolling_minimum ||
        confirmed_gear > safe_maximum_gear)
    {
        const auto rejection_reason =
            at_standstill
                ? AutomaticGearRejectionReason::above_safe_takeoff_gear
                : confirmed_gear < rolling_minimum
                    ? AutomaticGearRejectionReason::below_rolling_floor
                    : AutomaticGearRejectionReason::below_configured_minimum;
        if ((confirmed_gear != automatic_gearbox_rejected_gear_ ||
             rejection_reason != automatic_gearbox_rejection_reason_) &&
            config.shift_logging && logger)
        {
            char message[240];
            std::snprintf(
                message, sizeof(message),
                "EcoDrive: Automatic gearbox gear %d rejected | current speed %.2f m/s | minimum safe gear %d; staying in Automatic.",
                confirmed_gear, speed, required_minimum);
            logger(message);
        }
        automatic_gearbox_rejected_gear_ = confirmed_gear;
        automatic_gearbox_rejection_reason_ = rejection_reason;
        return false;
    }

    const float rpm_limit =
        std::isfinite(validation_context.rpm_limit) &&
        validation_context.rpm_limit > 500.0f
            ? validation_context.rpm_limit
            : 2300.0f;
    constexpr float MIN_REENGAGE_RPM = 500.0f;
    constexpr float MAX_REENGAGE_RPM = 1700.0f;
    const float safe_rpm_limit =
        std::max(0.0f, std::min(MAX_REENGAGE_RPM, rpm_limit - 150.0f));
    const float landing_rpm =
        validation_context.calculate_engine_rpm(confirmed_gear, speed);
    const bool safe_takeoff_selection =
        at_standstill && confirmed_gear <= required_minimum;
    const bool safe_landing =
        safe_takeoff_selection ||
        (std::isfinite(landing_rpm) &&
         landing_rpm >= MIN_REENGAGE_RPM &&
         landing_rpm <= safe_rpm_limit);
    if (!safe_landing)
    {
        const auto rejection_reason =
            AutomaticGearRejectionReason::predicted_rpm_out_of_range;
        if ((confirmed_gear != automatic_gearbox_rejected_gear_ ||
             rejection_reason != automatic_gearbox_rejection_reason_) &&
            config.shift_logging && logger)
        {
            char message[240];
            std::snprintf(
                message, sizeof(message),
                "EcoDrive: Automatic gearbox gear %d rejected | speed %.2f m/s | predicted RPM %.0f | safe range %.0f-%.0f; staying in Automatic.",
                confirmed_gear, speed, landing_rpm,
                MIN_REENGAGE_RPM, safe_rpm_limit);
            logger(message);
        }
        automatic_gearbox_rejected_gear_ = confirmed_gear;
        automatic_gearbox_rejection_reason_ = rejection_reason;
        return false;
    }

    // ETS2 may select Drive and a forward gear before the saved-speed
    // threshold is reached. Preserve the cruise session in that early path;
    // a cruise signal observed during sailing followed by its disappearance
    // is still treated as an explicit cancellation.
    const bool resume_cruise = is_restore_in_progress()
        ? resume_cruise_after_restore_
        : remembered_cruise_speed_ > 0.10f &&
          !cruise_active_seen_during_sailing_;
    if (resume_cruise)
        cruise_sailing_entry_hold_updates_ =
            CRUISE_SAILING_ENTRY_HOLD_UPDATES;

    input.cancel_gear_command();
    input.cancel_gear_drive_command();
    input.set_clutch_hold(false);
    clear_cruise_sailing_ratio_snapshot();
    remembered_gear_ = confirmed_gear;
    restore_target_gear_ = 0;
    restore_minimum_gear_ = 0;
    restore_wait_updates_ = 0.0f;
    restore_pending_gear_ = 0;
    restore_retry_delay_updates_ = 0.0f;
    restore_retry_exhausted_ = false;
    restore_failure_count_ = 0;
    restore_last_clutch_sample_sequence_ = 0;
    restore_clutch_wait_logged_ = false;
    // Keep the Automatic handoff guard active until SCS has emitted the
    // return keypress. Do not start sequential shifting or cruise-resume while
    // the mode is only queued and the input device may still be inactive.
    resume_cruise_after_restore_ = resume_cruise;
    cruise_resume_wait_logged_ = false;
    cruise_active_seen_during_sailing_ = false;
    remembered_cruise_speed_ = 0.0f;
    neutral_entry_speed_ = 0.0f;
    neutral_entry_rpm_ = 0.0f;
    automatic_gearbox_wait_logged_ = false;
    automatic_gearbox_rejected_gear_ = 0;
    automatic_gearbox_rejection_reason_ =
        AutomaticGearRejectionReason::none;
    automatic_gear_drive_requested_ = false;
    automatic_gear_drive_press_sequence_ = input.gear_drive_press_count();
    automatic_gearbox_return_toggle_sequence_ =
        input.gearbox_mode_toggle_press_count();
    if (!transition_sailing_phase(SailingPhase::sequential_return_pending, "sailing.sequential_return.requested"))
        return false;

    const bool sequential_toggle_queued =
        input.request_command(InputDevice::Command::gearbox_mode_toggle);
    if (config.shift_logging && logger)
    {
        char message[260];
        std::snprintf(
            message, sizeof(message),
            "EcoDrive: Automatic selected safe gear %d | predicted RPM %.0f / %.0f | return-to-Sequential keypress %s; mode guard retained until SCS emits it.",
            confirmed_gear, landing_rpm, safe_rpm_limit,
            sequential_toggle_queued ? "queued" : "waiting to queue");
        logger(message);
    }
    return true;
}

bool CoastingController::accept_game_selected_restore_target(
    InputDevice& input,
    int confirmed_gear,
    int effective_max_gear,
    float current_speed,
    const PowertrainContext& context,
    const Config& config,
    const std::function<void(const char*)>& logger)
{
    if (!is_restore_in_progress() ||
        confirmed_gear != restore_target_gear_ ||
        confirmed_gear < 1 ||
        confirmed_gear > effective_max_gear ||
        !std::isfinite(current_speed) ||
        !context.has_ratio_for_gear(confirmed_gear))
    {
        return false;
    }

    const float speed = std::fabs(current_speed);
    const float rpm_limit =
        std::isfinite(context.rpm_limit) && context.rpm_limit > 500.0f
            ? context.rpm_limit
            : 2300.0f;
    const float safe_rpm_limit = std::max(0.0f, rpm_limit - 150.0f);
    const float landing_rpm =
        context.calculate_engine_rpm(confirmed_gear, speed);
    const bool safe_landing =
        speed <= 0.05f ||
        (std::isfinite(landing_rpm) &&
         landing_rpm > 0.0f &&
         landing_rpm <= safe_rpm_limit);
    if (!safe_landing)
        return false;

    // The game has already selected our exact ratio- and speed-validated
    // target. Stop any remaining sequential pulse, but do not finish restore:
    // a fresh effective-clutch sample after this gear readback is still
    // required before releasing the clutch or resuming cruise.
    input.cancel_gear_command();
    input.set_clutch_hold(true);
    remembered_gear_ = confirmed_gear;
    restore_pending_gear_ = 0;
    restore_retry_delay_updates_ = 0.0f;
    restore_retry_exhausted_ = false;
    restore_wait_updates_ = 0.0f;
    restore_last_clutch_sample_sequence_ = clutch_sample_sequence_;
    restore_clutch_wait_logged_ = false;

    if (config.shift_logging && logger)
    {
        char message[260];
        std::snprintf(
            message, sizeof(message),
            "EcoDrive: game-selected neutral restore target accepted -> gear %d | predicted RPM %.0f / %.0f; waiting for a fresh post-selection clutch readback.",
            confirmed_gear, landing_rpm, safe_rpm_limit);
        logger(message);
    }
    return true;
}

void CoastingController::on_shift_confirmed(
    InputDevice& input,
    ShiftPurpose purpose,
    int confirmed_gear,
    int effective_max_gear,
    const Config& config,
    const std::function<void(const char*)>& logger)
{
    if (purpose == ShiftPurpose::neutralize)
    {
        input.cancel_gear_command();
        input.set_clutch_hold(false);
        if (is_cruise_sailing_pending() && confirmed_gear == 0)
        {
            if (!transition_sailing_phase(SailingPhase::neutral_sailing, "sailing.neutral.confirmed"))
                return;
            cruise_active_seen_during_sailing_ = false;
            // Starting in Sequential is an explicit session assumption:
            // the SDK does not expose the current gearbox mode. Keep the
            // handoff active even if the input is temporarily unavailable;
            // update_automatic_gearbox_mode() retries until it is emitted.
            {
                automatic_gearbox_toggle_sequence_ =
                    input.gearbox_mode_toggle_press_count();
                automatic_gearbox_wait_logged_ = false;
                automatic_gearbox_rejected_gear_ = 0;
                automatic_gearbox_rejection_reason_ =
                    AutomaticGearRejectionReason::none;
                automatic_gearbox_wait_updates_ = 0.0f;
                automatic_gearbox_diagnostic_updates_ = 0.0f;
                automatic_gear_drive_requested_ = false;
                automatic_gear_drive_press_sequence_ =
                    input.gear_drive_press_count();
                request_gearbox_mode_toggle_until_emitted(
                    input, automatic_gearbox_toggle_sequence_,
                    automatic_gearbox_wait_logged_, config, logger,
                    "EcoDrive: cruise sailing confirmed in Neutral -> queued transemi to Automatic; remain Automatic until a safe forward cruising gear is selected.",
                    "EcoDrive: cruise sailing confirmed in Neutral -> Automatic handoff pending; retrying transemi until SCS emits it.");
            }

        }
    }
    else if (purpose == ShiftPurpose::coast_downshift &&
             confirmed_gear >= 1 && confirmed_gear <= effective_max_gear)
    {
        remembered_gear_ = confirmed_gear;
        coast_wait_updates_ = 0.0f;
    }
    else if (purpose == ShiftPurpose::restore &&
              confirmed_gear >= 1 && confirmed_gear <= effective_max_gear)
    {
        // Gear telemetry acknowledges the step. The restore state machine
        // releases the clutch only after a newer clutch readback arrives.
        remembered_gear_ = confirmed_gear;
        restore_pending_gear_ = 0;
        restore_retry_delay_updates_ = 0.0f;
        restore_wait_updates_ = 0.0f;
        restore_last_clutch_sample_sequence_ = clutch_sample_sequence_;
        restore_clutch_wait_logged_ = false;
    }
}

bool CoastingController::on_manual_override_during_restore(
    InputDevice& input,
    int confirmed_gear,
    int effective_max_gear,
    float current_speed,
    const PowertrainContext& context,
    const Config& config,
    const std::function<void(const char*)>& logger)
{
    if (!is_restore_in_progress())
    {
        on_manual_override(
            input, confirmed_gear, effective_max_gear, config, logger);
        return true;
    }

    const float rpm_limit =
        std::isfinite(context.rpm_limit) && context.rpm_limit > 500.0f
            ? context.rpm_limit
            : 2300.0f;
    const bool ratio_verified =
        confirmed_gear >= 1 &&
        confirmed_gear <= effective_max_gear &&
        context.has_ratio_for_gear(confirmed_gear);
    const float landing_rpm = ratio_verified
        ? context.calculate_engine_rpm(confirmed_gear, current_speed)
        : 0.0f;
    constexpr float MIN_SAFE_ROLLING_RPM = 500.0f;
    constexpr float MAX_SAFE_ROLLING_RPM = 1700.0f;
    const float safe_rpm_limit = std::max(
        0.0f,
        std::min(MAX_SAFE_ROLLING_RPM, rpm_limit - 150.0f));
    const bool at_standstill =
        std::isfinite(current_speed) &&
        std::fabs(current_speed) <= STANDSTILL_SPEED_THRESHOLD;
    const int safe_maximum_gear = std::max(1, effective_max_gear);
    const int configured_takeoff_gear =
        std::clamp(config.takeoff_gear, 1, safe_maximum_gear);
    // During restore, restore_minimum_gear_ already contains the active
    // takeoff selection (configured, game-selected/dynamic minimum and load
    // adjustments). At a standstill, any verified lower forward gear is also
    // safe: it provides at least as much launch leverage as that ceiling.
    const int active_takeoff_gear =
        restore_minimum_gear_ >= 1
            ? std::clamp(restore_minimum_gear_, 1, safe_maximum_gear)
            : configured_takeoff_gear;
    const bool safe_gear =
        at_standstill
            ? confirmed_gear >= 1 && confirmed_gear <= active_takeoff_gear
            : std::isfinite(landing_rpm) &&
                  landing_rpm >= MIN_SAFE_ROLLING_RPM &&
                  landing_rpm <= safe_rpm_limit;
    const bool safe_takeover =
        std::isfinite(current_speed) && ratio_verified && safe_gear;

    if (!safe_takeover)
    {
        input.cancel_gear_command();
        input.set_clutch_hold(true);
        restore_pending_gear_ = 0;
        restore_retry_delay_updates_ = 0.0f;
        restore_retry_exhausted_ = true;
        restore_wait_updates_ = 0.0f;
        restore_clutch_wait_logged_ = false;

        if (config.shift_logging && logger)
        {
            char message[300];
            std::snprintf(
                message, sizeof(message),
                "EcoDrive: neutral recovery rejected gear %d takeover | speed %.2f m/s | ratio %s | predicted RPM %.0f | safe rolling RPM %.0f-%.0f | standstill requires a verified forward gear <= active takeoff gear %d; clutch hold retained.",
                confirmed_gear, current_speed,
                ratio_verified ? "verified" : "unavailable",
                landing_rpm, MIN_SAFE_ROLLING_RPM, safe_rpm_limit,
                active_takeoff_gear);
            logger(message);
        }
        return false;
    }

    if (config.shift_logging && logger)
    {
        char message[220];
        if (at_standstill)
            std::snprintf(
                message, sizeof(message),
                "EcoDrive: safe standstill takeover accepted -> gear %d (active takeoff ceiling %d).",
                confirmed_gear, active_takeoff_gear);
        else
            std::snprintf(
                message, sizeof(message),
                "EcoDrive: safe rolling takeover accepted -> gear %d | predicted RPM %.0f / %.0f",
                confirmed_gear, landing_rpm, safe_rpm_limit);
        logger(message);
    }
    on_manual_override(
        input, confirmed_gear, effective_max_gear, config, logger);
    return true;
}

void CoastingController::on_manual_override(InputDevice& input, int confirmed_gear, int effective_max_gear, const Config& config, const std::function<void(const char*)>& logger)
{
    stop_gear_coasting();
    restore_target_gear_ = 0;
    restore_wait_updates_ = 0;
    remembered_cruise_speed_ = 0.0f;
    neutral_entry_speed_ = 0.0f;
    neutral_entry_rpm_ = 0.0f;
    cruise_active_seen_during_sailing_ = false;
    resume_cruise_after_restore_ = false;
    cruise_resume_wait_logged_ = false;
    restore_last_clutch_sample_sequence_ = clutch_sample_sequence_;
    restore_clutch_wait_logged_ = false;
    restore_retry_exhausted_ = false;
    restore_failure_count_ = 0;
    restore_pending_gear_ = 0;
    restore_retry_delay_updates_ = 0.0f;
    input.cancel_gear_command();
    input.cancel_gear_drive_command();
    input.set_clutch_hold(false);
    automatic_gear_drive_requested_ = false;
    automatic_gear_drive_press_sequence_ = input.gear_drive_press_count();
    clear_cruise_sailing_ratio_snapshot();
    if (sailing_phase_ != SailingPhase::idle &&
        sailing_phase_ != SailingPhase::completed &&
        sailing_phase_ != SailingPhase::aborted)
    {
        transition_sailing_phase(SailingPhase::aborted, "sailing.manual_override");
    }

    if (confirmed_gear >= 1 && confirmed_gear <= effective_max_gear)
    {
        remembered_gear_ = confirmed_gear;
        if (config.shift_logging && logger)
        {
            char b[180];
            std::snprintf(b, sizeof(b), "EcoDrive: manual override remembered gear %d", remembered_gear_);
            logger(b);
        }
    }
}

void CoastingController::reset(bool preserve_automatic_gearbox_handoff)
{
    const SailingPhase saved_phase = sailing_phase_;
    const bool preserve_handoff =
        preserve_automatic_gearbox_handoff && is_automatic_gearbox_handoff();
    const bool preserve_restore =
        preserve_handoff && is_restore_in_progress();
    const int saved_remembered_gear = remembered_gear_;
    const int saved_restore_target = restore_target_gear_;
    const int saved_restore_minimum = restore_minimum_gear_;
    const float saved_cruise_speed = remembered_cruise_speed_;
    const float saved_cruise_entry_hold = cruise_sailing_entry_hold_updates_;
    const float saved_neutral_entry_speed = neutral_entry_speed_;
    const float saved_neutral_entry_rpm = neutral_entry_rpm_;
    const bool saved_cruise_active_seen = cruise_active_seen_during_sailing_;
    const bool saved_resume_cruise = resume_cruise_after_restore_;
    const bool saved_cruise_sailing_recovery = cruise_sailing_recovery_;
    const bool saved_cruise_resume_wait_logged = cruise_resume_wait_logged_;
    const PowertrainContext saved_ratio_snapshot =
        cruise_sailing_ratio_snapshot_;
    const int saved_ratio_snapshot_max_gear =
        cruise_sailing_ratio_snapshot_max_gear_;
    const bool saved_ratio_snapshot_valid =
        cruise_sailing_ratio_snapshot_valid_;
    const bool saved_ratio_fallback_logged =
        cruise_sailing_ratio_fallback_logged_;
    const bool saved_drive_requested = automatic_gear_drive_requested_;
    const std::uint64_t saved_drive_press_sequence =
        automatic_gear_drive_press_sequence_;
    const std::uint64_t saved_toggle_sequence =
        automatic_gearbox_toggle_sequence_;
    const std::uint64_t saved_return_toggle_sequence =
        automatic_gearbox_return_toggle_sequence_;
    const float saved_handoff_wait_updates =
        automatic_gearbox_wait_updates_;
    const float saved_handoff_diagnostic_updates =
        automatic_gearbox_diagnostic_updates_;
    const int saved_rejected_gear = automatic_gearbox_rejected_gear_;
    const AutomaticGearRejectionReason saved_rejection_reason =
        automatic_gearbox_rejection_reason_;
    const float saved_brake_entry_updates = brake_automatic_entry_updates_;
    const std::uint64_t saved_brake_entry_toggle_sequence =
        brake_automatic_entry_toggle_sequence_;
    const std::uint64_t saved_brake_return_toggle_sequence =
        brake_automatic_return_toggle_sequence_;
    const bool saved_brake_return_requested =
        brake_automatic_return_requested_;

    remembered_gear_ = 0;
    remembered_cruise_speed_ = 0.0f;
    cruise_sailing_entry_hold_updates_ = 0.0f;
    neutral_sailing_overspeed_updates_ = 0.0f;
    neutral_sailing_brake_updates_ = 0.0f;
    neutral_sailing_retarder_updates_ = 0.0f;
    neutral_sailing_speed_limit_updates_ = 0.0f;
    neutral_entry_speed_ = 0.0f;
    neutral_entry_rpm_ = 0.0f;
    cruise_active_seen_during_sailing_ = false;
    resume_cruise_after_restore_ = false;
    cruise_resume_wait_logged_ = false;
    clear_cruise_sailing_ratio_snapshot();
    stop_gear_coasting();
    if (!preserve_handoff && saved_phase != SailingPhase::idle)
    {
        last_sailing_phase_from_ = static_cast<int>(saved_phase);
        last_sailing_phase_to_ = static_cast<int>(SailingPhase::idle);
        last_sailing_transition_code_ =
            "sailing.input_interruption.abandoned";
        ++sailing_transition_sequence_;
    }
    sailing_phase_ = preserve_handoff ? saved_phase : SailingPhase::idle;
    restore_target_gear_ = 0;
    restore_minimum_gear_ = 0;
    restore_wait_updates_ = 0.0f;
    restore_throttle_updates_ = 0.0f;
    effective_throttle_zero_updates_ = 0.0f;
    effective_clutch_readback_ = 0.0f;
    clutch_sample_sequence_ = 0;
    restore_last_clutch_sample_sequence_ = 0;
    restore_clutch_wait_logged_ = false;
    restore_retry_exhausted_ = false;
    restore_failure_count_ = 0;
    restore_pending_gear_ = 0;
    restore_retry_delay_updates_ = 0.0f;
    brake_automatic_entry_updates_ = 0.0f;
    brake_automatic_entry_toggle_sequence_ = 0;
    brake_automatic_return_toggle_sequence_ = 0;
    brake_automatic_return_requested_ = false;
    brake_automatic_wait_logged_ = false;

    // Preserve the phase itself with its supporting transaction data. This
    // matters when SCS deactivates while Automatic is already selected: the
    // input queue is cleared, but the next fresh telemetry frame still needs
    // to know whether it is waiting for Automatic selection or the return
    // to Sequential. Input-device inactivity passes false and abandons it.
    automatic_gearbox_wait_logged_ = false;
    automatic_gearbox_rejected_gear_ =
        preserve_handoff ? saved_rejected_gear : 0;
    automatic_gearbox_rejection_reason_ =
        preserve_handoff
            ? saved_rejection_reason
            : AutomaticGearRejectionReason::none;
    automatic_gearbox_wait_updates_ =
        preserve_handoff ? saved_handoff_wait_updates : 0.0f;
    automatic_gearbox_diagnostic_updates_ =
        preserve_handoff ? saved_handoff_diagnostic_updates : 0.0f;
    automatic_gearbox_toggle_sequence_ =
        preserve_handoff ? saved_toggle_sequence : 0;
    automatic_gear_drive_requested_ =
        preserve_handoff && saved_drive_requested;
    automatic_gear_drive_press_sequence_ =
        preserve_handoff ? saved_drive_press_sequence : 0;
    automatic_gearbox_return_toggle_sequence_ =
        preserve_handoff ? saved_return_toggle_sequence : 0;

    if (preserve_handoff)
    {
        remembered_gear_ = saved_remembered_gear;
        remembered_cruise_speed_ = saved_cruise_speed;
        cruise_sailing_entry_hold_updates_ = saved_cruise_entry_hold;
        neutral_entry_speed_ = saved_neutral_entry_speed;
        neutral_entry_rpm_ = saved_neutral_entry_rpm;
        cruise_active_seen_during_sailing_ = saved_cruise_active_seen;
        resume_cruise_after_restore_ = saved_resume_cruise;
        cruise_sailing_recovery_ = saved_cruise_sailing_recovery;
        cruise_resume_wait_logged_ = saved_cruise_resume_wait_logged;
        cruise_sailing_ratio_snapshot_ = saved_ratio_snapshot;
        cruise_sailing_ratio_snapshot_max_gear_ =
            saved_ratio_snapshot_max_gear;
        cruise_sailing_ratio_snapshot_valid_ =
            saved_ratio_snapshot_valid;
        cruise_sailing_ratio_fallback_logged_ =
            saved_ratio_fallback_logged;
        brake_automatic_entry_updates_ = saved_brake_entry_updates;
        brake_automatic_entry_toggle_sequence_ =
            saved_brake_entry_toggle_sequence;
        brake_automatic_return_toggle_sequence_ =
            saved_brake_return_toggle_sequence;
        brake_automatic_return_requested_ =
            saved_brake_return_requested;
        restore_target_gear_ = preserve_restore ? saved_restore_target : 0;
        restore_minimum_gear_ = preserve_restore ? saved_restore_minimum : 0;
        restore_last_clutch_sample_sequence_ = clutch_sample_sequence_;
    }
}
}
