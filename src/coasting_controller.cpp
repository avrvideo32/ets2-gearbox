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
constexpr float COAST_DOWNSHIFT_RPM_MARGIN = 200.0f;
constexpr float COAST_DOWNSHIFT_FALLBACK_RATIO = 1.20f;

float safe_coast_landing_rpm_limit(const PowertrainContext& context)
{
    const float limit = std::isfinite(context.rpm_limit) && context.rpm_limit > 500.0f
        ? context.rpm_limit
        : 2300.0f;
    return std::max(800.0f, limit - COAST_DOWNSHIFT_RPM_MARGIN);
}

bool coast_downshift_is_safe(
    int target_gear,
    float speed,
    float current_rpm,
    const PowertrainContext& context)
{
    if (target_gear < 1 || !std::isfinite(speed))
        return false;

    float landing_rpm = 0.0f;
    if (context.has_exact_ratios())
    {
        landing_rpm = context.calculate_engine_rpm(target_gear, speed);
    }
    else
    {
        if (!std::isfinite(current_rpm) || current_rpm <= 0.0f)
            return false;
        landing_rpm = current_rpm * COAST_DOWNSHIFT_FALLBACK_RATIO;
    }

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

    for (unsigned step = steps; step > 0; --step)
    {
        const int candidate = current_gear - static_cast<int>(step);
        if (coast_downshift_is_safe(candidate, speed, current_rpm, context))
            return candidate;
    }

    return current_gear;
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
    coasting_start_speed_ = std::fabs(current_speed);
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
        !coast_downshift_is_safe(next_gear, current_speed, current_rpm, context))
    {
        if (config.shift_logging && logger)
            logger("EcoDrive: in-gear coast stopped; next downshift is not RPM-safe.");
        stop_gear_coasting();
        return;
    }

    if (!input.request_command(InputDevice::Command::gear_down))
        return;

    shift_in_progress = true;
    requested_gear = next_gear;
    shift_purpose = ShiftPurpose::coast_downshift;
    shift_wait_updates = 0.0f;
    coast_wait_updates_ = 0.0f;

    if (config.shift_logging && logger)
    {
        char message[180];
        std::snprintf(
            message, sizeof(message),
            "EcoDrive: COAST downshift request %d -> %d (one acknowledged step)",
            current_gear, next_gear);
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
    int remembered,
    int effective_max_gear,
    const PowertrainContext& context) const
{
    // Normalize caller-supplied limits before using std::clamp; clamp requires
    // its lower bound to be no greater than its upper bound.
    const int maximum_gear = std::clamp(effective_max_gear, 1, 32);
    const int safe_takeoff_gear = std::clamp(takeoff_gear, 1, maximum_gear);

    if (!std::isfinite(speed))
        return safe_takeoff_gear;

    const float abs_speed = std::fabs(speed);
    if (abs_speed <= STANDSTILL_SPEED_THRESHOLD)
        return safe_takeoff_gear;

    const int rolling_minimum =
        rolling_recovery_min_gear(abs_speed, safe_takeoff_gear, maximum_gear);

    if (context.has_exact_ratios())
    {
        const float configured_limit =
            std::isfinite(context.rpm_limit) && context.rpm_limit > 500.0f
                ? context.rpm_limit
                : 2300.0f;
        constexpr float RESTORE_RPM_SAFETY_MARGIN = 150.0f;
        constexpr float MAX_REENGAGE_RPM = 1700.0f;
        const float safe_landing_rpm_max =
            std::min(MAX_REENGAGE_RPM, configured_limit - RESTORE_RPM_SAFETY_MARGIN);

        int best_gear = 0;
        float best_diff = 99999.0f;
        constexpr float TARGET_REENGAGE_RPM = 1250.0f;

        // Only consider gears with a real ratio and a predicted landing RPM
        // below the truck's configured engine limit minus a safety margin.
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

        // Zero explicitly means that no ratio-backed gear is safe at this
        // road speed. Do not fall back to takeoff gear and risk an over-rev.
        return best_gear;
    }

    // Without exact transmission ratios, retain the conservative speed-based
    // estimate. There is no trustworthy RPM calculation available in this case.
    const float max_speed_reference = 25.0f;
    const float speed_per_gear = max_speed_reference / static_cast<float>(maximum_gear);
    int speed_gear = static_cast<int>(std::round(abs_speed / speed_per_gear));
    speed_gear = std::clamp(speed_gear, rolling_minimum, maximum_gear);

    if (remembered >= safe_takeoff_gear &&
        remembered <= maximum_gear &&
        coasting_start_speed_ > STANDSTILL_SPEED_THRESHOLD)
    {
        const float speed_ratio =
            std::clamp(abs_speed / coasting_start_speed_, 0.20f, 1.05f);
        const int scaled_gear = std::clamp(
            static_cast<int>(std::round(remembered * speed_ratio)),
            rolling_minimum,
            remembered);
        speed_gear = std::max(speed_gear, scaled_gear);
    }

    return std::clamp(speed_gear, rolling_minimum, maximum_gear);
}

void CoastingController::start_restore_if_needed(InputDevice& input, int current_gear, float speed, float driver_throttle, bool cruise_active, bool driver_wants_drive, bool shift_in_progress, int minimum_gear, int effective_max_gear, const Config& config, const std::function<void(const char*)>& logger, const PowertrainContext& context, bool force_restore)
{
    if (shift_in_progress || restore_in_progress_ || current_gear != 0)
        return;

    const float abs_speed = std::fabs(speed);
    const bool has_cruise_memory = remembered_cruise_speed() > 0.10f;
    const bool cruise_restore_needed = has_cruise_memory && abs_speed <= remembered_cruise_speed() - 0.05f;
    const bool standstill_takeoff_request = abs_speed <= STANDSTILL_SPEED_THRESHOLD && (driver_throttle > THROTTLE_RELEASE_THRESHOLD || cruise_active);
    const bool low_speed_safety_restore = abs_speed <= NEUTRAL_COASTING_RESTORE_SPEED;
    const bool driver_restore_needed = driver_wants_drive && (driver_throttle >= config.restore_throttle || restore_throttle_updates_ >= RESTORE_THROTTLE_DEBOUNCE_UPDATES);

    if (!force_restore && !cruise_restore_needed && !driver_restore_needed && !standstill_takeoff_request && !low_speed_safety_restore)
        return;

    const int safe_max = std::max(1, effective_max_gear);
    const int takeoff = std::clamp(config.takeoff_gear, 1, safe_max);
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
            speed, recovery_minimum, remembered, safe_max, context);

        if (restore_target_gear_ < recovery_minimum)
        {
            if (config.shift_logging && logger)
                logger("EcoDrive: neutral recovery deferred; no RPM-safe gear is available at current speed.");
            return;
        }
    }

    restore_target_gear_ =
        std::clamp(restore_target_gear_, recovery_minimum, safe_max);
    post_neutral_recovery_ = false;
    // Keep the drivetrain disconnected while moving through intermediate
    // gears. The clutch is released only after the RPM-safe target is selected.
    input.set_clutch_hold(true);
    restore_in_progress_ = true;
    restore_wait_updates_ = 0;
    restore_throttle_updates_ = 0;

    if (config.shift_logging && logger)
    {
        char b[280];
        std::snprintf(b, sizeof(b), "EcoDrive: neutral -> FAST restoring gear %d (remembered %d, speed %.2f m/s%s%s)", restore_target_gear_, remembered, abs_speed, cruise_restore_needed ? ", cruise speed threshold reached" : "", force_restore ? ", forced safety restore" : "");
        logger(b);
    }
}

void CoastingController::update_restore_logic(InputDevice& input, int current_gear, bool driver_wants_drive, int effective_max_gear, const Config& config, const std::function<void(const char*)>& logger, bool& shift_in_progress, int& requested_gear, ShiftPurpose& shift_purpose, float& shift_wait_updates, float elapsed_updates)
{
    if (!restore_in_progress_)
        return;

    if (current_gear >= 1 && (restore_target_gear_ <= 0 || current_gear >= restore_target_gear_))
    {
        restore_in_progress_ = false;
        restore_target_gear_ = 0;
        restore_wait_updates_ = 0;
        input.set_clutch_hold(false);
        remembered_gear_ = current_gear;
        post_neutral_recovery_ = true;

        // Cruise is resumed only after the speed-matched (or standstill takeoff)
        // restoration target has been confirmed.
        if (remembered_cruise_speed() > 0.10f)
        {
            input.request_command(InputDevice::Command::cruise_resume);
            if (config.shift_logging && logger) logger("EcoDrive: safe restoration gear confirmed -> queued cruise resume.");
        }
        else if (config.shift_logging && logger)
        {
            logger("EcoDrive: gear restoration complete.");
        }
        return;
    }

    (void)driver_wants_drive;

    if (restore_target_gear_ < 1 || restore_target_gear_ > effective_max_gear)
    {
        restore_in_progress_ = false;
        restore_target_gear_ = 0;
        restore_wait_updates_ = 0;
        input.set_clutch_hold(false);
        return;
    }

    if (shift_in_progress)
        return;

    restore_wait_updates_ += std::max(0.0f, elapsed_updates);
    if (restore_wait_updates_ < static_cast<float>(config.restore_wait_updates))
        return;

    if (current_gear >= effective_max_gear)
        return;

    // Recovery is deliberately acknowledged one gear at a time. Holding the
    // clutch prevents a high-speed intermediate gear from loading the engine.
    const int next_gear = current_gear + 1;
    if (input.request_command(InputDevice::Command::gear_up))
    {
        shift_in_progress = true;
        requested_gear = next_gear;
        shift_purpose = ShiftPurpose::restore;
        shift_wait_updates = 0;
        restore_wait_updates_ = config.restore_wait_updates;

        if (config.shift_logging && logger)
        {
            char b[200];
            std::snprintf(
                b, sizeof(b),
                "EcoDrive: FAST RESTORE step %d -> %d | RPM-safe target %d",
                current_gear, requested_gear, restore_target_gear_);
            logger(b);
        }
    }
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
        input.cancel_burst();
        input.set_clutch_hold(false);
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
        remembered_gear_ = confirmed_gear;
        if (confirmed_gear >= restore_target_gear_)
        {
            restore_in_progress_ = false;
            restore_target_gear_ = 0;
            restore_wait_updates_ = 0;
            input.set_clutch_hold(false);
            post_neutral_recovery_ = true;

            if (remembered_cruise_speed() > 0.10f)
            {
                input.request_command(InputDevice::Command::cruise_resume);
                if (config.shift_logging && logger)
                    logger("EcoDrive: RPM-safe restoration target confirmed -> queued cruise resume.");
            }
            else if (config.shift_logging && logger)
            {
                logger("EcoDrive: gear restoration complete.");
            }
        }
        else
        {
            // The next one-step command must wait for this gear acknowledgement.
            restore_wait_updates_ = 0.0f;
        }
    }
}

void CoastingController::on_manual_override(InputDevice& input, int confirmed_gear, int effective_max_gear, const Config& config, const std::function<void(const char*)>& logger)
{
    stop_gear_coasting();
    restore_in_progress_ = false;
    restore_target_gear_ = 0;
    restore_wait_updates_ = 0;
    post_neutral_recovery_ = false;
    remembered_cruise_speed_ = 0.0f;
    input.cancel_burst();
    input.set_clutch_hold(false);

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

void CoastingController::reset()
{
    remembered_gear_ = 0;
    coasting_start_speed_ = 0.0f;
    remembered_cruise_speed_ = 0.0f;
    stop_gear_coasting();
    restore_in_progress_ = false;
    restore_target_gear_ = 0;
    restore_wait_updates_ = 0;
    restore_throttle_updates_ = 0;
    effective_throttle_zero_updates_ = 0;
    post_neutral_recovery_ = false;
}
}
