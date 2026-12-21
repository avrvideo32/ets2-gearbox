#include "shifter.h"
#include "coasting_controller.h"
#include "adaptive_learner.h"
#include "trip_tracker.h"
#include <cmath>
#include <cstdio>
#include <algorithm>
#include <limits>
#include <cstring>

namespace ecodrive
{
namespace
{
const char* multi_upshift_rejection_code(const char* reason)
{
    if (!reason) return "skip_shift.rejected.no_safe_candidate";
    if (std::strcmp(reason, "multi-upshift feature disabled") == 0)
        return "skip_shift.rejected.disabled";
    if (std::strcmp(reason, "destination ceiling leaves no skip gear") == 0 ||
        std::strcmp(reason, "three-step burst ceiling leaves no candidate") == 0)
        return "skip_shift.rejected.destination_limit";
    if (std::strcmp(reason, "current gear ratio unavailable") == 0 ||
        std::strcmp(reason, "current gear ratio invalid") == 0 ||
        std::strcmp(reason, "one or more intermediate ratios are missing") == 0)
        return "skip_shift.rejected.ratio_unavailable";
    if (std::strcmp(reason, "strong-throttle gate not met") == 0)
        return "skip_shift.rejected.throttle_gate";
    if (std::strcmp(reason, "cargo mass exceeds skip-upshift limit") == 0)
        return "skip_shift.rejected.cargo_limit";
    if (std::strcmp(reason, "positive-speed-trend gate not met") == 0)
        return "skip_shift.rejected.speed_trend";
    if (std::strcmp(reason, "engine RPM limit leaves no safe landing window") == 0)
        return "skip_shift.rejected.rpm_window";
    if (std::strcmp(reason, "ratio-derived landing window is infeasible") == 0)
        return "skip_shift.rejected.landing_window";
    return "skip_shift.rejected.no_safe_candidate";
}

// Allow ordinary gear changes up to two seconds to reach telemetry. Multi-step
// shifts still send only one command per acknowledgement, so this longer
// window cannot queue or overshoot additional gear changes.
constexpr float MAX_SHIFT_WAIT_GEAR_UPDATES = 120.0f;
// Recovery advances through one gear at a time with the clutch held.
// Allow each telemetry acknowledgement up to two seconds before aborting
// recovery and releasing the clutch.
constexpr float MAX_RESTORE_SHIFT_WAIT_GEAR_UPDATES = 120.0f;
constexpr float THROTTLE_RELEASE_THRESHOLD = 0.02f;
constexpr float STANDSTILL_SPEED_THRESHOLD = 0.50f;
// Require a short stable stop before correcting a tall gear. At 60 Hz this
// is 100 ms; elapsed update-equivalents keep the debounce frame-rate neutral.
constexpr float STANDSTILL_TAKEOFF_STABLE_UPDATES_REQUIRED = 6.0f;
// Keep a confirmed stop actionable briefly after ETS2 reports Neutral and then
// selects a tall launch gear while the truck has already begun to creep.
constexpr float STANDSTILL_LAUNCH_GRACE_SPEED_MPS = 2.0f;
constexpr float STANDSTILL_LAUNCH_GRACE_UPDATES = 180.0f;
constexpr float POST_SHIFT_DRIVE_GRACE_UPDATES = 25.0f;
constexpr float MULTI_UPSHIFT_STRONG_THROTTLE = 0.45f;
constexpr float MULTI_UPSHIFT_MIN_SPEED_GAIN = 0.01f;
constexpr float LOAD_DOWNSHIFT_COOLDOWN_UPDATES = 30.0f;
constexpr float LOAD_DOWNSHIFT_UPSHIFT_BLOCK_UPDATES = 180.0f;
constexpr float MANUAL_BRAKE_MIN_SPEED = 4.0f;
// Service-brake downshifts continue until the standstill controller takes
// over at the same crawl threshold; do not leave a 1.5-to-0.5 m/s dead band.
constexpr float BRAKE_DOWNSHIFT_MIN_SPEED_MPS = 0.50f;
constexpr float BRAKE_NEUTRAL_RECOVERY_MAX_SPEED_MPS = 2.50f;
constexpr float BRAKE_DOWNSHIFT_MIN_LANDING_RPM = 800.0f;
// ATS/ETS can report Neutral for part of a sequential transmission transition.
// Use the normal two-second acknowledgement window, but never send another
// gear pulse until a forward gear is actually confirmed.
constexpr float BRAKE_NEUTRAL_READBACK_GRACE_UPDATES = 120.0f;
constexpr float MANUAL_BRAKE_STABLE_UPDATES_REQUIRED = 3.0f;
constexpr float BRAKE_LAUNCH_GEAR_HOLD_UPDATES_REQUIRED = 60.0f;
constexpr float RETARDER_DOWNSHIFT_COOLDOWN_UPDATES = 25.0f;
constexpr float NORMAL_DOWNSHIFT_STABLE_UPDATES_REQUIRED = 4.0f;
constexpr float CRUISE_ECONOMY_COOLDOWN_UPDATES = 25.0f;
constexpr float CRUISE_SPEED_TOLERANCE = 0.015f;
constexpr float CRUISE_TARGET_SPEED_TOLERANCE = 0.35f;
constexpr float CRUISE_SPEED_LOSS_TO_REJECT = 0.15f;
constexpr float CRUISE_ECONOMY_SPEED_LOSS_DELTA = 0.003f;
constexpr float CRUISE_ECONOMY_SPEED_LOSS_UPDATES_REQUIRED = 12.0f;
constexpr float CRUISE_ECONOMY_SPEED_RECOVERY_UPDATES_REQUIRED = 18.0f;
constexpr float CRUISE_ECONOMY_TARGET_TOLERANCE_MPS = 0.5f;
constexpr float CRUISE_ECONOMY_SPEED_RECOVERY_GAIN_MPS = 0.15f;
constexpr float NEUTRAL_RECOVERY_UPSHIFT_RPM = 1800.0f;
constexpr float NEUTRAL_RECOVERY_EXIT_RPM = 1600.0f;
constexpr float LOAD_DOWNSHIFT_THROTTLE_THRESHOLD = 0.35f;
constexpr float LOAD_DOWNSHIFT_STABLE_UPDATES_REQUIRED = 12.0f;
constexpr float LOAD_DOWNSHIFT_SPEED_CHANGE_TOLERANCE = 0.02f;
constexpr float CRUISE_LOAD_DOWNSHIFT_MIN_SPEED_LOSS_MPS = 0.15f;
constexpr float MILD_GRADE_LOAD_DOWNSHIFT_MIN_SPEED_LOSS_MPS = 0.25f;
constexpr float LOAD_DOWNSHIFT_CLEAR_SPEED_GAIN_MPS = 0.06f;
constexpr float LOAD_DOWNSHIFT_EARLY_RESPONSE_SPEED_LOSS_MPS = 0.60f;
constexpr float LOAD_DOWNSHIFT_EARLY_RESPONSE_STABLE_UPDATES_REQUIRED = 30.0f;
constexpr float CRUISE_FAILED_GEAR_BLOCK_UPDATES = 240.0f;
constexpr float UPHILL_BAD_UPSHIFT_COOLDOWN_UPDATES = 300.0f; // 5 seconds at 60 update-equivalents/second.
constexpr float UPHILL_BAD_UPSHIFT_GRADE_THRESHOLD = 1.5f;
constexpr float UPHILL_HOLD_UPSHIFT_MAX_RPM = 1550.0f;
constexpr float UPHILL_EARLY_DOWNSHIFT_MIN_RPM = 1400.0f;
constexpr float UPHILL_DOWNSHIFT_LANDING_RPM = 1450.0f;
constexpr float ADAPTIVE_RETRY_SPEED_GAIN = 0.10f;
constexpr float CRUISE_ACTIVE_SPEED_THRESHOLD = 0.10f;

constexpr float POST_NEUTRAL_RECOVERY_MIN_RPM = 950.0f;
constexpr float POST_NEUTRAL_RECOVERY_TARGET_RPM = 1250.0f;
constexpr float POST_NEUTRAL_RECOVERY_MAX_RPM = 1700.0f;
constexpr float POST_NEUTRAL_RECOVERY_RPM_MARGIN = 150.0f;

float post_neutral_recovery_rpm_ceiling(const PowertrainContext& context)
{
    const float engine_limit =
        std::isfinite(context.rpm_limit) && context.rpm_limit > 500.0f
            ? context.rpm_limit
            : 2300.0f;
    return std::min(
        POST_NEUTRAL_RECOVERY_MAX_RPM,
        engine_limit - POST_NEUTRAL_RECOVERY_RPM_MARGIN);
}

int find_post_neutral_cruise_gear(
    int current_gear,
    int maximum_gear,
    float current_speed,
    float cruise_target_speed,
    const PowertrainContext& context)
{
    if (!context.has_ratio_for_gear(current_gear) ||
        !context.has_usable_ratio_data() ||
        !std::isfinite(current_speed) ||
        !std::isfinite(cruise_target_speed) ||
        current_speed <= 0.1f ||
        cruise_target_speed <= 0.1f)
    {
        return 0;
    }

    const float rpm_ceiling = post_neutral_recovery_rpm_ceiling(context);
    if (rpm_ceiling < POST_NEUTRAL_RECOVERY_MIN_RPM)
        return 0;

    int best_gear = 0;
    float best_rpm_distance = std::numeric_limits<float>::max();

    for (int candidate = current_gear + 1;
         candidate <= maximum_gear;
         ++candidate)
    {
        // Recovery sends acknowledged single-step commands through every
        // intermediate gear. Never skip a gear whose ratio cannot be checked.
        if (!context.has_ratio_for_gear(candidate))
            break;

        const float current_landing =
            context.calculate_engine_rpm(candidate, current_speed);
        const float cruise_landing =
            context.calculate_engine_rpm(candidate, cruise_target_speed);

        if (!std::isfinite(current_landing) ||
            !std::isfinite(cruise_landing) ||
            current_landing < POST_NEUTRAL_RECOVERY_MIN_RPM ||
            cruise_landing < POST_NEUTRAL_RECOVERY_MIN_RPM ||
            current_landing > rpm_ceiling ||
            cruise_landing > rpm_ceiling)
        {
            continue;
        }

        const float average_landing =
            (current_landing + cruise_landing) * 0.5f;
        const float distance =
            std::fabs(average_landing - POST_NEUTRAL_RECOVERY_TARGET_RPM);
        if (distance < best_rpm_distance)
        {
            best_rpm_distance = distance;
            best_gear = candidate;
        }
    }

    return best_gear;
}

bool current_post_neutral_cruise_gear_is_safe(
    int current_gear,
    int maximum_gear,
    float current_speed,
    float cruise_target_speed,
    const PowertrainContext& context)
{
    // At the effective top gear there is no taller recovery candidate to
    // search for; ordinary logic can safely resume (protective downshifts
    // still run before this check).
    if (current_gear == maximum_gear)
        return true;

    if (current_gear < 1 ||
        current_gear > maximum_gear ||
        !context.has_ratio_for_gear(current_gear) ||
        !std::isfinite(current_speed) ||
        !std::isfinite(cruise_target_speed) ||
        current_speed <= 0.1f ||
        cruise_target_speed <= 0.1f)
    {
        return false;
    }

    const float rpm_ceiling = post_neutral_recovery_rpm_ceiling(context);
    if (rpm_ceiling < POST_NEUTRAL_RECOVERY_MIN_RPM)
        return false;

    const float current_rpm =
        context.calculate_engine_rpm(current_gear, current_speed);
    const float cruise_rpm =
        context.calculate_engine_rpm(current_gear, cruise_target_speed);

    // Keep recovery latched if the current ratio is unsafe at either the
    // present road speed or the saved cruise target. When it is safe at both,
    // a missing/unsafe taller ratio is not a reason to block all normal shifts.
    return std::isfinite(current_rpm) &&
           std::isfinite(cruise_rpm) &&
           current_rpm >= POST_NEUTRAL_RECOVERY_MIN_RPM &&
           cruise_rpm >= POST_NEUTRAL_RECOVERY_MIN_RPM &&
           current_rpm <= rpm_ceiling &&
           cruise_rpm <= rpm_ceiling;
}

int find_safe_downshift_target(
    int current_gear,
    float speed,
    float current_rpm,
    float minimum_landing_rpm,
    const PowertrainContext& context,
    float minimum_speed = MANUAL_BRAKE_MIN_SPEED,
    bool* missing_ratio = nullptr)
{
    if (missing_ratio)
        *missing_ratio = false;
    if (current_gear <= 1 || speed < minimum_speed)
        return 0;

    const float rpm_limit = context.rpm_limit > 500.0f
        ? context.rpm_limit - 150.0f
        : 2150.0f;

    if (minimum_landing_rpm >= rpm_limit)
        return 0;

    // Walk downward from the current gear. Every selected target needs its
    // own verified ratio; never substitute an assumed ratio multiplier or
    // skip across an unknown intermediate gear.
    for (int candidate = current_gear - 1; candidate >= 1; --candidate)
    {
        float landing = 0.0f;
        if (context.has_ratio_for_gear(candidate))
        {
            landing = context.calculate_engine_rpm(candidate, speed);
            if (!std::isfinite(landing) || landing <= 0.0f)
                break;
        }
        else
        {
            // A fixed multiplier cannot prove landing RPM for all 12/16-speed
            // mod transmissions. Do not approve a safety-critical downshift
            // from an assumed ratio; wait until this candidate is verifiable.
            if (missing_ratio)
                *missing_ratio = true;
            return 0;
        }

        if (landing > rpm_limit)
            break;
        if (landing >= minimum_landing_rpm)
            return candidate;

    }
    return 0;
}

// During service braking, target a useful engine-braking RPM rather than
// accepting the first gear that merely clears the normal 1,200 RPM floor.
// The hard over-rev ceiling is always calculated from the CURRENT road speed;
// every candidate and intermediate ratio must be known and <= rpm_limit - 150.
bool is_next_brake_downshift_rpm_safe(
    int current_gear,
    float current_speed,
    const PowertrainContext& context)
{
    if (current_gear <= 1 || !std::isfinite(current_speed))
        return false;

    const float hard_rpm_ceiling =
        std::isfinite(context.rpm_limit) && context.rpm_limit > 500.0f
            ? context.rpm_limit - 150.0f
            : 2150.0f;
    const int next_gear = current_gear - 1;
    const float landing_rpm =
        context.calculate_engine_rpm(next_gear, current_speed);
    return context.has_ratio_for_gear(next_gear) &&
           std::isfinite(landing_rpm) &&
           landing_rpm > 0.0f &&
           std::isfinite(hard_rpm_ceiling) &&
           landing_rpm <= hard_rpm_ceiling;
}

int find_lowest_safe_brake_gear(
    int current_gear,
    float speed,
    const PowertrainContext& context,
    int minimum_gear = 1,
    float minimum_speed = BRAKE_DOWNSHIFT_MIN_SPEED_MPS)
{
    if (current_gear <= minimum_gear ||
        minimum_gear < 1 ||
        !std::isfinite(speed) ||
        speed < minimum_speed)
        return 0;

    const float hard_rpm_ceiling =
        std::isfinite(context.rpm_limit) && context.rpm_limit > 500.0f
            ? context.rpm_limit - 150.0f
            : 2150.0f;
    if (!std::isfinite(hard_rpm_ceiling) || hard_rpm_ceiling <= 0.0f)
        return 0;

    const float target_braking_rpm =
        std::min(1550.0f, hard_rpm_ceiling);
    int lowest_safe_gear = 0;

    for (int candidate = current_gear - 1;
         candidate >= minimum_gear;
         --candidate)
    {
        if (!context.has_ratio_for_gear(candidate))
            return 0;

        const float landing_rpm =
            context.calculate_engine_rpm(candidate, speed);
        if (!std::isfinite(landing_rpm) || landing_rpm <= 0.0f)
            return 0;

        // The current-speed ceiling is a hard limit, not a preferred band.
        // Once a ratio exceeds it, all still-lower gears are unsafe.
        if (landing_rpm > hard_rpm_ceiling)
            break;

        lowest_safe_gear = candidate;
        // Walk down until the first ratio reaches the stronger braking band.
        // If no safe ratio reaches it, use the lowest ratio that was proven safe.
        if (landing_rpm >= target_braking_rpm)
            return candidate;
    }

    return lowest_safe_gear;
}

struct MultiUpshiftPlan
{
    int target_gear = 0;
    float trigger_rpm = 0.0f;
    float predicted_landing_rpm = 0.0f;
    float minimum_landing_rpm = 950.0f;
    float maximum_landing_rpm = 0.0f;
};

bool find_multi_upshift_plan(
    int current_gear,
    int maximum_gear,
    float current_rpm,
    float speed,
    float speed_delta,
    float throttle,
    float upshift_rpm,
    const Config& config,
    const PowertrainContext& context,
    MultiUpshiftPlan& plan,
    const char*& rejection_reason)
{
    plan = {};
    rejection_reason = "no feasible ratio-backed destination";

    if (!config.multi_upshift_enabled)
    {
        rejection_reason = "multi-upshift feature disabled";
        return false;
    }
    if (config.multi_upshift_max_gear <= current_gear + 1)
    {
        rejection_reason = "destination ceiling leaves no skip gear";
        return false;
    }
    if (!context.has_ratio_for_gear(current_gear))
    {
        rejection_reason = "current gear ratio unavailable";
        return false;
    }
    if (throttle < MULTI_UPSHIFT_STRONG_THROTTLE)
    {
        rejection_reason = "strong-throttle gate not met";
        return false;
    }
    if (std::isfinite(context.cargo_mass_kg) &&
        context.cargo_mass_kg > config.skip_upshift_max_cargo_kg)
    {
        rejection_reason = "cargo mass exceeds skip-upshift limit";
        return false;
    }
    if (speed_delta < MULTI_UPSHIFT_MIN_SPEED_GAIN)
    {
        rejection_reason = "positive-speed-trend gate not met";
        return false;
    }

    const float rpm_limit =
        std::isfinite(context.rpm_limit) && context.rpm_limit > 1200.0f
            ? context.rpm_limit
            : 2300.0f;
    constexpr float MINIMUM_POWER_SHIFT_LANDING_RPM = 950.0f;
    // The ecodrive16 New Actros ratios put 2->5 and 3->6 just below 950 RPM
    // at the live-speed validation point. Permit only these low-gear,
    // three-pulse power shifts a small 25 RPM relaxation; all other bursts
    // retain the established 950 RPM floor.
    constexpr float LOW_GEAR_THREE_STEP_LANDING_RPM = 925.0f;
    constexpr float ENGINE_RPM_SAFETY_MARGIN = 300.0f;
    const float landing_ceiling = rpm_limit - ENGINE_RPM_SAFETY_MARGIN;
    if (landing_ceiling <= LOW_GEAR_THREE_STEP_LANDING_RPM)
    {
        rejection_reason = "engine RPM limit leaves no safe landing window";
        return false;
    }

    // Option B initially limits real bursts to two or three gears. The input
    // layer accepts four as a hard API maximum for future, separately tested use.
    const int last_candidate = std::min(
        {maximum_gear,
         std::clamp(config.multi_upshift_max_gear, 1, 32),
         current_gear + 3});
    if (last_candidate <= current_gear + 1)
    {
        rejection_reason = "three-step burst ceiling leaves no candidate";
        return false;
    }

    const float current_ratio = context.get_ratio(current_gear);
    if (!std::isfinite(current_ratio) || current_ratio <= 0.0f)
    {
        rejection_reason = "current gear ratio invalid";
        return false;
    }

    bool saw_missing_ratio = false;
    bool saw_infeasible_window = false;
    for (int candidate = last_candidate; candidate > current_gear + 1; --candidate)
    {
        bool path_has_all_ratios = true;
        for (int gear = current_gear + 1; gear <= candidate; ++gear)
        {
            if (!context.has_ratio_for_gear(gear))
            {
                path_has_all_ratios = false;
                saw_missing_ratio = true;
                break;
            }
        }
        if (!path_has_all_ratios)
            continue;

        const float candidate_ratio = context.get_ratio(candidate);
        const float ratio_factor = candidate_ratio / current_ratio;
        if (!std::isfinite(ratio_factor) ||
            ratio_factor <= 0.0f ||
            ratio_factor >= 1.0f)
        {
            saw_infeasible_window = true;
            continue;
        }

        // Only a three-pulse burst starting in gears 2 or 3 receives the
        // narrowly relaxed floor. Two-pulse bursts and higher-gear three-step
        // candidates retain the original 950 RPM power-shift minimum.
        const float candidate_minimum_landing_rpm =
            (current_gear >= 2 && current_gear <= 3 &&
             candidate == current_gear + 3)
                ? LOW_GEAR_THREE_STEP_LANDING_RPM
                : MINIMUM_POWER_SHIFT_LANDING_RPM;

        // Derive a candidate-specific source RPM from the actual ratio step.
        // Never tie the power-shift landing floor to downshift_rpm.
        const float minimum_trigger_rpm = std::max(
            {upshift_rpm + 150.0f,
             config.skip_upshift_rpm,
             candidate_minimum_landing_rpm / ratio_factor});
        const float maximum_trigger_rpm = std::min(
            landing_ceiling,
            landing_ceiling / ratio_factor);
        if (!std::isfinite(minimum_trigger_rpm) ||
            !std::isfinite(maximum_trigger_rpm) ||
            minimum_trigger_rpm > maximum_trigger_rpm)
        {
            saw_infeasible_window = true;
            continue;
        }

        const float predicted_landing =
            minimum_trigger_rpm * ratio_factor;
        if (!std::isfinite(predicted_landing) ||
            predicted_landing < candidate_minimum_landing_rpm ||
            predicted_landing > landing_ceiling)
        {
            saw_infeasible_window = true;
            continue;
        }

        // When the trigger has arrived, validate with the live speed-derived
        // engine RPM model before asking ETS2 to process any skip pulses.
        if (current_rpm >= minimum_trigger_rpm)
        {
            const float speed_landing =
                context.calculate_engine_rpm(candidate, speed);
            if (!std::isfinite(speed_landing) ||
                speed_landing < candidate_minimum_landing_rpm ||
                speed_landing > landing_ceiling)
            {
                saw_infeasible_window = true;
                continue;
            }
            plan.predicted_landing_rpm = speed_landing;
        }
        else
        {
            plan.predicted_landing_rpm = predicted_landing;
        }

        plan.target_gear = candidate;
        plan.trigger_rpm = minimum_trigger_rpm;
        plan.minimum_landing_rpm = candidate_minimum_landing_rpm;
        plan.maximum_landing_rpm = landing_ceiling;
        rejection_reason = nullptr;
        return true;
    }

    if (saw_missing_ratio)
        rejection_reason = "one or more intermediate ratios are missing";
    else if (saw_infeasible_window)
        rejection_reason = "ratio-derived landing window is infeasible";
    return false;
}

}

bool Shifter::is_brake_active() const { return brake_active_updates_ >= MANUAL_BRAKE_STABLE_UPDATES_REQUIRED; }

void Shifter::set_multi_shift_active(bool active, int start_gear, bool priority)
{
    if (active)
    {
        if (!multi_shift_active_)
            multi_shift_start_gear_ = start_gear;
        multi_shift_active_ = true;
        multi_shift_priority_ = priority;
    }
    else
    {
        multi_shift_active_ = false;
        multi_shift_start_gear_ = 0;
        multi_shift_priority_ = false;
    }
}


void Shifter::record_trace_decision(const char* code)
{
    last_trace_decision_code_ = code && *code ? code : "shift.decision.unspecified";
    ++trace_decision_sequence_;
}

void Shifter::record_trace_skip_rejection(const char* code)
{
    const char* stable_code =
        code && *code ? code : "skip_shift.rejected.unspecified";
    if (last_trace_skip_rejection_code_ == stable_code)
        return;
    last_trace_skip_rejection_code_ = stable_code;
    ++trace_skip_rejection_sequence_;
}

void Shifter::reset_multi_gear_burst_state()
{
    multi_gear_burst_ = false;
    multi_gear_burst_clutch_owned_ = false;
    multi_gear_burst_fallback_ = false;
    multi_gear_burst_fallback_step_queued_ = false;
    multi_gear_burst_last_confirmed_gear_ = 0;
    multi_gear_burst_expected_pulses_ = 0;
    multi_gear_burst_emitted_press_count_at_start_ = 0;
    multi_gear_burst_drain_updates_ = 0.0f;
}

void Shifter::on_rpm_tick(float elapsed_updates)
{
    const float elapsed = std::max(0.0f, elapsed_updates);
    auto decay = [elapsed](float& timer) { timer = std::max(0.0f, timer - elapsed); };
    decay(post_shift_drive_grace_updates_);
    decay(load_downshift_cooldown_updates_);
    decay(load_downshift_upshift_block_updates_);
    decay(retarder_downshift_cooldown_updates_);
    decay(cruise_economy_cooldown_updates_);
    decay(uphill_bad_upshift_cooldown_updates_);
    decay(post_neutral_hold_log_updates_);
    decay(multi_upshift_log_cooldown_updates_);


    if (cruise_block_updates_ > 0.0f)
    {
        decay(cruise_block_updates_);
        if (cruise_block_updates_ <= 0.0f)
        {
            cruise_blocked_upshift_gear_ = 0;
            cruise_blocked_target_speed_ = 0.0f;
        }
    }
}

void Shifter::on_speed_sample(
    float new_speed,
    float delta,
    float throttle,
    float current_cruise,
    int current_gear,
    float current_rpm,
    const Config& config,
    AdaptiveLearner& learner,
    const std::function<void(const char*)>& logger,
    float elapsed_updates,
    float engine_rpm_limit,
    const PowertrainContext& context)
{
    const float elapsed = std::max(0.0f, elapsed_updates);

    if (update_cruise_target_reference(current_cruise))
    {
        clear_cruise_economy_rejection_state();
        if (config.shift_logging && logger)
            logger("EcoDrive: cruise economy holds cleared after cumulative cruise target movement.");
    }

    if (current_cruise <= CRUISE_ACTIVE_SPEED_THRESHOLD)
    {
        cruise_speed_loss_updates_ = 0.0f;
        cruise_speed_recovery_updates_ = 0.0f;
        cruise_speed_recovery_gain_mps_ = 0.0f;
        cruise_speed_loss_hold_ = false;
    }
    else if (delta <= -CRUISE_ECONOMY_SPEED_LOSS_DELTA)
    {
        cruise_speed_loss_updates_ += elapsed;
        cruise_speed_recovery_updates_ = 0.0f;
        cruise_speed_recovery_gain_mps_ = 0.0f;
        if (!cruise_speed_loss_hold_ &&
            cruise_speed_loss_updates_ >=
                CRUISE_ECONOMY_SPEED_LOSS_UPDATES_REQUIRED)
        {
            cruise_speed_loss_hold_ = true;
            if (config.shift_logging && logger)
                logger("EcoDrive: cruise-economy upshifts held after sustained road-speed loss.");
        }
    }
    else
    {
        cruise_speed_loss_updates_ = 0.0f;
        if (cruise_speed_loss_hold_)
        {
            // Merely stabilizing is not recovery. Require at least 0.15 m/s
            // of actual net road-speed gain, plus 18 update-equivalents of
            // positive speed trend, before reopening cruise-economy upshifts.
            if (std::isfinite(delta) && delta > 0.0f)
            {
                cruise_speed_recovery_gain_mps_ += delta * elapsed;
                cruise_speed_recovery_updates_ += elapsed;
            }
            else
            {
                if (std::isfinite(delta) && delta < 0.0f)
                    cruise_speed_recovery_gain_mps_ = std::max(
                        0.0f, cruise_speed_recovery_gain_mps_ + delta * elapsed);
                cruise_speed_recovery_updates_ = 0.0f;
            }

            if (cruise_speed_recovery_gain_mps_ >=
                    CRUISE_ECONOMY_SPEED_RECOVERY_GAIN_MPS &&
                cruise_speed_recovery_updates_ >=
                    CRUISE_ECONOMY_SPEED_RECOVERY_UPDATES_REQUIRED)
            {
                cruise_speed_loss_hold_ = false;
                cruise_speed_recovery_updates_ = 0.0f;
                cruise_speed_recovery_gain_mps_ = 0.0f;
                if (config.shift_logging && logger)
                    logger("EcoDrive: cruise-economy upshift hold cleared after at least 0.15 m/s of sustained speed recovery.");
            }
        }
        else
        {
            cruise_speed_recovery_updates_ = 0.0f;
            cruise_speed_recovery_gain_mps_ = 0.0f;
        }
    }

    if (!shift_in_progress_ &&
        current_gear > 1 &&
        throttle >= 0.10f &&
        current_rpm > 0.0f &&
        current_rpm <= config.downshift_rpm &&
        delta <= LOAD_DOWNSHIFT_SPEED_CHANGE_TOLERANCE)
    {
        normal_downshift_stable_updates_ += elapsed;
    }
    else
    {
        normal_downshift_stable_updates_ = 0;
    }

    // One sustained-load tracker handles both ordinary lugging and prolonged
    // speed loss. Small speed rebounds are tolerated; only a clear recovery
    // resets the history, preventing noisy samples from hiding a losing climb.
    if (!shift_in_progress_ &&
        throttle >= LOAD_DOWNSHIFT_THROTTLE_THRESHOLD)
    {
        if (load_downshift_stable_updates_ <= 0.0f)
        {
            load_downshift_reference_speed_ = new_speed - delta * elapsed;
            load_downshift_recovery_speed_gain_ = 0.0f;
        }

        if (delta <= 0.0f)
        {
            load_downshift_stable_updates_ += elapsed;
            load_downshift_recovery_speed_gain_ = 0.0f;
        }
        else
        {
            // delta is m/s per 60 Hz update-equivalent. Multiply by elapsed
            // update-equivalents to recover physical m/s, independent of
            // frame rate, and tolerate float accumulation at the boundary.
            load_downshift_recovery_speed_gain_ +=
                delta * elapsed;
            if (load_downshift_recovery_speed_gain_ >=
                LOAD_DOWNSHIFT_CLEAR_SPEED_GAIN_MPS - 0.0001f)
            {
                load_downshift_stable_updates_ = 0.0f;
                load_downshift_reference_speed_ = new_speed;
                load_downshift_recovery_speed_gain_ = 0.0f;
            }
        }
        // Small positive changes neither advance nor erase the history until
        // their accumulated recovery reaches the threshold.
    }
    else
    {
        load_downshift_stable_updates_ = 0.0f;
        load_downshift_reference_speed_ = new_speed;
        load_downshift_recovery_speed_gain_ = 0.0f;
    }

    if (cruise_economy_cooldown_updates_ > 0 &&
        current_cruise > CRUISE_ACTIVE_SPEED_THRESHOLD &&
        cruise_shift_start_speed_ > 0.0f &&
        cruise_shift_from_gear_ > 0 &&
        current_gear == cruise_shift_from_gear_ + 1 &&
        std::fabs(current_cruise - cruise_shift_start_target_speed_) <=
            CRUISE_TARGET_SPEED_TOLERANCE &&
        new_speed < cruise_shift_start_speed_ - CRUISE_SPEED_LOSS_TO_REJECT)
    {
        cruise_blocked_upshift_gear_ = cruise_shift_from_gear_ + 1;
        cruise_blocked_target_speed_ = current_cruise;
        cruise_block_updates_ = CRUISE_FAILED_GEAR_BLOCK_UPDATES;

        if (config.grade_detection_enabled &&
            std::isfinite(context.grade_percent) &&
            context.grade_percent >= UPHILL_BAD_UPSHIFT_GRADE_THRESHOLD)
        {
            uphill_bad_upshift_cooldown_updates_ =
                UPHILL_BAD_UPSHIFT_COOLDOWN_UPDATES;
            if (config.shift_logging && logger)
            {
                char message[220];
                std::snprintf(
                    message, sizeof(message),
                    "EcoDrive: bad cruise upshift rejected on %.1f%% uphill grade; all automatic upshifts held for 5 seconds.",
                    context.grade_percent);
                logger(message);
            }
        }

        if (config.adaptive_learning_enabled &&
            learner.is_observation_pending() &&
            learner.observation_target_gear() == current_gear)
        {
            learner.finish_observation(
                new_speed, current_rpm, true, config.shift_logging, logger,
                engine_rpm_limit);
        }

        if (config.shift_logging && logger)
        {
            char message[300];
            const float observed_speed_loss =
                std::max(0.0f, cruise_shift_start_speed_ - new_speed);
            std::snprintf(
                message,
                sizeof(message),
                "EcoDrive: cruise economy rejected gear %d -> %d | speed %.2f (start %.2f, loss %.2f m/s) | throttle sim %.2f / pedal %s%.2f | RPM %.0f | grade %.1f%% | cargo %.0f kg | retarder %d | motor brake %s | cruise target %.2f -> %.2f m/s | retry block %.0f update-equivalents",
                cruise_shift_from_gear_, cruise_blocked_upshift_gear_,
                new_speed, cruise_shift_start_speed_, observed_speed_loss,
                cruise_shift_start_throttle_,
                cruise_shift_start_driver_throttle_available_ ? "" : "n/a ",
                cruise_shift_start_driver_throttle_,
                cruise_shift_start_rpm_, cruise_shift_start_grade_,
                cruise_shift_start_cargo_mass_kg_,
                cruise_shift_start_retarder_level_,
                cruise_shift_start_motor_brake_active_ ? "ON" : "OFF",
                cruise_shift_start_target_speed_, current_cruise,
                CRUISE_FAILED_GEAR_BLOCK_UPDATES);
            logger(message);
        }
        cruise_shift_start_speed_ = 0.0f;
        cruise_shift_start_target_speed_ = 0.0f;
        cruise_shift_start_throttle_ = 0.0f;
        cruise_shift_from_gear_ = 0;
    }

    // The telemetry gear readback arrives before on_gear_update in the frame
    // loop. Capture the real acknowledgement delay here before learning samples
    // can finish the observation.
    if (config.adaptive_learning_enabled && shift_in_progress_ &&
        shift_purpose_ == ShiftPurpose::cruise_economy &&
        current_gear == requested_gear_)
        learner.mark_shift_acknowledged(shift_wait_updates_);

    // Passive post-shift scoring is independent of adaptive threshold
    // learning and never feeds a recommendation back into shift control.
    ShiftQualityEvaluator::CompletedScore quality_score{};
    if (shift_quality_evaluator_.on_sample(
            std::fabs(new_speed), current_rpm, current_gear, throttle,
            last_brake_sample_, last_effective_clutch_, context.retarder_level,
            context.motor_brake_active, elapsed, &quality_score))
    {
        // Preserve the completed result for the active truck card even when
        // human-readable shift logging is disabled.
        completed_quality_scores_.push_back(quality_score);
        if (config.shift_logging && logger)
        {
            char message[320];
            std::snprintf(
                message, sizeof(message),
                "EcoDrive: SHIFT QUALITY purpose=%d gear=%d->%d score=%.0f rpm=%.0f..%.0f speed_delta=%.2f flags=%s%s%s%s%s grade=%.1f%% cargo=%.0fkg",
                static_cast<int>(quality_score.purpose),
                quality_score.from_gear, quality_score.to_gear,
                quality_score.score, quality_score.minimum_rpm,
                quality_score.peak_rpm, quality_score.net_speed_change_mps,
                quality_score.low_rpm ? "LOW_RPM " : "",
                quality_score.high_rpm ? "HIGH_RPM " : "",
                quality_score.speed_loss ? "SPEED_LOSS " : "",
                quality_score.weak_acceleration ? "WEAK_ACCEL " : "",
                quality_score.quick_reversal ? "QUICK_REVERSAL " : "",
                quality_score.grade_percent, quality_score.cargo_mass_kg);
            logger(message);
        }
    }

    // Advance adaptive learning exactly once for each telemetry sample.
    if (config.adaptive_learning_enabled)
    {
        learner.on_speed_update(
            new_speed, current_rpm, current_gear, config.shift_logging, logger,
            elapsed, engine_rpm_limit);
    }

}

void Shifter::on_brake_sample(float brake, const Config& config, float elapsed_updates)
{
    last_brake_sample_ = std::isfinite(brake)
        ? std::clamp(brake, 0.0f, 1.0f) : 1.0f;
    if (brake >= config.brake_downshift_threshold)
    {
        const float elapsed = std::max(0.0f, elapsed_updates);
        brake_active_updates_ = std::min(
            MANUAL_BRAKE_STABLE_UPDATES_REQUIRED,
            brake_active_updates_ + elapsed);
        brake_held_updates_ += elapsed;
        if (brake_held_updates_ >= BRAKE_LAUNCH_GEAR_HOLD_UPDATES_REQUIRED)
            brake_launch_gear_pending_ = true;
    }
    else
    {
        brake_active_updates_ = 0.0f;
        brake_held_updates_ = 0.0f;
    }
}

bool Shifter::update_cruise_target_reference(float cruise_target)
{
    if (!std::isfinite(cruise_target) ||
        cruise_target <= CRUISE_ACTIVE_SPEED_THRESHOLD)
    {
        const bool was_active =
            cruise_reference_target_speed_ > CRUISE_ACTIVE_SPEED_THRESHOLD;
        cruise_reference_target_speed_ = 0.0f;
        return was_active;
    }

    if (cruise_reference_target_speed_ <= CRUISE_ACTIVE_SPEED_THRESHOLD)
    {
        cruise_reference_target_speed_ = cruise_target;
        return false;
    }

    // Compare with the last meaningful target, not the immediately previous
    // telemetry value. Several 1 km/h set-speed clicks therefore accumulate.
    if (std::fabs(cruise_target - cruise_reference_target_speed_) <= 0.50f)
        return false;

    cruise_reference_target_speed_ = cruise_target;
    return true;
}

void Shifter::clear_cruise_economy_rejection_state()
{
    cruise_economy_cooldown_updates_ = 0.0f;
    cruise_blocked_upshift_gear_ = 0;
    cruise_blocked_target_speed_ = 0.0f;
    cruise_block_updates_ = 0.0f;
    cruise_shift_start_speed_ = 0.0f;
    cruise_shift_start_target_speed_ = 0.0f;
    cruise_shift_start_throttle_ = 0.0f;
    cruise_shift_start_rpm_ = 0.0f;
    cruise_shift_start_grade_ = 0.0f;
    cruise_shift_start_cargo_mass_kg_ = 0.0f;
    cruise_shift_start_driver_throttle_ = -1.0f;
    cruise_shift_start_driver_throttle_available_ = false;
    cruise_shift_start_retarder_level_ = 0;
    cruise_shift_start_motor_brake_active_ = false;
    cruise_shift_from_gear_ = 0;
    cruise_speed_loss_updates_ = 0.0f;
    cruise_speed_recovery_updates_ = 0.0f;
    cruise_speed_recovery_gain_mps_ = 0.0f;
    cruise_speed_loss_hold_ = false;
    uphill_bad_upshift_cooldown_updates_ = 0.0f;
}

void Shifter::on_cruise_changed(
    float old_cruise,
    float new_cruise,
    const Config& config,
    const std::function<void(const char*)>& logger)
{
    const bool was_active = old_cruise > CRUISE_ACTIVE_SPEED_THRESHOLD;
    const bool now_active = new_cruise > CRUISE_ACTIVE_SPEED_THRESHOLD;

    if (was_active != now_active)
    {
        cruise_reference_target_speed_ = now_active ? new_cruise : 0.0f;
        clear_cruise_economy_rejection_state();
        if (config.shift_logging && logger)
            logger(now_active
                ? "EcoDrive: cruise control active; stale cruise-economy rejection state cleared."
                : "EcoDrive: cruise control disengaged; cruise-economy rejection state cleared.");
        return;
    }

    if (was_active && now_active)
    {
        // Late telemetry attachment may first observe cruise already active.
        // Seed from the previous value so later small steps still accumulate.
        if (cruise_reference_target_speed_ <= CRUISE_ACTIVE_SPEED_THRESHOLD)
            cruise_reference_target_speed_ = old_cruise;

        if (update_cruise_target_reference(new_cruise))
        {
            clear_cruise_economy_rejection_state();
            if (config.shift_logging && logger)
                logger("EcoDrive: cruise economy holds cleared after cumulative cruise target movement.");
        }
    }
}

void Shifter::update_automatic_shifter(InputDevice& input, int g, float r, float s, float speed_delta, float t, float clutch, bool cruise, float cruise_target, bool throttle_active, int minimum_gear, bool minimum_gear_locked, int effective_max_gear, const Config& config, CoastingController& coasting, AdaptiveLearner& learner, const std::function<void(const char*)>& logger, const PowertrainContext& context, float elapsed_updates, float driver_clutch_input, int selected_start_gear,
    float driver_throttle,
    bool driver_throttle_available)
{
    last_effective_clutch_ = std::isfinite(clutch)
        ? std::clamp(clutch, 0.0f, 1.0f) : 1.0f;
    last_engine_rpm_ = std::isfinite(r) && r >= 0.0f ? r : 0.0f;
    last_driver_clutch_input_ =
        std::isfinite(driver_clutch_input) &&
                driver_clutch_input >= 0.0f && driver_clutch_input <= 1.0f
            ? driver_clutch_input
            : -1.0f;
    // Use the physical accelerator pedal for handoff exit decisions. ATS can
    // briefly report rev-match/cruise torque with the pedal fully released.
    const float driver_throttle_input =
        driver_throttle_available && std::isfinite(driver_throttle) &&
                driver_throttle >= 0.0f && driver_throttle <= 1.0f
            ? driver_throttle
            : t;

    coasting.update_brake_automatic_handoff(
        input, driver_throttle_input, config, logger);
    if (coasting.is_brake_automatic_handoff() ||
        coasting.is_automatic_gearbox_handoff() ||
        coasting.is_cruise_resume_pending())
    {
        // Do not reopen ordinary shifting between the return-to-Sequential
        // keypress and successful queuing of the saved cruise-resume input.
        standstill_stable_updates_ = 0.0f;
        standstill_launch_correction_pending_ = false;
        standstill_neutral_seen_ = false;
        standstill_launch_gear_ = 0;
        standstill_launch_grace_updates_ = 0.0f;
        return;
    }

    const bool effective_power_request = t > THROTTLE_RELEASE_THRESHOLD;
    const bool manual_brake_active = is_brake_active();

    // On sustained heavy service braking, delegate ratio selection to ATS.
    // The Automatic handoff is independent of neutral coasting: no Neutral,
    // clutch hold or geardrive command is used, and it remains active through
    // brake release/standstill until the driver physically reapplies throttle.
    // A brake downshift can leave ATS reporting Neutral while its last
    // sequential gear command is already released. In that one narrowly
    // identified state, use the preserved last forward gear to qualify the
    // Automatic handoff and treat the idle input boundary as safe even though
    // telemetry has not acknowledged the requested forward gear.
    const bool brake_neutral_handoff_boundary =
        g == 0 &&
        brake_neutral_readback_pending_ &&
        shift_in_progress_ &&
        shift_purpose_ == ShiftPurpose::brake_downshift &&
        brake_neutral_last_forward_gear_ > 1 &&
        input.gear_commands_idle() &&
        !input.gear_burst_active() &&
        !multi_gear_burst_ &&
        !multi_gear_burst_clutch_owned_;
    const int brake_handoff_reference_gear =
        brake_neutral_handoff_boundary
            ? brake_neutral_last_forward_gear_
            : g;
    const bool brake_handoff_shift_busy =
        (shift_in_progress_ && !brake_neutral_handoff_boundary) ||
        !input.gear_commands_idle() ||
        input.gear_burst_active() ||
        coasting.is_restore_in_progress();
    const bool brake_handoff_entry_ready =
        coasting.should_start_brake_automatic_handoff(
            last_brake_sample_, driver_throttle_input,
            brake_handoff_reference_gear, s,
            brake_handoff_shift_busy, config, elapsed_updates);
    if (brake_handoff_entry_ready &&
        coasting.start_brake_automatic_handoff(
            input, brake_handoff_reference_gear, config, logger))
    {
        if (brake_neutral_handoff_boundary)
        {
            // Do not wait for the missing forward-gear acknowledgement: ATS
            // has remained in Neutral during a confirmed brake downshift, and
            // the command queue is idle. Cancel that Sequential transaction
            // before Automatic takes over ratio selection.
            input.cancel_gear_command();
            reset_multi_gear_burst_state();
            shift_in_progress_ = false;
            requested_gear_ = 0;
            shift_purpose_ = ShiftPurpose::none;
            shift_wait_updates_ = 0.0f;
            set_multi_shift_active(false, 0);
            brake_neutral_readback_pending_ = false;
            brake_neutral_last_forward_gear_ = 0;
            brake_neutral_readback_updates_ = 0.0f;
            learner.cancel_observation();

            if (config.shift_logging && logger)
            {
                char message[224];
                std::snprintf(
                    message, sizeof(message),
                    "EcoDrive: brake downshift Neutral handoff | cancelled Sequential %d -> %d; ATS Automatic takes over at %.2f m/s",
                    brake_handoff_reference_gear,
                    brake_handoff_reference_gear - 1,
                    std::fabs(s));
                logger(message);
            }
        }

        coasting.update_brake_automatic_handoff(
            input, driver_throttle_input, config, logger);
        standstill_stable_updates_ = 0.0f;
        standstill_launch_correction_pending_ = false;
        standstill_neutral_seen_ = false;
        standstill_launch_gear_ = 0;
        standstill_launch_grace_updates_ = 0.0f;
        return;
    }

    // Reserve the current forward gear for the brief heavy-brake debounce.
    // Without this hold, the first update can issue a Sequential geardown
    // before the three-update Automatic handoff qualification has matured;
    // that shift may pass through Neutral before transemi can be emitted.
    if (coasting.should_hold_gear_for_brake_automatic_handoff(s) &&
        !brake_handoff_shift_busy)
    {
        standstill_stable_updates_ = 0.0f;
        standstill_launch_correction_pending_ = false;
        standstill_neutral_seen_ = false;
        standstill_launch_gear_ = 0;
        standstill_launch_grace_updates_ = 0.0f;
        return;
    }
    // Clear the latched brake-stop request only for a real accelerator-pedal
    // input. Effective torque can remain non-zero from cruise/engine control
    // even while the driver's physical throttle pedal is released.
    if (driver_throttle_input > THROTTLE_RELEASE_THRESHOLD)
    {
        brake_launch_gear_pending_ = false;
        brake_held_updates_ = 0.0f;
    }
    const float player_clutch_input =
        std::isfinite(driver_clutch_input) &&
        driver_clutch_input >= 0.0f && driver_clutch_input <= 1.0f
            ? driver_clutch_input
            : clutch;
    const float braking_throttle = driver_throttle_input;
    // Shift thresholds must follow pedal intent, not ATS rev-match torque.
    // Use the same pedal-or-fallback value in every phase, including just
    // after a coasting downshift has completed its controller phase.
    const float upshift_throttle =
        coasting.is_in_gear_coasting() ? driver_throttle_input : t;
    const bool brake_downshift_auto_clutch_override =
        config.brake_downshift_enabled &&
        manual_brake_active &&
        braking_throttle < 0.10f &&
        s >= BRAKE_DOWNSHIFT_MIN_SPEED_MPS &&
        g > 1 &&
        player_clutch_input <= 0.10f;
    if (!manual_brake_active)
        brake_downshift_ratio_warning_active_ = false;
    const bool brake_launch_waiting_for_crawl =
        g == 0 && brake_launch_gear_pending_ &&
        driver_throttle_input <= THROTTLE_RELEASE_THRESHOLD;
    const bool brake_neutral_recovery_request =
        brake_launch_waiting_for_crawl && std::isfinite(s) &&
        std::fabs(s) <= BRAKE_NEUTRAL_RECOVERY_MAX_SPEED_MPS;
    const bool regular_neutral_restore_request =
        (effective_power_request ||
         driver_throttle_input > THROTTLE_RELEASE_THRESHOLD) &&
        !brake_launch_waiting_for_crawl;
    if (g == 0 && (regular_neutral_restore_request || brake_neutral_recovery_request))
    {
        standstill_stable_updates_ = 0.0f;
        if (!shift_in_progress_ && !coasting.is_restore_in_progress())
        {
            const int preferred_takeoff_gear =
                brake_neutral_recovery_request &&
                        selected_start_gear >= 1 &&
                        selected_start_gear <= effective_max_gear
                    ? selected_start_gear
                    : 0;
            coasting.start_restore_if_needed(
                input, g, s, t,
                brake_neutral_recovery_request ? false : cruise,
                brake_neutral_recovery_request ? false : regular_neutral_restore_request,
                shift_in_progress_,
                brake_neutral_recovery_request ? 1 : minimum_gear,
                effective_max_gear, config, logger, context,
                brake_neutral_recovery_request,
                false,
                brake_neutral_recovery_request
                    ? "brake downshift remained in Neutral at low speed"
                    : nullptr,
                preferred_takeoff_gear);
        }
        // A protected Neutral restore owns gear selection. In the brake-stop
        // case it may begin without throttle, but only once road speed is low
        // enough for a launch-gear engagement. Keep the pending request until
        // the restored forward gear is acknowledged.
        if (coasting.is_restore_in_progress())
        {
            standstill_launch_correction_pending_ = false;
            standstill_neutral_seen_ = false;
            standstill_launch_gear_ = 0;
            standstill_launch_grace_updates_ = 0.0f;
        }
        return;
    }

    if (coasting.is_restore_in_progress())
    {
        standstill_stable_updates_ = 0.0f;
        standstill_launch_correction_pending_ = false;
        standstill_neutral_seen_ = false;
        standstill_launch_gear_ = 0;
        standstill_launch_grace_updates_ = 0.0f;
        return;
    }

    // Neutral is a valid observation during a stop, not a reason to discard
    // the stop debounce. Reverse and out-of-range gears remain hard interlocks.
    if (g < 0 || g > effective_max_gear)
    {
        standstill_stable_updates_ = 0.0f;
        standstill_launch_correction_pending_ = false;
        standstill_neutral_seen_ = false;
        standstill_launch_gear_ = 0;
        standstill_launch_grace_updates_ = 0.0f;
        return;
    }

    // Cruise Neutral sailing owns its own current-speed/cruise-target gear
    // selection. If that recovery reaches crawl speed, do not immediately
    // replace its verified gear with the session's fixed launch preference.
    if (coasting.is_cruise_sailing_recovery() &&
        std::isfinite(s) &&
        std::fabs(s) <= STANDSTILL_LAUNCH_GRACE_SPEED_MPS)
    {
        neutral_coast_launch_suppressed_ = true;
    }
    else if (neutral_coast_launch_suppressed_ &&
             (!std::isfinite(s) ||
              std::fabs(s) > STANDSTILL_LAUNCH_GRACE_SPEED_MPS))
    {
        neutral_coast_launch_suppressed_ = false;
    }

    const float safe_elapsed_updates =
        std::isfinite(elapsed_updates)
            ? std::clamp(elapsed_updates, 0.0f, 15.0f)
            : 0.0f;
    const bool at_standstill =
        std::isfinite(s) && std::fabs(s) <= STANDSTILL_SPEED_THRESHOLD;
    const int safe_maximum_gear = std::max(1, effective_max_gear);
    const bool valid_start_gear =
        selected_start_gear >= 1 && selected_start_gear <= safe_maximum_gear;

    // The initial crawl correction is one-shot. Once the startup ratio is
    // acknowledged (or the truck has left the low-speed startup window), stop
    // using the startup grace; the persistent session launch gear is still
    // used later when a genuine standstill is confirmed.
    if (startup_launch_selection_pending_ &&
        (!valid_start_gear ||
         g == selected_start_gear ||
         !std::isfinite(s) ||
         std::fabs(s) > STANDSTILL_LAUNCH_GRACE_SPEED_MPS))
    {
        startup_launch_selection_pending_ = false;
    }

    // The engine-off selection is the session launch gear for ordinary
    // stops. If no valid selection was captured, preserve the game's current
    // gear rather than guessing from config or a speed-derived minimum.
    const int session_launch_gear =
        valid_start_gear ? selected_start_gear : g;

    if (neutral_coast_launch_suppressed_)
    {
        standstill_stable_updates_ = 0.0f;
        standstill_launch_correction_pending_ = false;
        standstill_neutral_seen_ = false;
        standstill_launch_gear_ = 0;
        standstill_launch_grace_updates_ = 0.0f;
    }
    else if (at_standstill)
    {
        standstill_stable_updates_ += safe_elapsed_updates;
        if (g == 0)
            standstill_neutral_seen_ = true;

        // A sustained service-brake stop is just as authoritative as a
        // Neutral readback. Drivers commonly remain in a forward gear while
        // holding the brake at a red light, so do not require Neutral before
        // correcting an overly tall gear to the selected launch gear.
        if ((standstill_neutral_seen_ || brake_launch_gear_pending_ ||
             (manual_brake_active && brake_held_updates_ >= BRAKE_LAUNCH_GEAR_HOLD_UPDATES_REQUIRED &&
              g != session_launch_gear)) &&
            standstill_stable_updates_ >=
                STANDSTILL_TAKEOFF_STABLE_UPDATES_REQUIRED)
        {
            const bool newly_latched =
                !standstill_launch_correction_pending_ ||
                standstill_launch_gear_ != session_launch_gear;
            standstill_launch_correction_pending_ = true;
            brake_launch_gear_pending_ = true;
            standstill_launch_gear_ = session_launch_gear;
            standstill_launch_grace_updates_ =
                STANDSTILL_LAUNCH_GRACE_UPDATES;

            if (newly_latched && config.shift_logging && logger)
            {
                char message[192];
                std::snprintf(
                    message, sizeof(message),
                    "EcoDrive: confirmed stop latched launch gear %d for post-stop correction.",
                    standstill_launch_gear_);
                logger(message);
            }
        }
    }
    else
    {
        standstill_stable_updates_ = 0.0f;
        if (standstill_launch_correction_pending_)
        {
            standstill_launch_grace_updates_ = std::max(
                0.0f, standstill_launch_grace_updates_ - safe_elapsed_updates);
            if (!std::isfinite(s) ||
                std::fabs(s) > STANDSTILL_LAUNCH_GRACE_SPEED_MPS ||
                standstill_launch_grace_updates_ <= 0.0f)
            {
                standstill_launch_correction_pending_ = false;
                standstill_neutral_seen_ = false;
                standstill_launch_gear_ = 0;
                standstill_launch_grace_updates_ = 0.0f;
            }
        }
        else
        {
            standstill_neutral_seen_ = false;
        }
    }

    // Neutral may latch a confirmed stop, but it is never a correction target.
    // Wait for the game's first forward-gear readback before issuing a shift.
    if (g == 0)
        return;

    // A selected step must be acknowledged before another can be sent.
    if (shift_in_progress_)
        return;

    // `throttle_active` is derived from the game's effective signal and can
    // be raised by rev-match blips. Driver intent is authoritative here.
    (void)throttle_active;
    const bool is_coasting =
        driver_throttle_input <= THROTTLE_RELEASE_THRESHOLD &&
        !manual_brake_active;

    // Only the first engine start receives this low-speed recovery grace.
    // Later ordinary red-light launches use the same session target, but only
    // after the normal standstill debounce below.
    const bool startup_launch_grace =
        startup_launch_selection_pending_ &&
        valid_start_gear &&
        !neutral_coast_launch_suppressed_ &&
        !standstill_neutral_seen_ &&
        !at_standstill &&
        std::isfinite(s) &&
        std::fabs(s) <= STANDSTILL_LAUNCH_GRACE_SPEED_MPS;

    // A stop can be followed by a Neutral sample and then a too-tall game
    // takeoff selection just after the 0.50 m/s standstill boundary. Keep the
    // configured post-stop launch gear actionable for the same low-speed window.
    const bool post_stop_launch_grace =
        standstill_launch_correction_pending_ &&
        !at_standstill &&
        std::isfinite(s) &&
        std::fabs(s) <= STANDSTILL_LAUNCH_GRACE_SPEED_MPS &&
        standstill_launch_grace_updates_ > 0.0f;
    if (!neutral_coast_launch_suppressed_ &&
        (at_standstill || post_stop_launch_grace || startup_launch_grace))
    {
        const int takeoff_gear = standstill_launch_correction_pending_
            ? std::clamp(standstill_launch_gear_, 1, safe_maximum_gear)
            : (valid_start_gear ? selected_start_gear : g);

        if (g == takeoff_gear)
        {
            brake_launch_gear_pending_ = false;
            standstill_launch_correction_pending_ = false;
            standstill_neutral_seen_ = false;
            standstill_launch_gear_ = 0;
            standstill_launch_grace_updates_ = 0.0f;
            // At a full stop, retain the old hold behaviour: normal shifting
            // must not immediately undo the launch-gear decision.
            if (at_standstill)
                return;
        }
        else
        {
            // Effective clutch can be released automatically by the game at
            // a stop. Use the physical player-pedal channel for this one
            // interlock; if unavailable/stale, retain the conservative
            // effective-clutch fallback.
            const float stop_clutch_input =
                std::isfinite(driver_clutch_input) &&
                driver_clutch_input >= 0.0f && driver_clutch_input <= 1.0f
                    ? driver_clutch_input
                    : clutch;
            if (stop_clutch_input > 0.10f ||
                (at_standstill &&
                 standstill_stable_updates_ <
                     STANDSTILL_TAKEOFF_STABLE_UPDATES_REQUIRED))
                return;

            const int gear_direction =
                g > takeoff_gear ? -1 : (g < takeoff_gear ? 1 : 0);
            const auto command = gear_direction < 0
                ? InputDevice::Command::gear_down
                : InputDevice::Command::gear_up;
            if (gear_direction != 0 && input.request_command(command))
            {
                shift_in_progress_ = true;
                requested_gear_ = g + gear_direction;
                shift_purpose_ = ShiftPurpose::automatic;
                shift_wait_updates_ = 0.0f;
                set_multi_shift_active(false, 0);

                if (config.shift_logging && logger)
                {
                    char message[224];
                    std::snprintf(
                        message, sizeof(message),
                        "EcoDrive: STANDSTILL TAKEOFF gear correction %d -> %d | launch gear %d | %s | %.0f grace updates",
                        g, requested_gear_, takeoff_gear,
                        post_stop_launch_grace
                            ? "post-stop crawl recovery"
                            : (startup_launch_grace
                                   ? "startup launch recovery"
                                   : "stable standstill"),
                        standstill_launch_grace_updates_);
                    logger(message);
                }
            }
            // Keep the correction exclusive until the launch gear is reached
            // or the short post-stop grace expires.
            return;
        }
    }

    // Neutral is allowed to hold the stop latch but is never a gear target.
    if (g < 1 || g > effective_max_gear)
        return;

    if (minimum_gear_locked && minimum_gear >= 1 &&
        minimum_gear <= effective_max_gear &&
        g < minimum_gear && !is_coasting && clutch <= 0.10f)
    {
        if (input.request_command(InputDevice::Command::gear_up))
        {
            record_trace_decision("shift.accepted.minimum_gear_correction");
            shift_in_progress_ = true;
            requested_gear_ = g + 1;
            shift_purpose_ = ShiftPurpose::automatic;
            shift_wait_updates_ = 0;
        }
        return;
    }

    // The game's effective clutch also rises when its automatic clutch
    // disengages during braking. Permit only the verified service-brake path
    // through this gate; all other shifting remains interlocked.
    if (clutch > 0.10f && !brake_downshift_auto_clutch_override)
        return;

    if (!coasting.is_post_neutral_recovery())
    {
        post_neutral_hold_logged_ = false;
        post_neutral_hold_log_updates_ = 0.0f;
    }

    if (coasting.is_post_neutral_recovery() &&
        post_shift_drive_grace_updates_ > 0.0f)
    {
        return;
    }

    float grade_rpm_bias = 0.0f;
    float grade_throttle_bias = 0.0f;
    if (config.grade_detection_enabled) { if (context.grade_percent > 1.5f) { grade_rpm_bias = std::min(context.grade_percent * 35.0f, 300.0f); grade_throttle_bias = std::min(context.grade_percent * 0.05f, 0.25f); } else if (context.grade_percent < -2.0f) grade_rpm_bias = -80.0f; }
    float cargo_rpm_bias = 0.0f;
    if (config.load_adaptive_shifting_enabled && context.cargo_mass_kg > 0.0f) { if (context.cargo_mass_kg > 25000.0f) cargo_rpm_bias = 120.0f; else if (context.cargo_mass_kg < 5000.0f) cargo_rpm_bias = -60.0f; }
    const float learned_downshift_rpm_bias = config.adaptive_learning_enabled
        ? std::clamp(context.learned_load_downshift_rpm_bias, 0.0f, 100.0f)
        : 0.0f;
    const float learned_upshift_rpm_bias = config.adaptive_learning_enabled
        ? std::clamp(context.learned_upshift_rpm_bias, -75.0f, 75.0f)
        : 0.0f;
    const float effective_hillclimb_throttle = std::max(0.40f, config.hillclimb_throttle_threshold - grade_throttle_bias);
    const float effective_hillclimb_rpm =
        config.hillclimb_rpm_threshold + grade_rpm_bias +
        cargo_rpm_bias + learned_downshift_rpm_bias;
    const float effective_load_downshift_rpm =
        config.load_downshift_rpm + grade_rpm_bias * 0.5f +
        cargo_rpm_bias + learned_downshift_rpm_bias;
    // Escalate the same load response when speed has been falling for long
    // enough to matter. This replaces the separate hill-climb counter/state.
    const float accumulated_load_speed_loss =
        load_downshift_reference_speed_ > 0.0f
            ? std::max(0.0f, load_downshift_reference_speed_ - s)
            : 0.0f;
    // Grade alone must never force a shift. Under sustained uphill power demand,
    // a stable road speed means the current ratio is working: hold it until the
    // engine reaches the bounded power-shift ceiling. A meaningful cumulative
    // speed loss instead enables an early downshift while RPM is still in the
    // useful torque band, before the engine is dragged down to the economy floor.
    const bool uphill_power_demand =
        config.grade_detection_enabled &&
        std::isfinite(context.grade_percent) &&
        context.grade_percent >= UPHILL_BAD_UPSHIFT_GRADE_THRESHOLD &&
        t >= effective_hillclimb_throttle;
    const bool uphill_speed_stable =
        speed_delta >= -CRUISE_ECONOMY_SPEED_LOSS_DELTA;
    // Never upshift while high-demand uphill speed is actually falling. If
    // speed is stable, allow the engine to work up to the power-shift ceiling.
    const bool uphill_upshift_block =
        uphill_power_demand &&
        (!uphill_speed_stable || r < UPHILL_HOLD_UPSHIFT_MAX_RPM);
    const float early_load_response_rpm =
        std::max(effective_hillclimb_rpm, UPHILL_EARLY_DOWNSHIFT_MIN_RPM);
    // Preserve the established sustained-load response even when grade
    // telemetry is level or unavailable. A verified steep uphill permits the
    // higher early-response RPM; otherwise retain the original hill/load RPM.
    const float required_early_load_rpm =
        uphill_power_demand
            ? early_load_response_rpm
            : effective_hillclimb_rpm;
    const bool early_load_response =
        config.hillclimb_downshift_enabled &&
        t >= effective_hillclimb_throttle &&
        r <= required_early_load_rpm &&
        load_downshift_stable_updates_ >=
            LOAD_DOWNSHIFT_EARLY_RESPONSE_STABLE_UPDATES_REQUIRED &&
        accumulated_load_speed_loss >=
            LOAD_DOWNSHIFT_EARLY_RESPONSE_SPEED_LOSS_MPS;
    const float required_load_rpm = early_load_response
        ? early_load_response_rpm
        : effective_load_downshift_rpm;
    const float required_load_updates = early_load_response
        ? LOAD_DOWNSHIFT_EARLY_RESPONSE_STABLE_UPDATES_REQUIRED
        : LOAD_DOWNSHIFT_STABLE_UPDATES_REQUIRED;

    // Cruise torque alone is not enough: for the ordinary load threshold the
    // truck must have lost speed cumulatively. The early response above is
    // reserved for a sustained, meaningful loss under heavier demand.
    const float required_cruise_load_speed_loss =
        config.grade_detection_enabled &&
        context.grade_percent >= 0.5f &&
        context.grade_percent < UPHILL_BAD_UPSHIFT_GRADE_THRESHOLD
            ? MILD_GRADE_LOAD_DOWNSHIFT_MIN_SPEED_LOSS_MPS
            : CRUISE_LOAD_DOWNSHIFT_MIN_SPEED_LOSS_MPS;
    const bool load_downshift =
        g > 2 &&
        t >= LOAD_DOWNSHIFT_THROTTLE_THRESHOLD &&
        r <= required_load_rpm &&
        load_downshift_stable_updates_ >= required_load_updates &&
        (early_load_response ||
         (speed_delta <= 0.0f &&
          (!cruise || accumulated_load_speed_loss >=
              required_cruise_load_speed_loss)));

    const bool engine_brake_active =
        context.retarder_level > 0 || context.motor_brake_active;

    const bool speed_limit_hold =
        config.speed_limit_awareness_enabled &&
        context.speed_limit_mps > 0.1f &&
        s >= context.speed_limit_mps - 0.20f &&
        speed_delta <= 0.002f;

    auto begin_downshift =
        [&](int target_gear, ShiftPurpose purpose, const char* reason,
            float cooldown_updates, bool block_upshifts) -> bool
    {
        if (target_gear < 1 || target_gear >= g)
            return false;

        const unsigned steps = static_cast<unsigned>(g - target_gear);
        const bool brake_burst_eligible =
            purpose == ShiftPurpose::brake_downshift &&
            steps >= 2 &&
            steps <= InputDevice::MAX_GEAR_BURST_STEPS;
        const std::uint64_t emitted_press_count_before =
            input.gear_burst_emitted_press_count();
        const bool brake_burst_started =
            brake_burst_eligible &&
            input.request_gear_burst(InputDevice::Command::gear_down, steps);
        if (!brake_burst_started &&
            !input.request_command(InputDevice::Command::gear_down))
            return false;

        record_trace_decision("shift.accepted.downshift");
        shift_in_progress_ = true;
        requested_gear_ = target_gear;
        shift_purpose_ = purpose;
        shift_wait_updates_ = 0;
        brake_neutral_readback_pending_ = false;
        brake_neutral_last_forward_gear_ = 0;
        brake_neutral_readback_updates_ = 0.0f;
        if (purpose != ShiftPurpose::brake_downshift)
            load_downshift_cooldown_updates_ = cooldown_updates;
        set_multi_shift_active(steps > 1, g);
        if (brake_burst_started)
        {
            multi_gear_burst_ = true;
            multi_gear_burst_clutch_owned_ = true;
            multi_gear_burst_fallback_ = false;
            multi_gear_burst_fallback_step_queued_ = false;
            multi_gear_burst_last_confirmed_gear_ = g;
            multi_gear_burst_expected_pulses_ = steps;
            multi_gear_burst_emitted_press_count_at_start_ =
                emitted_press_count_before;
            multi_gear_burst_drain_updates_ = 0.0f;
        }

        if (block_upshifts)
            load_downshift_upshift_block_updates_ = LOAD_DOWNSHIFT_UPSHIFT_BLOCK_UPDATES;

        // A LOAD downshift is direct evidence that a recent cruise-economy
        // upshift selected a ratio the truck cannot sustain under the current
        // load/grade. This can happen long after the short shift cooldown (and
        // even after the learner's two-second observation), so latch the weak
        // ratio here rather than waiting for the early speed-loss monitor.
        const bool rejected_recent_cruise_gear =
            purpose == ShiftPurpose::load_downshift &&
            cruise &&
            cruise_shift_from_gear_ > 0 &&
            g == cruise_shift_from_gear_ + 1 &&
            std::fabs(cruise_shift_start_target_speed_ - cruise_target) <=
                CRUISE_TARGET_SPEED_TOLERANCE;
        if (rejected_recent_cruise_gear)
        {
            cruise_blocked_upshift_gear_ = g;
            cruise_blocked_target_speed_ = cruise_target;
            cruise_block_updates_ = CRUISE_FAILED_GEAR_BLOCK_UPDATES;

            if (config.grade_detection_enabled &&
                std::isfinite(context.grade_percent) &&
                context.grade_percent >= UPHILL_BAD_UPSHIFT_GRADE_THRESHOLD)
            {
                uphill_bad_upshift_cooldown_updates_ =
                    UPHILL_BAD_UPSHIFT_COOLDOWN_UPDATES;
            }

            if (config.shift_logging && logger)
            {
                char message[240];
                std::snprintf(
                    message, sizeof(message),
                    "EcoDrive: cruise upshift gear %d blocked after sustained-load downshift | retry block %.0f updates | grade %.1f%%",
                    g, CRUISE_FAILED_GEAR_BLOCK_UPDATES,
                    context.grade_percent);
                logger(message);
            }

            cruise_shift_start_speed_ = 0.0f;
            cruise_shift_start_target_speed_ = 0.0f;
            cruise_shift_start_throttle_ = 0.0f;
            cruise_shift_from_gear_ = 0;
        }

        if (config.shift_logging && logger)
        {
            const float landing_rpm =
                context.calculate_engine_rpm(target_gear, s);
            char message[256];
            std::snprintf(
                message,
                sizeof(message),
                "EcoDrive: %s downshift %d -> %d | RPM %.0f | speed %.2f m/s | target landing %.0f RPM | %s",
                reason, g, target_gear, r, s, landing_rpm,
                brake_burst_started
                    ? "clutch-owned multi-pulse burst"
                    : (steps > 1 ? "single-step fallback sequence" : "single step"));
            logger(message);
        }
        return true;
    };

    // Driver braking has priority, including during a short load-shift cooldown.
    // Continue down to crawl speed, selecting a ratio whose predicted landing
    // stays above the low-speed floor and below the engine's RPM safety limit.
    if (config.brake_downshift_enabled &&
        manual_brake_active &&
        braking_throttle < 0.10f &&
        s >= BRAKE_DOWNSHIFT_MIN_SPEED_MPS &&
        g > 1)
    {
        // Braking uses the most aggressive ratio that remains below the
        // engine overspeed ceiling. Do not apply the normal economy/comfort
        // landing-RPM floor: it systematically chooses the next-higher gear
        // and can leave the truck several gears too tall while slowing down.
        bool missing_intermediate_ratio = false;
        const int brake_minimum_gear =
            valid_start_gear ? session_launch_gear : 1;
        int target = find_lowest_safe_brake_gear(
            g, s, context, brake_minimum_gear,
            BRAKE_DOWNSHIFT_MIN_SPEED_MPS);
        // Keep each physical burst to at most four adjacent gear pulses. If
        // the RPM target is farther away, the next cycle can request another
        // burst after ATS confirms this one.
        if (target > 0)
            target = std::max(
                target,
                g - static_cast<int>(InputDevice::MAX_GEAR_BURST_STEPS));
        // A one-second brake hold requests the selected launch gear. The
        // ratio-derived target remains the safety boundary at current speed.
        if (brake_launch_gear_pending_ && valid_start_gear && target > 0)
            target = std::max(target, session_launch_gear);
        if (target == 0)
        {
            for (int candidate = g - 1;
                 candidate >= brake_minimum_gear;
                 --candidate)
            {
                if (!context.has_ratio_for_gear(candidate))
                {
                    missing_intermediate_ratio = true;
                    break;
                }
                const float landing = context.calculate_engine_rpm(candidate, s);
                if (!std::isfinite(landing) || landing <= 0.0f)
                    break;
                if (landing > (std::isfinite(context.rpm_limit) && context.rpm_limit > 500.0f
                                   ? context.rpm_limit - 150.0f : 2150.0f))
                    break;
            }
        }

        if (missing_intermediate_ratio)
        {
            if (!brake_downshift_ratio_warning_active_ &&
                config.shift_logging && logger)
            {
                logger("EcoDrive: brake downshift withheld; an intermediate forward-gear ratio is missing, so the RPM safety check remains fail-closed.");
            }
            brake_downshift_ratio_warning_active_ = true;
        }
        else
        {
            brake_downshift_ratio_warning_active_ = false;
        }

        if (target > 0 &&
            begin_downshift(
                target, ShiftPurpose::brake_downshift, "BRAKE",
                0.0f, false))
        {
            brake_downshift_ratio_warning_active_ = false;
            return;
        }
    }

    // If the game has disengaged its automatic clutch, do not allow any
    // retarder, low-RPM, load, or upshift path to run after the brake attempt.
    if (clutch > 0.10f)
        return;

    // Retarder/engine-brake downshifts aim for higher landing RPM so that the
    // engine contributes useful braking without approaching the RPM limit.
    if (config.retarder_downshift_enabled &&
        engine_brake_active &&
        braking_throttle < 0.10f &&
        s >= MANUAL_BRAKE_MIN_SPEED &&
        g > 1 &&
        load_downshift_cooldown_updates_ == 0 &&
        retarder_downshift_cooldown_updates_ == 0)
    {
        const float target_rpm =
            std::max(1400.0f, config.downshift_rpm + 350.0f);
        const int target =
            find_safe_downshift_target(g, s, r, target_rpm, context);

        if (target > 0 &&
            begin_downshift(
                target, ShiftPurpose::retarder_downshift, "RETARDER",
                RETARDER_DOWNSHIFT_COOLDOWN_UPDATES, false))
        {
            retarder_downshift_cooldown_updates_ =
                RETARDER_DOWNSHIFT_COOLDOWN_UPDATES;
            return;
        }
    }

    // General low-RPM downshift during sustained power demand.
    if (g > 1 &&
        !cruise && // Cruise torque demand is not evidence that the current ratio is too tall.
        !is_coasting &&
        !manual_brake_active &&
        !engine_brake_active &&
        t < LOAD_DOWNSHIFT_THROTTLE_THRESHOLD &&
        normal_downshift_stable_updates_ >= NORMAL_DOWNSHIFT_STABLE_UPDATES_REQUIRED &&
        load_downshift_cooldown_updates_ == 0)
    {
        const float target_rpm =
            std::max(950.0f, config.downshift_rpm + 100.0f);
        const int target =
            find_safe_downshift_target(g, s, r, target_rpm, context);

        if (target > 0 &&
            begin_downshift(
                target, ShiftPurpose::automatic, "LOW RPM",
                LOAD_DOWNSHIFT_COOLDOWN_UPDATES, false))
        {
            return;
        }
    }

    if (load_downshift &&
        !manual_brake_active &&
        !engine_brake_active &&
        load_downshift_cooldown_updates_ == 0)
    {
        const float target_rpm =
            early_load_response && uphill_power_demand
                ? std::max(
                      UPHILL_DOWNSHIFT_LANDING_RPM,
                      effective_hillclimb_rpm + 150.0f)
                : std::max(1000.0f, effective_load_downshift_rpm + 200.0f);
        const int target = find_safe_downshift_target(g, s, r, target_rpm, context);
        if (target > 0 &&
            begin_downshift(target, ShiftPurpose::load_downshift, "LOAD",
                LOAD_DOWNSHIFT_COOLDOWN_UPDATES, true))
        {
            return;
        }
    }

    // Recovery may prefer a gear that is safe at both the current speed and
    // saved cruise target. That preference must never suppress the protective
    // brake/low-RPM/load downshifts handled above.
    if (coasting.is_post_neutral_recovery())
    {
        if (cruise)
        {
            const int target = find_post_neutral_cruise_gear(
                g, effective_max_gear, s, cruise_target, context);
            if (target > g)
            {
                post_neutral_hold_logged_ = false;
                post_neutral_hold_log_updates_ = 0.0f;
                const unsigned steps = static_cast<unsigned>(target - g);
                if (!input.request_priority_gear_step(InputDevice::Command::gear_up))
                    return;

                const float current_landing =
                    context.calculate_engine_rpm(target, s);
                const float cruise_landing =
                    context.calculate_engine_rpm(target, cruise_target);

                shift_in_progress_ = true;
                requested_gear_ = target;
                shift_purpose_ = ShiftPurpose::automatic;
                shift_wait_updates_ = 0;
                set_multi_shift_active(steps > 1, g, steps > 1);

                if (config.shift_logging && logger)
                {
                    char message[280];
                    std::snprintf(
                        message, sizeof(message),
                        "EcoDrive: CRUISE RECOVERY %d -> %d | speed %.2f | cruise target %.2f m/s | landing RPM %.0f / %.0f | safe ceiling %.0f",
                        g, target, s, cruise_target, current_landing,
                        cruise_landing, post_neutral_recovery_rpm_ceiling(context));
                    logger(message);
                }
            }
            else if (current_post_neutral_cruise_gear_is_safe(
                         g, effective_max_gear, s, cruise_target, context))
            {
                coasting.set_post_neutral_recovery(false);
                post_neutral_hold_logged_ = false;
                post_neutral_hold_log_updates_ = 0.0f;
                if (config.shift_logging && logger)
                    logger("EcoDrive: post-neutral cruise recovery complete; current gear is already safe or is the effective top gear.");
            }
            else if (config.shift_logging && logger &&
                     (!post_neutral_hold_logged_ ||
                      post_neutral_hold_log_updates_ <= 0.0f))
            {
                char message[280];
                std::snprintf(
                    message, sizeof(message),
                    "EcoDrive: cruise recovery held | current gear %d | speed %.2f m/s | saved target %.2f m/s | candidates %d-%d checked | none are RPM-safe at both speeds (RPM limit %.0f)",
                    g, s, cruise_target, g + 1, effective_max_gear,
                    context.rpm_limit);
                logger(message);
                post_neutral_hold_logged_ = true;
                post_neutral_hold_log_updates_ = 120.0f;
            }

            // Keep the gate only while the current gear is not yet a safe
            // cruise ratio and a protective recovery step is still required.
            if (coasting.is_post_neutral_recovery())
                return;
        }
        else if (r <= NEUTRAL_RECOVERY_EXIT_RPM)
        {
            coasting.set_post_neutral_recovery(false);
        }
        else if (r >= NEUTRAL_RECOVERY_UPSHIFT_RPM &&
                 g < effective_max_gear &&
                 !manual_brake_active)
        {
            // Without cruise, only take the immediate recovery upshift when
            // the next gear is ratio-verified and safe at the current speed.
            const float landing = context.calculate_engine_rpm(g + 1, s);
            const float rpm_ceiling = post_neutral_recovery_rpm_ceiling(context);
            if (context.has_ratio_for_gear(g + 1) &&
                std::isfinite(landing) &&
                landing >= POST_NEUTRAL_RECOVERY_MIN_RPM &&
                landing <= rpm_ceiling &&
                input.request_command(InputDevice::Command::gear_up))
            {
                shift_in_progress_ = true;
                requested_gear_ = g + 1;
                shift_purpose_ = ShiftPurpose::automatic;
                shift_wait_updates_ = 0;
            }
            return;
        }
        else
        {
            // Keep the post-recovery gate active rather than letting an
            // unrelated automatic upshift override the safe recovery plan.
            return;
        }
    }

    // Normal upshifts stay in the economy band. Load may add a small allowance,
    // but neither strong throttle nor grade can turn an ordinary upshift into a
    // high-RPM power shift. Uphill power demand is handled by the separate
    // stable-speed hold and sustained-speed-loss downshift paths above.
    const float normal_upshift_rpm = std::clamp(
        config.upshift_rpm + cargo_rpm_bias + learned_upshift_rpm_bias,
        950.0f, 1300.0f);
    // High-throttle RPM allowance is a separate opt-in policy. It never
    // changes the ordinary economy threshold or the cruise-economy floor.
    const bool high_throttle_upshift =
        config.high_throttle_upshift_enabled &&
        upshift_throttle >= config.high_throttle_upshift_throttle;
    const float effective_normal_upshift_rpm = high_throttle_upshift
        ? std::max(normal_upshift_rpm, config.high_throttle_upshift_rpm)
        : normal_upshift_rpm;
    
    // Leave a real RPM margin above the low-RPM downshift trigger. The
    // old 850 RPM floor allowed a shift to land at ~900 RPM, then immediately
    // satisfy the low-RPM downshift condition on the next telemetry samples
    // (observed repeatedly in the ATS Volvo VNL trip log).
    const float minimum_upshift_landing_rpm =
        std::max(950.0f, config.downshift_rpm + 50.0f);
    const float next_gear_landing_rpm =
        context.has_ratio_for_gear(g + 1)
            ? context.calculate_engine_rpm(g + 1, s)
            : 0.0f;
    const bool exact_landing_ok =
        g >= effective_max_gear ||
        !context.has_ratio_for_gear(g + 1) ||
        (std::isfinite(next_gear_landing_rpm) &&
         next_gear_landing_rpm >= minimum_upshift_landing_rpm);
    const auto now = time_source_->monotonic_now();
    const auto elapsed_shift_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_automatic_shift_time_).count();
    const bool normal_upshift_allowed =
        (!cruise || !config.cruise_economy_enabled) &&
        !is_coasting &&
        !uphill_upshift_block &&
        uphill_bad_upshift_cooldown_updates_ <= 0.0f;
    if (normal_upshift_allowed &&
        g < effective_max_gear &&
        load_downshift_upshift_block_updates_ == 0 &&
        elapsed_shift_ms >= static_cast<long long>(config.automatic_shift_cooldown_ms) &&
        r >= effective_normal_upshift_rpm &&
        upshift_throttle >= config.min_upshift_throttle &&
        !manual_brake_active &&
        !engine_brake_active &&
        !speed_limit_hold &&
        exact_landing_ok &&
        speed_delta >= -CRUISE_SPEED_TOLERANCE)
    {
        MultiUpshiftPlan plan;
        const char* rejection_reason = nullptr;
        const bool has_burst_plan = find_multi_upshift_plan(
            g, effective_max_gear, r, s, speed_delta, upshift_throttle,
            effective_normal_upshift_rpm, config, context, plan, rejection_reason);

        if (has_burst_plan && plan.target_gear > g + 1)
        {
            // Hold the source gear until the candidate-specific RPM trigger.
            // Firing the ordinary adjacent shift here would make the burst
            // impossible to perform at its intended RPM.
            if (r < plan.trigger_rpm)
            {
                if (multi_upshift_waiting_target_ != plan.target_gear &&
                    config.shift_logging && logger)
                {
                    char message[224];
                    std::snprintf(
                        message, sizeof(message),
                        "EcoDrive: MULTI UPSHIFT waiting for burst trigger %d -> %d | RPM %.0f / %.0f | predicted landing %.0f",
                        g, plan.target_gear, r, plan.trigger_rpm,
                        plan.predicted_landing_rpm);
                    logger(message);
                }
                multi_upshift_waiting_target_ = plan.target_gear;
                return;
            }

            const float actual_landing_rpm =
                context.calculate_engine_rpm(plan.target_gear, s);
            if (std::isfinite(actual_landing_rpm) &&
                actual_landing_rpm >= plan.minimum_landing_rpm &&
                actual_landing_rpm <= plan.maximum_landing_rpm)
            {
                const unsigned steps =
                    static_cast<unsigned>(plan.target_gear - g);
                const std::uint64_t emitted_press_count_before =
                    input.gear_burst_emitted_press_count();
                // The input layer atomically claims the clutch and owns every
                // event until Shifter completes/cancels the transaction.
                if (input.request_gear_burst(
                        InputDevice::Command::gear_up, steps))
                {
                    record_trace_decision("shift.accepted.multi_upshift");
                    shift_in_progress_ = true;
                    requested_gear_ = plan.target_gear;
                    shift_purpose_ = ShiftPurpose::automatic;
                    shift_wait_updates_ = 0.0f;
                    last_automatic_shift_time_ = now;
                    set_multi_shift_active(true, g);
                    multi_gear_burst_ = true;
                    multi_gear_burst_clutch_owned_ = true;
                    multi_gear_burst_fallback_ = false;
                    multi_gear_burst_fallback_step_queued_ = false;
                    multi_gear_burst_last_confirmed_gear_ = g;
                    multi_gear_burst_expected_pulses_ = steps;
                    multi_gear_burst_emitted_press_count_at_start_ =
                        emitted_press_count_before;
                    multi_gear_burst_drain_updates_ = 0.0f;
                    multi_upshift_waiting_target_ = 0;
                    if (config.shift_logging && logger)
                    {
                        char message[256];
                        std::snprintf(
                            message, sizeof(message),
                            "EcoDrive: MULTI UPSHIFT BURST %d -> %d (%u steps) | RPM %.0f / trigger %.0f | landing %.0f [%.0f..%.0f]",
                            g, plan.target_gear, steps, r,
                            plan.trigger_rpm, actual_landing_rpm,
                            plan.minimum_landing_rpm,
                            plan.maximum_landing_rpm);
                        logger(message);
                    }
                    return;
                }

                // The input API claims the clutch only after it atomically
                // acquires the burst and all event slots. A rejected request
                // therefore leaves the clutch untouched.
                if (config.shift_logging && logger &&
                    multi_upshift_log_cooldown_updates_ <= 0.0f)
                {
                    logger("EcoDrive: MULTI UPSHIFT burst request rejected by input arbitration; an adjacent fallback will be attempted only if all input slots are idle.");
                    multi_upshift_log_cooldown_updates_ = 120.0f;
                }
            }
            else if (config.shift_logging && logger &&
                     multi_upshift_log_cooldown_updates_ <= 0.0f)
            {
                char message[192];
                std::snprintf(
                    message, sizeof(message),
                    "EcoDrive: MULTI UPSHIFT rejected; live landing RPM %.0f is outside %.0f..%.0f.",
                    actual_landing_rpm, plan.minimum_landing_rpm,
                    plan.maximum_landing_rpm);
                logger(message);
                multi_upshift_log_cooldown_updates_ = 120.0f;
            }
        }
        else
        {
            // Trace decisions are independent of human-readable shift logging.
            record_trace_skip_rejection(
                multi_upshift_rejection_code(rejection_reason));
            if (config.shift_logging && logger &&
                multi_upshift_log_cooldown_updates_ <= 0.0f)
            {
                char message[192];
                std::snprintf(
                    message, sizeof(message),
                    "EcoDrive: MULTI UPSHIFT planner rejected candidate | %s.",
                    rejection_reason ? rejection_reason : "no safe skip gear");
                logger(message);
                multi_upshift_log_cooldown_updates_ = 120.0f;
            }
        }

        multi_upshift_waiting_target_ = 0;
        const bool input_slots_idle = input.gear_commands_idle();
        if (input_slots_idle &&
            input.request_command(InputDevice::Command::gear_up))
        {
            record_trace_decision("shift.accepted.upshift");
            last_automatic_shift_time_ = now;
            shift_in_progress_ = true;
            requested_gear_ = g + 1;
            shift_purpose_ = ShiftPurpose::automatic;
            shift_wait_updates_ = 0;
            set_multi_shift_active(false, 0);
        }
        return;
    }
    // The documented cruise-economy working band is enforced regardless of
    // whether adaptive learning is enabled. Disabling the learner must not
    // silently permit a lower or higher base RPM floor.
    const float configured_economy_floor =
        std::clamp(config.cruise_economy_min_rpm, 950.0f, 1200.0f);
    float adaptive_floor = configured_economy_floor;
    if (config.adaptive_learning_enabled)
    {
        const float quality_nudge = context.shift_quality_cruise_rpm_qualified
            ? std::clamp(context.shift_quality_cruise_rpm_nudge, -25.0f, 25.0f)
            : 0.0f;
        if (context.shift_quality_cruise_rpm_qualified)
        {
            // Once enough exact-card evidence matches this gear-pair context,
            // quality owns the recommendation even when mixed scores make it
            // neutral. The live throttle/speed baseline remains.
            adaptive_floor = learner.calculate_cruise_rpm_floor(
                g, speed_delta, t, configured_economy_floor, false) + quality_nudge;

            const int nudge_rpm = static_cast<int>(std::lround(quality_nudge));
            const bool same_pair =
                last_quality_guidance_from_gear_ == g &&
                last_quality_guidance_to_gear_ == g + 1;
            const int previous_nudge = same_pair
                ? last_quality_guidance_nudge_rpm_ : 0;
            if ((nudge_rpm != previous_nudge) &&
                (nudge_rpm != 0 || previous_nudge != 0) && config.shift_logging && logger)
            {
                char message[320];
                std::snprintf(
                    message, sizeof(message),
                    "EcoDrive: shift-quality cruise guidance changed for gear %d -> %d | RPM-floor adjustment %+d RPM | grade %.1f%% | cargo %.0f kg | exact truck card; ratio and safety gates unchanged",
                    g, g + 1, nudge_rpm,
                    context.grade_percent, context.cargo_mass_kg);
                logger(message);
            }
            last_quality_guidance_from_gear_ = g;
            last_quality_guidance_to_gear_ = g + 1;
            last_quality_guidance_nudge_rpm_ = nudge_rpm;
        }
        else
        {
            adaptive_floor = learner.calculate_cruise_rpm_floor(
                g, speed_delta, t, configured_economy_floor);
        }
        // Truck-specific learned bias may refine the floor, but the cruise
        // economy working band remains bounded at 950-1200 RPM.
        adaptive_floor = std::clamp(
            adaptive_floor + learned_upshift_rpm_bias +
                std::clamp(
                    context.borrowed_cruise_rpm_floor_nudge,
                    -25.0f, 25.0f),
            950.0f, 1200.0f);
    }
    const bool failed_gear_blocked =
        cruise_block_updates_ > 0 && cruise_blocked_upshift_gear_ == g + 1;
    const float next_economy_landing_rpm =
        context.has_ratio_for_gear(g + 1)
            ? context.calculate_engine_rpm(g + 1, s)
            : 0.0f;
    const bool economy_landing_ok =
        !context.has_ratio_for_gear(g + 1) ||
        (std::isfinite(next_economy_landing_rpm) &&
         next_economy_landing_rpm >= adaptive_floor);
    // Cruise normally holds the current ratio until near the set speed so
    // it does not trade away acceleration while recovering speed. Under strong,
    // positive-speed acceleration, permit an early single-step upshift as soon
    // as the next ratio can keep the engine at or above the adaptive cruise
    // economy floor. Do not apply the ordinary upshift threshold or an extra
    // landing-RPM reserve here: both were keeping gears 9-11 unnecessarily high.
    const bool cruise_acceleration_upshift =
        cruise &&
        !is_coasting &&
        !uphill_upshift_block &&
        t >= MULTI_UPSHIFT_STRONG_THROTTLE &&
        speed_delta >= MULTI_UPSHIFT_MIN_SPEED_GAIN &&
        economy_landing_ok &&
        context.has_ratio_for_gear(g + 1) &&
        next_economy_landing_rpm >= adaptive_floor;
    const bool cruise_speed_close_enough =
        std::isfinite(cruise_target) &&
        cruise_target > 0.1f &&
        (s >= cruise_target - CRUISE_ECONOMY_TARGET_TOLERANCE_MPS ||
         cruise_acceleration_upshift);
    const bool economy_allowed =
        config.cruise_economy_enabled &&
        cruise &&
        g < effective_max_gear &&
        !is_coasting &&
        !manual_brake_active &&
        !engine_brake_active &&
        !speed_limit_hold &&
        !cruise_speed_loss_hold_ &&
        !uphill_upshift_block &&
        uphill_bad_upshift_cooldown_updates_ <= 0.0f &&
        speed_delta > -CRUISE_ECONOMY_SPEED_LOSS_DELTA &&
        load_downshift_upshift_block_updates_ == 0 &&
        exact_landing_ok &&
        economy_landing_ok &&
        cruise_speed_close_enough &&
        r >= adaptive_floor &&
        cruise_economy_cooldown_updates_ == 0 &&
        !failed_gear_blocked;
    if (economy_allowed && input.request_command(InputDevice::Command::gear_up))
    {
        record_trace_decision("shift.accepted.cruise_economy_upshift");
        last_automatic_shift_time_ = now;
        shift_in_progress_ = true;
        requested_gear_ = g + 1;
        shift_purpose_ = ShiftPurpose::cruise_economy;
        shift_wait_updates_ = 0;
        cruise_shift_start_speed_ = s;
        cruise_shift_from_gear_ = g;
        cruise_shift_start_target_speed_ = cruise_target;
        cruise_shift_start_throttle_ = t;
        cruise_shift_start_rpm_ = r;
        cruise_shift_start_grade_ = context.grade_percent;
        cruise_shift_start_cargo_mass_kg_ = context.cargo_mass_kg;
        cruise_shift_start_driver_throttle_ = driver_throttle;
        cruise_shift_start_driver_throttle_available_ =
            driver_throttle_available;
        cruise_shift_start_retarder_level_ = context.retarder_level;
        cruise_shift_start_motor_brake_active_ = context.motor_brake_active;
        if (cruise_acceleration_upshift && config.shift_logging && logger)
        {
            char message[224];
            std::snprintf(
                message, sizeof(message),
                "EcoDrive: CRUISE acceleration upshift %d -> %d | RPM %.0f -> %.0f | floor %.0f | speed %.2f / target %.2f m/s",
                g, g + 1, r, next_economy_landing_rpm, adaptive_floor, s, cruise_target);
            logger(message);
        }
        if (config.adaptive_learning_enabled && !learner.is_observation_pending())
        {
            AdaptiveLearner::ShiftContext learning_context;
            learning_context.rpm_before = r;
            learning_context.grade_percent = context.grade_percent;
            learning_context.cruise_target_mps = cruise_target;
            learning_context.brake = manual_brake_active ? 1.0f : 0.0f;
            learning_context.clutch = clutch;
            learning_context.retarder_level = context.retarder_level;
            learning_context.motor_brake_active = context.motor_brake_active;
            learner.start_observation(
                g, g + 1, s, t, speed_delta, context.cargo_mass_kg,
                learning_context);
        }
        return;
    }
}

void Shifter::on_gear_update(
    InputDevice& input,
    int g,
    int previous_gear,
    int effective_max_gear,
    const Config& config,
    CoastingController& coasting,
    AdaptiveLearner& learner,
    TripTracker& tracker,
    const std::function<void(const char*)>& logger,
    float elapsed_updates,
    float current_speed,
    const PowertrainContext& context)
{
    // A failed cruise-economy ratio remains blocked while the plugin changes
    // gears for other reasons. Clear it only when an external gear readback
    // represents a driver takeover, not when one of our own shifts completes.
    const auto clear_cruise_block_after_external_selection = [&]()
    {
        if (cruise_blocked_upshift_gear_ > 0 &&
            g != previous_gear &&
            g >= cruise_blocked_upshift_gear_)
        {
            cruise_blocked_upshift_gear_ = 0;
            cruise_blocked_target_speed_ = 0.0f;
            cruise_block_updates_ = 0.0f;
            // A deliberate driver choice above the failed ratio supersedes
            // the hill-specific rejection cooldown as well as the gear block.
            uphill_bad_upshift_cooldown_updates_ = 0.0f;
            if (config.shift_logging && logger)
                logger("EcoDrive: cruise economy block and uphill cooldown cleared after external gear selection into/above the rejected gear.");
        }
    };

    // ATS/ETS can report Neutral while any plugin-initiated downshift passes
    // through the clutch transition. Preserve the last forward gear so the
    // subsequent adjacent readback acknowledges our pulse, not a manual
    // override to Neutral.
    const float brake_gap_elapsed =
        std::isfinite(elapsed_updates)
            ? std::max(0.0f, elapsed_updates)
            : 0.0f;
    const int last_known_forward_gear =
        brake_neutral_readback_pending_
            ? brake_neutral_last_forward_gear_
            : previous_gear;
    const bool plugin_downshift_in_progress =
        shift_in_progress_ &&
        requested_gear_ > 0 &&
        last_known_forward_gear > 0 &&
        requested_gear_ < last_known_forward_gear;
    if (plugin_downshift_in_progress)
    {
        if (g == 0 &&
            (last_known_forward_gear > 0 || brake_neutral_readback_pending_))
        {
            if (!brake_neutral_readback_pending_)
            {
                brake_neutral_readback_pending_ = true;
                brake_neutral_last_forward_gear_ = last_known_forward_gear;
                brake_neutral_readback_updates_ = 0.0f;
                if (config.shift_logging && logger)
                {
                    char message[320];
                    std::snprintf(
                        message, sizeof(message),
                        "EcoDrive: downshift entered transient Neutral wait | purpose=%s last_forward=%d target=%d speed=%.2f m/s rpm=%.0f brake=%.2f effective_clutch=%.2f pedal_clutch=%.2f elapsed_s=%.2f",
                        shift_purpose_ == ShiftPurpose::brake_downshift
                            ? "BRAKE"
                            : "other",
                        brake_neutral_last_forward_gear_, requested_gear_,
                        std::fabs(current_speed), last_engine_rpm_,
                        last_brake_sample_, last_effective_clutch_,
                        last_driver_clutch_input_,
                        brake_neutral_readback_updates_ / 60.0f);
                    logger(message);
                }
            }

            brake_neutral_readback_updates_ += brake_gap_elapsed;
            shift_wait_updates_ += brake_gap_elapsed;

            // When a brake downshift has genuinely reached crawl speed in
            // Neutral, do not spend the remaining grace window waiting for a
            // gear which ATS is no longer selecting. The latched brake request
            // hands control to the existing clutch-protected launch recovery.
            if (shift_purpose_ == ShiftPurpose::brake_downshift &&
                brake_launch_gear_pending_ &&
                std::isfinite(current_speed) &&
                std::fabs(current_speed) <= BRAKE_NEUTRAL_RECOVERY_MAX_SPEED_MPS)
            {
                if (config.shift_logging && logger)
                {
                    char message[320];
                    std::snprintf(
                        message, sizeof(message),
                        "EcoDrive: BRAKE downshift settled in Neutral at crawl; handing off to protected launch recovery | last_forward=%d target=%d speed=%.2f m/s rpm=%.0f brake=%.2f effective_clutch=%.2f pedal_clutch=%.2f elapsed_s=%.2f",
                        brake_neutral_last_forward_gear_, requested_gear_,
                        std::fabs(current_speed), last_engine_rpm_,
                        last_brake_sample_, last_effective_clutch_,
                        last_driver_clutch_input_,
                        shift_wait_updates_ / 60.0f);
                    logger(message);
                }

                const bool release_burst_clutch =
                    multi_gear_burst_clutch_owned_;
                input.cancel_gear_command();
                if (release_burst_clutch)
                    input.set_clutch_hold(false);
                reset_multi_gear_burst_state();
                shift_in_progress_ = false;
                requested_gear_ = 0;
                shift_purpose_ = ShiftPurpose::none;
                shift_wait_updates_ = 0.0f;
                set_multi_shift_active(false, 0);
                if (coasting.is_in_gear_coasting())
                    coasting.stop_gear_coasting();
                brake_neutral_readback_pending_ = false;
                brake_neutral_last_forward_gear_ = 0;
                brake_neutral_readback_updates_ = 0.0f;
                learner.cancel_observation();
                return;
            }

            if (brake_neutral_readback_updates_ <
                BRAKE_NEUTRAL_READBACK_GRACE_UPDATES)
            {
                return;
            }

            if (config.shift_logging && logger)
            {
                char message[320];
                std::snprintf(
                    message, sizeof(message),
                    "EcoDrive: plugin downshift timed out in Neutral; cancelling safely | last_forward=%d target=%d speed=%.2f m/s rpm=%.0f brake=%.2f effective_clutch=%.2f pedal_clutch=%.2f elapsed_s=%.2f",
                    brake_neutral_last_forward_gear_, requested_gear_,
                    std::fabs(current_speed), last_engine_rpm_,
                    last_brake_sample_, last_effective_clutch_,
                    last_driver_clutch_input_,
                    shift_wait_updates_ / 60.0f);
                logger(message);
            }

            // No forward-gear acknowledgement arrived inside the ordinary
            // shift window. Cancel explicitly; gear 0 is not proof of a manual
            // takeover, and no further gear pulse is safe without confirmation.
            const bool release_burst_clutch =
                multi_gear_burst_clutch_owned_;
            input.cancel_gear_command();
            if (release_burst_clutch)
                input.set_clutch_hold(false);
            reset_multi_gear_burst_state();
            shift_in_progress_ = false;
            requested_gear_ = 0;
            shift_purpose_ = ShiftPurpose::none;
            shift_wait_updates_ = 0.0f;
            set_multi_shift_active(false, 0);
            if (coasting.is_in_gear_coasting())
                coasting.stop_gear_coasting();
            brake_neutral_readback_pending_ = false;
            brake_neutral_last_forward_gear_ = 0;
            brake_neutral_readback_updates_ = 0.0f;
            learner.cancel_observation();
            return;
        }
        else if (brake_neutral_readback_pending_ && g > 0)
        {
            // Resume normal acknowledgement logic from the last real forward
            // gear, not from the one-frame Neutral telemetry value.
            previous_gear = brake_neutral_last_forward_gear_;
            brake_neutral_readback_pending_ = false;
            brake_neutral_last_forward_gear_ = 0;
            brake_neutral_readback_updates_ = 0.0f;
        }
    }

    if (g == 0 && previous_gear > 0 &&
        coasting.is_restore_in_progress() &&
        !coasting.is_automatic_gearbox_handoff())
    {
        // Neutral is a safe, explicit driver takeover after a failed
        // sequential restore. Do not retain dclutch indefinitely.
        input.cancel_gear_command();
        shift_in_progress_ = false;
        requested_gear_ = 0;
        shift_purpose_ = ShiftPurpose::none;
        shift_wait_updates_ = 0.0f;
        set_multi_shift_active(false, 0);
        coasting.on_manual_override(
            input, 0, effective_max_gear, config, logger);
        reset_multi_gear_burst_state();
        multi_upshift_waiting_target_ = 0;
        learner.cancel_observation();
        if (config.shift_logging && logger)
            logger("EcoDrive: driver selected Neutral during protected restore; aborting recovery and releasing virtual clutch.");
        return;
    }

    if ((multi_gear_burst_ || multi_gear_burst_fallback_) &&
        (g < 0 || g > effective_max_gear))
    {
        if (config.shift_logging && logger)
            logger("EcoDrive: multi-upshift aborted because gear telemetry is outside the configured forward range.");
        input.cancel_gear_command();
        if (multi_gear_burst_clutch_owned_ &&
            !coasting.is_restore_in_progress())
        {
            input.set_clutch_hold(false);
        }
        reset_multi_gear_burst_state();
        multi_upshift_waiting_target_ = 0;
        shift_in_progress_ = false;
        requested_gear_ = 0;
        shift_purpose_ = ShiftPurpose::none;
        shift_wait_updates_ = 0.0f;
        set_multi_shift_active(false, 0);
        learner.cancel_observation();
        return;
    }

    if ((multi_gear_burst_ || multi_gear_burst_fallback_) &&
        (coasting.is_restore_in_progress() ||
         coasting.is_automatic_gearbox_handoff() ||
         coasting.is_in_gear_coasting()))
    {
        input.cancel_gear_command();
        if (multi_gear_burst_clutch_owned_ &&
            !coasting.is_restore_in_progress())
        {
            input.set_clutch_hold(false);
        }
        reset_multi_gear_burst_state();
        multi_upshift_waiting_target_ = 0;
        shift_in_progress_ = false;
        requested_gear_ = 0;
        shift_purpose_ = ShiftPurpose::none;
        shift_wait_updates_ = 0.0f;
        set_multi_shift_active(false, 0);
        learner.cancel_observation();
        if (config.shift_logging && logger)
            logger("EcoDrive: multi-upshift burst aborted because coasting/recovery took ownership of the gearbox.");
        if (coasting.is_restore_in_progress() ||
            coasting.is_automatic_gearbox_handoff())
            return;
    }

    if (coasting.is_automatic_gearbox_handoff())
    {
        if (coasting.is_brake_automatic_handoff())
        {
            // In-place Automatic braking keeps its own selected ratio. This
            // is not a Neutral recovery, so do not validate or correct it.
            if (g > 0)
                coasting.set_remembered_gear(g);
            return;
        }

        if (g > 0 &&
            coasting.accept_automatic_gear_selection(
                input, g, effective_max_gear, current_speed,
                context, config, logger))
        {
            tracker.on_shift_confirmed(ShiftPurpose::restore, g - 1, g);
            post_shift_drive_grace_updates_ = POST_SHIFT_DRIVE_GRACE_UPDATES;
        }
        // Automatic remains in control from confirmed Neutral until it has
        // selected a ratio-verified, RPM-safe forward cruising gear. Never
        // issue Sequential corrections during that handoff.
        return;
    }

    const bool plugin_shift = shift_in_progress_;
    const ShiftPurpose cancelled_purpose = shift_purpose_;

    if (plugin_shift && g != requested_gear_ && g != previous_gear)
    {
        const bool cancelled_cruise_economy_shift =
            shift_purpose_ == ShiftPurpose::cruise_economy;
        const std::uint64_t burst_emitted_total =
            input.gear_burst_emitted_press_count();
        const std::uint64_t burst_emitted_pulses =
            burst_emitted_total >= multi_gear_burst_emitted_press_count_at_start_
                ? burst_emitted_total - multi_gear_burst_emitted_press_count_at_start_
                : 0;
        const bool burst_shifting_up =
            requested_gear_ > multi_shift_start_gear_;
        const int furthest_pulse_gear = burst_shifting_up
            ? multi_shift_start_gear_ + static_cast<int>(burst_emitted_pulses)
            : multi_shift_start_gear_ - static_cast<int>(burst_emitted_pulses);
        const bool burst_gear_progress =
            burst_shifting_up
                ? (g > multi_gear_burst_last_confirmed_gear_ &&
                   g < requested_gear_ &&
                   g <= furthest_pulse_gear)
                : (g < multi_gear_burst_last_confirmed_gear_ &&
                   g > requested_gear_ &&
                   g >= furthest_pulse_gear);

        if (multi_gear_burst_ &&
            burst_gear_progress &&
            g >= 1 &&
            g <= effective_max_gear)
        {
            const int previous_progress_gear =
                multi_gear_burst_last_confirmed_gear_;
            multi_gear_burst_last_confirmed_gear_ = g;
            shift_wait_updates_ = 0.0f;
            multi_gear_burst_drain_updates_ = 0.0f;
            if (config.shift_logging && logger)
            {
                char message[208];
                std::snprintf(
                    message, sizeof(message),
                    "EcoDrive: MULTI %s BURST progress %d -> %d (target %d); no extra pulse queued.",
                    burst_shifting_up ? "UPSHIFT" : "DOWNSHIFT",
                    previous_progress_gear, g, requested_gear_);
                logger(message);
            }
            return;
        }

        const bool multi_shift_progress =
            !multi_gear_burst_ &&
            multi_shift_active_ &&
            ((requested_gear_ > multi_shift_start_gear_ &&
              g > previous_gear &&
              g > multi_shift_start_gear_ &&
              g < requested_gear_) ||
             (requested_gear_ < multi_shift_start_gear_ &&
              g < previous_gear &&
              g < multi_shift_start_gear_ &&
              g > requested_gear_));

        if (cancelled_purpose == ShiftPurpose::restore &&
            coasting.accept_game_selected_restore_target(
                input, g, effective_max_gear, current_speed,
                context, config, logger))
        {
            // Some ETS2 transmission modes select the safe target gear
            // directly when the restore pulse is sent from neutral. This is
            // a successful restore selection, not a driver override.
            shift_in_progress_ = false;
            requested_gear_ = 0;
            shift_purpose_ = ShiftPurpose::none;
            shift_wait_updates_ = 0;
            brake_neutral_readback_pending_ = false;
            brake_neutral_last_forward_gear_ = 0;
            brake_neutral_readback_updates_ = 0.0f;
            set_multi_shift_active(false, 0);
            learner.cancel_observation();

            // This was one game-selected engagement, not a sequence of
            // individually acknowledged intermediate gears.
            tracker.on_shift_confirmed(
                ShiftPurpose::restore, g - 1, g);
            post_shift_drive_grace_updates_ =
                POST_SHIFT_DRIVE_GRACE_UPDATES;

            if (config.shift_logging && logger)
            {
                char message[192];
                std::snprintf(
                    message, sizeof(message),
                    "EcoDrive: game-selected neutral restore gear %d accepted; protected recovery continues until fresh clutch confirmation.",
                    g);
                logger(message);
            }
            return;
        }

        if (multi_shift_progress)
        {
            // Road speed may change while a multi-step shift is running.
            // Revalidate the next adjacent ratio at the latest CURRENT speed.
            if (cancelled_purpose == ShiftPurpose::brake_downshift &&
                !is_next_brake_downshift_rpm_safe(g, current_speed, context))
            {
                if (config.shift_logging && logger)
                {
                    const int next_gear = g - 1;
                    const float landing_rpm =
                        context.calculate_engine_rpm(next_gear, current_speed);
                    const float ceiling =
                        std::isfinite(context.rpm_limit) &&
                                context.rpm_limit > 500.0f
                            ? context.rpm_limit - 150.0f
                            : 2150.0f;
                    char message[240];
                    std::snprintf(
                        message, sizeof(message),
                        "EcoDrive: BRAKE multi-step stopped at confirmed gear %d; next gear %d would land at %.0f RPM at current speed %.2f m/s (hard ceiling %.0f).",
                        g, next_gear, landing_rpm, std::fabs(current_speed),
                        ceiling);
                    logger(message);
                }
                tracker.on_shift_confirmed(
                    cancelled_purpose, multi_shift_start_gear_, g);
                post_shift_drive_grace_updates_ =
                    POST_SHIFT_DRIVE_GRACE_UPDATES;
                input.cancel_gear_command();
                shift_in_progress_ = false;
                requested_gear_ = 0;
                shift_purpose_ = ShiftPurpose::none;
                shift_wait_updates_ = 0.0f;
                set_multi_shift_active(false, 0);
                coasting.set_remembered_gear(g);
                learner.cancel_observation();
                reset_multi_gear_burst_state();
                return;
            }

            if (cancelled_purpose == ShiftPurpose::coast_downshift)
            {
                const int next_gear = g - 1;
                const float rpm_limit =
                    std::isfinite(context.rpm_limit) && context.rpm_limit > 500.0f
                        ? context.rpm_limit
                        : 2300.0f;
                const float safe_landing_rpm_limit =
                    std::max(800.0f, rpm_limit - 200.0f);
                const float landing_rpm =
                    context.calculate_engine_rpm(next_gear, current_speed);
                if (!context.has_ratio_for_gear(next_gear) ||
                    !std::isfinite(landing_rpm) ||
                    landing_rpm <= 0.0f ||
                    landing_rpm > safe_landing_rpm_limit)
                {
                    if (config.shift_logging && logger)
                    {
                        char message[220];
                        std::snprintf(
                            message, sizeof(message),
                            "EcoDrive: COAST multi-step stopped at gear %d; next gear %d is no longer RPM-safe at %.2f m/s.",
                            g, next_gear, std::fabs(current_speed));
                        logger(message);
                    }
                    tracker.on_shift_confirmed(
                        cancelled_purpose, multi_shift_start_gear_, g);
                    post_shift_drive_grace_updates_ =
                        POST_SHIFT_DRIVE_GRACE_UPDATES;
                    input.cancel_gear_command();
                    shift_in_progress_ = false;
                    requested_gear_ = 0;
                    shift_purpose_ = ShiftPurpose::none;
                    shift_wait_updates_ = 0.0f;
                    set_multi_shift_active(false, 0);
                    coasting.stop_gear_coasting();
                    coasting.set_remembered_gear(g);
                    learner.cancel_observation();
                    return;
                }
            }

            const bool shifting_up = requested_gear_ > multi_shift_start_gear_;
            const InputDevice::Command next_command = shifting_up
                ? InputDevice::Command::gear_up
                : InputDevice::Command::gear_down;
            if (multi_gear_burst_fallback_)
                multi_gear_burst_fallback_step_queued_ = false;
            const bool queued =
                multi_gear_burst_fallback_ && !input.gear_commands_idle()
                    ? false
                    : multi_shift_priority_
                        ? input.request_priority_gear_step(next_command)
                        : input.request_command(next_command);

            if (!queued && multi_gear_burst_fallback_)
            {
                // A competing input owns the slot. Keep the original target
                // and retry on the next telemetry update; never overwrite it.
                shift_wait_updates_ = 0.0f;
                multi_gear_burst_fallback_step_queued_ = false;
                if (config.shift_logging && logger &&
                    multi_upshift_log_cooldown_updates_ <= 0.0f)
                {
                    logger("EcoDrive: multi-upshift sequential fallback deferred; gear input slot is occupied.");
                    multi_upshift_log_cooldown_updates_ = 120.0f;
                }
                return;
            }

            if (!queued)
            {
                if (config.shift_logging && logger)
                    logger("EcoDrive: multi-step shift aborted; the next gear command could not be queued.");
                input.cancel_gear_command();
                shift_in_progress_ = false;
                requested_gear_ = 0;
                shift_purpose_ = ShiftPurpose::none;
                shift_wait_updates_ = 0;
                set_multi_shift_active(false, 0);
                coasting.set_remembered_gear(g);
                if (coasting.is_post_neutral_recovery())
                {
                    coasting.set_post_neutral_recovery(false);
                    if (config.shift_logging && logger)
                        logger("EcoDrive: post-neutral recovery ended because the next gear step could not be queued.");
                }
                learner.cancel_observation();
                return;
            }

            shift_wait_updates_ = 0;
            if (multi_gear_burst_fallback_)
                multi_gear_burst_fallback_step_queued_ = true;
            if (config.shift_logging && logger)
            {
                char message[192];
                std::snprintf(
                    message, sizeof(message),
                    "EcoDrive: multi-shift acknowledged gear %d; next step queued (target %d)",
                    g, requested_gear_);
                logger(message);
            }
            return;
        }

        // This readback did not acknowledge the plugin's requested gear, so
        // the branch below treats it as an external/manual takeover.
        clear_cruise_block_after_external_selection();

        if (config.shift_logging && logger)
        {
            char message[220];
            if (cancelled_purpose == ShiftPurpose::restore)
            {
                std::snprintf(
                    message, sizeof(message),
                    "EcoDrive: unexpected gear readback during neutral restore -> gear %d (requested %d); validating safe takeover.",
                    g, requested_gear_);
            }
            else
            {
                std::snprintf(
                    message, sizeof(message),
                    "EcoDrive: manual override -> gear %d (requested %d cancelled)",
                    g, requested_gear_);
            }
            logger(message);
        }

        const bool aborted_multi_upshift_burst = multi_gear_burst_;
        input.cancel_gear_command();
        if (aborted_multi_upshift_burst &&
            multi_gear_burst_clutch_owned_ &&
            !coasting.is_restore_in_progress())
        {
            input.set_clutch_hold(false);
        }
        if (aborted_multi_upshift_burst || multi_gear_burst_fallback_)
            reset_multi_gear_burst_state();
        shift_in_progress_ = false;
        requested_gear_ = 0;
        shift_purpose_ = ShiftPurpose::none;
        shift_wait_updates_ = 0;
        brake_neutral_readback_pending_ = false;
        brake_neutral_last_forward_gear_ = 0;
        brake_neutral_readback_updates_ = 0.0f;
        set_multi_shift_active(false, 0);
        if (cancelled_purpose == ShiftPurpose::restore)
        {
            coasting.on_manual_override_during_restore(
                input, g, effective_max_gear, current_speed,
                context, config, logger);
        }
        else
        {
            coasting.on_manual_override(
                input, g, effective_max_gear, config, logger);
        }
        learner.cancel_observation();
        if (cancelled_cruise_economy_shift)
        {
            cruise_shift_start_speed_ = 0.0f;
        cruise_shift_start_target_speed_ = 0.0f;
        cruise_shift_start_throttle_ = 0.0f;
            cruise_shift_from_gear_ = 0;
        }
        return;
    }

    if (plugin_shift && g == requested_gear_)
    {
        const ShiftPurpose purpose = shift_purpose_;
        const bool completed_multi_gear_burst = multi_gear_burst_;
        const bool completed_burst_was_upshift =
            requested_gear_ > multi_shift_start_gear_;
        if (completed_multi_gear_burst)
        {
            const std::uint64_t emitted_total =
                input.gear_burst_emitted_press_count();
            const std::uint64_t emitted_pulses =
                emitted_total >= multi_gear_burst_emitted_press_count_at_start_
                    ? emitted_total - multi_gear_burst_emitted_press_count_at_start_
                    : 0;
            if (config.shift_logging && logger)
            {
                char message[192];
                std::snprintf(
                    message, sizeof(message),
                    completed_burst_was_upshift
                        ? "EcoDrive: MULTI UPSHIFT BURST complete at gear %d (%llu/%u pulses emitted)."
                        : "EcoDrive: MULTI DOWNSHIFT BURST complete at gear %d (%llu/%u pulses emitted).",
                    g,
                    static_cast<unsigned long long>(emitted_pulses),
                    multi_gear_burst_expected_pulses_);
                logger(message);
            }
            input.complete_gear_burst();
            if (multi_gear_burst_clutch_owned_ &&
                !coasting.is_restore_in_progress())
            {
                input.set_clutch_hold(false);
            }
            reset_multi_gear_burst_state();
        }
        else if (multi_gear_burst_fallback_)
        {
            reset_multi_gear_burst_state();
        }
        const bool post_neutral_recovery_shift =
            purpose == ShiftPurpose::automatic &&
            coasting.is_post_neutral_recovery();
        const int shift_origin =
            multi_shift_active_ ? multi_shift_start_gear_ : previous_gear;

        const float acknowledged_wait_updates = shift_wait_updates_;
        shift_in_progress_ = false;
        requested_gear_ = 0;
        shift_purpose_ = ShiftPurpose::none;
        shift_wait_updates_ = 0;
        brake_neutral_readback_pending_ = false;
        brake_neutral_last_forward_gear_ = 0;
        brake_neutral_readback_updates_ = 0.0f;
        set_multi_shift_active(false, 0);

        if (config.shift_logging && logger)
        {
            char message[160];
            std::snprintf(
                message, sizeof(message),
                "EcoDrive: shift confirmed -> gear %d",
                g);
            logger(message);
        }

        post_shift_drive_grace_updates_ = POST_SHIFT_DRIVE_GRACE_UPDATES;
        tracker.on_shift_confirmed(purpose, shift_origin, g);
        // A game-selected gear during the post-neutral handoff is recovery,
        // not an ordinary automatic shift. Keep it out of shift-quality
        // evidence so the saved profile cannot learn from the handoff path.
        if (post_neutral_recovery_shift)
        {
            // Cancel any earlier window too: the handoff can interrupt a
            // normal shift's two-second observation period.
            shift_quality_evaluator_.reset();
        }
        else
        {
            shift_quality_evaluator_.begin_confirmed_shift(
                purpose, shift_origin, g, std::fabs(current_speed),
                context.grade_percent, context.cargo_mass_kg,
                context.rpm_limit);
        }
        if (purpose == ShiftPurpose::cruise_economy)
            learner.mark_shift_acknowledged(acknowledged_wait_updates);

        if (purpose == ShiftPurpose::cruise_economy)
        {
            cruise_economy_cooldown_updates_ = CRUISE_ECONOMY_COOLDOWN_UPDATES;
        }
        else
        {
            // Any other acknowledged gear change supersedes the pending
            // cruise-economy observation. A LOAD downshift has already copied
            // its failed-ratio evidence into the persistent retry block.
            cruise_shift_start_speed_ = 0.0f;
            cruise_shift_start_target_speed_ = 0.0f;
            cruise_shift_start_throttle_ = 0.0f;
            cruise_shift_from_gear_ = 0;
        }

        coasting.on_shift_confirmed(
            input, purpose, g, effective_max_gear, config, logger);
        if (post_neutral_recovery_shift)
        {
            // The final selected recovery gear is now confirmed. Do not keep
            // the post-neutral gate active and search for another taller gear.
            coasting.set_post_neutral_recovery(false);
            if (config.shift_logging && logger)
                logger("EcoDrive: post-neutral recovery complete; normal shifting resumed.");
        }
        return;
    }

    if (plugin_shift)
    {
        const float elapsed = std::max(0.0f, elapsed_updates);

        if (multi_gear_burst_)
        {
            const std::uint64_t emitted_total =
                input.gear_burst_emitted_press_count();
            const std::uint64_t emitted_pulses =
                emitted_total >= multi_gear_burst_emitted_press_count_at_start_
                    ? emitted_total - multi_gear_burst_emitted_press_count_at_start_
                    : 0;
            if (emitted_pulses > multi_gear_burst_expected_pulses_)
            {
                if (config.shift_logging && logger)
                    logger(requested_gear_ > multi_shift_start_gear_
                        ? "EcoDrive: MULTI UPSHIFT burst aborted; emitted pulse count exceeded the plan."
                        : "EcoDrive: MULTI DOWNSHIFT burst aborted; emitted pulse count exceeded the plan.");
                input.cancel_gear_command();
                if (multi_gear_burst_clutch_owned_ &&
                    !coasting.is_restore_in_progress())
                {
                    input.set_clutch_hold(false);
                }
                reset_multi_gear_burst_state();
                shift_in_progress_ = false;
                requested_gear_ = 0;
                shift_purpose_ = ShiftPurpose::none;
                shift_wait_updates_ = 0.0f;
                set_multi_shift_active(false, 0);
                return;
            }

            if (input.gear_burst_pulses_complete() &&
                emitted_pulses == multi_gear_burst_expected_pulses_)
            {
                multi_gear_burst_drain_updates_ += elapsed;
                if (shift_purpose_ == ShiftPurpose::brake_downshift)
                {
                    // For braking, an unacknowledged pulse may already have
                    // changed the ratio. Keep clutch ownership until ATS
                    // confirms the target or the full acknowledgement timeout
                    // expires; do not guess a gear and send another downshift.
                    if (multi_gear_burst_drain_updates_ >=
                        MAX_SHIFT_WAIT_GEAR_UPDATES)
                    {
                        if (config.shift_logging && logger)
                            logger("EcoDrive: MULTI DOWNSHIFT pulses completed but final gear acknowledgement timed out; cancelling safely.");
                        input.cancel_gear_command();
                        if (multi_gear_burst_clutch_owned_ &&
                            !coasting.is_restore_in_progress())
                            input.set_clutch_hold(false);
                        reset_multi_gear_burst_state();
                        learner.cancel_observation();
                        shift_in_progress_ = false;
                        requested_gear_ = 0;
                        shift_purpose_ = ShiftPurpose::none;
                        shift_wait_updates_ = 0.0f;
                        set_multi_shift_active(false, 0);
                    }
                }
                else if (multi_gear_burst_drain_updates_ >= 45.0f)
                {
                    // Preserve the established multi-upshift behaviour: after
                    // the scheduler drains, release burst ownership and finish
                    // from the last confirmed gear with acknowledged single
                    // steps if target telemetry is delayed.
                    input.complete_gear_burst();
                    if (multi_gear_burst_clutch_owned_ &&
                        !coasting.is_restore_in_progress())
                        input.set_clutch_hold(false);
                    multi_gear_burst_ = false;
                    multi_gear_burst_clutch_owned_ = false;
                    multi_gear_burst_drain_updates_ = 0.0f;
                    multi_gear_burst_fallback_ = true;
                    multi_gear_burst_fallback_step_queued_ = false;
                    shift_wait_updates_ = 0.0f;
                    if (config.shift_logging && logger)
                    {
                        char message[192];
                        std::snprintf(
                            message, sizeof(message),
                            "EcoDrive: MULTI UPSHIFT burst drained (%u/%u pulses) at gear %d; sequential fallback to target %d.",
                            static_cast<unsigned>(emitted_pulses),
                            multi_gear_burst_expected_pulses_,
                            multi_gear_burst_last_confirmed_gear_,
                            requested_gear_);
                        logger(message);
                    }
                }
            }
            else
            {
                shift_wait_updates_ += elapsed;
                if (shift_wait_updates_ >= MAX_SHIFT_WAIT_GEAR_UPDATES)
                {
                    if (shift_purpose_ != ShiftPurpose::brake_downshift)
                    {
                        // Do not change the existing upshift safety policy.
                        if (config.shift_logging && logger)
                            logger("EcoDrive: MULTI UPSHIFT burst aborted; input pulses did not drain before the safety timeout.");
                        input.cancel_gear_command();
                        if (multi_gear_burst_clutch_owned_ &&
                            !coasting.is_restore_in_progress())
                            input.set_clutch_hold(false);
                        reset_multi_gear_burst_state();
                        learner.cancel_observation();
                        shift_in_progress_ = false;
                        requested_gear_ = 0;
                        shift_purpose_ = ShiftPurpose::none;
                        shift_wait_updates_ = 0.0f;
                        set_multi_shift_active(false, 0);
                    }
                    else
                    {
                        const bool burst_shifting_up =
                            requested_gear_ > multi_shift_start_gear_;
                        const int expected_after_emitted_pulses =
                            multi_shift_start_gear_ -
                            static_cast<int>(emitted_pulses);
                        const bool last_readback_matches_emitted_pulses =
                            multi_gear_burst_last_confirmed_gear_ ==
                            expected_after_emitted_pulses;

                        input.cancel_gear_command();
                        if (multi_gear_burst_clutch_owned_ &&
                            !coasting.is_restore_in_progress())
                            input.set_clutch_hold(false);
                        multi_gear_burst_ = false;
                        multi_gear_burst_clutch_owned_ = false;
                        multi_gear_burst_drain_updates_ = 0.0f;

                        if (emitted_pulses == 0 ||
                            last_readback_matches_emitted_pulses)
                        {
                            // Fall back only from a readback that proves all
                            // already-emitted pulses have been acknowledged.
                            multi_gear_burst_fallback_ = true;
                            multi_gear_burst_fallback_step_queued_ = false;
                            shift_wait_updates_ = 0.0f;
                            if (config.shift_logging && logger)
                            {
                                char message[224];
                                std::snprintf(
                                    message, sizeof(message),
                                    "EcoDrive: MULTI DOWNSHIFT burst timed out after %llu/%u pulses; switching to acknowledged single-step fallback from confirmed gear %d toward %d.",
                                    static_cast<unsigned long long>(emitted_pulses),
                                    multi_gear_burst_expected_pulses_,
                                    multi_gear_burst_last_confirmed_gear_,
                                    requested_gear_);
                                logger(message);
                            }
                        }
                        else
                        {
                            // A pulse may have shifted without telemetry
                            // confirming it: no speculative second pulse.
                            if (config.shift_logging && logger)
                                logger("EcoDrive: MULTI DOWNSHIFT burst timed out with an unacknowledged pulse; cancelling without a speculative sequential retry.");
                            reset_multi_gear_burst_state();
                            learner.cancel_observation();
                            shift_in_progress_ = false;
                            requested_gear_ = 0;
                            shift_purpose_ = ShiftPurpose::none;
                            shift_wait_updates_ = 0.0f;
                            set_multi_shift_active(false, 0);
                        }
                    }
                }
            }
            return;
        }

        // After the pulse sequence has ended, retry only when the ordinary
        // command slot is idle. Keep a single queued fallback step outstanding
        // until telemetry acknowledges it.
        if (multi_gear_burst_fallback_ &&
            !multi_gear_burst_fallback_step_queued_)
        {
            const bool fallback_shifting_up =
                requested_gear_ > multi_shift_start_gear_;
            const bool fallback_has_remaining_steps =
                fallback_shifting_up
                    ? g < requested_gear_
                    : g > requested_gear_;
            const InputDevice::Command fallback_command =
                fallback_shifting_up
                    ? InputDevice::Command::gear_up
                    : InputDevice::Command::gear_down;
            if (fallback_has_remaining_steps &&
                !fallback_shifting_up &&
                shift_purpose_ == ShiftPurpose::brake_downshift &&
                !is_next_brake_downshift_rpm_safe(g, current_speed, context))
            {
                if (config.shift_logging && logger)
                {
                    const int next_gear = g - 1;
                    const float landing_rpm =
                        context.calculate_engine_rpm(next_gear, current_speed);
                    const float ceiling =
                        std::isfinite(context.rpm_limit) &&
                                context.rpm_limit > 500.0f
                            ? context.rpm_limit - 150.0f
                            : 2150.0f;
                    char message[224];
                    std::snprintf(
                        message, sizeof(message),
                        "EcoDrive: BRAKE burst fallback stopped at confirmed gear %d; next gear %d would land at %.0f RPM at current speed %.2f m/s (hard ceiling %.0f).",
                        g, next_gear, landing_rpm, std::fabs(current_speed),
                        ceiling);
                    logger(message);
                }
                tracker.on_shift_confirmed(
                    shift_purpose_, multi_shift_start_gear_, g);
                post_shift_drive_grace_updates_ =
                    POST_SHIFT_DRIVE_GRACE_UPDATES;
                reset_multi_gear_burst_state();
                shift_in_progress_ = false;
                requested_gear_ = 0;
                shift_purpose_ = ShiftPurpose::none;
                shift_wait_updates_ = 0.0f;
                set_multi_shift_active(false, 0);
                coasting.set_remembered_gear(g);
                learner.cancel_observation();
                return;
            }

            if (fallback_has_remaining_steps &&
                input.gear_commands_idle() &&
                input.request_command(fallback_command))
            {
                multi_gear_burst_fallback_step_queued_ = true;
                shift_wait_updates_ = 0.0f;
                if (config.shift_logging && logger)
                {
                    char message[176];
                    std::snprintf(
                        message, sizeof(message),
                        "EcoDrive: MULTI %s sequential fallback queued %d -> %d (final target %d).",
                        fallback_shifting_up ? "UPSHIFT" : "DOWNSHIFT",
                        g, g + (fallback_shifting_up ? 1 : -1),
                        requested_gear_);
                    logger(message);
                }
            }
            else if (fallback_has_remaining_steps)
            {
                // Wait for the competing command owner, but do not remain in
                // a Shifter transaction forever if that slot never clears.
                // Abandon only our local fallback state; never cancel or
                // overwrite the command occupying the input device.
                shift_wait_updates_ += elapsed;
                if (shift_wait_updates_ >= MAX_SHIFT_WAIT_GEAR_UPDATES)
                {
                    if (config.shift_logging && logger)
                        logger(fallback_shifting_up
                            ? "EcoDrive: MULTI UPSHIFT fallback abandoned; competing input preserved."
                            : "EcoDrive: MULTI DOWNSHIFT fallback abandoned; competing input preserved.");
                    reset_multi_gear_burst_state();
                    multi_upshift_waiting_target_ = 0;
                    shift_in_progress_ = false;
                    requested_gear_ = 0;
                    shift_purpose_ = ShiftPurpose::none;
                    shift_wait_updates_ = 0.0f;
                    set_multi_shift_active(false, 0);
                    learner.cancel_observation();
                    coasting.set_remembered_gear(g);
                }
                return;
            }
        }

        // Called every telemetry frame so a command ignored by the game can time out.
        shift_wait_updates_ += elapsed;
        const float maximum_wait_updates =
            shift_purpose_ == ShiftPurpose::restore
                ? MAX_RESTORE_SHIFT_WAIT_GEAR_UPDATES
                : MAX_SHIFT_WAIT_GEAR_UPDATES;
        if (shift_wait_updates_ >= maximum_wait_updates)
        {
            if (config.shift_logging && logger)
            {
                char message[240];
                const char* expected_input =
                    shift_purpose_ == ShiftPurpose::neutralize
                        ? "gear0"
                        : (requested_gear_ > g ? "gearup" : "geardown");
                std::snprintf(
                    message, sizeof(message),
                    "EcoDrive: shift timeout -> requested %d, actual %d (expected SCS input %s; no gear telemetry acknowledgement; check for matching INPUT %s -> PRESS).",
                    requested_gear_, g, expected_input, expected_input);
                logger(message);
            }

            input.cancel_gear_command();
            if (multi_gear_burst_fallback_)
                reset_multi_gear_burst_state();
            if (shift_purpose_ == ShiftPurpose::cruise_economy)
                learner.record_shift_acknowledgement_failure();
            learner.cancel_observation();
            if (shift_purpose_ == ShiftPurpose::coast_downshift)
                coasting.stop_gear_coasting();
            else if (shift_purpose_ == ShiftPurpose::neutralize)
                coasting.on_neutralize_failed(input);
            else if (shift_purpose_ == ShiftPurpose::restore)
                coasting.on_restore_step_timeout(
                    input, g, requested_gear_, config, logger);
            else if (coasting.is_post_neutral_recovery())
            {
                coasting.set_post_neutral_recovery(false);
                if (config.shift_logging && logger)
                    logger("EcoDrive: post-neutral recovery ended after a shift acknowledgement timeout.");
            }
            if (shift_purpose_ == ShiftPurpose::cruise_economy)
            {
                cruise_shift_start_speed_ = 0.0f;
        cruise_shift_start_target_speed_ = 0.0f;
        cruise_shift_start_throttle_ = 0.0f;
                cruise_shift_from_gear_ = 0;
            }
            shift_in_progress_ = false;
            requested_gear_ = 0;
            shift_purpose_ = ShiftPurpose::none;
            shift_wait_updates_ = 0;
            brake_neutral_readback_pending_ = false;
            brake_neutral_last_forward_gear_ = 0;
            brake_neutral_readback_updates_ = 0.0f;
            set_multi_shift_active(false, 0);
        }
    }
    else if (g >= 1 && g <= effective_max_gear && g != previous_gear)
    {
        clear_cruise_block_after_external_selection();
        if (coasting.is_restore_in_progress())
        {
            // A gear readback for the exact step which timed out is a delayed
            // acknowledgement, not a manual override. Any other external gear
            // selection is an explicit driver takeover of the protected state.
            if (!coasting.accept_late_restore_step_acknowledgement(
                    g, effective_max_gear, config, logger))
            {
                // A game-selected final target may arrive after the first
                // sequential restore pulse has already timed out. Treat the
                // exact safe target the same as an on-time target readback.
                if (coasting.accept_game_selected_restore_target(
                        input, g, effective_max_gear, current_speed,
                        context, config, logger))
                {
                    tracker.on_shift_confirmed(
                        ShiftPurpose::restore, g - 1, g);
                    post_shift_drive_grace_updates_ =
                        POST_SHIFT_DRIVE_GRACE_UPDATES;
                }
                else
                {
                    if (config.shift_logging && logger)
                        logger("EcoDrive: gear readback differs from the timed-out restore step; validating manual takeover safety.");
                    coasting.on_manual_override_during_restore(
                        input, g, effective_max_gear, current_speed,
                        context, config, logger);
                }
            }
        }
        else if (coasting.is_in_gear_coasting())
        {
            // A gear change outside an active plugin shift is an external
            // intervention. Do not fight the driver's gear choice by
            // continuing the automatic coast-downshift sequence.
            coasting.on_manual_override(
                input, g, effective_max_gear, config, logger);
        }
        else
        {
            coasting.set_remembered_gear(g);
        }
    }
}

void Shifter::reset_shift_quality_learning()
{
    shift_quality_evaluator_.reset();
    completed_quality_scores_.clear();
    last_quality_guidance_from_gear_ = 0;
    last_quality_guidance_to_gear_ = 0;
    last_quality_guidance_nudge_rpm_ = 0;
}

void Shifter::reset()
{
    // Do not carry an unfinished observation or undelivered result across
    // telemetry/input lifecycle resets.
    shift_quality_evaluator_.reset();
    completed_quality_scores_.clear();
    last_quality_guidance_from_gear_ = 0;
    last_quality_guidance_to_gear_ = 0;
    last_quality_guidance_nudge_rpm_ = 0;

    shift_in_progress_ = false;
    requested_gear_ = 0;
    shift_purpose_ = ShiftPurpose::none;
    shift_wait_updates_ = 0;
    standstill_stable_updates_ = 0.0f;
    standstill_launch_correction_pending_ = false;
    brake_launch_gear_pending_ = false;
    brake_held_updates_ = 0.0f;
    standstill_neutral_seen_ = false;
    standstill_launch_gear_ = 0;
    standstill_launch_grace_updates_ = 0.0f;
    brake_downshift_ratio_warning_active_ = false;
    brake_neutral_readback_pending_ = false;
    brake_neutral_last_forward_gear_ = 0;
    brake_neutral_readback_updates_ = 0.0f;
    startup_launch_selection_pending_ = false;
    neutral_coast_launch_suppressed_ = false;
    set_multi_shift_active(false, 0);
    reset_multi_gear_burst_state();
    multi_upshift_waiting_target_ = 0;
    multi_upshift_log_cooldown_updates_ = 0.0f;
    last_automatic_shift_time_ = {};

    load_downshift_cooldown_updates_ = 0;
    load_downshift_upshift_block_updates_ = 0;
    retarder_downshift_cooldown_updates_ = 0;


    load_downshift_stable_updates_ = 0.0f;
    load_downshift_reference_speed_ = 0.0f;
    load_downshift_recovery_speed_gain_ = 0.0f;
    normal_downshift_stable_updates_ = 0.0f;

    cruise_economy_cooldown_updates_ = 0;
    cruise_reference_target_speed_ = 0.0f;
    cruise_blocked_upshift_gear_ = 0;
    cruise_blocked_target_speed_ = 0.0f;
    cruise_block_updates_ = 0;
    cruise_shift_start_speed_ = 0.0f;
        cruise_shift_start_target_speed_ = 0.0f;
        cruise_shift_start_throttle_ = 0.0f;
    cruise_shift_from_gear_ = 0;
    post_neutral_hold_log_updates_ = 0.0f;
    post_neutral_hold_logged_ = false;
    cruise_speed_loss_updates_ = 0.0f;
    cruise_speed_recovery_updates_ = 0.0f;
    cruise_speed_recovery_gain_mps_ = 0.0f;
    cruise_speed_loss_hold_ = false;
    uphill_bad_upshift_cooldown_updates_ = 0.0f;

    post_shift_drive_grace_updates_ = 0;
}
}
