#include "trip_tracker.h"
#include <cstdio>
#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace ecodrive
{

namespace
{

constexpr float STANDSTILL_SPEED_THRESHOLD = 0.50f;

// Avoid integrating stale speed over long telemetry/rendering stalls.
constexpr float MAX_METRIC_SAMPLE_SECONDS = 0.25f;

}

void TripTracker::on_rpm_sample(
    float rpm, float speed, int gear, float dt, float map_scale)
{
    if (!std::isfinite(dt) || dt <= 0.0f || !std::isfinite(speed))
        return;

    // A long rendering stall must not be interpreted as continuous travel
    // using one stale speed sample. Match the control loop's 250 ms resume cap.
    dt = std::min(dt, MAX_METRIC_SAMPLE_SECONDS);
    // SCS local.scale converts real elapsed time to simulated map distance.
    // Keep a safe 1:1 fallback for absent, stale-invalid or malformed values.
    const float map_scale_factor =
        std::isfinite(map_scale) && map_scale > 0.0f && map_scale <= 1000.0f
            ? map_scale
            : 1.0f;
    const float abs_speed = std::fabs(speed);
    auto update = [&](Metrics& metrics)
    {
        if (abs_speed > 0.1f)
            metrics.distance_meters += abs_speed * dt * map_scale_factor;

        if (gear == 0 && abs_speed > STANDSTILL_SPEED_THRESHOLD)
        {
            metrics.coast_time_seconds += dt * map_scale_factor;
        }
        else if (gear != 0 && abs_speed > STANDSTILL_SPEED_THRESHOLD)
        {
            metrics.drive_time_seconds += dt * map_scale_factor;
            if (std::isfinite(rpm) && rpm >= 0.0f)
            {
                metrics.rpm_sample_sum += rpm;
                ++metrics.rpm_sample_count;
            }
        }
    };

    update(metrics_);
    update(session_metrics_);
}

void TripTracker::reset_fuel_baseline()
{
    // A vehicle change invalidates the next fuel baseline, but the outgoing
    // truck's final partial interval still belongs in the trip/session totals.
    flush_pending_fuel_accounting();
    metrics_.initial_fuel = -1.0f;
    metrics_.current_fuel = -1.0f;
    metrics_.last_fuel_delta = 0.0f;
    session_metrics_.initial_fuel = -1.0f;
    session_metrics_.current_fuel = -1.0f;
    session_metrics_.last_fuel_delta = 0.0f;
    job_fuel_state_ = {};
    session_fuel_state_ = {};
}

void TripTracker::update_fuel_accounting(
    Metrics& metrics,
    FuelAccountingState& state,
    float fuel_amount,
    std::chrono::steady_clock::time_point sample_time)
{
    // Ignore out-of-order samples so shutdown/report flushing always uses the
    // most recent valid fuel reading observed for this accounting window.
    if (state.initialized && sample_time < state.latest_sample_time)
        return;

    // Keep the latest valid reading visible in telemetry, but only use it for
    // trip accounting once per minute. Measure net change between checkpoints.
    metrics.current_fuel = fuel_amount;

    if (!state.initialized)
    {
        state.initialized = true;
        state.baseline = fuel_amount;
        state.last_accounted_time = sample_time;
        state.latest_sample_time = sample_time;
        metrics.initial_fuel = fuel_amount;
        metrics.last_fuel_delta = 0.0f;
        ++metrics.fuel_sample_count;
        return;
    }

    state.latest_sample_time = sample_time;
    if (sample_time < state.last_accounted_time ||
        sample_time - state.last_accounted_time < std::chrono::seconds(60))
        return;

    const float delta = state.baseline - fuel_amount;
    metrics.last_fuel_delta = delta;
    if (delta > 0.0f)
        metrics.fuel_consumed += delta;

    // A rise is refuelling/tank adjustment. Rebase without undoing counted use.
    state.baseline = fuel_amount;
    state.last_accounted_time = sample_time;
    ++metrics.fuel_sample_count;
}

void TripTracker::flush_fuel_accounting(
    Metrics& metrics,
    FuelAccountingState& state)
{
    if (!state.initialized ||
        !std::isfinite(metrics.current_fuel) ||
        metrics.current_fuel < 0.0f ||
        state.latest_sample_time <= state.last_accounted_time)
        return;

    const float delta = state.baseline - metrics.current_fuel;
    metrics.last_fuel_delta = delta;
    if (delta > 0.0f)
        metrics.fuel_consumed += delta;

    // Commit the partial interval once; repeated report/shutdown flushes are
    // idempotent until another later fuel sample arrives.
    state.baseline = metrics.current_fuel;
    state.last_accounted_time = state.latest_sample_time;
    ++metrics.fuel_sample_count;
}

void TripTracker::flush_pending_fuel_accounting()
{
    flush_fuel_accounting(metrics_, job_fuel_state_);
    flush_fuel_accounting(session_metrics_, session_fuel_state_);
}

void TripTracker::on_fuel_sample(
    float fuel_amount,
    std::chrono::steady_clock::time_point sample_time)
{
    if (!std::isfinite(fuel_amount) || fuel_amount < 0.0f)
        return;

    update_fuel_accounting(metrics_, job_fuel_state_, fuel_amount, sample_time);
    update_fuel_accounting(
        session_metrics_, session_fuel_state_, fuel_amount, sample_time);
}

void TripTracker::on_shift_confirmed(
    ShiftPurpose purpose,
    int previous_gear,
    int current_gear)
{
    if (purpose == ShiftPurpose::none || current_gear == previous_gear)
        return;

    auto update = [&](Metrics& metrics)
    {
        const unsigned gear_steps =
            purpose == ShiftPurpose::neutralize
                ? 1u
                : static_cast<unsigned>(
                      std::max(1, std::abs(current_gear - previous_gear)));

        metrics.total_shifts += gear_steps;
        if (purpose == ShiftPurpose::automatic)
        {
            if (current_gear > previous_gear)
                metrics.automatic_upshifts += gear_steps;
            else
                metrics.automatic_downshifts += gear_steps;
        }
        else if (purpose == ShiftPurpose::cruise_economy)
            metrics.cruise_economy_shifts += gear_steps;
        else if (purpose == ShiftPurpose::neutralize)
            ++metrics.neutral_coasts;
        else if (purpose == ShiftPurpose::restore)
            metrics.restore_shifts += gear_steps;
        else if (purpose == ShiftPurpose::brake_downshift ||
                 purpose == ShiftPurpose::load_downshift ||
                 purpose == ShiftPurpose::retarder_downshift ||
                 purpose == ShiftPurpose::coast_downshift)
            metrics.automatic_downshifts += gear_steps;
    };

    update(metrics_);
    update(session_metrics_);
}

bool TripTracker::check_periodic_report(
    std::chrono::steady_clock::time_point current_time,
    unsigned interval_minutes)
{
    if (interval_minutes == 0)
        return false;

    if (last_periodic_summary_time_.time_since_epoch().count() == 0)
    {
        last_periodic_summary_time_ = current_time;
        return false;
    }

    if (std::chrono::duration_cast<std::chrono::minutes>(
            current_time - last_periodic_summary_time_)
            .count() >= static_cast<long long>(interval_minutes))
    {
        last_periodic_summary_time_ = current_time;
        return true;
    }

    return false;
}

void TripTracker::log_report(
    const std::string& brand,
    const std::string& name,
    const std::string& id,
    int max_gears,
    const std::function<void(const char*)>& logger)
{
    flush_pending_fuel_accounting();
    if (!logger)
        return;

    const bool job_activity = has_activity();
    const float session_total_time =
        session_metrics_.drive_time_seconds + session_metrics_.coast_time_seconds;
    const bool session_activity =
        session_metrics_.distance_meters > 1.0f ||
        session_total_time > 1.0f ||
        session_metrics_.total_shifts > 0 ||
        session_metrics_.fuel_consumed > 0.0f;

    if (!job_activity && !session_activity)
        return;

    if (job_activity)
    {
        const float total_time =
            metrics_.drive_time_seconds + metrics_.coast_time_seconds;
        const float coast_pct = total_time > 0.0f
            ? metrics_.coast_time_seconds / total_time * 100.0f
            : 0.0f;
        const float distance_km = metrics_.distance_meters / 1000.0f;
        const float avg_rpm = metrics_.rpm_sample_count > 0
            ? static_cast<float>(
                  metrics_.rpm_sample_sum /
                  static_cast<double>(metrics_.rpm_sample_count))
            : 0.0f;
        const float l_per_100km =
            distance_km > 1.0f && metrics_.fuel_consumed > 0.0f
                ? metrics_.fuel_consumed / distance_km * 100.0f
                : 0.0f;

        const unsigned drive_m =
            static_cast<unsigned>(metrics_.drive_time_seconds) / 60;
        const unsigned drive_s =
            static_cast<unsigned>(metrics_.drive_time_seconds) % 60;
        const unsigned coast_m =
            static_cast<unsigned>(metrics_.coast_time_seconds) / 60;
        const unsigned coast_s =
            static_cast<unsigned>(metrics_.coast_time_seconds) % 60;

        char line[320];
        logger(
            "================== [EcoDrive Job Efficiency Report] ==================");
        std::snprintf(
            line, sizeof(line),
            "EcoDrive: Vehicle: %s %s (%d gears) | Distance: %.1f km | Drive: %um %02us | Coast: %um %02us (%.1f%% coasting)",
            brand.empty() ? "Truck" : brand.c_str(),
            name.empty() ? id.c_str() : name.c_str(),
            max_gears, distance_km, drive_m, drive_s, coast_m, coast_s, coast_pct);
        logger(line);

        std::snprintf(
            line, sizeof(line),
            "EcoDrive: Shifts: %u total (%u up, %u down, %u cruise-eco, %u coasts, %u restore) | Avg RPM: %.0f",
            metrics_.total_shifts,
            metrics_.automatic_upshifts,
            metrics_.automatic_downshifts,
            metrics_.cruise_economy_shifts,
            metrics_.neutral_coasts,
            metrics_.restore_shifts,
            avg_rpm);
        logger(line);

        if (metrics_.fuel_consumed > 0.0f)
        {
            if (distance_km > 1.0f)
            {
                std::snprintf(
                    line, sizeof(line),
                    "EcoDrive: Fuel Consumed: %.2f L (avg %.1f L/100km)",
                    metrics_.fuel_consumed, l_per_100km);
            }
            else
            {
                std::snprintf(
                    line, sizeof(line),
                    "EcoDrive: Fuel Consumed: %.2f L (avg n/a)",
                    metrics_.fuel_consumed);
            }
            logger(line);
        }
        logger(
            "=======================================================================");
    }

    if (session_activity)
    {
        const float session_distance_km =
            session_metrics_.distance_meters / 1000.0f;
        const float session_coast_pct = session_total_time > 0.0f
            ? session_metrics_.coast_time_seconds / session_total_time * 100.0f
            : 0.0f;
        const float session_l_per_100km =
            session_distance_km > 1.0f && session_metrics_.fuel_consumed > 0.0f
                ? session_metrics_.fuel_consumed / session_distance_km * 100.0f
                : 0.0f;

        char session_line[320];
        if (session_distance_km > 1.0f)
        {
            std::snprintf(
                session_line, sizeof(session_line),
                "EcoDrive Session: %.1f km | %.1f%% coasting | %u shifts (%u restore) | %.2f L fuel (%.1f L/100km)",
                session_distance_km, session_coast_pct, session_metrics_.total_shifts,
                session_metrics_.restore_shifts,
                session_metrics_.fuel_consumed, session_l_per_100km);
        }
        else
        {
            std::snprintf(
                session_line, sizeof(session_line),
                "EcoDrive Session: %.1f km | %.1f%% coasting | %u shifts (%u restore) | %.2f L fuel (n/a)",
                session_distance_km, session_coast_pct, session_metrics_.total_shifts,
                session_metrics_.restore_shifts,
                session_metrics_.fuel_consumed);
        }
        logger(session_line);
    }
}

void TripTracker::reset_job()
{
    flush_pending_fuel_accounting();
    metrics_ = {};
    job_fuel_state_ = {};
    last_periodic_summary_time_ = {};
}

bool TripTracker::has_activity() const
{
    return metrics_.distance_meters > 1.0f ||
           metrics_.drive_time_seconds > 1.0f ||
           metrics_.coast_time_seconds > 1.0f ||
           metrics_.total_shifts > 0 ||
           metrics_.fuel_consumed > 0.0f;
}

void TripTracker::reset()
{
    reset_job();
    session_metrics_ = {};
    session_fuel_state_ = {};
}

}