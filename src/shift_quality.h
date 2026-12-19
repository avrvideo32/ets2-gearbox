#pragma once

#include "shift_types.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace ecodrive
{

// Passive, bounded observation of acknowledged automatic shifts. This class
// reports evidence only; it never changes a shift request or learned threshold.
class ShiftQualityEvaluator
{
public:
    static constexpr float OBSERVATION_UPDATES = 120.0f;
    static constexpr float REVERSAL_WINDOW_UPDATES = 300.0f;

    struct CompletedScore
    {
        ShiftPurpose purpose = ShiftPurpose::none;
        int from_gear = 0;
        int to_gear = 0;
        float score = 100.0f;
        float minimum_rpm = 0.0f;
        float peak_rpm = 0.0f;
        float net_speed_change_mps = 0.0f;
        float rpm_limit = 0.0f;
        float grade_percent = 0.0f;
        float cargo_mass_kg = 0.0f;
        bool low_rpm = false;
        bool high_rpm = false;
        bool speed_loss = false;
        bool weak_acceleration = false;
        bool quick_reversal = false;
    };

    struct Aggregate
    {
        unsigned completed = 0;
        unsigned poor = 0;
        unsigned quick_reversals = 0;
        double score_sum = 0.0;
    };

    static bool supports(ShiftPurpose purpose)
    {
        switch (purpose)
        {
        case ShiftPurpose::automatic:
        case ShiftPurpose::brake_downshift:
        case ShiftPurpose::load_downshift:
        case ShiftPurpose::retarder_downshift:
        case ShiftPurpose::cruise_economy:
        case ShiftPurpose::coast_downshift:
            return true;
        default:
            return false;
        }
    }

    void begin_confirmed_shift(
        ShiftPurpose purpose,
        int from_gear,
        int to_gear,
        float start_speed_mps,
        float grade_percent,
        float cargo_mass_kg,
        float rpm_limit)
    {
        active_ = false;
        if (!supports(purpose) || from_gear < 1 || to_gear < 1 ||
            from_gear > 32 || to_gear > 32 || from_gear == to_gear ||
            !std::isfinite(start_speed_mps) || start_speed_mps < 0.0f ||
            !std::isfinite(grade_percent) || !std::isfinite(cargo_mass_kg) ||
            cargo_mass_kg < 0.0f || !std::isfinite(rpm_limit) ||
            rpm_limit < 500.0f)
            return;

        active_ = true;
        result_ = {};
        result_.purpose = purpose;
        result_.from_gear = from_gear;
        result_.to_gear = to_gear;
        result_.net_speed_change_mps = 0.0f;
        result_.rpm_limit = rpm_limit;
        result_.grade_percent = grade_percent;
        result_.cargo_mass_kg = cargo_mass_kg;
        start_speed_mps_ = start_speed_mps;
        last_speed_mps_ = start_speed_mps;
        updates_ = 0.0f;
        sampled_ = false;
        braking_context_seen_ = false;
        peak_throttle_ = 0.0f;
        if (last_from_gear_ == to_gear && last_to_gear_ == from_gear &&
            updates_since_last_shift_ <= REVERSAL_WINDOW_UPDATES)
            result_.quick_reversal = true;
        last_from_gear_ = from_gear;
        last_to_gear_ = to_gear;
        updates_since_last_shift_ = 0.0f;
    }

    // Returns true only when a complete, uncontaminated observation is ready.
    // Brake/retarder context suppresses acceleration penalties, not RPM checks.
    bool on_sample(
        float speed_mps,
        float rpm,
        int gear,
        float throttle,
        float brake,
        float clutch,
        int retarder_level,
        bool motor_brake_active,
        float elapsed_updates,
        CompletedScore* completed = nullptr)
    {
        if (!std::isfinite(elapsed_updates) || elapsed_updates < 0.0f)
            return false;
        updates_since_last_shift_ = std::min(
            REVERSAL_WINDOW_UPDATES + 1.0f,
            updates_since_last_shift_ + elapsed_updates);
        if (!active_)
            return false;

        if (!std::isfinite(speed_mps) || !std::isfinite(rpm) ||
            !std::isfinite(throttle) || !std::isfinite(brake) ||
            !std::isfinite(clutch) || speed_mps < 0.0f || rpm < 0.0f ||
            rpm > result_.rpm_limit || gear != result_.to_gear ||
            clutch > 0.10f)
        {
            active_ = false;
            return false;
        }

        // Context is accumulated across the whole observation window. A brief
        // brake/retarder event must not disappear merely because it ended
        // before the final sample; likewise, use the highest observed throttle
        // when judging whether an upshift accelerated weakly under load.
        peak_throttle_ = std::max(peak_throttle_, throttle);
        braking_context_seen_ = braking_context_seen_ || brake > 0.05f ||
                                retarder_level > 0 || motor_brake_active;

        if (!sampled_)
        {
            sampled_ = true;
            result_.minimum_rpm = rpm;
            result_.peak_rpm = rpm;
            last_speed_mps_ = speed_mps;
            return false;
        }

        result_.minimum_rpm = std::min(result_.minimum_rpm, rpm);
        result_.peak_rpm = std::max(result_.peak_rpm, rpm);
        last_speed_mps_ = speed_mps;
        updates_ += elapsed_updates;
        if (updates_ < OBSERVATION_UPDATES)
            return false;

        result_.net_speed_change_mps = last_speed_mps_ - start_speed_mps_;
        const bool upshift = result_.to_gear > result_.from_gear;
        const bool braking_context = braking_context_seen_;
        result_.low_rpm = result_.minimum_rpm < result_.rpm_limit * 0.35f;
        result_.high_rpm = result_.peak_rpm > result_.rpm_limit * 0.92f;
        result_.speed_loss = upshift && !braking_context &&
                             result_.net_speed_change_mps <= -0.25f;
        result_.weak_acceleration = upshift && !braking_context &&
                                   peak_throttle_ >= 0.35f &&
                                   result_.net_speed_change_mps < 0.05f;

        // Conservative diagnostic weights only. No score feeds the shifter.
        result_.score = 100.0f;
        if (result_.low_rpm) result_.score -= 20.0f;
        if (result_.high_rpm) result_.score -= 20.0f;
        if (result_.speed_loss) result_.score -= 25.0f;
        if (result_.weak_acceleration) result_.score -= 15.0f;
        if (result_.quick_reversal) result_.score -= 30.0f;
        result_.score = std::max(0.0f, result_.score);

        const std::size_t index = purpose_index(result_.purpose);
        Aggregate& aggregate = aggregates_[index];
        ++aggregate.completed;
        if (result_.score < 60.0f) ++aggregate.poor;
        if (result_.quick_reversal) ++aggregate.quick_reversals;
        aggregate.score_sum += result_.score;
        if (completed) *completed = result_;
        active_ = false;
        return true;
    }

    const Aggregate& aggregate(ShiftPurpose purpose) const
    {
        return aggregates_[purpose_index(purpose)];
    }

    bool observation_pending() const { return active_; }

    void reset()
    {
        active_ = false;
        sampled_ = false;
        braking_context_seen_ = false;
        peak_throttle_ = 0.0f;
        updates_ = 0.0f;
        updates_since_last_shift_ = REVERSAL_WINDOW_UPDATES + 1.0f;
        last_from_gear_ = 0;
        last_to_gear_ = 0;
        aggregates_ = {};
    }

private:
    static std::size_t purpose_index(ShiftPurpose purpose)
    {
        switch (purpose)
        {
        case ShiftPurpose::automatic: return 0;
        case ShiftPurpose::brake_downshift: return 1;
        case ShiftPurpose::load_downshift: return 2;
        case ShiftPurpose::retarder_downshift: return 3;
        case ShiftPurpose::cruise_economy: return 4;
        case ShiftPurpose::coast_downshift: return 5;
        default: return 0;
        }
    }

    bool active_ = false;
    bool sampled_ = false;
    bool braking_context_seen_ = false;
    float peak_throttle_ = 0.0f;
    float updates_ = 0.0f;
    float updates_since_last_shift_ = REVERSAL_WINDOW_UPDATES + 1.0f;
    float start_speed_mps_ = 0.0f;
    float last_speed_mps_ = 0.0f;
    int last_from_gear_ = 0;
    int last_to_gear_ = 0;
    CompletedScore result_{};
    std::array<Aggregate, 6> aggregates_{};
};

} // namespace ecodrive
