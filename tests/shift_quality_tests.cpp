#include "shift_quality.h"
#include <cmath>
#include <iostream>

using namespace ecodrive;

namespace
{
bool run_observation(
    ShiftQualityEvaluator& evaluator,
    ShiftQualityEvaluator::CompletedScore& result,
    float start_speed,
    float end_speed,
    float rpm,
    float throttle,
    int target_gear,
    float brake = 0.0f,
    int retarder = 0)
{
    evaluator.on_sample(start_speed, rpm, target_gear, throttle, brake, 0.0f,
                        retarder, false, 1.0f);
    for (int i = 0; i < 120; ++i)
    {
        const float fraction = static_cast<float>(i + 1) / 120.0f;
        const float speed = start_speed + (end_speed - start_speed) * fraction;
        if (evaluator.on_sample(speed, rpm, target_gear, throttle, brake, 0.0f,
                                retarder, false, 1.0f, &result))
            return true;
    }
    return false;
}
}

int main()
{
    ShiftQualityEvaluator evaluator;
    ShiftQualityEvaluator::CompletedScore score{};

    const ShiftPurpose purposes[] = {
        ShiftPurpose::automatic, ShiftPurpose::brake_downshift,
        ShiftPurpose::load_downshift, ShiftPurpose::retarder_downshift,
        ShiftPurpose::cruise_economy, ShiftPurpose::coast_downshift};
    for (ShiftPurpose purpose : purposes)
        if (!ShiftQualityEvaluator::supports(purpose)) return 1;
    if (ShiftQualityEvaluator::supports(ShiftPurpose::restore) ||
        ShiftQualityEvaluator::supports(ShiftPurpose::neutralize) ||
        ShiftQualityEvaluator::supports(ShiftPurpose::none)) return 2;

    // A successful loaded downshift is observed without changing policy.
    evaluator.begin_confirmed_shift(
        ShiftPurpose::load_downshift, 7, 6, 20.0f, 4.0f, 20000.0f, 2300.0f);
    if (!run_observation(evaluator, score, 20.0f, 20.4f, 1500.0f, 0.8f, 6))
        return 3;
    if (score.score != 100.0f || score.purpose != ShiftPurpose::load_downshift)
        return 4;

    // RPM and weak-acceleration evidence is captured for a cruise upshift.
    evaluator.begin_confirmed_shift(
        ShiftPurpose::cruise_economy, 11, 12, 30.0f, 0.0f, 20000.0f, 2300.0f);
    if (!run_observation(evaluator, score, 30.0f, 29.6f, 2200.0f, 0.7f, 12))
        return 5;
    if (!score.high_rpm || !score.speed_loss || !score.weak_acceleration ||
        score.score >= 60.0f)
        return 6;

    // A rapid reversal is recorded as hunting, but remains diagnostic only.
    evaluator.begin_confirmed_shift(
        ShiftPurpose::automatic, 12, 11, 29.6f, 0.0f, 20000.0f, 2300.0f);
    if (!run_observation(evaluator, score, 29.6f, 29.8f, 1300.0f, 0.2f, 11))
        return 7;
    if (!score.quick_reversal || score.score > 70.0f)
        return 8;

    // A driver/brake-driven speed loss must not be classified as poor
    // acceleration; the braking context suppresses that component.
    evaluator.begin_confirmed_shift(
        ShiftPurpose::brake_downshift, 8, 6, 25.0f, -2.0f, 10000.0f, 2300.0f);
    if (!run_observation(evaluator, score, 25.0f, 23.0f, 1700.0f, 0.0f, 6, 0.8f))
        return 9;
    if (score.speed_loss || score.weak_acceleration)
        return 10;

    // An interrupted/clutch-disengaged observation is censored, not scored.
    evaluator.begin_confirmed_shift(
        ShiftPurpose::automatic, 5, 6, 20.0f, 0.0f, 0.0f, 2300.0f);
    evaluator.on_sample(20.0f, 1300.0f, 6, 0.5f, 0.0f, 0.5f,
                        0, false, 1.0f);
    if (evaluator.observation_pending()) return 11;

    const auto& load = evaluator.aggregate(ShiftPurpose::load_downshift);
    const auto& cruise = evaluator.aggregate(ShiftPurpose::cruise_economy);
    const auto& automatic = evaluator.aggregate(ShiftPurpose::automatic);
    const auto& brake = evaluator.aggregate(ShiftPurpose::brake_downshift);
    if (load.completed != 1 || cruise.completed != 1 ||
        automatic.completed != 1 || brake.completed != 1 ||
        cruise.poor != 1 || automatic.quick_reversals != 1)
        return 12;

    std::cout << "Shift quality evaluator tests passed\n";
    return 0;
}
