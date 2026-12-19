#include "shift_quality.h"
#include "shifter.h"
#include "coasting_controller.h"
#include "adaptive_learner.h"
#include "trip_tracker.h"
#include "truck_knowledge.h"
#include <cmath>
#include <iostream>
#include <sstream>

using namespace ecodrive;

#define FAIL(code) do { std::cerr << "shift_quality_tests failed at check " << code << '\n'; return code; } while (false)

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
        if (!ShiftQualityEvaluator::supports(purpose)) FAIL(1);
    if (ShiftQualityEvaluator::supports(ShiftPurpose::restore) ||
        ShiftQualityEvaluator::supports(ShiftPurpose::neutralize) ||
        ShiftQualityEvaluator::supports(ShiftPurpose::none)) FAIL(2);

    // A successful loaded downshift is observed without changing policy.
    evaluator.begin_confirmed_shift(
        ShiftPurpose::load_downshift, 7, 6, 20.0f, 4.0f, 20000.0f, 2300.0f);
    if (!run_observation(evaluator, score, 20.0f, 20.4f, 1500.0f, 0.8f, 6))
        FAIL(3);
    if (score.score != 100.0f || score.purpose != ShiftPurpose::load_downshift)
        FAIL(4);

    // RPM and weak-acceleration evidence is captured for a cruise upshift.
    evaluator.begin_confirmed_shift(
        ShiftPurpose::cruise_economy, 11, 12, 30.0f, 0.0f, 20000.0f, 2300.0f);
    if (!run_observation(evaluator, score, 30.0f, 29.6f, 2200.0f, 0.7f, 12))
        FAIL(5);
    if (!score.high_rpm || !score.speed_loss || !score.weak_acceleration ||
        score.score >= 60.0f)
        FAIL(6);

    // A rapid reversal is recorded as hunting, but remains diagnostic only.
    evaluator.begin_confirmed_shift(
        ShiftPurpose::automatic, 12, 11, 29.6f, 0.0f, 20000.0f, 2300.0f);
    if (!run_observation(evaluator, score, 29.6f, 29.8f, 1300.0f, 0.2f, 11))
        FAIL(7);
    if (!score.quick_reversal || score.score > 70.0f)
        FAIL(8);

    // A driver/brake-driven speed loss must not be classified as poor
    // acceleration; the braking context suppresses that component.
    evaluator.begin_confirmed_shift(
        ShiftPurpose::brake_downshift, 8, 6, 25.0f, -2.0f, 10000.0f, 2300.0f);
    if (!run_observation(evaluator, score, 25.0f, 23.0f, 1700.0f, 0.0f, 6, 0.8f))
        FAIL(9);
    if (score.speed_loss || score.weak_acceleration)
        FAIL(10);

    // A brake pulse in the middle of the window remains a braking context
    // even after the driver releases the pedal before the final sample.
    evaluator.begin_confirmed_shift(
        ShiftPurpose::automatic, 9, 10, 30.0f, 0.0f, 12000.0f, 2300.0f);
    evaluator.on_sample(30.0f, 1500.0f, 10, 0.0f, 0.0f, 0.0f,
                        0, false, 1.0f);
    for (int i = 0; i < 120; ++i)
    {
        const bool mid_window_braking = i >= 30 && i < 60;
        const float speed = 30.0f - 0.01f * static_cast<float>(i + 1);
        const bool completed = evaluator.on_sample(
            speed, 1500.0f, 10, 0.0f,
            mid_window_braking ? 0.8f : 0.0f, 0.0f,
            0, false, 1.0f, &score);
        if (completed && (score.speed_loss || score.weak_acceleration))
            FAIL(13);
    }

    // Peak throttle is used for the entire observation, not just the final
    // frame. A loaded upshift that stops accelerating remains visible after
    // the throttle is eased near the end of the window.
    evaluator.begin_confirmed_shift(
        ShiftPurpose::cruise_economy, 10, 11, 30.0f, 0.0f, 12000.0f, 2300.0f);
    evaluator.on_sample(30.0f, 1600.0f, 11, 0.7f, 0.0f, 0.0f,
                        0, false, 1.0f);
    bool peak_throttle_completed = false;
    for (int i = 0; i <= 120; ++i)
    {
        const float throttle = i < 60 ? 0.7f : 0.0f;
        if (evaluator.on_sample(
                30.0f, 1600.0f, 11, throttle, 0.0f, 0.0f,
                0, false, 1.0f, &score))
        {
            peak_throttle_completed = true;
            break;
        }
    }
    if (!peak_throttle_completed || !score.weak_acceleration)
        FAIL(14);

    // An interrupted/clutch-disengaged observation is censored, not scored.
    evaluator.begin_confirmed_shift(
        ShiftPurpose::automatic, 5, 6, 20.0f, 0.0f, 0.0f, 2300.0f);
    evaluator.on_sample(20.0f, 1300.0f, 6, 0.5f, 0.0f, 0.5f,
                        0, false, 1.0f);
    if (evaluator.observation_pending()) FAIL(11);

    const auto& load = evaluator.aggregate(ShiftPurpose::load_downshift);
    const auto& cruise = evaluator.aggregate(ShiftPurpose::cruise_economy);
    const auto& automatic = evaluator.aggregate(ShiftPurpose::automatic);
    const auto& brake = evaluator.aggregate(ShiftPurpose::brake_downshift);
    if (load.completed != 1 || cruise.completed != 2 ||
        automatic.completed != 2 || brake.completed != 1 ||
        cruise.poor != 1 || automatic.quick_reversals != 1)
        FAIL(12);

    // The production Shifter publishes a completed score even when shift
    // logging is disabled. Acknowledgement starts the observation window.
    {
        Shifter shifter;
        InputDevice input;
        CoastingController coasting;
        AdaptiveLearner learner;
        TripTracker tracker;
        Config config;
        config.shift_logging = false;
        config.adaptive_learning_enabled = false;
        PowertrainContext context;
        context.rpm_limit = 2300.0f;
        context.grade_percent = 2.0f;
        context.cargo_mass_kg = 18000.0f;
        const auto quiet_log = [](const char*) {};

        shifter.set_shift_in_progress(true);
        shifter.set_requested_gear(6);
        shifter.set_shift_purpose(ShiftPurpose::load_downshift);
        shifter.on_gear_update(
            input, 6, 7, 12, config, coasting, learner, tracker,
            quiet_log, 1.0f, 20.0f, context);

        if (shifter.is_shift_in_progress()) FAIL(15);
        for (int i = 0; i <= 120; ++i)
        {
            const float speed = 20.0f + 0.003f * static_cast<float>(i);
            shifter.on_speed_sample(
                speed, 0.003f, 0.8f, 0.0f, 6, 1500.0f,
                config, learner, quiet_log, 1.0f, 2300.0f, context);
        }

        const auto completed = shifter.take_completed_quality_scores();
        if (completed.size() != 1u) FAIL(16);
        if (completed.front().purpose != ShiftPurpose::load_downshift ||
            completed.front().from_gear != 7 ||
            completed.front().to_gear != 6 ||
            completed.front().score != 100.0f)
            FAIL(17);
        if (!shifter.take_completed_quality_scores().empty()) FAIL(18);
    }

    // A Shifter lifecycle reset censors an in-progress observation.
    {
        Shifter shifter;
        InputDevice input;
        CoastingController coasting;
        AdaptiveLearner learner;
        TripTracker tracker;
        Config config;
        config.shift_logging = false;
        config.adaptive_learning_enabled = false;
        PowertrainContext context;
        context.rpm_limit = 2300.0f;
        const auto quiet_log = [](const char*) {};

        shifter.set_shift_in_progress(true);
        shifter.set_requested_gear(6);
        shifter.set_shift_purpose(ShiftPurpose::load_downshift);
        shifter.on_gear_update(
            input, 6, 7, 12, config, coasting, learner, tracker,
            quiet_log, 1.0f, 20.0f, context);
        if (shifter.is_shift_in_progress()) FAIL(19);

        // Only a few samples have arrived; resetting must discard this
        // partial window rather than finish it in a later telemetry session.
        shifter.on_speed_sample(
            20.0f, 0.0f, 0.0f, 0.0f, 6, 1500.0f,
            config, learner, quiet_log, 1.0f, 2300.0f, context);
        shifter.reset();
        for (int i = 0; i < 130; ++i)
        {
            shifter.on_speed_sample(
                20.0f + 0.01f * static_cast<float>(i), 0.01f,
                0.0f, 0.0f, 6, 1500.0f,
                config, learner, quiet_log, 1.0f, 2300.0f, context);
        }
        if (!shifter.take_completed_quality_scores().empty()) FAIL(20);
    }

    // Neutral-recovery's game-selected gear is not an ordinary Automatic
    // shift. It must also cancel a normal shift observation already pending.
    {
        Shifter shifter;
        InputDevice input;
        CoastingController coasting;
        AdaptiveLearner learner;
        TripTracker tracker;
        Config config;
        config.shift_logging = false;
        config.adaptive_learning_enabled = false;
        PowertrainContext context;
        context.rpm_limit = 2300.0f;
        const auto quiet_log = [](const char*) {};

        // Start a normal 7 -> 6 downshift observation.
        shifter.set_shift_in_progress(true);
        shifter.set_requested_gear(6);
        shifter.set_shift_purpose(ShiftPurpose::load_downshift);
        shifter.on_gear_update(
            input, 6, 7, 12, config, coasting, learner, tracker,
            quiet_log, 1.0f, 20.0f, context);
        if (shifter.is_shift_in_progress()) FAIL(21);
        shifter.on_speed_sample(
            20.0f, 0.0f, 0.0f, 0.0f, 6, 1500.0f,
            config, learner, quiet_log, 1.0f, 2300.0f, context);

        // A post-neutral Automatic handoff selects the same gear. If the
        // earlier window were not explicitly cancelled, the next samples
        // would incorrectly finish and attribute that earlier observation.
        coasting.set_post_neutral_recovery(true);
        shifter.set_shift_in_progress(true);
        shifter.set_requested_gear(6);
        shifter.set_shift_purpose(ShiftPurpose::automatic);
        shifter.on_gear_update(
            input, 6, 5, 12, config, coasting, learner, tracker,
            quiet_log, 1.0f, 20.0f, context);
        if (shifter.is_shift_in_progress()) FAIL(22);

        for (int i = 0; i < 130; ++i)
        {
            shifter.on_speed_sample(
                20.0f + 0.01f * static_cast<float>(i), 0.01f,
                0.0f, 0.0f, 6, 1500.0f,
                config, learner, quiet_log, 1.0f, 2300.0f, context);
        }
        if (!shifter.take_completed_quality_scores().empty()) FAIL(23);
    }

    // The operator report is a deterministic, read-only view of the
    // aggregate card data. It includes shift outcomes without exposing frames.
    {
        TruckKnowledgeCatalog catalogue;
        TruckKnowledgeDescriptor descriptor;
        descriptor.identity = "diagnostic-test";
        descriptor.brand = "EcoDrive";
        descriptor.name = "Report Fixture";
        descriptor.forward_gears = 2;
        descriptor.differential_ratio = 3.08f;
        descriptor.rpm_limit = 2300.0f;
        descriptor.forward_ratios = {4.0f, 2.0f};
        const std::size_t card = catalogue.upsert(descriptor);
        if (card == TruckKnowledgeCatalog::invalid_index()) FAIL(24);
        if (!catalogue.record_valid_driving(card, 300.0, 30) ||
            !catalogue.record_wheel_radius(card, 0.51f, 12) ||
            !catalogue.begin_job(card, 18000.0f) ||
            !catalogue.record_job(card, 18000.0f, 0.6f, 4) ||
            !catalogue.record_gear_observation(
                card, 2, 18000.0f, 0.25f, 1450.0f, 22.0f,
                0.60f, 0.0f))
            FAIL(25);

        ShiftQualityEvaluator::CompletedScore quality;
        quality.purpose = ShiftPurpose::cruise_economy;
        quality.from_gear = 1;
        quality.to_gear = 2;
        quality.score = 87.0f;
        quality.minimum_rpm = 1100.0f;
        quality.peak_rpm = 1550.0f;
        quality.net_speed_change_mps = 0.3f;
        quality.rpm_limit = 2300.0f;
        quality.grade_percent = 0.0f;
        quality.cargo_mass_kg = 18000.0f;
        if (!catalogue.record_shift_quality(card, quality)) FAIL(26);

        std::ostringstream report;
        if (!catalogue.write_card_diagnostics(card, report)) FAIL(27);
        const std::string rendered = report.str();
        if (rendered.find("Identity: \"diagnostic-test\"") == std::string::npos ||
            rendered.find("warm-up complete") == std::string::npos ||
            rendered.find("Wheel calibration: 0.51 m from 12 samples") == std::string::npos ||
            rendered.find("Shift quality: 1 completed across 1 purpose/gear buckets") == std::string::npos ||
            rendered.find("cruise 1->2: 1, 0, 87.00") == std::string::npos)
            FAIL(28);

        std::ostringstream repeated;
        if (!catalogue.write_card_diagnostics(card, repeated) ||
            repeated.str() != rendered)
            FAIL(29);
        if (catalogue.write_card_diagnostics(
                TruckKnowledgeCatalog::invalid_index(), repeated))
            FAIL(30);
    }

    std::cout << "Shift quality evaluator tests passed\n";
    std::cout << "Shift quality evaluator tests passed\n";
    return 0;
}
