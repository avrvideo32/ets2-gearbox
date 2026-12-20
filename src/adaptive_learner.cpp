#include "adaptive_learner.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <istream>
#include <limits>
#include <ostream>
#include <sstream>

namespace ecodrive
{
namespace
{
constexpr unsigned ADAPTIVE_MIN_OBSERVATIONS = 5;
constexpr float ADAPTIVE_MIN_CONFIDENCE = 0.50f;
constexpr float ADAPTIVE_CONFIDENCE_SAMPLE_TARGET = 8.0f;
constexpr float ADAPTIVE_SPEED_LOSS_STABILITY_SCALE = 0.15f;
constexpr float ADAPTIVE_RPM_STABILITY_SCALE = 150.0f;
constexpr std::uint64_t ADAPTIVE_CONFIDENCE_HALF_LIFE_SECONDS =
    90ull * 24ull * 60ull * 60ull;
constexpr float ADAPTIVE_OBSERVATION_UPDATES = 120.0f;
constexpr float ADAPTIVE_ACCEPTABLE_SPEED_LOSS = 0.15f;
constexpr float ADAPTIVE_SPEED_LOSS_MARGIN = 0.05f;
constexpr float ADAPTIVE_SUCCESS_RATE_FOR_LOWER_FLOOR = 0.80f;
constexpr float ADAPTIVE_MAX_SPEED_LOSS_FOR_LOWER_FLOOR = 0.10f;
constexpr float ADAPTIVE_RPM_STEP = 100.0f;
constexpr float ECONOMY_FLOOR_MIN_RPM = 950.0f;
constexpr float ECONOMY_FLOOR_MAX_RPM = 1200.0f;
constexpr std::size_t MAX_LEARNING_RECORD_LINE_BYTES = 1024;
constexpr float LEARNING_LOAD_1 = 0.10f;
constexpr float LEARNING_LOAD_2 = 0.35f;
constexpr float LEARNING_LOAD_3 = 0.70f;
constexpr float LEARNING_SPEED_TREND_THRESHOLD = 0.015f;
}

std::size_t AdaptiveLearner::learning_bucket_index(int from_gear, int to_gear, float throttle, float speed_delta) const
{
    const int from = std::clamp(from_gear, 0, static_cast<int>(LEARNING_GEAR_COUNT - 1));
    const int to = std::clamp(to_gear, 0, static_cast<int>(LEARNING_GEAR_COUNT - 1));
    std::size_t load_band = 0;
    if (throttle >= LEARNING_LOAD_3) load_band = 3;
    else if (throttle >= LEARNING_LOAD_2) load_band = 2;
    else if (throttle >= LEARNING_LOAD_1) load_band = 1;
    std::size_t trend_band = 1;
    if (speed_delta > LEARNING_SPEED_TREND_THRESHOLD) trend_band = 2;
    else if (speed_delta < -LEARNING_SPEED_TREND_THRESHOLD) trend_band = 0;
    const std::size_t pair = static_cast<std::size_t>(from) * LEARNING_GEAR_COUNT + static_cast<std::size_t>(to);
    const std::size_t index = ((pair * LEARNING_LOAD_BANDS) + load_band) * LEARNING_SPEED_TREND_BANDS + trend_band;
    return std::min(index, LEARNING_BUCKET_COUNT - 1);
}

void AdaptiveLearner::start_observation(
    int from_gear,
    int to_gear,
    float speed,
    float throttle,
    float speed_delta,
    float cargo_mass_kg,
    const ShiftContext& context)
{
    // EcoDrive only observes a one-step forward cruise-economy shift. Reject
    // invalid telemetry before it can create a bucket with corrupted values.
    if (from_gear < 1 ||
        from_gear >= static_cast<int>(LEARNING_GEAR_COUNT - 1) ||
        to_gear != from_gear + 1 ||
        !std::isfinite(speed) ||
        !std::isfinite(throttle) ||
        !std::isfinite(speed_delta) ||
        !std::isfinite(cargo_mass_kg) ||
        cargo_mass_kg < 0.0f || cargo_mass_kg > 1000000.0f ||
        speed < 0.0f ||
        !std::isfinite(context.rpm_before) ||
        context.rpm_before < 0.0f || context.rpm_before > 20000.0f ||
        !std::isfinite(context.grade_percent) ||
        context.grade_percent < -100.0f || context.grade_percent > 100.0f ||
        !std::isfinite(context.cruise_target_mps) ||
        context.cruise_target_mps < 0.0f || context.cruise_target_mps > 100.0f ||
        !std::isfinite(context.brake) || context.brake < 0.0f || context.brake > 1.0f ||
        !std::isfinite(context.clutch) || context.clutch < 0.0f || context.clutch > 1.0f ||
        context.retarder_level < 0 || context.retarder_level > 20)
    {
        cancel_observation();
        return;
    }

    learning_observation_pending_ = true;
    learning_observation_updates_ = 0;
    learning_shift_from_gear_ = from_gear;
    learning_shift_to_gear_ = to_gear;
    learning_shift_start_speed_ = speed;
    learning_shift_throttle_ = std::clamp(throttle, 0.0f, 1.0f);
    learning_shift_speed_delta_ = speed_delta;
    learning_shift_cargo_mass_kg_ = cargo_mass_kg;
    learning_context_ = context;
    learning_shift_acknowledged_ = false;
    learning_shift_ack_updates_ = 0.0f;
    learning_last_observed_speed_ = speed;
    learning_last_observed_rpm_ = 0.0f;
    learning_target_gear_sampled_ = false;
    learning_post_speed_delta_sum_ = 0.0f;
    learning_post_speed_delta_samples_ = 0;
    learning_minimum_rpm_after_ = std::numeric_limits<float>::max();
    learning_peak_rpm_after_ = 0.0f;
}

void AdaptiveLearner::mark_shift_acknowledged(float elapsed_updates)
{
    if (!learning_observation_pending_ || learning_shift_acknowledged_ ||
        !std::isfinite(elapsed_updates) || elapsed_updates < 0.0f)
        return;
    learning_shift_acknowledged_ = true;
    learning_shift_ack_updates_ = std::min(elapsed_updates, 10000.0f);
}

void AdaptiveLearner::record_shift_acknowledgement_failure()
{
    if (!learning_observation_pending_)
        return;
    const std::size_t bucket = learning_bucket_index(
        learning_shift_from_gear_, learning_shift_to_gear_,
        learning_shift_throttle_, learning_shift_speed_delta_);
    ShiftLearning& learning = shift_learning_[bucket];
    if (learning.acknowledgement_failures < 1000000u)
        ++learning.acknowledgement_failures;

    const double speed_variance = learning.attempts > 1
        ? learning.speed_loss_m2 / static_cast<double>(learning.attempts - 1)
        : 0.0;
    const double rpm_variance = learning.attempts > 1
        ? learning.rpm_after_m2 / static_cast<double>(learning.attempts - 1)
        : 0.0;
    const double speed_quality = 1.0 /
        (1.0 + std::sqrt(std::max(0.0, speed_variance)) /
                   ADAPTIVE_SPEED_LOSS_STABILITY_SCALE);
    const double rpm_quality = 1.0 /
        (1.0 + std::sqrt(std::max(0.0, rpm_variance)) /
                   ADAPTIVE_RPM_STABILITY_SCALE);
    const double attempts = static_cast<double>(learning.attempts);
    const double failures = static_cast<double>(learning.acknowledgement_failures);
    const double acknowledgement_quality =
        attempts / std::max(1.0, attempts + failures);
    learning.sample_quality = learning.attempts == 0
        ? 0.0f
        : static_cast<float>(std::clamp(
              std::sqrt(speed_quality * rpm_quality) * acknowledgement_quality,
              0.0, 1.0));
    learning.confidence = static_cast<float>(std::clamp(
        std::min(1.0, attempts / ADAPTIVE_CONFIDENCE_SAMPLE_TARGET) *
            learning.sample_quality,
        0.0, 1.0));
    const auto now = time_source_->wall_now().time_since_epoch();
    learning.last_updated_unix_seconds = static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::seconds>(now).count());
}

void AdaptiveLearner::cancel_observation()
{
    learning_observation_pending_ = false;
    learning_observation_updates_ = 0;
    learning_shift_from_gear_ = 0;
    learning_shift_to_gear_ = 0;
    learning_shift_start_speed_ = 0.0f;
    learning_shift_throttle_ = 0.0f;
    learning_shift_speed_delta_ = 0.0f;
    learning_shift_cargo_mass_kg_ = 0.0f;
    learning_context_ = {};
    learning_shift_acknowledged_ = false;
    learning_shift_ack_updates_ = 0.0f;
    learning_last_observed_speed_ = 0.0f;
    learning_last_observed_rpm_ = 0.0f;
    learning_target_gear_sampled_ = false;
    learning_post_speed_delta_sum_ = 0.0f;
    learning_post_speed_delta_samples_ = 0;
    learning_minimum_rpm_after_ = 0.0f;
    learning_peak_rpm_after_ = 0.0f;
}

std::vector<AdaptiveLearner::CompletedObservation>
AdaptiveLearner::take_completed_observations()
{
    std::vector<CompletedObservation> completed;
    completed.swap(completed_observations_);
    return completed;
}

void AdaptiveLearner::on_speed_update(
    float new_speed,
    float current_rpm,
    int current_gear,
    bool logging_enabled,
    const std::function<void(const char*)>& logger,
    float elapsed_updates,
    float maximum_rpm)
{
    if (!learning_observation_pending_)
        return;

    if (!std::isfinite(new_speed) ||
        !std::isfinite(current_rpm) ||
        !std::isfinite(elapsed_updates) || elapsed_updates < 0.0f ||
        current_rpm < 0.0f ||
        !std::isfinite(maximum_rpm) ||
        maximum_rpm < 500.0f ||
        current_rpm > maximum_rpm)
    {
        cancel_observation();
        return;
    }

    if (current_gear != learning_shift_to_gear_)
    {
        // Before the requested gear is acknowledged, telemetry naturally
        // remains in the source gear. Once acknowledged, leaving the target
        // gear ends this observation; never let it resume minutes later if
        // the truck happens to revisit the same gear.
        if (learning_shift_acknowledged_)
        {
            if (current_gear == 0 ||
                learning_observation_updates_ <= 0.0f ||
                !std::isfinite(learning_last_observed_rpm_) ||
                learning_last_observed_rpm_ <= 0.0f)
            {
                cancel_observation();
            }
            else
            {
                finish_observation(
                    learning_last_observed_speed_,
                    learning_last_observed_rpm_,
                    true, logging_enabled, logger, maximum_rpm);
            }
        }
        return;
    }

    // The first telemetry frame that actually reports the target gear is the
    // post-shift baseline. The speed change leading up to that readback spans
    // clutch disengagement and gear-selection time, so it must not be divided
    // by one frame and counted as post-shift acceleration.
    if (!learning_target_gear_sampled_)
    {
        learning_target_gear_sampled_ = true;
        learning_last_observed_speed_ = new_speed;
        learning_last_observed_rpm_ = current_rpm;
        learning_minimum_rpm_after_ = current_rpm;
        learning_peak_rpm_after_ = current_rpm;
        return;
    }

    // speed_delta from telemetry is normalized to 60 Hz update-equivalents.
    // A zero/near-zero elapsed interval is not a valid speed-rate sample; it
    // must not be divided by 0.001 and persisted as a huge derivative.
    if (elapsed_updates > 0.001f)
    {
        const float delta = new_speed - learning_last_observed_speed_;
        if (std::isfinite(delta))
        {
            const float per_update_delta =
                std::clamp(delta / elapsed_updates, -0.5f, 0.5f);
            learning_post_speed_delta_sum_ += per_update_delta;
            ++learning_post_speed_delta_samples_;
        }
    }
    // Even when elapsed time is too small to form a valid rate sample, this
    // telemetry value becomes the new baseline for the next valid interval.
    learning_last_observed_speed_ = new_speed;
    learning_last_observed_rpm_ = current_rpm;
    learning_minimum_rpm_after_ =
        std::min(learning_minimum_rpm_after_, current_rpm);
    learning_peak_rpm_after_ =
        std::max(learning_peak_rpm_after_, current_rpm);
    learning_observation_updates_ += std::max(0.0f, elapsed_updates);
    if (learning_observation_updates_ >= ADAPTIVE_OBSERVATION_UPDATES)
    {
        finish_observation(
            new_speed, current_rpm, false, logging_enabled, logger,
            maximum_rpm);
    }
}

void AdaptiveLearner::finish_observation(
    float observed_speed, float observed_rpm, bool left_gear_early,
    bool logging_enabled, const std::function<void(const char*)>& logger,
    float maximum_rpm)
{
    if (!std::isfinite(observed_speed) ||
        !std::isfinite(observed_rpm) ||
        observed_speed < 0.0f ||
        observed_rpm < 0.0f ||
        !std::isfinite(maximum_rpm) ||
        maximum_rpm < 500.0f ||
        observed_rpm > maximum_rpm)
    {
        cancel_observation();
        return;
    }

    if (!learning_observation_pending_ ||
        learning_shift_from_gear_ < 1 ||
        learning_shift_to_gear_ != learning_shift_from_gear_ + 1 ||
        learning_shift_to_gear_ >= static_cast<int>(LEARNING_GEAR_COUNT))
    {
        cancel_observation();
        return;
    }
    // Direct finish calls (legacy API/tests) have no separate acknowledgement
    // callback. In live shifting, Shifter records the actual wait before this.
    if (!learning_shift_acknowledged_)
        mark_shift_acknowledged(0.0f);
    const float speed_loss = std::max(0.0f, learning_shift_start_speed_ - observed_speed);
    completed_observations_.push_back({
        learning_shift_cargo_mass_kg_, speed_loss});
    const std::size_t bucket = learning_bucket_index(learning_shift_from_gear_, learning_shift_to_gear_, learning_shift_throttle_, learning_shift_speed_delta_);
    ShiftLearning& learning = shift_learning_[bucket];
    ++learning.attempts;
    const double speed_loss_delta =
        static_cast<double>(speed_loss) - learning.average_speed_loss;
    learning.average_speed_loss +=
        speed_loss_delta / static_cast<double>(learning.attempts);
    learning.speed_loss_m2 +=
        speed_loss_delta * (static_cast<double>(speed_loss) - learning.average_speed_loss);

    const double rpm_delta =
        static_cast<double>(observed_rpm) - learning.average_rpm_after;
    learning.average_rpm_after +=
        rpm_delta / static_cast<double>(learning.attempts);
    learning.rpm_after_m2 +=
        rpm_delta * (static_cast<double>(observed_rpm) - learning.average_rpm_after);
    const auto update_average = [attempts = learning.attempts](double& average, float sample)
    {
        average += (static_cast<double>(sample) - average) / static_cast<double>(attempts);
    };
    update_average(learning.average_rpm_before, learning_context_.rpm_before);
    update_average(learning.average_start_speed, learning_shift_start_speed_);
    update_average(learning.average_throttle, learning_shift_throttle_);
    update_average(learning.average_cargo_mass_kg, learning_shift_cargo_mass_kg_);
    update_average(learning.average_grade_percent, learning_context_.grade_percent);
    update_average(learning.average_cruise_target_mps, learning_context_.cruise_target_mps);
    update_average(learning.average_brake, learning_context_.brake);
    update_average(learning.average_clutch, learning_context_.clutch);
    update_average(learning.average_motor_brake_active,
                   learning_context_.motor_brake_active ? 1.0f : 0.0f);
    update_average(learning.average_retarder_level,
                   static_cast<float>(learning_context_.retarder_level));
    update_average(learning.average_shift_ack_updates, learning_shift_ack_updates_);
    const float post_speed_delta =
        learning_post_speed_delta_samples_ > 0
            ? learning_post_speed_delta_sum_ /
                static_cast<float>(learning_post_speed_delta_samples_)
            : 0.0f;
    update_average(learning.average_post_speed_delta, post_speed_delta);
    const float minimum_rpm = learning_minimum_rpm_after_ ==
        std::numeric_limits<float>::max() ? observed_rpm : learning_minimum_rpm_after_;
    learning.minimum_rpm_after =
        learning.minimum_rpm_after <= 0.0f || learning.attempts == 1
            ? minimum_rpm
            : std::min(learning.minimum_rpm_after, minimum_rpm);
    learning.peak_rpm_after = std::max(
        learning.peak_rpm_after,
        learning_peak_rpm_after_ > 0.0f ? learning_peak_rpm_after_ : observed_rpm);

    const double speed_loss_variance = learning.attempts > 1
        ? learning.speed_loss_m2 / static_cast<double>(learning.attempts - 1)
        : 0.0;
    const double speed_loss_stddev = std::sqrt(std::max(0.0, speed_loss_variance));
    const double stability_quality = 1.0 /
        (1.0 + speed_loss_stddev / ADAPTIVE_SPEED_LOSS_STABILITY_SCALE);
    const double acknowledgement_attempts = static_cast<double>(learning.attempts);
    const double acknowledgement_failures = static_cast<double>(learning.acknowledgement_failures);
    const double acknowledgement_quality = acknowledgement_attempts /
        std::max(1.0, acknowledgement_attempts + acknowledgement_failures);
    const double rpm_after_variance = learning.attempts > 1
        ? learning.rpm_after_m2 / static_cast<double>(learning.attempts - 1)
        : 0.0;
    const double rpm_after_stddev = std::sqrt(std::max(0.0, rpm_after_variance));
    const double rpm_stability_quality = 1.0 /
        (1.0 + rpm_after_stddev / ADAPTIVE_RPM_STABILITY_SCALE);
    learning.sample_quality = static_cast<float>(std::clamp(
        std::sqrt(stability_quality * rpm_stability_quality) * acknowledgement_quality,
        0.0, 1.0));
    learning.confidence = static_cast<float>(std::clamp(
        std::min(1.0, static_cast<double>(learning.attempts) / ADAPTIVE_CONFIDENCE_SAMPLE_TARGET) * learning.sample_quality,
        0.0, 1.0));
    const auto now = time_source_->wall_now().time_since_epoch();
    learning.last_updated_unix_seconds = static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::seconds>(now).count());

    const bool good = !left_gear_early && speed_loss <= ADAPTIVE_ACCEPTABLE_SPEED_LOSS;
    if (good) ++learning.successful;
    if (logging_enabled && logger)
    {
        char b[360];
        std::snprintf(b, sizeof(b), "EcoDrive adaptive: %d -> %d | load %.2f | dSpeed %.3f | RPM %.0f->%.0f | loss %.2f | grade %.2f%% | cruise %.2f | brake %.2f | clutch %.2f | retarder %d | motor brake %d | ack %.1f updates | post dSpeed %.4f | RPM range %.0f-%.0f | %s | samples %u | good %u",
            learning_shift_from_gear_, learning_shift_to_gear_,
            learning_shift_throttle_, learning_shift_speed_delta_,
            learning_context_.rpm_before, observed_rpm, speed_loss,
            learning_context_.grade_percent, learning_context_.cruise_target_mps,
            learning_context_.brake, learning_context_.clutch,
            learning_context_.retarder_level,
            learning_context_.motor_brake_active ? 1 : 0,
            learning_shift_ack_updates_, post_speed_delta, minimum_rpm,
            learning_peak_rpm_after_ > 0.0f
                ? learning_peak_rpm_after_ : observed_rpm,
            good ? "GOOD" : "BAD",
            learning.attempts, learning.successful);
        logger(b);
    }
    cancel_observation();
}

std::size_t AdaptiveLearner::discard_observations_above_rpm(float maximum_rpm)
{
    if (!std::isfinite(maximum_rpm) || maximum_rpm < 500.0f)
        return 0;

    std::size_t discarded = 0;
    for (ShiftLearning& learning : shift_learning_)
    {
        if (learning.attempts > 0 &&
            (learning.average_rpm_after > maximum_rpm ||
             learning.peak_rpm_after > maximum_rpm))
        {
            learning = {};
            ++discarded;
        }
    }
    return discarded;
}

float AdaptiveLearner::calculate_cruise_rpm_floor(int current_gear, float speed_delta, float throttle, float base_floor_rpm, bool include_learned_observations) const
{
    float floor = std::clamp(base_floor_rpm, ECONOMY_FLOOR_MIN_RPM, ECONOMY_FLOOR_MAX_RPM);

    // Let the truck use the lower 950-1200 RPM economy band when it is stable.
    // Rising speed and light throttle favor the lower end; falling speed or high
    // throttle favor the upper end. Learning can then raise the floor for a
    // specific gear/load/trend bucket when that gear repeatedly loses speed.
    if (speed_delta > 0.015f && throttle < 0.35f)
        floor = std::max(ECONOMY_FLOOR_MIN_RPM, floor - 50.0f);
    else if (speed_delta < -0.015f || throttle >= 0.70f)
        floor = std::min(ECONOMY_FLOOR_MAX_RPM, floor + 50.0f);

    // Keep collecting observations during a new-truck warm-up, but do not
    // let a tiny or borrowed sample set alter live shift recommendations.
    if (!recommendations_enabled_ || !include_learned_observations)
        return floor;

    if (current_gear + 1 < static_cast<int>(LEARNING_GEAR_COUNT))
    {
        const std::size_t bucket = learning_bucket_index(current_gear, current_gear + 1, throttle, speed_delta);
        const ShiftLearning& learning = shift_learning_[bucket];
        const auto now = time_source_->wall_now().time_since_epoch();
        const auto now_seconds = static_cast<std::uint64_t>(
            std::chrono::duration_cast<std::chrono::seconds>(now).count());
        if (learning.attempts >= ADAPTIVE_MIN_OBSERVATIONS &&
            confidence_at(current_gear, current_gear + 1,
                          throttle, speed_delta, now_seconds) >=
                ADAPTIVE_MIN_CONFIDENCE)
        {
            const float success_rate = static_cast<float>(learning.successful) / static_cast<float>(learning.attempts);
            const bool repeated_failures =
                success_rate < 0.34f ||
                learning.average_speed_loss >
                    ADAPTIVE_ACCEPTABLE_SPEED_LOSS + ADAPTIVE_SPEED_LOSS_MARGIN;
            const bool repeated_successes =
                success_rate >= ADAPTIVE_SUCCESS_RATE_FOR_LOWER_FLOOR &&
                learning.average_speed_loss <=
                    ADAPTIVE_MAX_SPEED_LOSS_FOR_LOWER_FLOOR;

            if (repeated_failures)
            {
                floor = std::min(
                    ECONOMY_FLOOR_MAX_RPM, floor + ADAPTIVE_RPM_STEP);
            }
            else if (repeated_successes)
            {
                // A consistently successful higher gear is evidence that the
                // economy floor can safely move down for this shift bucket.
                floor = std::max(
                    ECONOMY_FLOOR_MIN_RPM, floor - ADAPTIVE_RPM_STEP);
            }
        }
    }

    return std::clamp(floor, ECONOMY_FLOOR_MIN_RPM, ECONOMY_FLOOR_MAX_RPM);
}

float AdaptiveLearner::calculate_borrowed_cruise_rpm_floor_nudge(
    int current_gear,
    float speed_delta,
    float throttle,
    float cargo_mass_kg,
    float grade_percent,
    float cruise_target_mps,
    float maximum_rpm,
    float source_confidence,
    float local_training_progress,
    std::uint64_t now_unix_seconds,
    float destination_rpm_scale) const
{
    constexpr float MAX_BORROWED_NUDGE_RPM = 25.0f;
    constexpr float MIN_PRIOR_CONFIDENCE = 0.50f;
    constexpr float MAX_CARGO_MASS_KG = 1000000.0f;
    constexpr float GRADE_MATCH_TOLERANCE_PERCENT = 2.5f;
    constexpr float THROTTLE_MATCH_TOLERANCE = 0.20f;
    constexpr float CRUISE_TARGET_MATCH_TOLERANCE_MPS = 2.0f;
    constexpr std::uint64_t MAX_PRIOR_AGE_SECONDS =
        180ull * 24ull * 60ull * 60ull;

    if (current_gear < 1 ||
        current_gear + 1 >= static_cast<int>(LEARNING_GEAR_COUNT) ||
        !std::isfinite(speed_delta) ||
        !std::isfinite(throttle) || throttle < 0.10f || throttle > 1.0f ||
        !std::isfinite(cargo_mass_kg) || cargo_mass_kg < 0.0f ||
        cargo_mass_kg > MAX_CARGO_MASS_KG ||
        !std::isfinite(grade_percent) || std::fabs(grade_percent) > 25.0f ||
        !std::isfinite(cruise_target_mps) || cruise_target_mps <= 0.1f ||
        cruise_target_mps > 100.0f ||
        !std::isfinite(maximum_rpm) || maximum_rpm < 500.0f ||
        !std::isfinite(source_confidence) ||
        source_confidence < MIN_PRIOR_CONFIDENCE ||
        source_confidence > 1.0f ||
        !std::isfinite(local_training_progress) ||
        local_training_progress < 0.0f || local_training_progress >= 1.0f ||
        !std::isfinite(destination_rpm_scale) ||
        destination_rpm_scale < 0.90f || destination_rpm_scale > 1.10f ||
        now_unix_seconds == 0)
        return 0.0f;

    const std::uint64_t age_seconds_limit = MAX_PRIOR_AGE_SECONDS;
    const ShiftLearning& learning = learning_for(
        current_gear, current_gear + 1, throttle, speed_delta);
    if (learning.attempts < ADAPTIVE_MIN_OBSERVATIONS ||
        learning.successful > learning.attempts ||
        learning.last_updated_unix_seconds == 0 ||
        learning.last_updated_unix_seconds > now_unix_seconds ||
        !std::isfinite(learning.peak_rpm_after) ||
        !std::isfinite(learning.average_rpm_after) ||
        !std::isfinite(learning.minimum_rpm_after) ||
        learning.peak_rpm_after * destination_rpm_scale > maximum_rpm ||
        learning.average_rpm_after * destination_rpm_scale > maximum_rpm ||
        learning.minimum_rpm_after * destination_rpm_scale < 500.0f ||
        !std::isfinite(learning.sample_quality) ||
        learning.sample_quality < MIN_PRIOR_CONFIDENCE ||
        !std::isfinite(learning.average_speed_loss) ||
        learning.average_speed_loss < 0.0f ||
        !std::isfinite(learning.average_cargo_mass_kg) ||
        !std::isfinite(learning.average_grade_percent) ||
        !std::isfinite(learning.average_throttle) ||
        !std::isfinite(learning.average_cruise_target_mps) ||
        !std::isfinite(learning.average_brake) ||
        !std::isfinite(learning.average_clutch) ||
        !std::isfinite(learning.average_motor_brake_active) ||
        !std::isfinite(learning.average_retarder_level) ||
        learning.average_brake > 0.02f ||
        learning.average_clutch > 0.05f ||
        learning.average_motor_brake_active > 0.10f ||
        learning.average_retarder_level > 0.10f ||
        static_cast<float>(learning.acknowledgement_failures) >
            static_cast<float>(learning.attempts) * 0.25f)
        return 0.0f;

    const std::uint64_t evidence_age =
        now_unix_seconds - learning.last_updated_unix_seconds;
    if (evidence_age > age_seconds_limit)
        return 0.0f;

    const auto cargo_band = [](double mass)
    {
        if (mass < 5000.0f) return 0;
        if (mass < 15000.0f) return 1;
        if (mass < 25000.0f) return 2;
        if (mass < 35000.0f) return 3;
        if (mass < 45000.0f) return 4;
        return 5;
    };
    const auto grade_band = [](float grade)
    {
        return grade < -1.0f ? 0 : (grade > 1.0f ? 2 : 1);
    };

    if (cargo_band(learning.average_cargo_mass_kg) !=
            cargo_band(cargo_mass_kg) ||
        grade_band(learning.average_grade_percent) !=
            grade_band(grade_percent) ||
        std::fabs(
            learning.average_grade_percent - grade_percent) >
            GRADE_MATCH_TOLERANCE_PERCENT ||
        std::fabs(learning.average_throttle - throttle) >
            THROTTLE_MATCH_TOLERANCE ||
        learning.average_cruise_target_mps <= 0.1f ||
        std::fabs(
            learning.average_cruise_target_mps - cruise_target_mps) >
            std::max(
                CRUISE_TARGET_MATCH_TOLERANCE_MPS,
                cruise_target_mps * 0.10f))
        return 0.0f;

    const float bucket_confidence = confidence_at(
        current_gear, current_gear + 1, throttle, speed_delta,
        now_unix_seconds);
    const float evidence_confidence = std::clamp(
        std::min({
            source_confidence,
            bucket_confidence,
            learning.confidence,
            learning.sample_quality
        }),
        0.0f, 1.0f);
    // Geometry similarity lowers confidence globally; this additional
    // pair-specific factor accounts for the ratio scale used to translate
    // the donor's observed post-shift RPM into the destination transmission.
    const float ratio_interpretation_confidence = std::clamp(
        1.0f - std::fabs(destination_rpm_scale - 1.0f) / 0.10f,
        0.0f, 1.0f);
    const float confidence =
        evidence_confidence * ratio_interpretation_confidence;
    if (confidence < MIN_PRIOR_CONFIDENCE)
        return 0.0f;

    const float success_rate =
        static_cast<float>(learning.successful) /
        static_cast<float>(learning.attempts);
    float direction = 0.0f;
    if (success_rate < 0.34f ||
        learning.average_speed_loss >
            ADAPTIVE_ACCEPTABLE_SPEED_LOSS + ADAPTIVE_SPEED_LOSS_MARGIN)
    {
        direction = 1.0f;
    }
    else if (success_rate >= ADAPTIVE_SUCCESS_RATE_FOR_LOWER_FLOOR &&
             learning.average_speed_loss <=
                ADAPTIVE_MAX_SPEED_LOSS_FOR_LOWER_FLOOR)
    {
        direction = -1.0f;
    }
    else
    {
        // Ambiguous donor outcomes must not steer the destination profile.
        return 0.0f;
    }

    // Local evidence takes over linearly during the destination's warm-up.
    // The donor is never copied into local counters or local ShiftLearning.
    const float remaining_warmup_weight =
        1.0f - std::clamp(local_training_progress, 0.0f, 1.0f);
    return direction * MAX_BORROWED_NUDGE_RPM *
        confidence * remaining_warmup_weight;
}

bool AdaptiveLearner::load_from_stream(std::istream& stream)
{
    last_load_report_ = {};

    std::string header;
    if (!std::getline(stream, header) ||
        header.size() > 64 ||
        (header != "ECODRIVE_LEARNING 1" &&
         header != "ECODRIVE_LEARNING 2" &&
         header != "ECODRIVE_LEARNING 3"))
        return false;
    last_load_report_.header_valid = true;

    const bool has_context_fields =
        header == "ECODRIVE_LEARNING 2" || header == "ECODRIVE_LEARNING 3";
    const bool has_confidence_fields = header == "ECODRIVE_LEARNING 3";

    std::vector<ShiftLearning> loaded(LEARNING_BUCKET_COUNT);
    std::array<bool, LEARNING_BUCKET_COUNT> seen{};
    std::string line;
    while (std::getline(stream, line))
    {
        if (line.size() > MAX_LEARNING_RECORD_LINE_BYTES)
        {
            ++last_load_report_.rejected_records;
            last_load_report_.stream_error = true;
            return false;
        }
        if (line.find_first_not_of(" \t\r\n") == std::string::npos)
            continue;

        ++last_load_report_.rows_seen;
        if (last_load_report_.rows_seen > loaded.size())
        {
            ++last_load_report_.rejected_records;
            last_load_report_.stream_error = true;
            return false;
        }
        std::istringstream row(line);
        std::size_t index = 0;
        ShiftLearning value{};
        std::string trailing;

        // A bucket index is its stable record ID. Claim it before validating
        // the rest of the row so a later duplicate cannot replace a damaged
        // first occurrence with potentially ambiguous data.
        if (!(row >> index) || index >= loaded.size() || seen[index])
        {
            ++last_load_report_.rejected_records;
            continue;
        }
        seen[index] = true;

        if (!(row >> value.attempts >> value.successful >>
              value.average_speed_loss >> value.average_rpm_after) ||
            (has_context_fields &&
             !(row >> value.average_rpm_before >>
               value.average_start_speed >> value.average_throttle >>
               value.average_cargo_mass_kg >> value.acknowledgement_failures >>
               value.average_grade_percent >> value.average_cruise_target_mps >>
               value.average_brake >> value.average_clutch >>
               value.average_motor_brake_active >> value.average_retarder_level >>
               value.average_shift_ack_updates >>
               value.average_post_speed_delta >> value.minimum_rpm_after >>
               value.peak_rpm_after)) ||
            (has_confidence_fields &&
             !(row >> value.speed_loss_m2 >> value.rpm_after_m2 >>
               value.confidence >> value.sample_quality >>
               value.last_updated_unix_seconds)) ||
            (row >> trailing) ||
            (value.attempts == 0 && value.acknowledgement_failures == 0) ||
            value.attempts > 1000000u ||
            value.acknowledgement_failures > 1000000u ||
            value.successful > value.attempts ||
            !std::isfinite(value.average_speed_loss) ||
            !std::isfinite(value.average_rpm_after) ||
            !std::isfinite(value.average_rpm_before) ||
            !std::isfinite(value.average_start_speed) ||
            !std::isfinite(value.average_throttle) ||
            !std::isfinite(value.average_cargo_mass_kg) ||
            !std::isfinite(value.average_grade_percent) ||
            !std::isfinite(value.average_cruise_target_mps) ||
            !std::isfinite(value.average_brake) ||
            !std::isfinite(value.average_clutch) ||
            !std::isfinite(value.average_motor_brake_active) ||
            !std::isfinite(value.average_retarder_level) ||
            !std::isfinite(value.average_shift_ack_updates) ||
            !std::isfinite(value.average_post_speed_delta) ||
            !std::isfinite(value.minimum_rpm_after) ||
            !std::isfinite(value.peak_rpm_after) ||
            !std::isfinite(value.speed_loss_m2) ||
            !std::isfinite(value.rpm_after_m2) ||
            !std::isfinite(value.confidence) ||
            !std::isfinite(value.sample_quality) ||
            value.average_speed_loss < 0.0f ||
            value.average_speed_loss > 200.0f ||
            value.average_rpm_after < 0.0f ||
            value.average_rpm_after > 20000.0f ||
            value.average_rpm_before < 0.0f || value.average_rpm_before > 20000.0f ||
            value.average_grade_percent < -100.0f || value.average_grade_percent > 100.0f ||
            value.average_post_speed_delta < -100.0f || value.average_post_speed_delta > 100.0f ||
            value.average_start_speed < 0.0f || value.average_start_speed > 200.0f ||
            value.average_throttle < 0.0f || value.average_throttle > 1.0f ||
            value.average_cargo_mass_kg < 0.0f || value.average_cargo_mass_kg > 1000000.0f ||
            value.average_cruise_target_mps < 0.0f || value.average_cruise_target_mps > 100.0f ||
            value.average_brake < 0.0f || value.average_brake > 1.0f ||
            value.average_clutch < 0.0f || value.average_clutch > 1.0f ||
            value.average_motor_brake_active < 0.0f || value.average_motor_brake_active > 1.0f ||
            value.average_retarder_level < 0.0f || value.average_retarder_level > 20.0f ||
            value.average_shift_ack_updates < 0.0f || value.average_shift_ack_updates > 10000.0f ||
            value.minimum_rpm_after < 0.0f || value.minimum_rpm_after > 20000.0f ||
            value.peak_rpm_after < 0.0f || value.peak_rpm_after > 20000.0f ||
            value.speed_loss_m2 < 0.0f || value.speed_loss_m2 > 40000000.0f ||
            value.rpm_after_m2 < 0.0f || value.rpm_after_m2 > 400000000.0f ||
            value.confidence < 0.0f || value.confidence > 1.0f ||
            value.sample_quality < 0.0f || value.sample_quality > 1.0f)
        {
            ++last_load_report_.rejected_records;
            continue;
        }

        if (!has_confidence_fields && value.attempts > 0)
        {
            // Older profiles lack spread/age metadata. Treat them as
            // moderately reliable, never as fully confident.
            value.sample_quality = 0.5f;
            value.confidence = std::min(
                0.5f, 0.5f * static_cast<float>(value.attempts) /
                          ADAPTIVE_CONFIDENCE_SAMPLE_TARGET);
            if (value.attempts > 1)
            {
                // Unknown historical spread must not become falsely certain
                // after just one new sample is appended to a legacy profile.
                value.speed_loss_m2 =
                    ADAPTIVE_SPEED_LOSS_STABILITY_SCALE *
                    ADAPTIVE_SPEED_LOSS_STABILITY_SCALE *
                    static_cast<float>(value.attempts - 1);
                value.rpm_after_m2 =
                    ADAPTIVE_RPM_STABILITY_SCALE *
                    ADAPTIVE_RPM_STABILITY_SCALE *
                    static_cast<float>(value.attempts - 1);
            }
        }

        loaded[index] = value;
        ++last_load_report_.retained_records;
    }

    if (stream.bad())
    {
        last_load_report_.stream_error = true;
        return false;
    }

    // A valid header with no rows represents a legitimate empty snapshot.
    // If rows were present but none survived validation, fail closed and keep
    // the caller's existing learner unchanged rather than accepting an empty
    // replacement after a damaged file.
    if (last_load_report_.rows_seen > 0 &&
        last_load_report_.retained_records == 0)
        return false;

    shift_learning_ = loaded;
    completed_observations_.clear();
    cancel_observation();
    return true;
}

bool AdaptiveLearner::save_to_stream(std::ostream& stream) const
{
    stream << "ECODRIVE_LEARNING 3\n";
    stream << std::setprecision(17);
    for (std::size_t index = 0; index < shift_learning_.size(); ++index)
    {
        const ShiftLearning& value = shift_learning_[index];
        if (value.attempts == 0 && value.acknowledgement_failures == 0)
            continue;

        stream << index << ' ' << value.attempts << ' ' << value.successful
               << ' ' << value.average_speed_loss << ' '
               << value.average_rpm_after << ' '
               << value.average_rpm_before << ' '
               << value.average_start_speed << ' '
               << value.average_throttle << ' '
               << value.average_cargo_mass_kg << ' '
               << value.acknowledgement_failures << ' '
               << value.average_grade_percent << ' '
               << value.average_cruise_target_mps << ' '
               << value.average_brake << ' ' << value.average_clutch << ' '
               << value.average_motor_brake_active << ' '
               << value.average_retarder_level << ' '
               << value.average_shift_ack_updates << ' '
               << value.average_post_speed_delta << ' '
               << value.minimum_rpm_after << ' '
               << value.peak_rpm_after << ' '
               << value.speed_loss_m2 << ' '
               << value.rpm_after_m2 << ' '
               << value.confidence << ' '
               << value.sample_quality << ' '
               << value.last_updated_unix_seconds << '\n';
    }

    return stream.good();
}

float AdaptiveLearner::confidence_at(
    int from_gear, int to_gear, float throttle, float speed_delta,
    std::uint64_t now_unix_seconds) const
{
    const ShiftLearning& learning = learning_for(
        from_gear, to_gear, throttle, speed_delta);
    if (learning.attempts == 0)
        return 0.0f;
    if (learning.last_updated_unix_seconds == 0 ||
        now_unix_seconds <= learning.last_updated_unix_seconds)
        return learning.confidence;

    const std::uint64_t age_seconds =
        now_unix_seconds - learning.last_updated_unix_seconds;
    const double half_lives =
        static_cast<double>(age_seconds) /
        static_cast<double>(ADAPTIVE_CONFIDENCE_HALF_LIFE_SECONDS);
    return static_cast<float>(
        learning.confidence * std::pow(0.5, half_lives));
}

std::uint64_t AdaptiveLearner::total_observations() const
{
    std::uint64_t total = 0;
    for (const ShiftLearning& value : shift_learning_)
    {
        if (value.attempts >
            std::numeric_limits<std::uint64_t>::max() - total)
            return std::numeric_limits<std::uint64_t>::max();
        total += value.attempts;
    }
    return total;
}

bool AdaptiveLearner::has_data() const
{
    for (const ShiftLearning& value : shift_learning_)
    {
        if (value.attempts > 0 || value.acknowledgement_failures > 0)
            return true;
    }
    return false;
}

void AdaptiveLearner::reset()
{
    std::fill(shift_learning_.begin(), shift_learning_.end(), ShiftLearning{});
    completed_observations_.clear();
    cancel_observation();
}

}