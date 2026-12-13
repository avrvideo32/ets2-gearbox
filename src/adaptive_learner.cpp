#include "adaptive_learner.h"
#include <algorithm>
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
constexpr unsigned ADAPTIVE_MIN_OBSERVATIONS = 3;
constexpr float ADAPTIVE_OBSERVATION_UPDATES = 120.0f;
constexpr float ADAPTIVE_ACCEPTABLE_SPEED_LOSS = 0.15f;
constexpr float ADAPTIVE_SPEED_LOSS_MARGIN = 0.05f;
constexpr float ADAPTIVE_RPM_STEP = 100.0f;
constexpr float CRUISE_ECONOMY_RECOVERY_RPM = 1300.0f;
constexpr float ECONOMY_FLOOR_MIN_RPM = 950.0f;
constexpr float ECONOMY_FLOOR_MAX_RPM = 1200.0f;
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
    float cargo_mass_kg)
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
        speed < 0.0f)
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
        current_rpm < 0.0f)
    {
        cancel_observation();
        return;
    }

    if (current_gear == learning_shift_to_gear_)
    {
        learning_observation_updates_ += std::max(0.0f, elapsed_updates);
        if (learning_observation_updates_ >= ADAPTIVE_OBSERVATION_UPDATES)
        {
            finish_observation(
                new_speed, current_rpm, false, logging_enabled, logger,
                maximum_rpm);
        }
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
    const float speed_loss = std::max(0.0f, learning_shift_start_speed_ - observed_speed);
    completed_observations_.push_back({
        learning_shift_cargo_mass_kg_, speed_loss});
    const std::size_t bucket = learning_bucket_index(learning_shift_from_gear_, learning_shift_to_gear_, learning_shift_throttle_, learning_shift_speed_delta_);
    ShiftLearning& learning = shift_learning_[bucket];
    ++learning.attempts;
    learning.average_speed_loss += (speed_loss - learning.average_speed_loss) / static_cast<float>(learning.attempts);
    learning.average_rpm_after += (observed_rpm - learning.average_rpm_after) / static_cast<float>(learning.attempts);
    const bool good = !left_gear_early && speed_loss <= ADAPTIVE_ACCEPTABLE_SPEED_LOSS;
    if (good) ++learning.successful;
    if (logging_enabled && logger)
    {
        char b[360];
        std::snprintf(b, sizeof(b), "EcoDrive adaptive: %d -> %d | load %.2f | dSpeed %.3f | speed loss %.2f | RPM after %.0f | result %s | samples %u | good %u", learning_shift_from_gear_, learning_shift_to_gear_, learning_shift_throttle_, learning_shift_speed_delta_, speed_loss, observed_rpm, good ? "GOOD" : "BAD", learning.attempts, learning.successful);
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
        if (learning.attempts > 0 && learning.average_rpm_after > maximum_rpm)
        {
            learning = {};
            ++discarded;
        }
    }
    return discarded;
}

float AdaptiveLearner::calculate_cruise_rpm_floor(int current_gear, float speed_delta, float throttle, float base_floor_rpm) const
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
    if (!recommendations_enabled_)
        return floor;

    if (current_gear + 1 < static_cast<int>(LEARNING_GEAR_COUNT))
    {
        const std::size_t bucket = learning_bucket_index(current_gear, current_gear + 1, throttle, speed_delta);
        const ShiftLearning& learning = shift_learning_[bucket];
        if (learning.attempts >= ADAPTIVE_MIN_OBSERVATIONS)
        {
            const float success_rate = static_cast<float>(learning.successful) / static_cast<float>(learning.attempts);
            if (success_rate < 0.34f || learning.average_speed_loss > ADAPTIVE_ACCEPTABLE_SPEED_LOSS + ADAPTIVE_SPEED_LOSS_MARGIN)
                floor = std::max(floor, std::min(CRUISE_ECONOMY_RECOVERY_RPM, floor + ADAPTIVE_RPM_STEP));
        }
    }

    return std::clamp(floor, ECONOMY_FLOOR_MIN_RPM, ECONOMY_FLOOR_MAX_RPM);
}

bool AdaptiveLearner::load_from_stream(std::istream& stream)
{
    std::string header;
    if (!std::getline(stream, header) || header != "ECODRIVE_LEARNING 1")
        return false;

    std::array<ShiftLearning, LEARNING_BUCKET_COUNT> loaded{};
    std::array<bool, LEARNING_BUCKET_COUNT> seen{};
    std::string line;
    while (std::getline(stream, line))
    {
        if (line.find_first_not_of(" \t\r\n") == std::string::npos)
            continue;

        std::istringstream row(line);
        std::size_t index = 0;
        ShiftLearning value{};
        std::string trailing;
        if (!(row >> index >> value.attempts >> value.successful >>
              value.average_speed_loss >> value.average_rpm_after) ||
            (row >> trailing) ||
            index >= loaded.size() ||
            seen[index] ||
            value.attempts == 0 ||
            value.attempts > 1000000u ||
            value.successful > value.attempts ||
            !std::isfinite(value.average_speed_loss) ||
            !std::isfinite(value.average_rpm_after) ||
            value.average_speed_loss < 0.0f ||
            value.average_speed_loss > 200.0f ||
            value.average_rpm_after < 0.0f ||
            value.average_rpm_after > 20000.0f)
        {
            // Do not silently accept a partial/corrupt profile. Keep the
            // caller's current learning state unchanged on any bad row.
            return false;
        }

        seen[index] = true;
        loaded[index] = value;
    }

    if (stream.bad())
        return false;

    shift_learning_ = loaded;
    completed_observations_.clear();
    cancel_observation();
    return true;
}

bool AdaptiveLearner::save_to_stream(std::ostream& stream) const
{
    stream << "ECODRIVE_LEARNING 1\n";
    stream << std::setprecision(7);
    for (std::size_t index = 0; index < shift_learning_.size(); ++index)
    {
        const ShiftLearning& value = shift_learning_[index];
        if (value.attempts == 0)
            continue;

        stream << index << ' ' << value.attempts << ' ' << value.successful
               << ' ' << value.average_speed_loss << ' '
               << value.average_rpm_after << '\n';
    }

    return stream.good();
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
        if (value.attempts > 0)
            return true;
    }
    return false;
}

void AdaptiveLearner::reset()
{
    shift_learning_.fill(ShiftLearning{});
    completed_observations_.clear();
    cancel_observation();
}

}