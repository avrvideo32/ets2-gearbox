#pragma once
#include "learning_storage.h"
#include "time_source.h"
#include <array>
#include <cstddef>
#include <functional>
#include <cstdint>
#include <vector>
#include <iosfwd>

namespace ecodrive
{

class AdaptiveLearner
{
public:
    struct CompletedObservation
    {
        float cargo_mass_kg = 0.0f;
        float speed_loss = 0.0f;
    };

    struct ShiftContext
    {
        float rpm_before = 0.0f;
        float grade_percent = 0.0f;
        float cruise_target_mps = 0.0f;
        float brake = 0.0f;
        float clutch = 0.0f;
        int retarder_level = 0;
        bool motor_brake_active = false;
    };

    struct ShiftLearning
    {
        unsigned attempts = 0;
        unsigned successful = 0;
        double average_speed_loss = 0.0;
        double average_rpm_after = 0.0;
        double average_start_speed = 0.0;
        double average_throttle = 0.0;
        double average_cargo_mass_kg = 0.0;
        unsigned acknowledgement_failures = 0;
        double average_rpm_before = 0.0;
        double average_grade_percent = 0.0;
        double average_cruise_target_mps = 0.0;
        double average_brake = 0.0;
        double average_clutch = 0.0;
        double average_motor_brake_active = 0.0;
        double average_retarder_level = 0.0;
        double average_shift_ack_updates = 0.0;
        double average_post_speed_delta = 0.0;
        float minimum_rpm_after = 0.0f;
        float peak_rpm_after = 0.0f;
        double speed_loss_m2 = 0.0;
        double rpm_after_m2 = 0.0;
        float confidence = 0.0f;
        float sample_quality = 0.0f;
        std::uint64_t last_updated_unix_seconds = 0;
    };

    static constexpr std::size_t LEARNING_GEAR_COUNT = 33;
    static constexpr std::size_t LEARNING_LOAD_BANDS = 4;
    static constexpr std::size_t LEARNING_SPEED_TREND_BANDS = 3;

    static constexpr std::size_t LEARNING_BUCKET_COUNT =
        LEARNING_GEAR_COUNT *
        LEARNING_GEAR_COUNT *
        LEARNING_LOAD_BANDS *
        LEARNING_SPEED_TREND_BANDS;

    AdaptiveLearner() : shift_learning_(LEARNING_BUCKET_COUNT) {}
    void set_time_source(std::shared_ptr<const TimeSource> time_source)
    {
        time_source_ = time_source ? time_source : default_time_source();
    }

    void start_observation(
        int from_gear,
        int to_gear,
        float speed,
        float throttle,
        float speed_delta,
        float cargo_mass_kg = 0.0f,
        const ShiftContext& context = {});

    std::vector<CompletedObservation> take_completed_observations();

    void on_speed_update(
        float new_speed,
        float current_rpm,
        int current_gear,
        bool logging_enabled,
        const std::function<void(const char*)>& logger,
        float elapsed_updates = 1.0f,
        float maximum_rpm = 2300.0f);

    void finish_observation(
        float observed_speed,
        float observed_rpm,
        bool left_gear_early,
        bool logging_enabled,
        const std::function<void(const char*)>& logger,
        float maximum_rpm = 2300.0f);

    std::size_t discard_observations_above_rpm(float maximum_rpm);

    float calculate_cruise_rpm_floor(
        int current_gear,
        float speed_delta,
        float throttle,
        float base_floor_rpm,
        bool include_learned_observations = true) const;

    // Returns a +/-25 RPM maximum borrowed hint for the existing cruise
    // economy floor. It never mutates local observations or issues a shift.
    float calculate_borrowed_cruise_rpm_floor_nudge(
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
        float destination_rpm_scale = 1.0f) const;

    bool is_observation_pending() const
    {
        return learning_observation_pending_;
    }

    int observation_target_gear() const
    {
        return learning_shift_to_gear_;
    }

    // FIX: allow cancellation on manual override / shift timeout / engine stop.
    void cancel_observation();
    void mark_shift_acknowledged(float elapsed_updates);
    void record_shift_acknowledgement_failure();
    const ShiftLearning& learning_for(
        int from_gear, int to_gear, float throttle, float speed_delta) const
    {
        return shift_learning_[learning_bucket_index(
            from_gear, to_gear, throttle, speed_delta)];
    }
    float confidence_at(
        int from_gear, int to_gear, float throttle, float speed_delta,
        std::uint64_t now_unix_seconds) const;

    bool load_from_stream(std::istream& stream);
    const PersistenceLoadReport& last_load_report() const
    {
        return last_load_report_;
    }
    bool save_to_stream(std::ostream& stream) const;
    bool has_data() const;
    std::uint64_t total_observations() const;
    void set_recommendations_enabled(bool enabled)
    {
        recommendations_enabled_ = enabled;
    }
    bool recommendations_enabled() const
    {
        return recommendations_enabled_;
    }

    void reset();

private:
    std::size_t learning_bucket_index(
        int from_gear,
        int to_gear,
        float throttle,
        float speed_delta) const;

    // Keep the expanded context catalogue off the stack; the bucket table is
    // intentionally heap-backed to remain safe in telemetry/test call stacks.
    std::vector<ShiftLearning> shift_learning_;
    std::vector<CompletedObservation> completed_observations_;
    PersistenceLoadReport last_load_report_{};

    bool recommendations_enabled_ = true;
    bool learning_observation_pending_ = false;
    float learning_observation_updates_ = 0.0f;

    int learning_shift_from_gear_ = 0;
    int learning_shift_to_gear_ = 0;

    float learning_shift_start_speed_ = 0.0f;
    float learning_shift_throttle_ = 0.0f;
    float learning_shift_speed_delta_ = 0.0f;
    float learning_shift_cargo_mass_kg_ = 0.0f;
    ShiftContext learning_context_{};
    bool learning_shift_acknowledged_ = false;
    float learning_shift_ack_updates_ = 0.0f;
    float learning_last_observed_speed_ = 0.0f;
    float learning_last_observed_rpm_ = 0.0f;
    bool learning_target_gear_sampled_ = false;
    float learning_post_speed_delta_sum_ = 0.0f;
    unsigned learning_post_speed_delta_samples_ = 0;
    float learning_minimum_rpm_after_ = 0.0f;
    float learning_peak_rpm_after_ = 0.0f;
    std::shared_ptr<const TimeSource> time_source_ = default_time_source();
};

}