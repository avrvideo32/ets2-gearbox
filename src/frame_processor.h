#pragma once

#include "adaptive_learner.h"
#include "coasting_controller.h"
#include "config.h"
#include "input_device.h"
#include "shifter.h"
#include "shift_types.h"
#include "trip_tracker.h"

#include <chrono>
#include <functional>

namespace ecodrive
{

// A validated, SCS-independent snapshot for one control frame. Telemetry owns
// SDK sampling and freshness checks; this structure is the boundary between
// the callback and the reusable controller/acknowledgement pipeline.
struct TelemetryFrameInput
{
    int current_gear = 0;
    float rpm = 0.0f;
    float speed = 0.0f;
    float speed_delta = 0.0f;
    float clutch = 0.0f;
    std::uint64_t clutch_sample_sequence = 0;
    float brake = 0.0f;
    bool brake_fresh = false;
    bool speed_limit_fresh = false;
    bool retarder_fresh = false;
    bool motor_brake_fresh = false;
    float driver_throttle = 0.0f;
    float sim_throttle = 0.0f;
    bool driver_throttle_available = false;
    bool throttle_active = false;
    bool minimum_gear_locked = false;
    float cruise = 0.0f;
    int min_gear = 1;
    int max_gear = 1;
    float elapsed_updates = 0.0f;
    float player_clutch_input = -1.0f;
    int selected_start_gear = 0;

    float dt_seconds = 0.0f;
    float fuel_litres = -1.0f;
    float map_scale = 1.0f;
    std::chrono::steady_clock::time_point sample_time{};
};

class TelemetryFrameProcessor
{
public:
    using Logger = std::function<void(const char*)>;

    TelemetryFrameProcessor(
        InputDevice& input,
        Shifter& shifter,
        CoastingController& coasting,
        AdaptiveLearner& learner,
        TripTracker& trip_tracker);

    // Runs the same ordered controller and acknowledgement path used by the
    // live plugin. No SCS callback or telemetry API is accessed here.
    void process(
        const TelemetryFrameInput& frame,
        const Config& config,
        PowertrainContext& context,
        int& previous_gear,
        float& previous_cruise,
        const Logger& logger);

private:
    void update_shift_control(
        const TelemetryFrameInput& frame,
        const Config& config,
        const PowertrainContext& context,
        bool cruise_active,
        bool driver_wants_drive,
        bool manual_driver_wants_drive,
        const Logger& logger);

    InputDevice& input_device_;
    Shifter& shifter_;
    CoastingController& coasting_;
    AdaptiveLearner& adaptive_learner_;
    TripTracker& trip_tracker_;
    bool cruise_sailing_ratio_warning_active_ = false;
};

} // namespace ecodrive
