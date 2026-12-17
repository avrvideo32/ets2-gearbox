#pragma once

#include "config.h"
#include "input_device.h"
#include "shift_types.h"

#include <functional>

namespace ecodrive
{

class Shifter;
class CoastingController;
class AdaptiveLearner;
struct TelemetryTraceFrame;

// Inputs to the stateful shift/coasting decision stage. The live telemetry path
// and trace-replay path both construct this exact frame type.
struct ShiftControlFrame
{
    int current_gear = 0;
    float rpm = 0.0f;
    float speed = 0.0f;
    float speed_delta = 0.0f;
    float clutch = 0.0f;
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
    PowertrainContext context{};
};

class ShiftControlProcessor
{
public:
    // Reconstruct the controller inputs from a captured trace record.
    static ShiftControlFrame from_trace_frame(const TelemetryTraceFrame& frame);

    // Runs the same stateful arbitration for live telemetry and replay.
    // Persistent controller instances are supplied by the caller so a replay
    // can process a sequence of frames without resetting state between them.
    static void update(
        InputDevice& input_device,
        Shifter& shifter,
        CoastingController& coasting,
        AdaptiveLearner& adaptive_learner,
        const Config& config,
        const ShiftControlFrame& frame,
        const std::function<void(const char*)>& logger);
};

} // namespace ecodrive
