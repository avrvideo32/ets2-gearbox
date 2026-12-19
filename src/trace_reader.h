#pragma once

#include "frame_processor.h"
#include "telemetry_trace.h"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <iosfwd>
#include <string>
#include <vector>

namespace ecodrive
{

struct TelemetryTraceSession
{
    std::uint32_t schema_version = 0;
    std::string build_id;
    std::uint64_t maximum_bytes = 0;
    std::vector<TelemetryTraceFrame> frames;
};

struct TelemetryTraceReaderOptions
{
    // When non-empty, the session build must match unless explicitly allowed.
    std::string expected_build_id;
    bool allow_build_mismatch = false;
    std::size_t maximum_frames = 1000000;
    std::size_t maximum_line_bytes = 1024 * 1024;
};

struct TelemetryTraceReplayFrame
{
    TelemetryFrameInput input;
    Config config;
    PowertrainContext context;
    int previous_gear = 0;
    float previous_cruise_target_mps = 0.0f;
};

class TelemetryTraceReader
{
public:
    static constexpr std::uint32_t CURRENT_SCHEMA_VERSION = 2;

    bool read_file(
        const std::string& path,
        const TelemetryTraceReaderOptions& options,
        TelemetryTraceSession& session,
        std::string& error) const;

    bool read_stream(
        std::istream& input,
        const TelemetryTraceReaderOptions& options,
        TelemetryTraceSession& session,
        std::string& error) const;

    // Converts a recorded game-reported frame into the exact production
    // processor input. The supplied time point is a deterministic replay clock.
    bool make_processor_frame(
        const TelemetryTraceFrame& trace_frame,
        std::chrono::steady_clock::time_point sample_time,
        TelemetryTraceReplayFrame& replay_frame,
        std::string& error) const;

    // Calls the same stateful processor used by the live plugin. Requested
    // gears and recorded input events remain diagnostics; only trace_frame.gear
    // (the game-reported readback) is passed as the current gear.
    bool process_frame(
        const TelemetryTraceFrame& trace_frame,
        TelemetryFrameProcessor& processor,
        std::chrono::steady_clock::time_point sample_time,
        const TelemetryFrameProcessor::Logger& logger,
        std::string& error) const;
};

} // namespace ecodrive
