#include "trace_reader.h"
#include "time_source.h"

#include <array>
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
using namespace ecodrive;

void require(bool condition, const char* message)
{
    if (!condition)
        throw std::runtime_error(message);
}

class ReplayClock final : public TimeSource
{
public:
    ReplayClock()
        : monotonic_(std::chrono::steady_clock::time_point{} + std::chrono::seconds(1)),
          wall_(std::chrono::system_clock::time_point{} + std::chrono::seconds(1))
    {
    }

    std::chrono::steady_clock::time_point monotonic_now() const override
    {
        return monotonic_;
    }

    std::chrono::system_clock::time_point wall_now() const override
    {
        return wall_;
    }

    void advance_frame()
    {
        monotonic_ += std::chrono::milliseconds(16);
        wall_ += std::chrono::milliseconds(16);
    }

private:
    std::chrono::steady_clock::time_point monotonic_{};
    std::chrono::system_clock::time_point wall_{};
};

TelemetryTraceFrame make_frame(
    int gear,
    float rpm,
    float speed,
    float throttle,
    float cruise,
    float previous_cruise)
{
    TelemetryTraceFrame frame;
    frame.status = "active";
    frame.required_telemetry_ready = true;
    frame.truck_configuration_complete = true;
    frame.input_device_active = true;
    frame.dropped_input_events = 0;
    frame.elapsed_updates = 1.0f;
    frame.dt_seconds = 1.0f / 60.0f;
    frame.gear = gear;
    frame.previous_gear = gear;
    frame.rpm = rpm;
    frame.speed_mps = speed;
    frame.speed_delta_mps = 0.1f;
    frame.effective_throttle = throttle;
    frame.driver_throttle = throttle;
    frame.driver_throttle_fresh = true;
    frame.throttle_active = throttle > 0.02f;
    frame.effective_clutch = 0.0f;
    frame.clutch_sample_sequence = 1;
    frame.driver_clutch = 0.0f;
    frame.driver_clutch_fresh = true;
    frame.brake = 0.0f;
    frame.cruise_target_mps = cruise;
    frame.previous_cruise_target_mps = previous_cruise;
    frame.minimum_gear = 1;
    frame.maximum_gear = 6;
    frame.fuel_litres = 500.0f;
    frame.forward_gears = 6;
    frame.forward_ratio_count = 6;
    frame.forward_ratios = {{12.0f, 8.0f, 6.0f, 4.5f, 3.5f, 2.7f}};
    frame.differential_ratio = 2.85f;
    frame.rpm_limit = 2300.0f;
    frame.wheel_radius = 0.51f;
    frame.grade_percent = 0.0f;
    frame.cargo_mass_kg = 12000.0f;
    frame.has_job = true;
    frame.config.shift_logging = false;
    frame.config.telemetry_logging = false;
    frame.config.cruise_economy_enabled = false;
    frame.config.adaptive_learning_enabled = false;
    frame.config.multi_upshift_enabled = false;
    frame.config.in_gear_coasting_enabled = false;
    frame.config.cruise_sailing_enabled = false;
    return frame;
}

struct ReplayOutput
{
    std::vector<int> intents;
    std::vector<std::string> edges;

    std::string serialize() const
    {
        std::ostringstream out;
        for (int intent : intents) out << "I" << intent << ';';
        for (const auto& edge : edges) out << edge << ';';
        return out.str();
    }
};

class ReplayHarness
{
public:
    ReplayHarness()
        : clock(std::make_shared<ReplayClock>()),
          processor(input, shifter, coasting, learner, trips)
    {
        input.set_time_source(clock);
        shifter.set_time_source(clock);
        learner.set_time_source(clock);
    }

    bool try_run(const TelemetryTraceFrame& frame, std::string& error)
    {
        clock->advance_frame();
        if (!reader.process_frame(
                frame, processor, clock->monotonic_now(),
                [](const char*) {}, error))
            return false;

        InputCommandIntentRecord intents[16]{};
        std::uint64_t dropped_intents = 0;
        const std::size_t intent_count =
            input.drain_command_intents(intents, 16, dropped_intents);
        require(dropped_intents == 0, "command-intent ring overflowed");
        for (std::size_t i = 0; i < intent_count; ++i)
            output.intents.push_back(intents[i].command);

        std::vector<std::string> frame_edges;
        scs_input_event_t event{};
        scs_result_t result = input.handle_event(
            &event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame);
        while (result == SCS_RESULT_ok)
        {
            frame_edges.push_back(
                std::to_string(event.input_index) +
                (event.value_bool.value ? "+" : "-"));
            result = input.handle_event(&event, 0);
        }

        InputEventRecord events[16]{};
        std::uint64_t dropped_events = 0;
        const std::size_t event_count =
            input.drain_emitted_events(events, 16, dropped_events);
        require(dropped_events == 0, "emitted-event ring overflowed");
        require(event_count == frame_edges.size(), "fake host and emitted-event journal diverged");
        for (std::size_t i = 0; i < event_count; ++i)
        {
            const std::string expected = std::to_string(events[i].input_index) +
                (events[i].pressed ? "+" : "-");
            require(expected == frame_edges[i], "emitted-event edge order changed");
        }
        output.edges.insert(output.edges.end(), frame_edges.begin(), frame_edges.end());
        error.clear();
        return true;
    }

    void run(const TelemetryTraceFrame& frame)
    {
        std::string error;
        require(try_run(frame, error), error.c_str());
    }

    SailingPhase phase() const { return coasting.sailing_phase(); }
    bool restore_active() const { return coasting.is_restore_in_progress(); }
    bool clutch_held() const { return input.is_clutch_held(); }

    void prepare_standstill_restore_for_manual_takeover()
    {
        Config config;
        config.takeoff_gear = 2;
        PowertrainContext context;
        context.differential_ratio = 2.85f;
        context.forward_ratios = {12.0f, 8.0f, 6.0f, 4.5f, 3.5f, 2.7f};
        context.wheel_radius = 0.51f;
        context.rpm_limit = 2300.0f;

        coasting.set_remembered_cruise_speed(22.0f);
        coasting.start_restore_if_needed(
            input, 0, 0.0f, 0.0f, false, true, false,
            1, 6, config, [](const char*) {}, context, true, false);
        require(coasting.is_restore_in_progress() && input.is_clutch_held(),
            "standstill replay did not establish the protected restore/clutch hold");

        // Model the pending sequential restore step. The game will select
        // first gear instead of the requested second gear on the next frame.
        shifter.set_shift_in_progress(true);
        shifter.set_requested_gear(2);
        shifter.set_shift_purpose(ShiftPurpose::restore);
        shifter.set_shift_wait_updates(1.0f);
    }

    ReplayOutput output;

private:
    std::shared_ptr<ReplayClock> clock;
    InputDevice input;
    Shifter shifter;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker trips;
    TelemetryTraceReader reader;
    TelemetryFrameProcessor processor;
};

ReplayOutput run_normal_shift()
{
    ReplayHarness replay;
    auto frame = make_frame(4, 1350.0f, 20.0f, 0.25f, 0.0f, 0.0f);
    frame.config.upshift_rpm = 1200.0f;
    frame.config.min_upshift_throttle = 0.10f;
    replay.run(frame);
    require(!replay.output.intents.empty(), "normal shift did not queue an intent");
    require(replay.output.intents.front() ==
        static_cast<int>(InputDevice::Command::gear_up),
        "normal shift golden intent changed");
    require(!replay.output.edges.empty() && replay.output.edges.front() == "0+",
        "normal shift did not emit the expected gear-up press");
    return replay.output;
}

ReplayOutput run_in_gear_coast()
{
    ReplayHarness replay;
    auto frame = make_frame(5, 1500.0f, 8.0f, 0.0f, 0.0f, 0.0f);
    frame.config.in_gear_coasting_enabled = true;
    frame.config.coast_zero_throttle_delay_updates = 1;
    frame.config.coast_downshift_gears = 1;
    frame.config.restore_wait_updates = 1;
    replay.run(frame);
    require(!replay.output.intents.empty(), "in-gear coast did not queue a downshift");
    require(replay.output.intents.front() ==
        static_cast<int>(InputDevice::Command::gear_down),
        "in-gear coast golden intent changed");
    return replay.output;
}

ReplayOutput run_multi_upshift_burst()
{
    ReplayHarness replay;
    auto frame = make_frame(3, 2000.0f, 7.7f, 0.80f, 0.0f, 0.0f);
    frame.config.multi_upshift_enabled = true;
    frame.config.multi_upshift_max_gear = 5;
    frame.config.skip_upshift_max_cargo_kg = 50000.0f;
    frame.forward_ratios[5] = 2.9f;

    // The two-step burst must be driven through the production frame
    // processor and the fake SCS poll callback. Game gear readback is fed
    // back only after each corresponding gear-up pulse.
    replay.run(frame); // clutch PRESS
    replay.run(frame); // clutch settle
    replay.run(frame); // first gear-up PRESS

    auto intermediate = make_frame(4, 1425.0f, 7.7f, 0.80f, 0.0f, 0.0f);
    intermediate.previous_gear = 3;
    intermediate.config.multi_upshift_enabled = true;
    intermediate.config.multi_upshift_max_gear = 5;
    intermediate.config.skip_upshift_max_cargo_kg = 50000.0f;
    intermediate.forward_ratios[5] = 2.9f;
    replay.run(intermediate); // first gear-up RELEASE; gear 4 acknowledged

    // Subsequent frames must report gear 4 as both current and previous;
    // otherwise the replay falsely presents the same gear change repeatedly.
    intermediate.previous_gear = 4;
    replay.run(intermediate); // inter-pulse gap
    replay.run(intermediate); // second gear-up PRESS

    auto target = make_frame(5, 1190.0f, 7.7f, 0.80f, 0.0f, 0.0f);
    target.previous_gear = 4;
    target.config.multi_upshift_enabled = true;
    target.config.multi_upshift_max_gear = 5;
    target.config.skip_upshift_max_cargo_kg = 50000.0f;
    target.forward_ratios[5] = 2.9f;
    replay.run(target); // second gear-up RELEASE; final gear readback
    replay.run(target); // confirm completion and release burst clutch

    require(replay.output.intents.size() == 1,
        "multi-upshift did not produce exactly one burst intent");
    require(replay.output.intents.front() ==
        static_cast<int>(InputDevice::Command::gear_up),
        "multi-upshift burst intent changed");
    const std::vector<std::string> expected{
        "4+", "0+", "0-", "0+", "0-", "4-"};
    if (replay.output.edges != expected)
    {
        std::ostringstream actual;
        for (std::size_t i = 0; i < replay.output.edges.size(); ++i)
        {
            if (i != 0) actual << ',';
            actual << replay.output.edges[i];
        }
        throw std::runtime_error(
            "multi-upshift clutch/gear pulse sequence changed; actual=[" +
            actual.str() + "]");
    }
    return replay.output;
}

ReplayOutput run_cruise_sailing()
{
    ReplayHarness replay;
    auto frame = make_frame(5, 1250.0f, 20.8f, 0.0f, 20.0f, 20.0f);
    frame.config.cruise_sailing_enabled = true;
    replay.run(frame);
    require(!replay.output.intents.empty(), "cruise sailing did not request Neutral");
    require(replay.output.intents.front() ==
        static_cast<int>(InputDevice::Command::neutral),
        "cruise sailing golden intent changed");
    return replay.output;
}


ReplayOutput run_neutral_automatic_recovery(float recovery_speed = 15.0f, int selected_gear = 6)
{
    ReplayHarness replay;
    auto entry = make_frame(5, 1250.0f, 15.0f, 0.0f, 14.5f, 14.5f);
    entry.config.cruise_sailing_enabled = true;
    entry.forward_ratios[5] = 2.1f;
    entry.clutch_sample_sequence = 1;
    replay.run(entry); // request Neutral
    require(replay.phase() == SailingPhase::neutral_entry_pending,
        "cruise-sailing entry did not remain pending until Neutral readback");

    auto neutral = make_frame(0, 0.0f, 15.0f, 0.0f, 0.0f, 14.5f);
    neutral.previous_gear = 5;
    neutral.forward_ratios[5] = 2.1f;
    neutral.clutch_sample_sequence = 2;
    replay.run(neutral); // Neutral acknowledgement; queue Automatic toggle
    require(replay.phase() == SailingPhase::neutral_sailing,
        "confirmed Neutral did not advance to neutral sailing");

    auto idle = make_frame(0, 0.0f, 15.0f, 0.0f, 0.0f, 0.0f);
    idle.forward_ratios[5] = 2.1f;
    idle.clutch_sample_sequence = 3;
    replay.run(idle); // Automatic toggle PRESS
    replay.run(idle); // Automatic toggle RELEASE
    require(replay.phase() == SailingPhase::neutral_sailing,
        "Automatic selection phase changed before a recovery request");

    auto pedal = make_frame(0, 0.0f, recovery_speed, 0.10f, 0.0f, 0.0f);
    pedal.forward_ratios[5] = 2.1f;
    pedal.throttle_active = true;
    pedal.clutch_sample_sequence = 4;
    replay.run(pedal); // pedal requests recovery; queue Drive
    require(replay.phase() == SailingPhase::automatic_selection_pending,
        "pedal exit did not transfer ownership to Automatic recovery");

    auto waiting = make_frame(0, 0.0f, recovery_speed, 0.0f, 0.0f, 0.0f);
    waiting.forward_ratios[5] = 2.1f;
    waiting.clutch_sample_sequence = 5;
    replay.run(waiting); // Drive RELEASE; no gear readback yet
    replay.run(waiting); // delayed game acknowledgement
    require(replay.phase() == SailingPhase::automatic_selection_pending,
        "recovery left Automatic while ETS2 was still reporting Neutral");

    auto selected = make_frame(
        selected_gear, selected_gear == 1 ? 800.0f : 1675.0f,
        recovery_speed, 0.0f, 0.0f, 0.0f);
    selected.previous_gear = 0;
    selected.forward_ratios[5] = 2.1f;
    selected.clutch_sample_sequence = 6;
    replay.run(selected); // game-selected safe gear; queue Sequential toggle
    require(replay.phase() == SailingPhase::sequential_return_pending,
        "safe game-selected gear did not queue the Sequential return");

    auto cruising = make_frame(
        selected_gear, selected_gear == 1 ? 800.0f : 1675.0f,
        recovery_speed, 0.0f, 0.0f, 0.0f);
    cruising.previous_gear = selected_gear;
    cruising.forward_ratios[5] = 2.1f;
    cruising.clutch_sample_sequence = 7;
    replay.run(cruising); // return toggle RELEASE; queue cruise resume
    require(replay.phase() == SailingPhase::post_neutral_recovery,
        "Sequential return did not advance after its emitted keypress");

    replay.run(cruising); // cruise-resume scheduling / retry delay
    replay.run(cruising); // cruise-resume PRESS
    replay.run(cruising); // cruise-resume RELEASE on the following SCS frame

    const std::vector<int> expected_intents{
        static_cast<int>(InputDevice::Command::neutral),
        static_cast<int>(InputDevice::Command::gearbox_mode_toggle),
        static_cast<int>(InputDevice::Command::gear_drive),
        static_cast<int>(InputDevice::Command::gearbox_mode_toggle),
        static_cast<int>(InputDevice::Command::cruise_resume)};
    require(replay.output.intents == expected_intents,
        "Neutral/Automatic recovery command-intent order changed");

    const std::vector<std::string> expected_edges{
        "2+", "2-", "5+", "5-", "6+", "6-", "5+", "5-", "3+", "3-"};
    if (replay.output.edges != expected_edges)
    {
        std::ostringstream actual;
        for (std::size_t i = 0; i < replay.output.edges.size(); ++i)
        {
            if (i != 0) actual << ',';
            actual << replay.output.edges[i];
        }
        throw std::runtime_error(
            "Neutral/Automatic recovery input-edge order changed; actual=[" +
            actual.str() + "]");
    }
    if (selected_gear == 6)
    {
        // Continue the same recovery at the effective top gear. The cruise
        // target remains active; once the short post-shift grace expires, the
        // current top gear must release the recovery gate without another shift.
        const std::size_t intents_before_top_gear_check = replay.output.intents.size();
        const std::size_t edges_before_top_gear_check = replay.output.edges.size();
        auto top_gear_cruise = make_frame(6, 1675.0f, 15.0f, 0.0f, 14.5f, 14.5f);
        top_gear_cruise.previous_gear = 6;
        top_gear_cruise.forward_ratios[5] = 2.1f;
        top_gear_cruise.clutch_sample_sequence = 8;
        for (int i = 0; i < 40 &&
             replay.phase() == SailingPhase::post_neutral_recovery; ++i)
            replay.run(top_gear_cruise);

        require(replay.phase() == SailingPhase::completed,
            "top-gear cruise recovery did not release the post-neutral gate");
        require(replay.output.intents.size() == intents_before_top_gear_check &&
                replay.output.edges.size() == edges_before_top_gear_check,
            "top-gear cruise recovery emitted an unnecessary gear/input command");
    }
    return replay.output;
}

std::string run_standstill_manual_takeover_replay()
{
    ReplayHarness replay;
    replay.prepare_standstill_restore_for_manual_takeover();

    auto selected = make_frame(1, 800.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    selected.previous_gear = 0;
    selected.config.takeoff_gear = 2;
    selected.clutch_sample_sequence = 2;
    replay.run(selected);

    require(!replay.restore_active(),
        "safe first-gear standstill takeover did not end neutral restoration");
    require(!replay.clutch_held(),
        "safe first-gear standstill takeover left the virtual clutch held");
    return replay.output.serialize();
}

std::string run_missing_ratio_replay()
{
    ReplayHarness replay;
    auto incomplete = make_frame(5, 1250.0f, 20.8f, 0.0f, 20.0f, 20.0f);
    incomplete.config.cruise_sailing_enabled = true;
    incomplete.forward_ratios[2] = 0.0f;
    replay.run(incomplete);

    require(replay.phase() == SailingPhase::idle,
        "missing-ratio truck entered cruise sailing");
    require(replay.output.intents.empty() && replay.output.edges.empty(),
        "missing-ratio truck emitted a Neutral/input command");
    return replay.output.serialize() + ";phase=" +
        std::to_string(static_cast<int>(replay.phase()));
}

std::string run_neutral_sailing_telemetry_stall_replay()
{
    ReplayHarness replay;
    auto entry = make_frame(5, 1250.0f, 20.8f, 0.0f, 20.0f, 20.0f);
    entry.config.cruise_sailing_enabled = true;
    replay.run(entry);
    require(replay.phase() == SailingPhase::neutral_entry_pending,
        "telemetry-stall fixture did not enter pending Neutral");

    const std::size_t intents_before_stall = replay.output.intents.size();
    const std::size_t edges_before_stall = replay.output.edges.size();
    auto stalled = entry;
    stalled.status = "stale";
    stalled.elapsed_updates = 126.0f;
    stalled.dt_seconds = 2.1f;
    std::string error;
    require(!replay.try_run(stalled, error),
        "telemetry stall longer than two seconds was accepted for control replay");
    require(error.find("only active telemetry frames") != std::string::npos,
        "telemetry-stall rejection reason changed");
    require(replay.phase() == SailingPhase::neutral_entry_pending,
        "stale telemetry advanced the Neutral-sailing state");
    require(replay.output.intents.size() == intents_before_stall &&
            replay.output.edges.size() == edges_before_stall,
        "stale telemetry emitted an input edge");
    return error + ";" + replay.output.serialize() + ";phase=" +
        std::to_string(static_cast<int>(replay.phase()));
}

std::string run_dropped_burst_pulse_replay()
{
    ReplayHarness replay;
    auto burst = make_frame(3, 2000.0f, 7.7f, 0.80f, 0.0f, 0.0f);
    burst.config.multi_upshift_enabled = true;
    burst.config.multi_upshift_max_gear = 5;
    burst.config.skip_upshift_max_cargo_kg = 50000.0f;
    burst.forward_ratios[5] = 2.9f;
    replay.run(burst); // clutch PRESS
    replay.run(burst); // clutch settle
    replay.run(burst); // first gear-up PRESS

    const std::size_t intents_before_drop = replay.output.intents.size();
    const std::size_t edges_before_drop = replay.output.edges.size();
    auto dropped = burst;
    dropped.dropped_input_events = 1;
    std::string error;
    require(!replay.try_run(dropped, error),
        "replay accepted a burst frame with a dropped input pulse");
    require(error.find("lost emitted input events") != std::string::npos,
        "dropped-pulse rejection reason changed");
    require(replay.output.intents.size() == intents_before_drop &&
            replay.output.edges.size() == edges_before_drop,
        "dropped-pulse frame changed the deterministic input journal");
    return error + ";" + replay.output.serialize();
}

void verify_lifecycle_rejections()
{
    TelemetryTraceReader reader;
    TelemetryTraceReplayFrame replay;
    std::string error;
    auto stale = make_frame(4, 1200.0f, 20.0f, 0.0f, 0.0f, 0.0f);
    stale.status = "stale";
    require(!reader.make_processor_frame(
        stale, std::chrono::steady_clock::time_point{}, replay, error),
        "stale telemetry frame was accepted for replay");

    auto inactive = make_frame(4, 1200.0f, 20.0f, 0.0f, 0.0f, 0.0f);
    inactive.input_device_active = false;
    require(!reader.make_processor_frame(
        inactive, std::chrono::steady_clock::time_point{}, replay, error),
        "inactive input-device frame was accepted for replay");
}
} // namespace

int main()
{
    try
    {
        const auto normal_a = run_normal_shift();
        const auto normal_b = run_normal_shift();
        require(normal_a.serialize() == normal_b.serialize(),
            "normal-shift replay was not deterministic");

        const auto coast_a = run_in_gear_coast();
        const auto coast_b = run_in_gear_coast();
        require(coast_a.serialize() == coast_b.serialize(),
            "coasting replay was not deterministic");

        const auto burst_a = run_multi_upshift_burst();
        const auto burst_b = run_multi_upshift_burst();
        require(burst_a.serialize() == burst_b.serialize(),
            "multi-upshift burst replay was not deterministic");

        const auto sailing_a = run_cruise_sailing();
        const auto sailing_b = run_cruise_sailing();
        require(sailing_a.serialize() == sailing_b.serialize(),
            "cruise-sailing replay was not deterministic");

        const auto recovery_a = run_neutral_automatic_recovery();
        const auto recovery_b = run_neutral_automatic_recovery();
        require(recovery_a.serialize() == recovery_b.serialize(),
            "Neutral/Automatic recovery replay was not deterministic");

        const auto crawl_a = run_neutral_automatic_recovery(0.20f, 1);
        const auto crawl_b = run_neutral_automatic_recovery(0.20f, 1);
        require(crawl_a.serialize() == crawl_b.serialize(),
            "crawl-speed Neutral/Automatic recovery replay was not deterministic");

        const auto standstill_a = run_standstill_manual_takeover_replay();
        const auto standstill_b = run_standstill_manual_takeover_replay();
        require(standstill_a == standstill_b,
            "standstill manual-takeover replay was not deterministic");

        const auto missing_ratio_a = run_missing_ratio_replay();
        const auto missing_ratio_b = run_missing_ratio_replay();
        require(missing_ratio_a == missing_ratio_b,
            "missing-ratio replay was not deterministic");

        const auto stall_a = run_neutral_sailing_telemetry_stall_replay();
        const auto stall_b = run_neutral_sailing_telemetry_stall_replay();
        require(stall_a == stall_b,
            "Neutral-sailing telemetry-stall replay was not deterministic");

        const auto dropped_pulse_a = run_dropped_burst_pulse_replay();
        const auto dropped_pulse_b = run_dropped_burst_pulse_replay();
        require(dropped_pulse_a == dropped_pulse_b,
            "dropped-burst-pulse replay was not deterministic");

        verify_lifecycle_rejections();
        std::cout << "[replay-golden] normal shift, multi-upshift burst, in-gear coast, "
                     "cruise sailing, Neutral/Automatic, top-gear and crawl-speed recovery, "
                     "missing-ratio rejection, telemetry-stall and dropped-pulse rejection, "
                     "stale telemetry and input inactivity passed\n";
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "[replay-golden] " << error.what() << '\n';
        return 1;
    }
}
