#include "trace_reader.h"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>

namespace
{

void require(bool condition, const char* message)
{
    if (!condition)
        throw std::runtime_error(message);
}

std::string make_trace(std::uint32_t schema = 3)
{
    std::ostringstream trace;
    trace
        << "{\"type\":\"session\",\"schema\":" << schema
        << ",\"build_id\":\"trace-reader-test\",\"format\":\"jsonl\",\"max_bytes\":1048576}\n"
        << R"json({"type":"frame","frame":1,"status":"active",)json";
    if (schema >= 3)
        trace << R"json("decision":{"shift_code":"shift.accepted.upshift","skip_shift_rejection_code":"future.skip.reason","sailing_transition_code":"sailing.neutral.confirmed","sailing_phase_from":1,"sailing_phase_to":2},)json";
    trace << R"json("elapsed_updates":1,"dt_seconds":0.016666667,"previous_cruise_target_mps":22,"throttle_active":true,"minimum_gear_locked":true,"selected_start_gear":2,)json"
        << R"json("truck":{"id":"reader-truck","brand":"Volvo","name":"FH","forward_gears":6,"ratios":[12,8,6,4.5,3.5,2.7],"differential_ratio":2.85,"rpm_limit":2300,"wheel_radius":0.51,"wheel_radius_calibrated":false,"grade_percent":0,"cargo_mass_kg":18000,"has_job":true,"motor_brake_active":false,"retarder_level":0,"speed_limit_mps":25,"learned_upshift_rpm_bias":-12,"borrowed_cruise_rpm_floor_nudge":4,"learned_load_downshift_rpm_bias":25,"learned_upshift_confidence":0.8,"learned_downshift_confidence":0.7,"learned_upshift_samples":17,"learned_downshift_samples":23},)json"
        << R"json("telemetry":{"rpm":1250,"speed_mps":22,"speed_delta_mps":0.01,"effective_throttle":0.2,"driver_throttle":0.2,"brake":0,"effective_clutch":0,"driver_clutch":0,"cruise_target_mps":22,"fuel_litres":650,"longitudinal_acceleration_mps2":0.1,"gear":6,"previous_gear":5,"minimum_gear":1,"maximum_gear":6,"throttle_active_updates":3,"throttle_inactive_updates":0,"clutch_sample_sequence":88},)json"
        << R"json("availability":{"driver_throttle_available":true,"driver_clutch_available":true,"fuel_available":true,"acceleration_available":true,"cruise_available":true,"speed_limit_available":true,"grade_available":true,"retarder_available":true,"motor_brake_available":true,"truck_configuration_complete":true,"input_device_active":true},)json"
        << R"json("freshness":{"rpm":true,"speed":true,"effective_throttle":true,"driver_throttle":true,"brake":true,"driver_clutch":true,"effective_clutch":true,"gear":true,"fuel":true,"acceleration":true,"cruise":true,"speed_limit":true,"grade":true,"retarder":true,"motor_brake":true,"required_ready":true},)json"
        << R"json("control":{"shift_in_progress":false,"requested_gear":10,"shift_purpose":0,"shift_wait_updates":0,"post_shift_drive_grace_updates":0,"brake_active":false,"multi_shift_active":false,"multi_shift_start_gear":0,"in_gear_coasting":false,"coast_target_gear":0,"cruise_sailing":false,"cruise_sailing_pending":false,"restore_in_progress":false,"automatic_gearbox_handoff":false,"post_neutral_recovery":false,"remembered_gear":0,"remembered_cruise_speed_mps":0,"restore_target_gear":0,"pending_command":0,"priority_gear_command":0,"gearbox_mode_toggle_pending":false,"gear_drive_pending":false,"clutch_hold_requested":false,"cruise_resume_pending":false,"gearbox_mode_toggle_press_count":0,"gear_drive_press_count":0,"inactivity_generation":0},)json"
        << R"json("config":{"upshift_rpm":1200,"downshift_rpm":1050,"min_upshift_throttle":0.12,"high_throttle_upshift_enabled":false,"high_throttle_upshift_throttle":0.45,"high_throttle_upshift_rpm":1600,"automatic_shift_cooldown_ms":350,"max_forward_gear":16,"takeoff_gear":1,"multi_upshift_enabled":true,"multi_upshift_max_gear":10,"skip_upshift_rpm":0,"skip_upshift_max_cargo_kg":50000,"gearbox_mode_resync_request":0,"in_gear_coasting_enabled":true,"cruise_sailing_enabled":true,"coast_downshift_gears":3,"coast_zero_throttle_delay_updates":30,"restore_throttle":0.15,"restore_wait_updates":4,"hillclimb_downshift_enabled":true,"hillclimb_throttle_threshold":0.7,"hillclimb_rpm_threshold":1150,"load_downshift_rpm":950,"cruise_economy_enabled":true,"cruise_economy_min_rpm":1000,"adaptive_learning_enabled":true,"brake_downshift_enabled":true,"brake_downshift_threshold":0.5,"grade_detection_enabled":true,"retarder_downshift_enabled":true,"load_adaptive_shifting_enabled":true,"speed_limit_awareness_enabled":false,"telemetry_logging":true,"shift_logging":true,"trip_summary_interval_minutes":5,"telemetry_trace_enabled":false,"telemetry_trace_max_file_mb":64},)json"
        << R"json("input_events":[],"dropped_input_events":0})json" << '\n'
        << "{\"type\":\"end\",\"frames\":1}\n";
    return trace.str();
}

} // namespace

int main()
{
    try
    {
        ecodrive::TelemetryTraceReader reader;
        ecodrive::TelemetryTraceReaderOptions options;
        options.expected_build_id = "trace-reader-test";
        ecodrive::TelemetryTraceSession session;
        std::string error;

        std::cout << "[trace-reader] parse schema 3 fixture" << std::endl;
        std::istringstream input(make_trace());
        require(reader.read_stream(input, options, session, error), error.c_str());
        require(session.schema_version == 3, "wrong schema version");
        require(session.frames.size() == 1, "wrong frame count");
        require(session.frames[0].gear == 6, "game gear was not restored");
        require(session.frames[0].requested_gear == 10, "requested gear diagnostic was not restored");
        require(session.frames[0].shift_decision_code == "shift.accepted.upshift",
            "shift decision code was not restored");
        require(session.frames[0].skip_shift_rejection_code == "future.skip.reason",
            "unknown decision code was not preserved");
        require(session.frames[0].sailing_transition_code == "sailing.neutral.confirmed" &&
                session.frames[0].sailing_phase_from == 1 &&
                session.frames[0].sailing_phase_to == 2,
            "sailing transition diagnostic was not restored");

        std::cout << "[trace-reader] reconstruct processor snapshot" << std::endl;
        ecodrive::TelemetryTraceReplayFrame replay;
        require(reader.make_processor_frame(
            session.frames[0],
            std::chrono::steady_clock::time_point{},
            replay,
            error), error.c_str());
        require(replay.input.current_gear == 6, "requested gear replaced game gear");
        require(replay.input.clutch_sample_sequence == 88, "clutch sample sequence mismatch");
        require(replay.input.speed_limit_fresh, "speed-limit freshness was not restored");
        require(replay.config.cruise_sailing_speed_limit_margin_mps == 0.0f,
            "older trace did not receive the default disabled speed-limit margin");
        require(replay.input.brake_fresh && replay.input.retarder_fresh && replay.input.motor_brake_fresh,
            "optional control signal freshness was not restored");
        require(replay.config.cruise_sailing_max_overspeed_mps == 0.0f &&
                !replay.config.cruise_sailing_exit_on_brake &&
                !replay.config.cruise_sailing_exit_on_retarder &&
                replay.config.cruise_sailing_exit_debounce_updates == 18u,
            "legacy trace did not receive safe neutral-sailing defaults");
        require(replay.previous_gear == 5, "previous gear baseline mismatch");
        require(replay.context.forward_ratios.size() == 6, "ratio count mismatch");
        require(replay.context.learned_upshift_rpm_bias == -12.0f, "learned bias mismatch");
        require(replay.config.multi_upshift_max_gear == 10, "configuration mismatch");

        std::cout << "[trace-reader] open trace file" << std::endl;
        const std::filesystem::path file_path =
            std::filesystem::temp_directory_path() / "ecodrive_trace_reader_smoke.jsonl";
        {
            std::ofstream file(file_path, std::ios::binary | std::ios::trunc);
            require(file.is_open(), "could not create trace reader test file");
            file << make_trace();
            require(file.good(), "could not write trace reader test file");
        }
        ecodrive::TelemetryTraceSession file_session;
        require(reader.read_file(file_path.string(), options, file_session, error),
            error.c_str());
        require(file_session.frames.size() == 1, "file reader returned the wrong frame count");
        std::filesystem::remove(file_path);

        std::cout << "[trace-reader] parse previous schema 4 with default speed-limit exit" << std::endl;
        std::istringstream previous_schema(make_trace(4));
        require(reader.read_stream(previous_schema, options, session, error), error.c_str());
        require(session.schema_version == 4 &&
                session.frames[0].config.cruise_sailing_speed_limit_margin_mps == 0.0f,
            "schema 4 trace did not retain the default disabled speed-limit exit");

        std::cout << "[trace-reader] parse legacy schema 2 without decision fields" << std::endl;
        std::istringstream legacy_schema(make_trace(2));
        require(reader.read_stream(legacy_schema, options, session, error), error.c_str());
        require(session.schema_version == 2 &&
                session.frames[0].shift_decision_code.empty() &&
                session.frames[0].sailing_transition_code.empty(),
            "schema 2 compatibility defaults were not preserved");

        std::cout << "[trace-reader] write and read structured decision frame" << std::endl;
        const std::filesystem::path writer_path =
            std::filesystem::temp_directory_path() / "ecodrive_trace_decision_writer.jsonl";
        std::filesystem::remove(writer_path);
        std::filesystem::remove(writer_path.string() + ".previous");
        std::filesystem::remove(writer_path.string() + ".previous.rotate-old");
        ecodrive::TelemetryTraceRecorder recorder;
        require(recorder.start(writer_path.string(), "trace-reader-test", 1048576),
            "trace recorder did not start");
        ecodrive::TelemetryTraceFrame decision_frame;
        decision_frame.frame_index = 1;
        decision_frame.status = "active";
        decision_frame.shift_decision_code = "shift.accepted.multi_upshift";
        decision_frame.skip_shift_rejection_code = "skip_shift.rejected.ratio_unavailable";
        decision_frame.sailing_transition_code = "sailing.neutral.confirmed";
        decision_frame.sailing_phase_from = 1;
        decision_frame.sailing_phase_to = 2;
        decision_frame.config.cruise_sailing_max_overspeed_mps = 7.5f;
        decision_frame.config.cruise_sailing_exit_on_brake = true;
        decision_frame.config.cruise_sailing_exit_on_retarder = true;
        decision_frame.config.cruise_sailing_exit_debounce_updates = 24u;
        decision_frame.config.cruise_sailing_speed_limit_margin_mps = 3.5f;
        require(recorder.write_frame(decision_frame),
            "trace recorder rejected decision frame");
        recorder.stop();
        ecodrive::TelemetryTraceSession written_session;
        const bool writer_trace_read =
            reader.read_file(writer_path.string(), options, written_session, error);
        if (!writer_trace_read)
            std::cerr << "[trace-reader] writer round-trip parse error: "
                      << error << std::endl;
        require(writer_trace_read, "trace writer output could not be parsed");
        require(written_session.schema_version == 5 &&
                written_session.frames.size() == 1 &&
                written_session.frames[0].shift_decision_code ==
                    "shift.accepted.multi_upshift" &&
                written_session.frames[0].skip_shift_rejection_code ==
                    "skip_shift.rejected.ratio_unavailable" &&
                written_session.frames[0].sailing_transition_code ==
                    "sailing.neutral.confirmed" &&
                written_session.frames[0].sailing_phase_from == 1 &&
                written_session.frames[0].sailing_phase_to == 2 &&
                written_session.frames[0].config.cruise_sailing_max_overspeed_mps == 7.5f &&
                written_session.frames[0].config.cruise_sailing_exit_on_brake &&
                written_session.frames[0].config.cruise_sailing_exit_on_retarder &&
                written_session.frames[0].config.cruise_sailing_exit_debounce_updates == 24u &&
                written_session.frames[0].config.cruise_sailing_speed_limit_margin_mps == 3.5f,
            "serialized decision/configuration fields did not round-trip");
        std::filesystem::remove(writer_path);
        std::filesystem::remove(writer_path.string() + ".previous");

        std::cout << "[trace-reader] reject schema 1" << std::endl;
        std::istringstream old_schema(make_trace(1));
        require(!reader.read_stream(old_schema, options, session, error),
            "schema 1 unexpectedly accepted");

        std::cout << "[trace-reader] reject build mismatch" << std::endl;
        options.expected_build_id = "another-build";
        std::istringstream wrong_build(make_trace());
        require(!reader.read_stream(wrong_build, options, session, error),
            "build mismatch unexpectedly accepted");

        std::cout << "[trace-reader] reject truncated session" << std::endl;
        std::string truncated = make_trace();
        const std::size_t end = truncated.find("{\"type\":\"end\"");
        require(end != std::string::npos, "end marker missing from fixture");
        truncated.resize(end);
        options.expected_build_id = "trace-reader-test";
        std::istringstream truncated_input(truncated);
        require(!reader.read_stream(truncated_input, options, session, error),
            "truncated session unexpectedly accepted");

        std::cout << "[trace-reader] all checks passed" << std::endl;
        return 0;
    }
    catch (const std::exception& exception)
    {
        std::cerr << "[trace-reader] " << exception.what() << std::endl;
        return 1;
    }
}
