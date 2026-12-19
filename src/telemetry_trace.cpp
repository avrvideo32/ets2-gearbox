#include "telemetry_trace.h"
#include "file_path_utils.h"

#include <windows.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <exception>
#include <iomanip>
#include <locale>
#include <sstream>
#include <utility>

namespace ecodrive
{
namespace
{

void write_json_string(std::ostream& output, const std::string& value)
{
    static const char HEX[] = "0123456789abcdef";
    output << '"';
    for (unsigned char ch : value)
    {
        switch (ch)
        {
        case '"': output << "\\\""; break;
        case '\\': output << "\\\\"; break;
        case '\b': output << "\\b"; break;
        case '\f': output << "\\f"; break;
        case '\n': output << "\\n"; break;
        case '\r': output << "\\r"; break;
        case '\t': output << "\\t"; break;
        default:
            if (ch < 0x20)
            {
                output << "\\u00" << HEX[(ch >> 4) & 0x0f] << HEX[ch & 0x0f];
            }
            else
                output << static_cast<char>(ch);
            break;
        }
    }
    output << '"';
}

void write_json_float(std::ostream& output, float value)
{
    if (!std::isfinite(value))
        output << "null";
    else
        output << std::setprecision(9) << value;
}

const char* input_name(unsigned index)
{
    switch (index)
    {
    case 0: return "gearup";
    case 1: return "geardown";
    case 2: return "gear0";
    case 3: return "cruise_resume";
    case 4: return "dclutch";
    case 5: return "transemi";
    case 6: return "geardrive";
    default: return "unknown";
    }
}

void write_config(std::ostream& output, const Config& config)
{
    output << "\"upshift_rpm\":";
    write_json_float(output, config.upshift_rpm);
    output << ",\"downshift_rpm\":";
    write_json_float(output, config.downshift_rpm);
    output << ",\"min_upshift_throttle\":";
    write_json_float(output, config.min_upshift_throttle);
    output << ",\"high_throttle_upshift_enabled\":" << (config.high_throttle_upshift_enabled ? "true" : "false")
        << ",\"high_throttle_upshift_throttle\":";
    write_json_float(output, config.high_throttle_upshift_throttle);
    output << ",\"high_throttle_upshift_rpm\":";
    write_json_float(output, config.high_throttle_upshift_rpm);
    output << ",\"automatic_shift_cooldown_ms\":" << config.automatic_shift_cooldown_ms
        << ",\"max_forward_gear\":" << config.max_forward_gear
        << ",\"takeoff_gear\":" << config.takeoff_gear
        << ",\"multi_upshift_enabled\":" << (config.multi_upshift_enabled ? "true" : "false")
        << ",\"multi_upshift_max_gear\":" << config.multi_upshift_max_gear
        << ",\"skip_upshift_rpm\":";
    write_json_float(output, config.skip_upshift_rpm);
    output << ",\"skip_upshift_max_cargo_kg\":";
    write_json_float(output, config.skip_upshift_max_cargo_kg);
    output << ",\"gearbox_mode_resync_request\":" << config.gearbox_mode_resync_request
        << ",\"in_gear_coasting_enabled\":" << (config.in_gear_coasting_enabled ? "true" : "false")
        << ",\"cruise_sailing_enabled\":" << (config.cruise_sailing_enabled ? "true" : "false")
        << ",\"cruise_sailing_exit_on_brake\":" << (config.cruise_sailing_exit_on_brake ? "true" : "false")
        << ",\"cruise_sailing_exit_on_retarder\":" << (config.cruise_sailing_exit_on_retarder ? "true" : "false")
        << ",\"cruise_sailing_exit_debounce_updates\":" << config.cruise_sailing_exit_debounce_updates
        << ",\"cruise_sailing_max_overspeed_mps\":";
    write_json_float(output, config.cruise_sailing_max_overspeed_mps);
    output << ",\"cruise_sailing_speed_limit_margin_mps\":";
    write_json_float(output, config.cruise_sailing_speed_limit_margin_mps);
    output << ",\"coast_downshift_gears\":" << config.coast_downshift_gears
        << ",\"coast_zero_throttle_delay_updates\":" << config.coast_zero_throttle_delay_updates
        << ",\"restore_throttle\":";
    write_json_float(output, config.restore_throttle);
    output << ",\"restore_wait_updates\":" << config.restore_wait_updates
        << ",\"hillclimb_downshift_enabled\":" << (config.hillclimb_downshift_enabled ? "true" : "false")
        << ",\"hillclimb_throttle_threshold\":";
    write_json_float(output, config.hillclimb_throttle_threshold);
    output << ",\"hillclimb_rpm_threshold\":";
    write_json_float(output, config.hillclimb_rpm_threshold);
    output << ",\"load_downshift_rpm\":";
    write_json_float(output, config.load_downshift_rpm);
    output << ",\"cruise_economy_enabled\":" << (config.cruise_economy_enabled ? "true" : "false")
        << ",\"cruise_economy_min_rpm\":";
    write_json_float(output, config.cruise_economy_min_rpm);
    output << ",\"adaptive_learning_enabled\":" << (config.adaptive_learning_enabled ? "true" : "false")
        << ",\"brake_downshift_enabled\":" << (config.brake_downshift_enabled ? "true" : "false")
        << ",\"brake_downshift_threshold\":";
    write_json_float(output, config.brake_downshift_threshold);
    output << ",\"grade_detection_enabled\":" << (config.grade_detection_enabled ? "true" : "false")
        << ",\"retarder_downshift_enabled\":" << (config.retarder_downshift_enabled ? "true" : "false")
        << ",\"load_adaptive_shifting_enabled\":" << (config.load_adaptive_shifting_enabled ? "true" : "false")
        << ",\"speed_limit_awareness_enabled\":" << (config.speed_limit_awareness_enabled ? "true" : "false")
        << ",\"telemetry_logging\":" << (config.telemetry_logging ? "true" : "false")
        << ",\"shift_logging\":" << (config.shift_logging ? "true" : "false")
        << ",\"trip_summary_interval_minutes\":" << config.trip_summary_interval_minutes
        << ",\"telemetry_trace_enabled\":" << (config.telemetry_trace_enabled ? "true" : "false")
        << ",\"telemetry_trace_max_file_mb\":" << config.telemetry_trace_max_file_mb;
}

std::string make_frame_line(const TelemetryTraceFrame& frame)
{
    std::ostringstream output;
    output.imbue(std::locale::classic());
    output << "{\"type\":\"frame\",\"frame\":" << frame.frame_index
        << ",\"status\":";
    write_json_string(output, frame.status);
    output << ",\"decision\":{\"shift_code\":";
    write_json_string(output, frame.shift_decision_code);
    output << ",\"skip_shift_rejection_code\":";
    write_json_string(output, frame.skip_shift_rejection_code);
    output << ",\"sailing_transition_code\":";
    write_json_string(output, frame.sailing_transition_code);
    output << ",\"sailing_phase_from\":" << frame.sailing_phase_from
        << ",\"sailing_phase_to\":" << frame.sailing_phase_to << '}';
    output << ",\"elapsed_updates\":";
    write_json_float(output, frame.elapsed_updates);
    output << ",\"dt_seconds\":";
    write_json_float(output, frame.dt_seconds);
    output << ",\"previous_cruise_target_mps\":";
    write_json_float(output, frame.previous_cruise_target_mps);
    output << ",\"throttle_active\":" << (frame.throttle_active ? "true" : "false")
        << ",\"minimum_gear_locked\":" << (frame.minimum_gear_locked ? "true" : "false")
        << ",\"selected_start_gear\":" << frame.selected_start_gear;

    output << ",\"truck\":{\"id\":";
    write_json_string(output, frame.truck_id);
    output << ",\"brand\":";
    write_json_string(output, frame.truck_brand);
    output << ",\"name\":";
    write_json_string(output, frame.truck_name);
    output << ",\"forward_gears\":" << frame.forward_gears
        << ",\"ratios\":[";
    const std::size_t ratio_count =
        std::min(frame.forward_ratio_count, frame.forward_ratios.size());
    for (std::size_t i = 0; i < ratio_count; ++i)
    {
        if (i != 0) output << ',';
        write_json_float(output, frame.forward_ratios[i]);
    }
    output << "],\"differential_ratio\":";
    write_json_float(output, frame.differential_ratio);
    output << ",\"rpm_limit\":";
    write_json_float(output, frame.rpm_limit);
    output << ",\"wheel_radius\":";
    write_json_float(output, frame.wheel_radius);
    output << ",\"wheel_radius_calibrated\":" << (frame.wheel_radius_calibrated ? "true" : "false")
        << ",\"grade_percent\":";
    write_json_float(output, frame.grade_percent);
    output << ",\"cargo_mass_kg\":";
    write_json_float(output, frame.cargo_mass_kg);
    output << ",\"has_job\":" << (frame.has_job ? "true" : "false")
        << ",\"motor_brake_active\":" << (frame.motor_brake_active ? "true" : "false")
        << ",\"retarder_level\":" << frame.retarder_level
        << ",\"speed_limit_mps\":";
    write_json_float(output, frame.speed_limit_mps);
    output << ",\"learned_upshift_rpm_bias\":";
    write_json_float(output, frame.learned_upshift_rpm_bias);
    output << ",\"borrowed_cruise_rpm_floor_nudge\":";
    write_json_float(output, frame.borrowed_cruise_rpm_floor_nudge);
    output << ",\"learned_load_downshift_rpm_bias\":";
    write_json_float(output, frame.learned_load_downshift_rpm_bias);
    output << ",\"learned_upshift_confidence\":";
    write_json_float(output, frame.learned_upshift_confidence);
    output << ",\"learned_downshift_confidence\":";
    write_json_float(output, frame.learned_downshift_confidence);
    output << ",\"learned_upshift_samples\":" << frame.learned_upshift_samples
        << ",\"learned_downshift_samples\":" << frame.learned_downshift_samples;
    output << '}';

    output << ",\"telemetry\":{\"rpm\":";
    write_json_float(output, frame.rpm);
    output << ",\"speed_mps\":";
    write_json_float(output, frame.speed_mps);
    output << ",\"speed_delta_mps\":";
    write_json_float(output, frame.speed_delta_mps);
    output << ",\"effective_throttle\":";
    write_json_float(output, frame.effective_throttle);
    output << ",\"driver_throttle\":";
    write_json_float(output, frame.driver_throttle);
    output << ",\"brake\":";
    write_json_float(output, frame.brake);
    output << ",\"effective_clutch\":";
    write_json_float(output, frame.effective_clutch);
    output << ",\"driver_clutch\":";
    write_json_float(output, frame.driver_clutch);
    output << ",\"cruise_target_mps\":";
    write_json_float(output, frame.cruise_target_mps);
    output << ",\"fuel_litres\":";
    write_json_float(output, frame.fuel_litres);
    output << ",\"longitudinal_acceleration_mps2\":";
    write_json_float(output, frame.longitudinal_acceleration_mps2);
    output << ",\"gear\":" << frame.gear
        << ",\"previous_gear\":" << frame.previous_gear
        << ",\"minimum_gear\":" << frame.minimum_gear
        << ",\"maximum_gear\":" << frame.maximum_gear
        << ",\"throttle_active_updates\":";
    write_json_float(output, frame.throttle_active_updates);
    output << ",\"throttle_inactive_updates\":";
    write_json_float(output, frame.throttle_inactive_updates);
    output << ",\"clutch_sample_sequence\":" << frame.clutch_sample_sequence
        << '}';

    output << ",\"availability\":{"
        << "\"driver_throttle_available\":" << (frame.driver_throttle_available ? "true" : "false")
        << ",\"driver_clutch_available\":" << (frame.driver_clutch_available ? "true" : "false")
        << ",\"fuel_available\":" << (frame.fuel_available ? "true" : "false")
        << ",\"acceleration_available\":" << (frame.acceleration_available ? "true" : "false")
        << ",\"cruise_available\":" << (frame.cruise_available ? "true" : "false")
        << ",\"speed_limit_available\":" << (frame.speed_limit_available ? "true" : "false")
        << ",\"grade_available\":" << (frame.grade_available ? "true" : "false")
        << ",\"retarder_available\":" << (frame.retarder_available ? "true" : "false")
        << ",\"motor_brake_available\":" << (frame.motor_brake_available ? "true" : "false")
        << ",\"truck_configuration_complete\":" << (frame.truck_configuration_complete ? "true" : "false")
        << ",\"input_device_active\":" << (frame.input_device_active ? "true" : "false")
        << '}';

    output << ",\"freshness\":{"
        << "\"rpm\":" << (frame.rpm_fresh ? "true" : "false")
        << ",\"speed\":" << (frame.speed_fresh ? "true" : "false")
        << ",\"effective_throttle\":" << (frame.effective_throttle_fresh ? "true" : "false")
        << ",\"driver_throttle\":" << (frame.driver_throttle_fresh ? "true" : "false")
        << ",\"brake\":" << (frame.brake_fresh ? "true" : "false")
        << ",\"driver_clutch\":" << (frame.driver_clutch_fresh ? "true" : "false")
        << ",\"effective_clutch\":" << (frame.effective_clutch_fresh ? "true" : "false")
        << ",\"gear\":" << (frame.gear_fresh ? "true" : "false")
        << ",\"fuel\":" << (frame.fuel_fresh ? "true" : "false")
        << ",\"acceleration\":" << (frame.acceleration_fresh ? "true" : "false")
        << ",\"cruise\":" << (frame.cruise_fresh ? "true" : "false")
        << ",\"speed_limit\":" << (frame.speed_limit_fresh ? "true" : "false")
        << ",\"grade\":" << (frame.grade_fresh ? "true" : "false")
        << ",\"retarder\":" << (frame.retarder_fresh ? "true" : "false")
        << ",\"motor_brake\":" << (frame.motor_brake_fresh ? "true" : "false")
        << ",\"required_ready\":" << (frame.required_telemetry_ready ? "true" : "false")
        << '}';

    output << ",\"control\":{\"shift_in_progress\":" << (frame.shift_in_progress ? "true" : "false")
        << ",\"requested_gear\":" << frame.requested_gear
        << ",\"shift_purpose\":" << frame.shift_purpose
        << ",\"shift_wait_updates\":";
    write_json_float(output, frame.shift_wait_updates);
    output << ",\"post_shift_drive_grace_updates\":";
    write_json_float(output, frame.post_shift_drive_grace_updates);
    output << ",\"brake_active\":" << (frame.brake_active ? "true" : "false")
        << ",\"multi_shift_active\":" << (frame.multi_shift_active ? "true" : "false")
        << ",\"multi_shift_start_gear\":" << frame.multi_shift_start_gear
        << ",\"in_gear_coasting\":" << (frame.in_gear_coasting ? "true" : "false")
        << ",\"coast_target_gear\":" << frame.coast_target_gear
        << ",\"cruise_sailing\":" << (frame.cruise_sailing ? "true" : "false")
        << ",\"cruise_sailing_pending\":" << (frame.cruise_sailing_pending ? "true" : "false")
        << ",\"restore_in_progress\":" << (frame.restore_in_progress ? "true" : "false")
        << ",\"automatic_gearbox_handoff\":" << (frame.automatic_gearbox_handoff ? "true" : "false")
        << ",\"post_neutral_recovery\":" << (frame.post_neutral_recovery ? "true" : "false")
        << ",\"remembered_gear\":" << frame.remembered_gear
        << ",\"remembered_cruise_speed_mps\":";
    write_json_float(output, frame.remembered_cruise_speed_mps);
    output << ",\"restore_target_gear\":" << frame.restore_target_gear
        << ",\"pending_command\":" << frame.pending_command
        << ",\"priority_gear_command\":" << frame.priority_gear_command
        << ",\"gearbox_mode_toggle_pending\":" << (frame.gearbox_mode_toggle_pending ? "true" : "false")
        << ",\"gear_drive_pending\":" << (frame.gear_drive_pending ? "true" : "false")
        << ",\"clutch_hold_requested\":" << (frame.clutch_hold_requested ? "true" : "false")
        << ",\"cruise_resume_pending\":" << (frame.cruise_resume_pending ? "true" : "false")
        << ",\"gearbox_mode_toggle_press_count\":" << frame.gearbox_mode_toggle_press_count
        << ",\"gear_drive_press_count\":" << frame.gear_drive_press_count
        << ",\"inactivity_generation\":" << frame.inactivity_generation
        << '}';

    output << ",\"config\":{";
    write_config(output, frame.config);
    output << '}';

    output << ",\"input_events\":[";
    const std::size_t event_count =
        std::min(frame.input_event_count, frame.input_events.size());
    for (std::size_t i = 0; i < event_count; ++i)
    {
        if (i != 0) output << ',';
        const InputEventRecord& event = frame.input_events[i];
        output << "{\"sequence\":" << event.sequence
            << ",\"index\":" << event.input_index
            << ",\"name\":";
        write_json_string(output, input_name(event.input_index));
        output << ",\"pressed\":" << (event.pressed ? "true" : "false") << '}';
    }
    output << "],\"dropped_input_events\":" << frame.dropped_input_events << '}';
    return output.str();
}

} // namespace

TelemetryTraceRecorder::~TelemetryTraceRecorder()
{
    stop();
}

void TelemetryTraceRecorder::set_error(const std::string& error)
{
    std::lock_guard<std::mutex> lock(queue_mutex_);
    last_error_ = error;
}

std::string TelemetryTraceRecorder::last_error() const
{
    std::lock_guard<std::mutex> lock(queue_mutex_);
    return last_error_;
}

bool TelemetryTraceRecorder::start(
    const std::string& path,
    const std::string& build_id,
    std::uint64_t maximum_bytes,
    unsigned flush_interval_frames)
{
    // Do not block a telemetry callback waiting for a previous writer. The
    // caller checks is_flushing(); this guard also protects direct callers.
    if (writer_thread_.joinable())
    {
        if (!worker_finished_.load(std::memory_order_acquire))
        {
            set_error("previous trace capture is still flushing");
            return false;
        }
        writer_thread_.join();
    }

    if (output_.is_open())
    {
        output_.flush();
        output_.close();
    }

    path_ = path;
    build_id_ = build_id.empty() ? "unknown" : build_id;
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        pending_frames_.clear();
        stop_requested_ = false;
        queue_overflow_ = false;
        last_error_.clear();
    }

    accepting_frames_.store(false, std::memory_order_release);
    size_limit_reached_.store(false, std::memory_order_release);
    failed_.store(false, std::memory_order_release);
    bytes_written_.store(0, std::memory_order_release);
    frames_written_.store(0, std::memory_order_release);
    maximum_bytes_.store(maximum_bytes, std::memory_order_release);
    flush_interval_frames_ = std::max(1u, flush_interval_frames);

    if (path_.empty() || maximum_bytes == 0)
    {
        failed_.store(true, std::memory_order_release);
        worker_finished_.store(true, std::memory_order_release);
        set_error("trace path or maximum file size is invalid");
        return false;
    }

    // File rotation, opening and session-header I/O are all done by the
    // worker. The frame-end callback only starts the worker and enqueues frames.
    worker_finished_.store(false, std::memory_order_release);
    accepting_frames_.store(true, std::memory_order_release);
    try
    {
        writer_thread_ = std::thread(&TelemetryTraceRecorder::writer_loop, this);
    }
    catch (const std::exception& error)
    {
        accepting_frames_.store(false, std::memory_order_release);
        failed_.store(true, std::memory_order_release);
        worker_finished_.store(true, std::memory_order_release);
        set_error(std::string("could not start trace writer thread: ") + error.what());
        return false;
    }
    catch (...)
    {
        accepting_frames_.store(false, std::memory_order_release);
        failed_.store(true, std::memory_order_release);
        worker_finished_.store(true, std::memory_order_release);
        set_error("could not start trace writer thread");
        return false;
    }

    return true;
}

bool TelemetryTraceRecorder::write_line(
    const std::string& line,
    bool allow_over_limit)
{
    if (!output_.is_open() ||
        failed_.load(std::memory_order_acquire) ||
        (size_limit_reached_.load(std::memory_order_acquire) &&
         !allow_over_limit))
        return false;

    const std::uint64_t required =
        static_cast<std::uint64_t>(line.size()) + 1u;
    const std::uint64_t written =
        bytes_written_.load(std::memory_order_acquire);
    const std::uint64_t maximum =
        maximum_bytes_.load(std::memory_order_acquire);
    if (!allow_over_limit &&
        required > maximum - std::min(maximum, written))
    {
        size_limit_reached_.store(true, std::memory_order_release);
        accepting_frames_.store(false, std::memory_order_release);
        set_error("trace reached configured size limit");
        // Keep the stream open so writer_loop can append the small session-end
        // record with allow_over_limit=true after draining accepted frames.
        output_.flush();
        return false;
    }

    output_.write(line.data(), static_cast<std::streamsize>(line.size()));
    output_.put('\n');
    if (!output_.good())
    {
        failed_.store(true, std::memory_order_release);
        accepting_frames_.store(false, std::memory_order_release);
        set_error("trace file write failed");
        output_.close();
        return false;
    }
    bytes_written_.fetch_add(required, std::memory_order_acq_rel);
    return true;
}

bool TelemetryTraceRecorder::write_frame(TelemetryTraceFrame frame)
{
    if (!accepting_frames_.load(std::memory_order_acquire) ||
        failed_.load(std::memory_order_acquire) ||
        size_limit_reached_.load(std::memory_order_acquire))
        return false;

    bool queued = false;
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        if (!accepting_frames_.load(std::memory_order_relaxed) ||
            stop_requested_)
            return false;

        if (pending_frames_.size() >= MAX_PENDING_FRAMES)
        {
            // Do not silently drop a control frame. Stop accepting frames,
            // drain the already queued prefix, and mark the resulting file
            // as truncated by omitting the normal end marker.
            queue_overflow_ = true;
            accepting_frames_.store(false, std::memory_order_release);
            stop_requested_ = true;
            last_error_ = "trace writer queue reached its bounded capacity; capture stopped to avoid silently dropping frames";
        }
        else
        {
            pending_frames_.push_back(std::move(frame));
            queued = true;
        }
    }
    queue_condition_.notify_one();
    return queued;
}

void TelemetryTraceRecorder::request_stop()
{
    accepting_frames_.store(false, std::memory_order_release);
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        stop_requested_ = true;
    }
    queue_condition_.notify_all();
}

void TelemetryTraceRecorder::writer_loop()
{
    // All filesystem activity belongs to this worker, never the SCS frame
    // callback. Keep the previous completed/partial capture as one backup.
    const std::string previous_path = path_ + ".previous";
    const std::string preserved_previous_path =
        previous_path + ".rotate-old";
    const std::filesystem::path native_current =
        native_path_from_utf8(path_);
    const std::filesystem::path native_previous =
        native_path_from_utf8(previous_path);
    const std::filesystem::path native_preserved_previous =
        native_path_from_utf8(preserved_previous_path);
    {
        std::ifstream existing(native_current, std::ios::binary);
        if (existing.good())
        {
            existing.close();

            // Keep the existing backup until the current trace has moved.
            // Wide Win32 file operations preserve UTF-8 module paths, including
            // renamed DLLs under non-ASCII and extended-length directories.
            bool preserved_old_backup = false;
            {
                std::ifstream previous(native_previous, std::ios::binary);
                if (previous.good())
                {
                    previous.close();
                    std::ifstream stale_rotation(
                        native_preserved_previous, std::ios::binary);
                    if (stale_rotation.good() ||
                        !MoveFileExW(
                            native_previous.c_str(),
                            native_preserved_previous.c_str(),
                            MOVEFILE_WRITE_THROUGH))
                    {
                        failed_.store(true, std::memory_order_release);
                        accepting_frames_.store(false, std::memory_order_release);
                        set_error("could not preserve previous trace backup");
                    }
                    else
                    {
                        preserved_old_backup = true;
                    }
                }
            }

            if (!failed_.load(std::memory_order_acquire) &&
                !MoveFileExW(
                    native_current.c_str(), native_previous.c_str(),
                    MOVEFILE_WRITE_THROUGH))
            {
                if (preserved_old_backup)
                    MoveFileExW(
                        native_preserved_previous.c_str(),
                        native_previous.c_str(),
                        MOVEFILE_WRITE_THROUGH);
                failed_.store(true, std::memory_order_release);
                accepting_frames_.store(false, std::memory_order_release);
                set_error("could not rotate current trace; previous backup preserved");
            }
            else if (!failed_.load(std::memory_order_acquire) &&
                     preserved_old_backup)
            {
                DeleteFileW(native_preserved_previous.c_str());
            }
        }
    }

    if (!failed_.load(std::memory_order_acquire))
    {
        output_.open(
            native_current, std::ios::out | std::ios::trunc | std::ios::binary);
        if (!output_.is_open())
        {
            failed_.store(true, std::memory_order_release);
            accepting_frames_.store(false, std::memory_order_release);
            set_error("could not open trace file");
        }
    }

    if (output_.is_open() && !failed_.load(std::memory_order_acquire))
    {
        std::ostringstream header;
        header.imbue(std::locale::classic());
        header << "{\"type\":\"session\",\"schema\":5,\"build_id\":";
        write_json_string(header, build_id_);
        header << ",\"format\":\"jsonl\",\"max_bytes\":"
            << maximum_bytes_.load(std::memory_order_acquire) << '}';
        if (!write_line(header.str()))
        {
            accepting_frames_.store(false, std::memory_order_release);
        }
        else
        {
            output_.flush();
            if (!output_.good())
            {
                failed_.store(true, std::memory_order_release);
                accepting_frames_.store(false, std::memory_order_release);
                set_error("failed to flush trace session header");
            }
        }
    }

    // If opening the file or writing its header failed, wake and terminate the
    // worker rather than waiting forever for frames that can never be saved.
    if (!output_.is_open() ||
        failed_.load(std::memory_order_acquire) ||
        size_limit_reached_.load(std::memory_order_acquire))
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        pending_frames_.clear();
        stop_requested_ = true;
    }

    unsigned frames_since_flush = 0;
    for (;;)
    {
        TelemetryTraceFrame frame;
        {
            std::unique_lock<std::mutex> lock(queue_mutex_);
            queue_condition_.wait(lock, [this]()
            {
                return stop_requested_ || !pending_frames_.empty();
            });

            if (pending_frames_.empty() && stop_requested_)
                break;

            frame = std::move(pending_frames_.front());
            pending_frames_.pop_front();
        }

        if (!write_line(make_frame_line(frame)))
        {
            accepting_frames_.store(false, std::memory_order_release);
            {
                std::lock_guard<std::mutex> lock(queue_mutex_);
                stop_requested_ = true;
                pending_frames_.clear();
            }
            break;
        }

        frames_written_.fetch_add(1, std::memory_order_acq_rel);
        if (++frames_since_flush >= flush_interval_frames_)
        {
            output_.flush();
            frames_since_flush = 0;
            if (!output_.good())
            {
                failed_.store(true, std::memory_order_release);
                accepting_frames_.store(false, std::memory_order_release);
                set_error("trace flush failed");
                {
                    std::lock_guard<std::mutex> lock(queue_mutex_);
                    stop_requested_ = true;
                    pending_frames_.clear();
                }
                break;
            }
        }
    }

    bool queue_overflow = false;
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        queue_overflow = queue_overflow_;
    }

    if (!queue_overflow && !failed_.load(std::memory_order_acquire))
    {
        std::ostringstream end;
        end.imbue(std::locale::classic());
        end << "{\"type\":\"end\",\"frames\":"
            << frames_written_.load(std::memory_order_acquire) << '}';
        write_line(end.str(), true);
    }
    else if (queue_overflow)
    {
        failed_.store(true, std::memory_order_release);
    }

    if (output_.is_open())
    {
        output_.flush();
        if (!output_.good() && !failed_.load(std::memory_order_acquire))
        {
            failed_.store(true, std::memory_order_release);
            set_error("trace final flush failed");
        }
        output_.close();
    }
    accepting_frames_.store(false, std::memory_order_release);
    worker_finished_.store(true, std::memory_order_release);
}

void TelemetryTraceRecorder::stop()
{
    request_stop();
    if (writer_thread_.joinable())
        writer_thread_.join();

    if (output_.is_open())
    {
        output_.flush();
        output_.close();
    }
    path_.clear();
}


} // namespace ecodrive
