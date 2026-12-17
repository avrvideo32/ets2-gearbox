#include "telemetry_trace.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iomanip>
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
    output
        << "\"upshift_rpm\":"; write_json_float(output, config.upshift_rpm);
    output << ",\"downshift_rpm\":"; write_json_float(output, config.downshift_rpm);
    output << ",\"min_upshift_throttle\":"; write_json_float(output, config.min_upshift_throttle);
    output << ",\"automatic_shift_cooldown_ms\":" << config.automatic_shift_cooldown_ms
        << ",\"max_forward_gear\":" << config.max_forward_gear
        << ",\"takeoff_gear\":" << config.takeoff_gear
        << ",\"multi_upshift_enabled\":" << (config.multi_upshift_enabled ? "true" : "false")
        << ",\"multi_upshift_max_gear\":" << config.multi_upshift_max_gear
        << ",\"in_gear_coasting_enabled\":" << (config.in_gear_coasting_enabled ? "true" : "false")
        << ",\"cruise_sailing_enabled\":" << (config.cruise_sailing_enabled ? "true" : "false")
        << ",\"coast_downshift_gears\":" << config.coast_downshift_gears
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
    output << "{\"type\":\"frame\",\"frame\":" << frame.frame_index
        << ",\"status\":";
    write_json_string(output, frame.status);
    output << ",\"elapsed_updates\":";
    write_json_float(output, frame.elapsed_updates);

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
        << "\"driver_throttle\":" << (frame.driver_throttle_available ? "true" : "false")
        << ",\"driver_clutch\":" << (frame.driver_clutch_available ? "true" : "false")
        << ",\"fuel\":" << (frame.fuel_available ? "true" : "false")
        << ",\"acceleration\":" << (frame.acceleration_available ? "true" : "false")
        << ",\"cruise\":" << (frame.cruise_available ? "true" : "false")
        << ",\"speed_limit\":" << (frame.speed_limit_available ? "true" : "false")
        << ",\"retarder\":" << (frame.retarder_available ? "true" : "false")
        << ",\"motor_brake\":" << (frame.motor_brake_available ? "true" : "false")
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

bool TelemetryTraceRecorder::start(
    const std::string& path,
    const std::string& build_id,
    std::uint64_t maximum_bytes,
    unsigned flush_interval_frames)
{
    stop();
    path_ = path;
    last_error_.clear();
    size_limit_reached_ = false;
    failed_ = false;
    bytes_written_ = 0;
    frames_written_ = 0;
    frames_since_flush_ = 0;
    maximum_bytes_ = maximum_bytes;
    flush_interval_frames_ = std::max(1u, flush_interval_frames);

    if (path_.empty() || maximum_bytes_ == 0)
    {
        failed_ = true;
        last_error_ = "trace path or maximum file size is invalid";
        return false;
    }

    const std::string previous_path = path_ + ".previous";
    std::remove(previous_path.c_str());
    {
        std::ifstream existing(path_, std::ios::binary);
        if (existing.good())
        {
            existing.close();
            if (std::rename(path_.c_str(), previous_path.c_str()) != 0)
            {
                failed_ = true;
                last_error_ = "could not rotate previous trace file";
                return false;
            }
        }
    }

    output_.open(path_, std::ios::out | std::ios::trunc | std::ios::binary);
    if (!output_.is_open())
    {
        failed_ = true;
        last_error_ = "could not open trace file";
        return false;
    }

    std::ostringstream header;
    header << "{\"type\":\"session\",\"schema\":1,\"build_id\":";
    write_json_string(header, build_id.empty() ? "unknown" : build_id);
    header << ",\"format\":\"jsonl\",\"max_bytes\":" << maximum_bytes_ << '}';
    if (!write_line(header.str()))
        return false;

    output_.flush();
    if (!output_.good())
    {
        failed_ = true;
        last_error_ = "failed to flush trace session header";
        output_.close();
        return false;
    }
    return true;
}

bool TelemetryTraceRecorder::write_line(
    const std::string& line,
    bool allow_over_limit)
{
    if (!output_.is_open() || failed_ || size_limit_reached_)
        return false;

    const std::uint64_t required =
        static_cast<std::uint64_t>(line.size()) + 1u;
    if (!allow_over_limit &&
        required > maximum_bytes_ - std::min(maximum_bytes_, bytes_written_))
    {
        size_limit_reached_ = true;
        last_error_ = "trace reached configured size limit";
        output_.flush();
        output_.close();
        return false;
    }

    output_.write(line.data(), static_cast<std::streamsize>(line.size()));
    output_.put('\n');
    if (!output_.good())
    {
        failed_ = true;
        last_error_ = "trace file write failed";
        output_.close();
        return false;
    }
    bytes_written_ += required;
    return true;
}

bool TelemetryTraceRecorder::write_frame(const TelemetryTraceFrame& frame)
{
    if (!output_.is_open() || failed_ || size_limit_reached_)
        return false;

    if (!write_line(make_frame_line(frame)))
        return false;

    ++frames_written_;
    if (++frames_since_flush_ >= flush_interval_frames_)
    {
        output_.flush();
        frames_since_flush_ = 0;
        if (!output_.good())
        {
            failed_ = true;
            last_error_ = "trace flush failed";
            output_.close();
            return false;
        }
    }
    return true;
}

void TelemetryTraceRecorder::stop()
{
    if (output_.is_open())
    {
        std::ostringstream end;
        end << "{\"type\":\"end\",\"frames\":" << frames_written_ << '}';
        if (!size_limit_reached_ && !failed_)
            write_line(end.str());
        if (output_.is_open())
        {
            output_.flush();
            output_.close();
        }
    }
    path_.clear();
}

} // namespace ecodrive
