#include "config.h"
#include "file_path_utils.h"
#include <windows.h>
#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>

namespace
{
constexpr const char* CONFIG_FILE_NAME = "ecodrive.cfg";
std::atomic<std::uint64_t> config_temporary_file_sequence{0};
std::string trim(const std::string& value)
{
    std::size_t first = 0;
    while (first < value.size() && std::isspace(static_cast<unsigned char>(value[first]))) ++first;
    std::size_t last = value.size();
    while (last > first && std::isspace(static_cast<unsigned char>(value[last - 1]))) --last;
    return value.substr(first, last - first);
}
bool parse_float(const std::string& text, float& output)
{
    try { std::size_t p = 0; float v = std::stof(text, &p); if (p != text.size() || !std::isfinite(v)) return false; output = v; return true; } catch (...) { return false; }
}
bool parse_int(const std::string& text, int& output)
{
    try { std::size_t p = 0; int v = std::stoi(text, &p); if (p != text.size()) return false; output = v; return true; } catch (...) { return false; }
}
bool parse_unsigned(const std::string& text, unsigned& output)
{
    // std::stoul accepts a leading minus sign and converts it to an unsigned
    // value. Reject it explicitly instead of turning "-1" into UINT_MAX.
    if (text.empty() || text.front() == '-')
        return false;

    try
    {
        std::size_t parsed = 0;
        const unsigned long value = std::stoul(text, &parsed);
        if (parsed != text.size() ||
            value > std::numeric_limits<unsigned>::max())
        {
            return false;
        }

        output = static_cast<unsigned>(value);
        return true;
    }
    catch (...)
    {
        return false;
    }
}
bool parse_bool(const std::string& text, bool& output)
{
    std::string value = text;
    std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (value == "true" || value == "1" || value == "yes" || value == "on") { output = true; return true; }
    if (value == "false" || value == "0" || value == "no" || value == "off") { output = false; return true; }
    return false;
}
std::string get_config_path()
{
    const std::string module_path = ecodrive::current_module_path_utf8();
    const std::size_t separator = module_path.find_last_of("\\\\/");
    if (separator == std::string::npos)
        return {};
    return module_path.substr(0, separator + 1) + CONFIG_FILE_NAME;
}
}

namespace ecodrive
{
Config::Config() { set_defaults(); }

void Config::set_defaults()
{
    // Economy-oriented baseline. Cruise learning can move within 950-1200 RPM.
    upshift_rpm = 1200.0f;
    downshift_rpm = 900.0f;
    min_upshift_throttle = 0.10f;
    high_throttle_upshift_enabled = false;
    high_throttle_upshift_throttle = 0.70f;
    high_throttle_upshift_rpm = 1550.0f;
    automatic_shift_cooldown_ms = 250;
    max_forward_gear = 16;
    takeoff_gear = 1;
    multi_upshift_enabled = true;
    multi_upshift_max_gear = 16;
    // Zero preserves the existing ratio-derived skip-shift trigger.
    skip_upshift_rpm = 0.0f;
    skip_upshift_max_cargo_kg = 50000.0f;
    in_gear_coasting_enabled = true;
    cruise_sailing_enabled = true;
    cruise_sailing_max_overspeed_mps = 0.0f;
    cruise_sailing_speed_limit_margin_mps = 0.0f;
    cruise_sailing_exit_on_brake = false;
    cruise_sailing_exit_on_retarder = false;
    cruise_sailing_exit_debounce_updates = 18;
    cruise_sailing_resume_cruise_after_demand = true;
    coast_downshift_gears = 2;
    coast_zero_throttle_delay_updates = 60;
    gearbox_mode_resync_request = 0;
    truck_knowledge_report_request = 0;
    truck_knowledge_export_request = 0;
    truck_knowledge_reset_request = 0;
    restore_throttle = 0.10f;
    restore_wait_updates = 2;
    hillclimb_downshift_enabled = true;
    hillclimb_throttle_threshold = 0.65f;
    hillclimb_rpm_threshold = 1100.0f;
    load_downshift_rpm = 900.0f;
    cruise_economy_enabled = true;
    cruise_economy_min_rpm = 1000.0f;
    adaptive_learning_enabled = true;
    brake_downshift_enabled = true;
    brake_downshift_threshold = 0.15f;
    brake_automatic_handoff_enabled = true;
    brake_automatic_handoff_threshold = 0.65f;
    grade_detection_enabled = true;
    retarder_downshift_enabled = true;
    load_adaptive_shifting_enabled = true;
    speed_limit_awareness_enabled = true;
    telemetry_logging = false;
    shift_logging = true;
    trip_summary_interval_minutes = 5;
    telemetry_trace_enabled = false;
    telemetry_trace_max_file_mb = 16;
}

void Config::write_log(scs_log_t log, const char* message) const
{
    if (log && message) log(SCS_LOG_TYPE_message, message);
}

bool Config::write_default_file(const char* path, scs_log_t log)
{
    if (!path || !*path)
        return false;

    std::ostringstream contents;
    contents << "# EcoDrive Configuration File\n"
             << "upshift_rpm=1200\n"
             << "downshift_rpm=900\n"
             << "min_upshift_throttle=0.10\n"
             << "high_throttle_upshift_enabled=false\n"
             << "high_throttle_upshift_throttle=0.70\n"
             << "high_throttle_upshift_rpm=1550\n"
             << "automatic_shift_cooldown_ms=250\n\n"
             << "max_forward_gear=16\n"
             << "takeoff_gear=1\n"
             << "multi_upshift_enabled=true\n"
             << "multi_upshift_max_gear=16\n"
             << "skip_upshift_rpm=0\n"
             << "skip_upshift_max_cargo_kg=50000\n\n"
             << "in_gear_coasting_enabled=true\n"
             << "cruise_sailing_enabled=true\n"
             << "cruise_sailing_max_overspeed_mps=0\n"
             << "cruise_sailing_speed_limit_margin_mps=0\n"
             << "cruise_sailing_exit_on_brake=false\n"
             << "cruise_sailing_exit_on_retarder=false\n"
             << "cruise_sailing_exit_debounce_updates=18\n"
             << "cruise_sailing_resume_cruise_after_demand=true\n"
             << "coast_downshift_gears=2\n"
             << "coast_zero_throttle_delay_updates=60\n"
             << "gearbox_mode_resync_request=0\n"
             << "truck_knowledge_report_request=0\n"
             << "truck_knowledge_export_request=0\n"
             << "truck_knowledge_reset_request=0\n"
             << "restore_throttle=0.10\n"
             << "restore_wait_updates=2\n\n"
             << "hillclimb_downshift_enabled=true\n"
             << "hillclimb_throttle_threshold=0.65\n"
             << "hillclimb_rpm_threshold=1100\n"
             << "load_downshift_rpm=900\n\n"
             << "cruise_economy_enabled=true\n"
             << "cruise_economy_min_rpm=1000\n"
             << "adaptive_learning_enabled=true\n\n"
             << "brake_downshift_enabled=true\n"
             << "brake_downshift_threshold=0.15\n"
             << "brake_automatic_handoff_enabled=true\n"
             << "brake_automatic_handoff_threshold=0.65\n\n"
             << "grade_detection_enabled=true\n"
             << "retarder_downshift_enabled=true\n"
             << "load_adaptive_shifting_enabled=true\n"
             << "speed_limit_awareness_enabled=true\n\n"
             << "logging_level=shifts\n"
             << "trip_summary_interval_minutes=5\n"
             << "telemetry_trace_enabled=false\n"
             << "telemetry_trace_max_file_mb=16\n";
    const std::string serialized = contents.str();
    const std::uint64_t sequence =
        config_temporary_file_sequence.fetch_add(1, std::memory_order_relaxed) + 1;
    const std::string temporary_path =
        std::string(path) + ".tmp." + std::to_string(GetCurrentProcessId()) +
        "." + std::to_string(sequence);
    const auto native_temporary = ecodrive::native_path_from_utf8(temporary_path);
    const auto native_destination = ecodrive::native_path_from_utf8(path);

    {
        std::ofstream file(
            native_temporary,
            std::ios::out | std::ios::trunc | std::ios::binary);
        if (!file.is_open())
            return false;
        file.write(serialized.data(), static_cast<std::streamsize>(serialized.size()));
        file.flush();
        const bool succeeded = file.good();
        file.close();
        if (!succeeded || !file.good())
        {
            DeleteFileW(native_temporary.c_str());
            return false;
        }
    }

    if (!MoveFileExW(
            native_temporary.c_str(), native_destination.c_str(),
            MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH))
    {
        DeleteFileW(native_temporary.c_str());
        return false;
    }

    write_log(log, "EcoDrive: created default ecodrive.cfg");
    return true;
}

bool Config::check_and_reload_if_modified(scs_log_t log)
{
    if (++frame_counter_ < FILE_CHECK_INTERVAL_FRAMES) return false;
    frame_counter_ = 0;

    const std::string path = get_config_path();
    if (path.empty())
        return false;

    return check_and_reload_if_modified(path, log);
}

bool Config::check_and_reload_if_modified(const std::string& path, scs_log_t log)
{
    if (path.empty())
        return false;

    WIN32_FILE_ATTRIBUTE_DATA attr{};
    if (!GetFileAttributesExW(ecodrive::native_path_from_utf8(path).c_str(), GetFileExInfoStandard, &attr))
    {
        pending_file_write_time_ = 0;
        pending_file_size_ = 0;
        pending_file_stable_checks_ = 0;
        return false;
    }

    const uint64_t current_time =
        (static_cast<uint64_t>(attr.ftLastWriteTime.dwHighDateTime) << 32) |
        static_cast<uint64_t>(attr.ftLastWriteTime.dwLowDateTime);
    const uint64_t current_size =
        (static_cast<uint64_t>(attr.nFileSizeHigh) << 32) |
        static_cast<uint64_t>(attr.nFileSizeLow);

    // If the initial config load failed, last_file_write_time_ remains
    // zero. Still use the normal two-poll stability gate so a file that
    // appears later can be loaded without restarting the game.
    if ((last_file_write_time_ != 0 || last_file_size_ != 0) &&
        current_time == last_file_write_time_ &&
        current_size == last_file_size_)
    {
        pending_file_write_time_ = 0;
        pending_file_size_ = 0;
        pending_file_stable_checks_ = 0;
        return false;
    }

    // Editors commonly truncate and rewrite the config in several writes.
    // Wait until both timestamp and size are unchanged across two polling
    // intervals before applying the new file.
    if (current_time != pending_file_write_time_ || current_size != pending_file_size_)
    {
        pending_file_write_time_ = current_time;
        pending_file_size_ = current_size;
        pending_file_stable_checks_ = 1;
        return false;
    }

    if (pending_file_stable_checks_ < 2)
        ++pending_file_stable_checks_;
    if (pending_file_stable_checks_ < 2)
        return false;

    write_log(log, "EcoDrive: detected stable change in ecodrive.cfg -> reloading settings live!");
    if (load_from_path(path, log))
    {
        pending_file_write_time_ = 0;
        pending_file_size_ = 0;
        pending_file_stable_checks_ = 0;
        return true;
    }

    // Keep retrying a stable file after transient sharing/read failures, but
    // only once per polling interval rather than on every frame.
    pending_file_stable_checks_ = 1;
    return false;
}

bool Config::load(scs_log_t log)
{
    const std::string path = get_config_path();
    if (path.empty())
    {
        write_log(log, "EcoDrive: could not determine DLL directory; keeping current settings");
        return false;
    }

    return load_from_path(path, log);
}

bool Config::load_from_path(const std::string& path, scs_log_t log)
{
    if (path.empty())
        return false;

    WIN32_FILE_ATTRIBUTE_DATA attr{};
    const bool file_exists =
        GetFileAttributesExW(ecodrive::native_path_from_utf8(path).c_str(), GetFileExInfoStandard, &attr) != 0;

    if (!file_exists)
    {
        const DWORD error = GetLastError();
        if (error != ERROR_FILE_NOT_FOUND && error != ERROR_PATH_NOT_FOUND)
        {
            write_log(log, "EcoDrive: could not inspect ecodrive.cfg; keeping current settings");
            return false;
        }

        // Do not discard the active configuration unless the default file was
        // actually created. A failed path or write must leave live settings
        // untouched.
        if (!write_default_file(path.c_str(), log))
        {
            write_log(log, "EcoDrive: could not create ecodrive.cfg; keeping current settings");
            return false;
        }

        set_defaults();
        if (GetFileAttributesExW(ecodrive::native_path_from_utf8(path).c_str(), GetFileExInfoStandard, &attr))
        {
            last_file_write_time_ =
                (static_cast<uint64_t>(attr.ftLastWriteTime.dwHighDateTime) << 32) |
                static_cast<uint64_t>(attr.ftLastWriteTime.dwLowDateTime);
            last_file_size_ =
                (static_cast<uint64_t>(attr.nFileSizeHigh) << 32) |
                static_cast<uint64_t>(attr.nFileSizeLow);
        }
        else
        {
            last_file_write_time_ = 0;
            last_file_size_ = 0;
        }
        pending_file_write_time_ = 0;
        pending_file_size_ = 0;
        pending_file_stable_checks_ = 0;
        return true;
    }

    if ((attr.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) != 0)
    {
        write_log(log, "EcoDrive: config path is a directory; keeping current settings");
        return false;
    }

    const uint64_t initial_write_time =
        (static_cast<uint64_t>(attr.ftLastWriteTime.dwHighDateTime) << 32) |
        static_cast<uint64_t>(attr.ftLastWriteTime.dwLowDateTime);
    const uint64_t initial_size =
        (static_cast<uint64_t>(attr.nFileSizeHigh) << 32) |
        static_cast<uint64_t>(attr.nFileSizeLow);

    std::ifstream file(ecodrive::native_path_from_utf8(path));
    if (!file.is_open())
    {
        write_log(log, "EcoDrive: could not open ecodrive.cfg; keeping current settings");
        return false;
    }

    const Config previous = *this;
    // Parsing is transactional: load_from_stream restores the previous
    // configuration if reading fails partway through the file.
    if (!load_from_stream(file, log))
        return false;

    WIN32_FILE_ATTRIBUTE_DATA after_read{};
    if (!GetFileAttributesExW(ecodrive::native_path_from_utf8(path).c_str(), GetFileExInfoStandard, &after_read))
    {
        *this = previous;
        write_log(log, "EcoDrive: config file disappeared while being read; keeping current settings");
        return false;
    }

    const uint64_t final_write_time =
        (static_cast<uint64_t>(after_read.ftLastWriteTime.dwHighDateTime) << 32) |
        static_cast<uint64_t>(after_read.ftLastWriteTime.dwLowDateTime);
    const uint64_t final_size =
        (static_cast<uint64_t>(after_read.nFileSizeHigh) << 32) |
        static_cast<uint64_t>(after_read.nFileSizeLow);
    if (final_write_time != initial_write_time || final_size != initial_size)
    {
        *this = previous;
        write_log(log, "EcoDrive: config changed while being read; keeping current settings");
        return false;
    }

    last_file_write_time_ = final_write_time;
    last_file_size_ = final_size;
    pending_file_write_time_ = 0;
    pending_file_size_ = 0;
    pending_file_stable_checks_ = 0;
    return true;
}

bool Config::load_from_stream(std::istream& stream, scs_log_t log)
{
    if (!stream.good() && !stream.eof())
        return false;

    const Config previous = *this;
    set_defaults();

    bool parse_error = false;
    std::string line;
    std::size_t line_number = 0;
    bool logging_level_set = false;
    bool telemetry_logging_seen = false;
    bool shift_logging_seen = false;
    std::string requested_telemetry_logging;
    std::string requested_shift_logging;
    std::string effective_logging_level;
    bool legacy_neutral_coasting_seen = false;
    bool legacy_neutral_coasting_value = true;
    bool in_gear_coasting_setting_seen = false;
    const auto warn_invalid = [&](const std::string& key)
    {
        parse_error = true;
        char message[192];
        std::snprintf(message, sizeof(message),
            "EcoDrive: ecodrive.cfg line %zu: invalid value for '%s'; rejecting reload and keeping current settings.",
            line_number, key.c_str());
        write_log(log, message);
    };
    const auto parse_checked = [&](bool valid, const std::string& key)
    {
        if (!valid)
            warn_invalid(key);
    };

    while (std::getline(stream, line))
    {
        ++line_number;
        const std::string trimmed = trim(line);
        if (trimmed.empty() ||
            trimmed[0] == '#' ||
            trimmed[0] == ';' ||
            trimmed[0] == '[')
        {
            continue;
        }

        const std::size_t equals = trimmed.find('=');
        if (equals == std::string::npos)
        {
            parse_error = true;
            char message[192];
            std::snprintf(message, sizeof(message),
                "EcoDrive: ecodrive.cfg line %zu: expected key=value; rejecting reload.",
                line_number);
            write_log(log, message);
            continue;
        }

        const std::string key = trim(trimmed.substr(0, equals));
        const std::string value = trim(trimmed.substr(equals + 1));

        if (key == "upshift_rpm") parse_checked(parse_float(value, upshift_rpm), key);
        else if (key == "downshift_rpm") parse_checked(parse_float(value, downshift_rpm), key);
        else if (key == "min_upshift_throttle") parse_checked(parse_float(value, min_upshift_throttle), key);
        else if (key == "high_throttle_upshift_enabled") parse_checked(parse_bool(value, high_throttle_upshift_enabled), key);
        else if (key == "high_throttle_upshift_throttle") parse_checked(parse_float(value, high_throttle_upshift_throttle), key);
        else if (key == "high_throttle_upshift_rpm") parse_checked(parse_float(value, high_throttle_upshift_rpm), key);
        else if (key == "automatic_shift_cooldown_ms") parse_checked(parse_unsigned(value, automatic_shift_cooldown_ms), key);
        else if (key == "max_forward_gear") parse_checked(parse_int(value, max_forward_gear), key);
        else if (key == "takeoff_gear") parse_checked(parse_int(value, takeoff_gear), key);
        else if (key == "multi_upshift_enabled") parse_checked(parse_bool(value, multi_upshift_enabled), key);
        else if (key == "multi_upshift_max_gear") parse_checked(parse_int(value, multi_upshift_max_gear), key);
        else if (key == "skip_upshift_rpm") parse_checked(parse_float(value, skip_upshift_rpm), key);
        else if (key == "skip_upshift_max_cargo_kg") parse_checked(parse_float(value, skip_upshift_max_cargo_kg), key);
        else if (key == "neutral_coasting_enabled")
        {
            const bool valid = parse_bool(value, legacy_neutral_coasting_value);
            parse_checked(valid, key);
            if (valid)
                legacy_neutral_coasting_seen = true;
        }
        else if (key == "in_gear_coasting_enabled")
        {
            const bool valid = parse_bool(value, in_gear_coasting_enabled);
            parse_checked(valid, key);
            if (valid)
                in_gear_coasting_setting_seen = true;
        }
        else if (key == "cruise_sailing_enabled") parse_checked(parse_bool(value, cruise_sailing_enabled), key);
        else if (key == "cruise_sailing_max_overspeed_mps") parse_checked(parse_float(value, cruise_sailing_max_overspeed_mps), key);
        else if (key == "cruise_sailing_speed_limit_margin_mps") parse_checked(parse_float(value, cruise_sailing_speed_limit_margin_mps), key);
        else if (key == "cruise_sailing_exit_on_brake") parse_checked(parse_bool(value, cruise_sailing_exit_on_brake), key);
        else if (key == "cruise_sailing_exit_on_retarder") parse_checked(parse_bool(value, cruise_sailing_exit_on_retarder), key);
        else if (key == "cruise_sailing_exit_debounce_updates") parse_checked(parse_unsigned(value, cruise_sailing_exit_debounce_updates), key);
        else if (key == "cruise_sailing_resume_cruise_after_demand") parse_checked(parse_bool(value, cruise_sailing_resume_cruise_after_demand), key);
        else if (key == "coast_downshift_gears")
            parse_checked(parse_unsigned(value, coast_downshift_gears), key);
        else if (key == "coast_zero_throttle_delay_updates") parse_checked(parse_unsigned(value, coast_zero_throttle_delay_updates), key);
        else if (key == "gearbox_mode_resync_request") parse_checked(parse_unsigned(value, gearbox_mode_resync_request), key);
        else if (key == "truck_knowledge_report_request") parse_checked(parse_unsigned(value, truck_knowledge_report_request), key);
        else if (key == "truck_knowledge_export_request") parse_checked(parse_unsigned(value, truck_knowledge_export_request), key);
        else if (key == "truck_knowledge_reset_request") parse_checked(parse_unsigned(value, truck_knowledge_reset_request), key);
        else if (key == "restore_throttle") parse_checked(parse_float(value, restore_throttle), key);
        else if (key == "restore_wait_updates") parse_checked(parse_unsigned(value, restore_wait_updates), key);
        else if (key == "hillclimb_downshift_enabled") parse_checked(parse_bool(value, hillclimb_downshift_enabled), key);
        else if (key == "hillclimb_throttle_threshold") parse_checked(parse_float(value, hillclimb_throttle_threshold), key);
        else if (key == "hillclimb_rpm_threshold") parse_checked(parse_float(value, hillclimb_rpm_threshold), key);
        else if (key == "load_downshift_rpm") parse_checked(parse_float(value, load_downshift_rpm), key);
        else if (key == "cruise_economy_enabled") parse_checked(parse_bool(value, cruise_economy_enabled), key);
        else if (key == "cruise_economy_min_rpm") parse_checked(parse_float(value, cruise_economy_min_rpm), key);
        else if (key == "adaptive_learning_enabled") parse_checked(parse_bool(value, adaptive_learning_enabled), key);
        else if (key == "brake_downshift_enabled") parse_checked(parse_bool(value, brake_downshift_enabled), key);
        else if (key == "brake_downshift_threshold") parse_checked(parse_float(value, brake_downshift_threshold), key);
        else if (key == "brake_automatic_handoff_enabled") parse_checked(parse_bool(value, brake_automatic_handoff_enabled), key);
        else if (key == "brake_automatic_handoff_threshold") parse_checked(parse_float(value, brake_automatic_handoff_threshold), key);
        else if (key == "grade_detection_enabled") parse_checked(parse_bool(value, grade_detection_enabled), key);
        else if (key == "retarder_downshift_enabled") parse_checked(parse_bool(value, retarder_downshift_enabled), key);
        else if (key == "load_adaptive_shifting_enabled") parse_checked(parse_bool(value, load_adaptive_shifting_enabled), key);
        else if (key == "speed_limit_awareness_enabled") parse_checked(parse_bool(value, speed_limit_awareness_enabled), key);
        else if (key == "trip_summary_interval_minutes") parse_checked(parse_unsigned(value, trip_summary_interval_minutes), key);
        else if (key == "telemetry_trace_enabled") parse_checked(parse_bool(value, telemetry_trace_enabled), key);
        else if (key == "telemetry_trace_max_file_mb") parse_checked(parse_unsigned(value, telemetry_trace_max_file_mb), key);
        else if (key == "logging_level")
        {
            std::string level = value;
            std::transform(
                level.begin(), level.end(), level.begin(),
                [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

            if (level == "off")
            {
                telemetry_logging = false;
                shift_logging = false;
                logging_level_set = true;
                effective_logging_level = level;
            }
            else if (level == "shifts")
            {
                telemetry_logging = false;
                shift_logging = true;
                logging_level_set = true;
                effective_logging_level = level;
            }
            else if (level == "verbose")
            {
                telemetry_logging = true;
                shift_logging = true;
                logging_level_set = true;
                effective_logging_level = level;
            }
            else
            {
                parse_checked(false, key);
            }
        }
        else if (key == "telemetry_logging")
        {
            telemetry_logging_seen = true;
            requested_telemetry_logging = value;
            if (!logging_level_set)
                parse_checked(parse_bool(value, telemetry_logging), key);
        }
        else if (key == "shift_logging")
        {
            shift_logging_seen = true;
            requested_shift_logging = value;
            if (!logging_level_set)
                parse_checked(parse_bool(value, shift_logging), key);
        }
        else if (key != "telemetry_logging" && key != "shift_logging")
        {
            char message[192];
            std::snprintf(message, sizeof(message),
                "EcoDrive: ecodrive.cfg line %zu: unknown setting '%s' ignored.",
                line_number, key.c_str());
            write_log(log, message);
        }
    }

    if (stream.bad() || parse_error)
    {
        *this = previous;
        if (stream.bad())
            write_log(log, "EcoDrive: config read failed before end of file; keeping current settings");
        else
            write_log(log, "EcoDrive: config reload rejected because at least one setting was invalid; keeping current settings.");
        return false;
    }

    // Preserve existing user configs while preferring the new, explicit key
    // whenever both names are present.
    if (!in_gear_coasting_setting_seen && legacy_neutral_coasting_seen)
        in_gear_coasting_enabled = legacy_neutral_coasting_value;

    const auto report_adjustment = [&](const char* key, double requested,
                                        double effective, const char* reason)
    {
        if (requested == effective)
            return;
        char message[256]{};
        std::snprintf(message, sizeof(message),
            "EcoDrive config: %s requested %.3f, effective %.3f (%s).",
            key, requested, effective, reason);
        write_log(log, message);
    };
    const auto clamp_float = [&](const char* key, float& setting,
                                 float minimum, float maximum)
    {
        const float requested = setting;
        setting = std::clamp(setting, minimum, maximum);
        report_adjustment(key, requested, setting, "outside supported range");
    };
    const auto clamp_int = [&](const char* key, int& setting,
                               int minimum, int maximum)
    {
        const int requested = setting;
        setting = std::clamp(setting, minimum, maximum);
        report_adjustment(key, requested, setting, "outside supported range");
    };
    const auto clamp_unsigned = [&](const char* key, unsigned& setting,
                                     unsigned minimum, unsigned maximum)
    {
        const unsigned requested = setting;
        setting = std::clamp(setting, minimum, maximum);
        report_adjustment(key, requested, setting, "outside supported range");
    };

    clamp_float("upshift_rpm", upshift_rpm, 800.0f, 2500.0f);
    clamp_float("downshift_rpm", downshift_rpm, 500.0f, 2000.0f);
    const float clamped_downshift_rpm = downshift_rpm;
    if (downshift_rpm >= upshift_rpm - 100.0f)
    {
        downshift_rpm = std::max(500.0f, upshift_rpm - 150.0f);
        if (downshift_rpm != clamped_downshift_rpm)
        {
            char message[192];
            std::snprintf(
                message, sizeof(message),
                "EcoDrive config: downshift_rpm %.0f adjusted to %.0f RPM to remain below upshift_rpm %.0f.",
                clamped_downshift_rpm, downshift_rpm, upshift_rpm);
            write_log(log, message);
        }
    }

    clamp_float("min_upshift_throttle", min_upshift_throttle, 0.01f, 1.0f);
    clamp_float("high_throttle_upshift_throttle", high_throttle_upshift_throttle, 0.10f, 1.0f);
    clamp_float("high_throttle_upshift_rpm", high_throttle_upshift_rpm, 1200.0f, 2000.0f);
    clamp_float("skip_upshift_rpm", skip_upshift_rpm, 0.0f, 2200.0f);
    clamp_float("skip_upshift_max_cargo_kg", skip_upshift_max_cargo_kg, 0.0f, 100000.0f);
    clamp_float("restore_throttle", restore_throttle, 0.01f, 1.0f);
    clamp_float("cruise_sailing_max_overspeed_mps", cruise_sailing_max_overspeed_mps, 0.0f, 20.0f);
    clamp_float("cruise_sailing_speed_limit_margin_mps", cruise_sailing_speed_limit_margin_mps, 0.0f, 20.0f);
    clamp_unsigned("cruise_sailing_exit_debounce_updates", cruise_sailing_exit_debounce_updates, 1u, 300u);
    clamp_int("max_forward_gear", max_forward_gear, 1, 32);
    clamp_int("takeoff_gear", takeoff_gear, 1, 8);
    clamp_int("multi_upshift_max_gear", multi_upshift_max_gear, 1, 32);
    clamp_unsigned("coast_downshift_gears", coast_downshift_gears, 1u, 3u);
    clamp_unsigned("restore_wait_updates", restore_wait_updates, 1u, 100u);
    clamp_unsigned("coast_zero_throttle_delay_updates", coast_zero_throttle_delay_updates, 5u, 300u);
    clamp_unsigned("automatic_shift_cooldown_ms", automatic_shift_cooldown_ms, 50u, 5000u);
    clamp_float("hillclimb_throttle_threshold", hillclimb_throttle_threshold, 0.10f, 1.0f);
    clamp_float("hillclimb_rpm_threshold", hillclimb_rpm_threshold, 600.0f, 2200.0f);
    clamp_float("load_downshift_rpm", load_downshift_rpm, 500.0f, 2000.0f);
    clamp_float("cruise_economy_min_rpm", cruise_economy_min_rpm, 950.0f, 1200.0f);
    clamp_float("brake_downshift_threshold", brake_downshift_threshold, 0.05f, 1.0f);
    clamp_float("brake_automatic_handoff_threshold", brake_automatic_handoff_threshold, 0.30f, 1.0f);
    clamp_unsigned("trip_summary_interval_minutes", trip_summary_interval_minutes, 0u, 120u);
    clamp_unsigned("telemetry_trace_max_file_mb", telemetry_trace_max_file_mb, 1u, 64u);

    if (logging_level_set)
    {
        if (telemetry_logging_seen)
        {
            char message[256]{};
            std::snprintf(message, sizeof(message),
                "EcoDrive config: telemetry_logging requested '%s', effective %s (logging_level=%s takes precedence).",
                requested_telemetry_logging.c_str(),
                telemetry_logging ? "true" : "false", effective_logging_level.c_str());
            write_log(log, message);
        }
        if (shift_logging_seen)
        {
            char message[256]{};
            std::snprintf(message, sizeof(message),
                "EcoDrive config: shift_logging requested '%s', effective %s (logging_level=%s takes precedence).",
                requested_shift_logging.c_str(),
                shift_logging ? "true" : "false", effective_logging_level.c_str());
            write_log(log, message);
        }
    }

    char message[512]{};
    std::snprintf(
        message, sizeof(message),
        "EcoDrive: config loaded | upshift %.0f | downshift %.0f | cruise economy floor %.0f | in-gear coast: %s (%u gears) | cruise sailing: %s | multi-up: %s | grade: %s | retarder: %s | load-adapt: %s",
        upshift_rpm, downshift_rpm, cruise_economy_min_rpm,
        in_gear_coasting_enabled ? "ON" : "OFF", coast_downshift_gears,
        cruise_sailing_enabled ? "ON" : "OFF",
        multi_upshift_enabled ? "ON" : "OFF",
        grade_detection_enabled ? "ON" : "OFF",
        retarder_downshift_enabled ? "ON" : "OFF",
        load_adaptive_shifting_enabled ? "ON" : "OFF");
    write_log(log, message);
    return true;
}
}


