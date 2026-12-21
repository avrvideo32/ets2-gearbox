#include "config.h"

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <regex>
#include <sstream>
#include <string>
#include <vector>

#ifndef ECODRIVE_SOURCE_DIR
#error "ECODRIVE_SOURCE_DIR must point to the repository source tree"
#endif

namespace
{
struct Setting
{
    const char* key;
    std::function<double(const ecodrive::Config&)> value;
    bool boolean = false;
    bool unsigned_value = false;
};

std::string trim(std::string value)
{
    const std::size_t first = value.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) return {};
    const std::size_t last = value.find_last_not_of(" \t\r\n");
    return value.substr(first, last - first + 1);
}

std::vector<std::string> split_columns(const std::string& line)
{
    std::vector<std::string> columns;
    std::size_t start = 0;
    for (;;)
    {
        const std::size_t separator = line.find('|', start);
        if (separator == std::string::npos)
        {
            columns.push_back(trim(line.substr(start)));
            break;
        }
        columns.push_back(trim(line.substr(start, separator - start)));
        start = separator + 1;
    }
    return columns;
}

bool near(double left, double right)
{
    return std::fabs(left - right) <= 0.0001 * (1.0 + std::fabs(right));
}

bool load_probe(const Setting& setting, const char* value, double& effective)
{
    ecodrive::Config config;
    std::ostringstream input;
    if (std::string(setting.key) == "downshift_rpm")
        input << "upshift_rpm=2500\n";
    input << setting.key << '=' << value << '\n';
    std::istringstream stream(input.str());
    if (!config.load_from_stream(stream)) return false;
    effective = setting.value(config);
    return true;
}

bool check_documentation_row(
    const std::vector<std::string>& lines,
    const Setting& setting,
    const ecodrive::Config& defaults)
{
    const char tick = static_cast<char>(96);
    const std::string key_token = std::string(1, tick) + setting.key + tick;
    std::string matched;
    bool found = false;
    for (const std::string& line : lines)
    {
        const auto columns = split_columns(line);
        if (columns.size() >= 4 && columns[1] == key_token)
        {
            matched = line;
            found = true;
            break;
        }
    }

    if (!found)
    {
        std::cerr << "Missing configuration documentation row for " << setting.key << '\n';
        return false;
    }

    const auto columns = split_columns(matched);
    std::string documented_default = trim(columns[2]);
    const std::string documented_range = trim(columns[3]);
    if (documented_default.size() >= 2 && documented_default.front() == '`' &&
        documented_default.back() == '`')
        documented_default = documented_default.substr(1, documented_default.size() - 2);
    const double actual_default = setting.value(defaults);

    if (setting.boolean)
    {
        const std::string expected = actual_default != 0.0 ? "true" : "false";
        if (documented_default != expected || documented_range != "Boolean")
        {
            std::cerr << setting.key << " boolean default/range differs: docs="
                      << documented_default << " / " << documented_range
                      << ", code=" << expected << " / Boolean\n";
            return false;
        }
        return true;
    }

    char* default_end = nullptr;
    const double parsed_default = std::strtod(documented_default.c_str(), &default_end);
    if (default_end == documented_default.c_str() ||
        !trim(default_end ? default_end : "").empty() ||
        !near(parsed_default, actual_default))
    {
        std::cerr << setting.key << " default differs: docs=" << documented_default
                  << ", code=" << actual_default << '\n';
        return false;
    }

    double minimum = 0.0;
    double maximum = 0.0;
    if (!load_probe(setting, setting.unsigned_value ? "0" : "-1000000", minimum) ||
        !load_probe(setting, "1000000", maximum))
    {
        std::cerr << "Could not probe supported range for " << setting.key << '\n';
        return false;
    }

    static const std::regex number_pattern(R"([-+]?[0-9]*\.?[0-9]+)");
    std::vector<double> documented_bounds;
    for (std::sregex_iterator it(documented_range.begin(), documented_range.end(), number_pattern), end;
         it != end; ++it)
        documented_bounds.push_back(std::stod(it->str()));

    if (documented_bounds.size() < 2 ||
        !near(documented_bounds[0], minimum) ||
        !near(documented_bounds[1], maximum))
    {
        std::cerr << setting.key << " range differs: docs='" << documented_range
                  << "', parser=[" << minimum << ", " << maximum << "]\n";
        return false;
    }
    return true;
}
} // namespace

int main()
{
    const ecodrive::Config defaults;
    const std::vector<Setting> settings = {
        {"upshift_rpm", [](const auto& c) { return c.upshift_rpm; }},
        {"downshift_rpm", [](const auto& c) { return c.downshift_rpm; }},
        {"min_upshift_throttle", [](const auto& c) { return c.min_upshift_throttle; }},
        {"high_throttle_upshift_enabled", [](const auto& c) { return c.high_throttle_upshift_enabled ? 1.0 : 0.0; }, true},
        {"high_throttle_upshift_throttle", [](const auto& c) { return c.high_throttle_upshift_throttle; }},
        {"high_throttle_upshift_rpm", [](const auto& c) { return c.high_throttle_upshift_rpm; }},
        {"automatic_shift_cooldown_ms", [](const auto& c) { return c.automatic_shift_cooldown_ms; }, false, true},
        {"max_forward_gear", [](const auto& c) { return c.max_forward_gear; }},
        {"takeoff_gear", [](const auto& c) { return c.takeoff_gear; }},
        {"multi_upshift_enabled", [](const auto& c) { return c.multi_upshift_enabled ? 1.0 : 0.0; }, true},
        {"multi_upshift_max_gear", [](const auto& c) { return c.multi_upshift_max_gear; }},
        {"skip_upshift_rpm", [](const auto& c) { return c.skip_upshift_rpm; }},
        {"skip_upshift_max_cargo_kg", [](const auto& c) { return c.skip_upshift_max_cargo_kg; }},
        {"cruise_sailing_enabled", [](const auto& c) { return c.cruise_sailing_enabled ? 1.0 : 0.0; }, true},
        {"cruise_sailing_max_overspeed_mps", [](const auto& c) { return c.cruise_sailing_max_overspeed_mps; }},
        {"cruise_sailing_speed_limit_margin_mps", [](const auto& c) { return c.cruise_sailing_speed_limit_margin_mps; }},
        {"cruise_sailing_exit_on_brake", [](const auto& c) { return c.cruise_sailing_exit_on_brake ? 1.0 : 0.0; }, true},
        {"cruise_sailing_exit_on_retarder", [](const auto& c) { return c.cruise_sailing_exit_on_retarder ? 1.0 : 0.0; }, true},
        {"cruise_sailing_exit_debounce_updates", [](const auto& c) { return c.cruise_sailing_exit_debounce_updates; }, false, true},
        {"cruise_sailing_resume_cruise_after_demand", [](const auto& c) { return c.cruise_sailing_resume_cruise_after_demand ? 1.0 : 0.0; }, true},
        {"in_gear_coasting_enabled", [](const auto& c) { return c.in_gear_coasting_enabled ? 1.0 : 0.0; }, true},
        {"coast_downshift_gears", [](const auto& c) { return c.coast_downshift_gears; }, false, true},
        {"coast_zero_throttle_delay_updates", [](const auto& c) { return c.coast_zero_throttle_delay_updates; }, false, true},
        {"restore_throttle", [](const auto& c) { return c.restore_throttle; }},
        {"restore_wait_updates", [](const auto& c) { return c.restore_wait_updates; }, false, true},
        {"hillclimb_downshift_enabled", [](const auto& c) { return c.hillclimb_downshift_enabled ? 1.0 : 0.0; }, true},
        {"hillclimb_throttle_threshold", [](const auto& c) { return c.hillclimb_throttle_threshold; }},
        {"hillclimb_rpm_threshold", [](const auto& c) { return c.hillclimb_rpm_threshold; }},
        {"load_downshift_rpm", [](const auto& c) { return c.load_downshift_rpm; }},
        {"cruise_economy_enabled", [](const auto& c) { return c.cruise_economy_enabled ? 1.0 : 0.0; }, true},
        {"cruise_economy_min_rpm", [](const auto& c) { return c.cruise_economy_min_rpm; }},
        {"adaptive_learning_enabled", [](const auto& c) { return c.adaptive_learning_enabled ? 1.0 : 0.0; }, true},
        {"brake_downshift_enabled", [](const auto& c) { return c.brake_downshift_enabled ? 1.0 : 0.0; }, true},
        {"brake_downshift_threshold", [](const auto& c) { return c.brake_downshift_threshold; }},
        {"brake_automatic_handoff_enabled", [](const auto& c) { return c.brake_automatic_handoff_enabled ? 1.0 : 0.0; }, true},
        {"brake_automatic_handoff_threshold", [](const auto& c) { return c.brake_automatic_handoff_threshold; }},
        {"grade_detection_enabled", [](const auto& c) { return c.grade_detection_enabled ? 1.0 : 0.0; }, true},
        {"retarder_downshift_enabled", [](const auto& c) { return c.retarder_downshift_enabled ? 1.0 : 0.0; }, true},
        {"load_adaptive_shifting_enabled", [](const auto& c) { return c.load_adaptive_shifting_enabled ? 1.0 : 0.0; }, true},
        {"speed_limit_awareness_enabled", [](const auto& c) { return c.speed_limit_awareness_enabled ? 1.0 : 0.0; }, true},
        {"telemetry_logging", [](const auto& c) { return c.telemetry_logging ? 1.0 : 0.0; }, true},
        {"shift_logging", [](const auto& c) { return c.shift_logging ? 1.0 : 0.0; }, true},
        {"trip_summary_interval_minutes", [](const auto& c) { return c.trip_summary_interval_minutes; }, false, true},
        {"telemetry_trace_enabled", [](const auto& c) { return c.telemetry_trace_enabled ? 1.0 : 0.0; }, true},
        {"telemetry_trace_max_file_mb", [](const auto& c) { return c.telemetry_trace_max_file_mb; }, false, true},
    };

    const std::string path =
        std::string(ECODRIVE_SOURCE_DIR) + "/docs/CONFIGURATION.md";
    std::ifstream input(path);
    if (!input)
    {
        std::cerr << "Could not open configuration reference: " << path << '\n';
        return 1;
    }

    std::vector<std::string> lines;
    std::string line;
    std::ostringstream documentation;
    while (std::getline(input, line))
    {
        lines.push_back(line);
        documentation << line << '\n';
    }

    unsigned failures = 0;
    for (const Setting& setting : settings)
        if (!check_documentation_row(lines, setting, defaults)) ++failures;

    const auto read_source = [](const std::string& relative_path)
    {
        std::ifstream file(std::string(ECODRIVE_SOURCE_DIR) + "/" + relative_path);
        std::ostringstream contents;
        contents << file.rdbuf();
        return file ? contents.str() : std::string{};
    };
    const auto read_constant = [](const std::string& source, const std::string& name, double& value)
    {
        const std::regex pattern(name + R"(\s*=\s*([0-9]+(?:\.[0-9]+)?)f)");
        std::smatch match;
        if (!std::regex_search(source, match, pattern)) return false;
        value = std::stod(match[1].str());
        return true;
    };
    const auto format_number_pattern = [](double value)
    {
        std::ostringstream formatted;
        formatted << std::setprecision(6) << value;
        std::string pattern = formatted.str();
        const std::size_t decimal = pattern.find('.');
        if (decimal != std::string::npos)
            pattern.replace(decimal, 1, R"(\.)");
        else
            pattern += R"((?:\.0+)?)";
        return pattern;
    };

    const std::string coasting_source = read_source("src/coasting_controller.cpp");
    const std::string coasting_header = read_source("src/coasting_controller.h");
    const std::string docs = documentation.str();
    double minimum_speed = 0.0;
    double minimum_overspeed = 0.0;
    double maximum_overspeed = 0.0;
    if (!read_constant(coasting_source, "MIN_SAILING_SPEED_MPS", minimum_speed) ||
        !read_constant(coasting_header, "CRUISE_SAILING_MIN_ENTRY_OVERSPEED_MPS", minimum_overspeed) ||
        !read_constant(coasting_header, "CRUISE_SAILING_MAX_ENTRY_OVERSPEED_MPS", maximum_overspeed))
    {
        std::cerr << "Could not read cruise-sailing thresholds from the controller\n";
        ++failures;
    }
    else
    {
        const std::regex speed_phrase(
            "at least " + format_number_pattern(minimum_speed) + R"(\s+m/s)");
        const std::regex overspeed_phrase(
            format_number_pattern(minimum_overspeed) + "–" +
            format_number_pattern(maximum_overspeed) + R"(\s+m/s)");
        if (!std::regex_search(docs, speed_phrase))
        {
            std::cerr << "Cruise-sailing minimum speed differs from documentation: "
                      << minimum_speed << " m/s\n";
            ++failures;
        }
        if (!std::regex_search(docs, overspeed_phrase))
        {
            std::cerr << "Cruise-sailing entry overspeed differs from documentation: "
                      << minimum_overspeed << "–" << maximum_overspeed << " m/s\n";
            ++failures;
        }
    }

    if (docs.find("`truck_knowledge_report_request`") == std::string::npos ||
        docs.find("`truck_knowledge_export_request`") == std::string::npos ||
        docs.find("`truck_knowledge_reset_request`") == std::string::npos)
    {
        std::cerr << "Missing truck knowledge report/export/reset counter documentation\n";
        ++failures;
    }
    ecodrive::Config report_request_config;
    std::istringstream report_request_input(
        "truck_knowledge_report_request=42\n"
        "truck_knowledge_export_request=43\n"
        "truck_knowledge_reset_request=44\n");
    if (!report_request_config.load_from_stream(report_request_input) ||
        report_request_config.truck_knowledge_report_request != 42u ||
        report_request_config.truck_knowledge_export_request != 43u ||
        report_request_config.truck_knowledge_reset_request != 44u)
    {
        std::cerr << "Truck knowledge action counters did not parse\n";
        ++failures;
    }
    ecodrive::Config overflow_request_config;
    std::istringstream overflow_request_input(
        "truck_knowledge_report_request=4294967296\n"
        "truck_knowledge_export_request=4294967296\n"
        "truck_knowledge_reset_request=4294967296\n");
    if (overflow_request_config.load_from_stream(overflow_request_input) ||
        overflow_request_config.truck_knowledge_report_request != 0u ||
        overflow_request_config.truck_knowledge_export_request != 0u ||
        overflow_request_config.truck_knowledge_reset_request != 0u)
    {
        std::cerr << "Overflowing truck knowledge action counter was not rejected\n";
        ++failures;
    }

    if (failures != 0)
    {
        std::cerr << failures << " configuration documentation check(s) failed\n";
        return 1;
    }

    std::cout << "[config-docs] " << settings.size()
              << " documented defaults/parser ranges, cruise-sailing thresholds and report-counter parsing match the implementation\n";
    return 0;
}
