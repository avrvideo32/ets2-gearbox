#include "trace_reader.h"
#include "file_path_utils.h"

#include <algorithm>
#include <cmath>
#include <locale>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <sstream>
#include <string_view>
#include <utility>

namespace ecodrive
{
namespace
{

struct JsonValue
{
    enum class Kind { null_value, boolean, number, string, array, object };
    Kind kind = Kind::null_value;
    bool boolean = false;
    double number = 0.0;
    std::string string;
    std::vector<JsonValue> array;
    std::map<std::string, JsonValue> object;
};

class JsonParser
{
public:
    explicit JsonParser(std::string_view input) : input_(input) {}

    bool parse(JsonValue& value, std::string& error)
    {
        if (!parse_value(value, 0, error))
            return false;
        skip_whitespace();
        if (position_ != input_.size())
            return fail(error, "unexpected trailing characters");
        return true;
    }

private:
    bool fail(std::string& error, const char* message) const
    {
        error = message;
        return false;
    }

    void skip_whitespace()
    {
        while (position_ < input_.size())
        {
            const char ch = input_[position_];
            if (ch != ' ' && ch != '\t' && ch != '\r' && ch != '\n')
                break;
            ++position_;
        }
    }

    static void append_utf8(std::string& output, std::uint32_t codepoint)
    {
        if (codepoint <= 0x7f)
            output.push_back(static_cast<char>(codepoint));
        else if (codepoint <= 0x7ff)
        {
            output.push_back(static_cast<char>(0xc0 | (codepoint >> 6)));
            output.push_back(static_cast<char>(0x80 | (codepoint & 0x3f)));
        }
        else if (codepoint <= 0xffff)
        {
            output.push_back(static_cast<char>(0xe0 | (codepoint >> 12)));
            output.push_back(static_cast<char>(0x80 | ((codepoint >> 6) & 0x3f)));
            output.push_back(static_cast<char>(0x80 | (codepoint & 0x3f)));
        }
        else
        {
            output.push_back(static_cast<char>(0xf0 | (codepoint >> 18)));
            output.push_back(static_cast<char>(0x80 | ((codepoint >> 12) & 0x3f)));
            output.push_back(static_cast<char>(0x80 | ((codepoint >> 6) & 0x3f)));
            output.push_back(static_cast<char>(0x80 | (codepoint & 0x3f)));
        }
    }

    bool parse_hex4(std::uint32_t& value, std::string& error)
    {
        if (input_.size() - position_ < 4)
            return fail(error, "incomplete Unicode escape");
        value = 0;
        for (unsigned i = 0; i < 4; ++i)
        {
            const char ch = input_[position_++];
            value <<= 4;
            if (ch >= '0' && ch <= '9') value |= static_cast<std::uint32_t>(ch - '0');
            else if (ch >= 'a' && ch <= 'f') value |= static_cast<std::uint32_t>(ch - 'a' + 10);
            else if (ch >= 'A' && ch <= 'F') value |= static_cast<std::uint32_t>(ch - 'A' + 10);
            else return fail(error, "invalid Unicode escape");
        }
        return true;
    }

    bool parse_string(std::string& output, std::string& error)
    {
        if (position_ >= input_.size() || input_[position_] != '"')
            return fail(error, "expected string");
        ++position_;
        output.clear();

        while (position_ < input_.size())
        {
            const unsigned char ch = static_cast<unsigned char>(input_[position_++]);
            if (ch == '"')
                return true;
            if (ch < 0x20)
                return fail(error, "unescaped control character in string");
            if (ch != '\\')
            {
                output.push_back(static_cast<char>(ch));
                continue;
            }

            if (position_ >= input_.size())
                return fail(error, "incomplete string escape");
            const char escaped = input_[position_++];
            switch (escaped)
            {
            case '"': output.push_back('"'); break;
            case '\\': output.push_back('\\'); break;
            case '/': output.push_back('/'); break;
            case 'b': output.push_back('\b'); break;
            case 'f': output.push_back('\f'); break;
            case 'n': output.push_back('\n'); break;
            case 'r': output.push_back('\r'); break;
            case 't': output.push_back('\t'); break;
            case 'u':
            {
                std::uint32_t codepoint = 0;
                if (!parse_hex4(codepoint, error))
                    return false;
                if (codepoint >= 0xd800 && codepoint <= 0xdbff)
                {
                    if (input_.size() - position_ < 6 ||
                        input_[position_] != '\\' || input_[position_ + 1] != 'u')
                        return fail(error, "unpaired high surrogate");
                    position_ += 2;
                    std::uint32_t low = 0;
                    if (!parse_hex4(low, error))
                        return false;
                    if (low < 0xdc00 || low > 0xdfff)
                        return fail(error, "invalid low surrogate");
                    codepoint = 0x10000 + ((codepoint - 0xd800) << 10) + (low - 0xdc00);
                }
                else if (codepoint >= 0xdc00 && codepoint <= 0xdfff)
                    return fail(error, "unpaired low surrogate");
                append_utf8(output, codepoint);
                break;
            }
            default:
                return fail(error, "invalid string escape");
            }
        }
        return fail(error, "unterminated string");
    }

    bool parse_number(JsonValue& value, std::string& error)
    {
        const std::size_t start = position_;
        if (position_ < input_.size() && input_[position_] == '-')
            ++position_;
        if (position_ >= input_.size())
            return fail(error, "incomplete number");

        if (input_[position_] == '0')
            ++position_;
        else
        {
            if (input_[position_] < '1' || input_[position_] > '9')
                return fail(error, "invalid number");
            while (position_ < input_.size() &&
                   input_[position_] >= '0' && input_[position_] <= '9')
                ++position_;
        }

        if (position_ < input_.size() && input_[position_] == '.')
        {
            ++position_;
            const std::size_t fraction_start = position_;
            while (position_ < input_.size() &&
                   input_[position_] >= '0' && input_[position_] <= '9')
                ++position_;
            if (fraction_start == position_)
                return fail(error, "fraction has no digits");
        }

        if (position_ < input_.size() &&
            (input_[position_] == 'e' || input_[position_] == 'E'))
        {
            ++position_;
            if (position_ < input_.size() &&
                (input_[position_] == '+' || input_[position_] == '-'))
                ++position_;
            const std::size_t exponent_start = position_;
            while (position_ < input_.size() &&
                   input_[position_] >= '0' && input_[position_] <= '9')
                ++position_;
            if (exponent_start == position_)
                return fail(error, "exponent has no digits");
        }

        const std::string token(input_.substr(start, position_ - start));
        std::istringstream number_stream(token);
        number_stream.imbue(std::locale::classic());
        double parsed = 0.0;
        number_stream >> parsed;
        if (!number_stream || number_stream.peek() != std::char_traits<char>::eof() ||
            !std::isfinite(parsed))
            return fail(error, "number is outside the finite numeric range");
        value.kind = JsonValue::Kind::number;
        value.number = parsed;
        return true;
    }

    bool parse_value(JsonValue& value, unsigned depth, std::string& error)
    {
        if (depth > 32)
            return fail(error, "maximum JSON nesting depth exceeded");
        skip_whitespace();
        if (position_ >= input_.size())
            return fail(error, "unexpected end of JSON");

        const char ch = input_[position_];
        if (ch == '"')
        {
            value.kind = JsonValue::Kind::string;
            return parse_string(value.string, error);
        }
        if (ch == '{')
        {
            ++position_;
            value.kind = JsonValue::Kind::object;
            skip_whitespace();
            if (position_ < input_.size() && input_[position_] == '}')
            {
                ++position_;
                return true;
            }
            for (;;)
            {
                skip_whitespace();
                std::string key;
                if (!parse_string(key, error))
                    return false;
                skip_whitespace();
                if (position_ >= input_.size() || input_[position_++] != ':')
                    return fail(error, "expected ':' after object key");
                JsonValue child;
                if (!parse_value(child, depth + 1, error))
                    return false;
                if (!value.object.emplace(std::move(key), std::move(child)).second)
                    return fail(error, "duplicate object key");
                skip_whitespace();
                if (position_ >= input_.size())
                    return fail(error, "unterminated object");
                const char delimiter = input_[position_++];
                if (delimiter == '}')
                    return true;
                if (delimiter != ',')
                    return fail(error, "expected ',' or '}' in object");
            }
        }
        if (ch == '[')
        {
            ++position_;
            value.kind = JsonValue::Kind::array;
            skip_whitespace();
            if (position_ < input_.size() && input_[position_] == ']')
            {
                ++position_;
                return true;
            }
            for (;;)
            {
                JsonValue child;
                if (!parse_value(child, depth + 1, error))
                    return false;
                value.array.push_back(std::move(child));
                skip_whitespace();
                if (position_ >= input_.size())
                    return fail(error, "unterminated array");
                const char delimiter = input_[position_++];
                if (delimiter == ']')
                    return true;
                if (delimiter != ',')
                    return fail(error, "expected ',' or ']' in array");
            }
        }
        if (input_.substr(position_, 4) == "true")
        {
            position_ += 4;
            value.kind = JsonValue::Kind::boolean;
            value.boolean = true;
            return true;
        }
        if (input_.substr(position_, 5) == "false")
        {
            position_ += 5;
            value.kind = JsonValue::Kind::boolean;
            value.boolean = false;
            return true;
        }
        if (input_.substr(position_, 4) == "null")
        {
            position_ += 4;
            value.kind = JsonValue::Kind::null_value;
            return true;
        }
        if (ch == '-' || (ch >= '0' && ch <= '9'))
            return parse_number(value, error);
        return fail(error, "unexpected JSON token");
    }

    std::string_view input_;
    std::size_t position_ = 0;
};

const JsonValue* member(
    const JsonValue& object,
    const char* key,
    std::string& error)
{
    if (object.kind != JsonValue::Kind::object)
    {
        error = "expected JSON object";
        return nullptr;
    }
    const auto found = object.object.find(key);
    if (found == object.object.end())
    {
        error = std::string("missing field '") + key + "'";
        return nullptr;
    }
    return &found->second;
}

bool read_string(
    const JsonValue& object, const char* key,
    std::string& result, std::string& error)
{
    const JsonValue* value = member(object, key, error);
    if (!value) return false;
    if (value->kind != JsonValue::Kind::string)
    {
        error = std::string("field '") + key + "' must be a string";
        return false;
    }
    result = value->string;
    return true;
}

bool read_optional_string(
    const JsonValue& object, const char* key,
    std::string& result, std::string& error)
{
    const auto found = object.object.find(key);
    if (found == object.object.end())
        return true;
    if (found->second.kind != JsonValue::Kind::string)
    {
        error = std::string("field '") + key + "' must be a string";
        return false;
    }
    result = found->second.string;
    return true;
}

bool read_bool(
    const JsonValue& object, const char* key,
    bool& result, std::string& error)
{
    const JsonValue* value = member(object, key, error);
    if (!value) return false;
    if (value->kind != JsonValue::Kind::boolean)
    {
        error = std::string("field '") + key + "' must be a boolean";
        return false;
    }
    result = value->boolean;
    return true;
}

bool read_bool_alias(
    const JsonValue& object, const char* key, const char* legacy_key,
    bool& result, std::string& error)
{
    auto found = object.object.find(key);
    if (found == object.object.end() && legacy_key)
        found = object.object.find(legacy_key);
    if (found == object.object.end())
    {
        error = std::string("missing field '") + key + "'";
        return false;
    }
    if (found->second.kind != JsonValue::Kind::boolean)
    {
        error = std::string("field '") + key + "' must be a boolean";
        return false;
    }
    result = found->second.boolean;
    return true;
}

bool read_number(
    const JsonValue& object, const char* key,
    double& result, std::string& error)
{
    const JsonValue* value = member(object, key, error);
    if (!value) return false;
    if (value->kind != JsonValue::Kind::number || !std::isfinite(value->number))
    {
        error = std::string("field '") + key + "' must be a finite number";
        return false;
    }
    result = value->number;
    return true;
}

bool read_float(
    const JsonValue& object, const char* key,
    float& result, std::string& error)
{
    double value = 0.0;
    if (!read_number(object, key, value, error))
        return false;
    if (value < -static_cast<double>(std::numeric_limits<float>::max()) ||
        value > static_cast<double>(std::numeric_limits<float>::max()))
    {
        error = std::string("field '") + key + "' is outside float range";
        return false;
    }
    result = static_cast<float>(value);
    return std::isfinite(result);
}

bool read_integer(
    const JsonValue& object, const char* key,
    int minimum, int maximum, int& result, std::string& error)
{
    double value = 0.0;
    if (!read_number(object, key, value, error))
        return false;
    if (std::floor(value) != value || value < minimum || value > maximum)
    {
        error = std::string("field '") + key + "' is outside its integer range";
        return false;
    }
    result = static_cast<int>(value);
    return true;
}

bool read_unsigned(
    const JsonValue& object, const char* key,
    std::uint64_t& result, std::string& error)
{
    double value = 0.0;
    if (!read_number(object, key, value, error))
        return false;
    // 2^64 is exactly representable as double; uint64_t max is not.
    // Reject that boundary rather than risk an out-of-range float conversion.
    if (std::floor(value) != value || value < 0.0 ||
        value >= 18446744073709551616.0)
    {
        error = std::string("field '") + key + "' must be a non-negative integer";
        return false;
    }
    result = static_cast<std::uint64_t>(value);
    return true;
}

bool read_object(
    const JsonValue& parent, const char* key,
    const JsonValue*& result, std::string& error)
{
    result = member(parent, key, error);
    if (!result) return false;
    if (result->kind != JsonValue::Kind::object)
    {
        error = std::string("field '") + key + "' must be an object";
        return false;
    }
    return true;
}

bool read_array(
    const JsonValue& parent, const char* key,
    const JsonValue*& result, std::string& error)
{
    result = member(parent, key, error);
    if (!result) return false;
    if (result->kind != JsonValue::Kind::array)
    {
        error = std::string("field '") + key + "' must be an array";
        return false;
    }
    return true;
}

bool parse_config(
    const JsonValue& object,
    Config& config,
    std::string& error)
{
#define READ_CFG_FLOAT(key) if (!read_float(object, #key, config.key, error)) return false
#define READ_CFG_INT(key) if (!read_integer(object, #key, -1000000, 1000000, config.key, error)) return false
#define READ_CFG_UINT(key) do { \
    std::uint64_t value = 0; \
    if (!read_unsigned(object, #key, value, error)) return false; \
    if (value > std::numeric_limits<unsigned>::max()) { \
        error = std::string("field '") + #key + "' exceeds unsigned range"; \
        return false; \
    } \
    config.key = static_cast<unsigned>(value); \
} while (false)
#define READ_CFG_BOOL(key) if (!read_bool(object, #key, config.key, error)) return false

    READ_CFG_FLOAT(upshift_rpm);
    READ_CFG_FLOAT(downshift_rpm);
    READ_CFG_FLOAT(min_upshift_throttle);
    READ_CFG_BOOL(high_throttle_upshift_enabled);
    READ_CFG_FLOAT(high_throttle_upshift_throttle);
    READ_CFG_FLOAT(high_throttle_upshift_rpm);
    READ_CFG_UINT(automatic_shift_cooldown_ms);
    READ_CFG_INT(max_forward_gear);
    READ_CFG_INT(takeoff_gear);
    READ_CFG_BOOL(multi_upshift_enabled);
    READ_CFG_INT(multi_upshift_max_gear);
    READ_CFG_FLOAT(skip_upshift_rpm);
    READ_CFG_FLOAT(skip_upshift_max_cargo_kg);
    READ_CFG_UINT(gearbox_mode_resync_request);
    READ_CFG_BOOL(in_gear_coasting_enabled);
    READ_CFG_BOOL(cruise_sailing_enabled);
    READ_CFG_UINT(coast_downshift_gears);
    READ_CFG_UINT(coast_zero_throttle_delay_updates);
    READ_CFG_FLOAT(restore_throttle);
    READ_CFG_UINT(restore_wait_updates);
    READ_CFG_BOOL(hillclimb_downshift_enabled);
    READ_CFG_FLOAT(hillclimb_throttle_threshold);
    READ_CFG_FLOAT(hillclimb_rpm_threshold);
    READ_CFG_FLOAT(load_downshift_rpm);
    READ_CFG_BOOL(cruise_economy_enabled);
    READ_CFG_FLOAT(cruise_economy_min_rpm);
    READ_CFG_BOOL(adaptive_learning_enabled);
    READ_CFG_BOOL(brake_downshift_enabled);
    READ_CFG_FLOAT(brake_downshift_threshold);
    READ_CFG_BOOL(grade_detection_enabled);
    READ_CFG_BOOL(retarder_downshift_enabled);
    READ_CFG_BOOL(load_adaptive_shifting_enabled);
    READ_CFG_BOOL(speed_limit_awareness_enabled);
    READ_CFG_BOOL(telemetry_logging);
    READ_CFG_BOOL(shift_logging);
    READ_CFG_UINT(trip_summary_interval_minutes);
    READ_CFG_BOOL(telemetry_trace_enabled);
    READ_CFG_UINT(telemetry_trace_max_file_mb);

    const auto has_config_field = [&object](const char* key)
    {
        return object.object.find(key) != object.object.end();
    };
    if (has_config_field("cruise_sailing_max_overspeed_mps") &&
        !read_float(object, "cruise_sailing_max_overspeed_mps", config.cruise_sailing_max_overspeed_mps, error)) return false;
    if (has_config_field("cruise_sailing_speed_limit_margin_mps") &&
        !read_float(object, "cruise_sailing_speed_limit_margin_mps", config.cruise_sailing_speed_limit_margin_mps, error)) return false;
    if (has_config_field("cruise_sailing_exit_on_brake") &&
        !read_bool(object, "cruise_sailing_exit_on_brake", config.cruise_sailing_exit_on_brake, error)) return false;
    if (has_config_field("cruise_sailing_exit_on_retarder") &&
        !read_bool(object, "cruise_sailing_exit_on_retarder", config.cruise_sailing_exit_on_retarder, error)) return false;
    if (has_config_field("cruise_sailing_exit_debounce_updates"))
    {
        std::uint64_t debounce_updates = 0;
        if (!read_unsigned(object, "cruise_sailing_exit_debounce_updates", debounce_updates, error) ||
            debounce_updates > std::numeric_limits<unsigned>::max())
        {
            if (error.empty()) error = "cruise_sailing_exit_debounce_updates exceeds unsigned range";
            return false;
        }
        config.cruise_sailing_exit_debounce_updates = static_cast<unsigned>(debounce_updates);
    }

#undef READ_CFG_FLOAT
#undef READ_CFG_INT
#undef READ_CFG_UINT
#undef READ_CFG_BOOL
    return true;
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

bool parse_frame(
    const JsonValue& root,
    TelemetryTraceFrame& frame,
    std::string& error)
{
    std::string type;
    if (!read_string(root, "type", type, error) || type != "frame")
    {
        error = "record type must be 'frame'";
        return false;
    }
    if (!read_unsigned(root, "frame", frame.frame_index, error) ||
        !read_string(root, "status", frame.status, error) ||
        !read_float(root, "elapsed_updates", frame.elapsed_updates, error) ||
        !read_float(root, "dt_seconds", frame.dt_seconds, error) ||
        !read_float(root, "previous_cruise_target_mps", frame.previous_cruise_target_mps, error) ||
        !read_bool(root, "throttle_active", frame.throttle_active, error) ||
        !read_bool(root, "minimum_gear_locked", frame.minimum_gear_locked, error) ||
        !read_integer(root, "selected_start_gear", 0, 32, frame.selected_start_gear, error))
        return false;

    const auto decision = root.object.find("decision");
    if (decision != root.object.end())
    {
        if (decision->second.kind != JsonValue::Kind::object ||
            !read_optional_string(decision->second, "shift_code",
                frame.shift_decision_code, error) ||
            !read_optional_string(decision->second, "skip_shift_rejection_code",
                frame.skip_shift_rejection_code, error) ||
            !read_optional_string(decision->second, "sailing_transition_code",
                frame.sailing_transition_code, error) ||
            !read_integer(decision->second, "sailing_phase_from", -1, 16,
                frame.sailing_phase_from, error) ||
            !read_integer(decision->second, "sailing_phase_to", -1, 16,
                frame.sailing_phase_to, error))
        {
            if (error.empty()) error = "decision must be an object";
            return false;
        }
    }

    if (frame.elapsed_updates < 0.0f || frame.elapsed_updates > 15.0f ||
        frame.dt_seconds < 0.0f || frame.dt_seconds > 60.0f)
    {
        error = "frame timing is outside the supported replay range";
        return false;
    }

    const JsonValue* truck = nullptr;
    if (!read_object(root, "truck", truck, error) ||
        !read_string(*truck, "id", frame.truck_id, error) ||
        !read_string(*truck, "brand", frame.truck_brand, error) ||
        !read_string(*truck, "name", frame.truck_name, error) ||
        !read_integer(*truck, "forward_gears", 0, 32, frame.forward_gears, error))
        return false;

    const JsonValue* ratios = nullptr;
    if (!read_array(*truck, "ratios", ratios, error) || ratios->array.size() > 32)
    {
        if (error.empty()) error = "truck.ratios has more than 32 entries";
        return false;
    }
    frame.forward_ratio_count = ratios->array.size();
    for (std::size_t i = 0; i < frame.forward_ratio_count; ++i)
    {
        if (ratios->array[i].kind != JsonValue::Kind::number ||
            !std::isfinite(ratios->array[i].number) ||
            std::fabs(ratios->array[i].number) > std::numeric_limits<float>::max())
        {
            error = "truck.ratios contains a non-finite or invalid entry";
            return false;
        }
        frame.forward_ratios[i] = static_cast<float>(ratios->array[i].number);
    }

#define READ_TRUCK_FLOAT(key) if (!read_float(*truck, #key, frame.key, error)) return false
#define READ_TRUCK_BOOL(key) if (!read_bool(*truck, #key, frame.key, error)) return false
#define READ_TRUCK_INT(key, minv, maxv) if (!read_integer(*truck, #key, minv, maxv, frame.key, error)) return false
#define READ_TRUCK_UINT(key) if (!read_unsigned(*truck, #key, frame.key, error)) return false
    READ_TRUCK_FLOAT(differential_ratio);
    READ_TRUCK_FLOAT(rpm_limit);
    READ_TRUCK_FLOAT(wheel_radius);
    READ_TRUCK_BOOL(wheel_radius_calibrated);
    READ_TRUCK_FLOAT(grade_percent);
    READ_TRUCK_FLOAT(cargo_mass_kg);
    READ_TRUCK_BOOL(has_job);
    READ_TRUCK_BOOL(motor_brake_active);
    READ_TRUCK_INT(retarder_level, 0, 5);
    READ_TRUCK_FLOAT(speed_limit_mps);
    READ_TRUCK_FLOAT(learned_upshift_rpm_bias);
    READ_TRUCK_FLOAT(borrowed_cruise_rpm_floor_nudge);
    READ_TRUCK_FLOAT(learned_load_downshift_rpm_bias);
    READ_TRUCK_FLOAT(learned_upshift_confidence);
    READ_TRUCK_FLOAT(learned_downshift_confidence);
    READ_TRUCK_UINT(learned_upshift_samples);
    READ_TRUCK_UINT(learned_downshift_samples);
#undef READ_TRUCK_FLOAT
#undef READ_TRUCK_BOOL
#undef READ_TRUCK_INT
#undef READ_TRUCK_UINT

    const JsonValue* telemetry = nullptr;
    if (!read_object(root, "telemetry", telemetry, error))
        return false;
#define READ_TLM_FLOAT(key) if (!read_float(*telemetry, #key, frame.key, error)) return false
#define READ_TLM_INT(key, minv, maxv) if (!read_integer(*telemetry, #key, minv, maxv, frame.key, error)) return false
#define READ_TLM_UINT(key) if (!read_unsigned(*telemetry, #key, frame.key, error)) return false
    READ_TLM_FLOAT(rpm);
    READ_TLM_FLOAT(speed_mps);
    READ_TLM_FLOAT(speed_delta_mps);
    READ_TLM_FLOAT(effective_throttle);
    READ_TLM_FLOAT(driver_throttle);
    READ_TLM_FLOAT(brake);
    READ_TLM_FLOAT(effective_clutch);
    READ_TLM_FLOAT(driver_clutch);
    READ_TLM_FLOAT(cruise_target_mps);
    READ_TLM_FLOAT(fuel_litres);
    READ_TLM_FLOAT(longitudinal_acceleration_mps2);
    READ_TLM_INT(gear, -1, 32);
    READ_TLM_INT(previous_gear, -1, 32);
    READ_TLM_INT(minimum_gear, 1, 32);
    READ_TLM_INT(maximum_gear, 1, 32);
    READ_TLM_FLOAT(throttle_active_updates);
    READ_TLM_FLOAT(throttle_inactive_updates);
    READ_TLM_UINT(clutch_sample_sequence);
#undef READ_TLM_FLOAT
#undef READ_TLM_INT
#undef READ_TLM_UINT

    const JsonValue* availability = nullptr;
    if (!read_object(root, "availability", availability, error))
        return false;
#define READ_AVAIL(key, legacy) if (!read_bool_alias(*availability, #key, legacy, frame.key, error)) return false
    READ_AVAIL(driver_throttle_available, "driver_throttle");
    READ_AVAIL(driver_clutch_available, "driver_clutch");
    READ_AVAIL(fuel_available, "fuel");
    READ_AVAIL(acceleration_available, "acceleration");
    READ_AVAIL(cruise_available, "cruise");
    READ_AVAIL(speed_limit_available, "speed_limit");
    READ_AVAIL(grade_available, "grade");
    READ_AVAIL(retarder_available, "retarder");
    READ_AVAIL(motor_brake_available, "motor_brake");
    READ_AVAIL(truck_configuration_complete, nullptr);
    READ_AVAIL(input_device_active, nullptr);
#undef READ_AVAIL

    const JsonValue* freshness = nullptr;
    if (!read_object(root, "freshness", freshness, error))
        return false;
#define READ_FRESH(key, target) if (!read_bool(*freshness, key, frame.target, error)) return false
    READ_FRESH("rpm", rpm_fresh);
    READ_FRESH("speed", speed_fresh);
    READ_FRESH("effective_throttle", effective_throttle_fresh);
    READ_FRESH("driver_throttle", driver_throttle_fresh);
    READ_FRESH("brake", brake_fresh);
    READ_FRESH("driver_clutch", driver_clutch_fresh);
    READ_FRESH("effective_clutch", effective_clutch_fresh);
    READ_FRESH("gear", gear_fresh);
    READ_FRESH("fuel", fuel_fresh);
    READ_FRESH("acceleration", acceleration_fresh);
    READ_FRESH("cruise", cruise_fresh);
    READ_FRESH("speed_limit", speed_limit_fresh);
    READ_FRESH("grade", grade_fresh);
    READ_FRESH("retarder", retarder_fresh);
    READ_FRESH("motor_brake", motor_brake_fresh);
    READ_FRESH("required_ready", required_telemetry_ready);
#undef READ_FRESH

    const JsonValue* control = nullptr;
    if (!read_object(root, "control", control, error))
        return false;
#define READ_CTL_BOOL(key) if (!read_bool(*control, #key, frame.key, error)) return false
#define READ_CTL_INT(key, minv, maxv) if (!read_integer(*control, #key, minv, maxv, frame.key, error)) return false
#define READ_CTL_FLOAT(key) if (!read_float(*control, #key, frame.key, error)) return false
#define READ_CTL_UINT(key) if (!read_unsigned(*control, #key, frame.key, error)) return false
    READ_CTL_BOOL(shift_in_progress);
    READ_CTL_INT(requested_gear, -1, 32);
    READ_CTL_INT(shift_purpose, 0, 32);
    READ_CTL_FLOAT(shift_wait_updates);
    READ_CTL_FLOAT(post_shift_drive_grace_updates);
    READ_CTL_BOOL(brake_active);
    READ_CTL_BOOL(multi_shift_active);
    READ_CTL_INT(multi_shift_start_gear, -1, 32);
    READ_CTL_BOOL(in_gear_coasting);
    READ_CTL_INT(coast_target_gear, -1, 32);
    READ_CTL_BOOL(cruise_sailing);
    READ_CTL_BOOL(cruise_sailing_pending);
    READ_CTL_BOOL(restore_in_progress);
    READ_CTL_BOOL(automatic_gearbox_handoff);
    READ_CTL_BOOL(post_neutral_recovery);
    READ_CTL_INT(remembered_gear, -1, 32);
    READ_CTL_FLOAT(remembered_cruise_speed_mps);
    READ_CTL_INT(restore_target_gear, -1, 32);
    READ_CTL_INT(pending_command, 0, 6);
    READ_CTL_INT(priority_gear_command, 0, 6);
    READ_CTL_BOOL(gearbox_mode_toggle_pending);
    READ_CTL_BOOL(gear_drive_pending);
    READ_CTL_BOOL(clutch_hold_requested);
    READ_CTL_BOOL(cruise_resume_pending);
    READ_CTL_UINT(gearbox_mode_toggle_press_count);
    READ_CTL_UINT(gear_drive_press_count);
    READ_CTL_UINT(inactivity_generation);
#undef READ_CTL_BOOL
#undef READ_CTL_INT
#undef READ_CTL_FLOAT
#undef READ_CTL_UINT

    const JsonValue* config = nullptr;
    if (!read_object(root, "config", config, error) ||
        !parse_config(*config, frame.config, error))
        return false;

    const JsonValue* events = nullptr;
    if (!read_array(root, "input_events", events, error) || events->array.size() > frame.input_events.size())
    {
        if (error.empty()) error = "input_events exceeds the fixed trace event capacity";
        return false;
    }
    frame.input_event_count = events->array.size();
    std::uint64_t last_sequence = 0;
    for (std::size_t i = 0; i < frame.input_event_count; ++i)
    {
        const JsonValue& event = events->array[i];
        std::uint64_t sequence = 0;
        std::uint64_t index = 0;
        std::string name;
        bool pressed = false;
        if (!read_unsigned(event, "sequence", sequence, error) ||
            !read_unsigned(event, "index", index, error) || index >= 7 ||
            !read_string(event, "name", name, error) ||
            !read_bool(event, "pressed", pressed, error))
        {
            if (error.empty()) error = "input event contains an invalid input index";
            return false;
        }
        if (sequence == 0 || (i > 0 && sequence <= last_sequence) ||
            name != input_name(static_cast<unsigned>(index)))
        {
            error = "input event sequence or semantic input name is inconsistent";
            return false;
        }
        last_sequence = sequence;
        frame.input_events[i] = {
            sequence, static_cast<unsigned>(index), pressed
        };
    }
    if (!read_unsigned(root, "dropped_input_events", frame.dropped_input_events, error))
        return false;

    if (frame.forward_gears > 0 &&
        frame.forward_ratio_count > 0 &&
        frame.maximum_gear > static_cast<int>(frame.forward_ratio_count))
    {
        error = "maximum_gear exceeds the recorded ratio array";
        return false;
    }
    if (frame.minimum_gear > frame.maximum_gear)
    {
        error = "minimum_gear exceeds maximum_gear";
        return false;
    }
    return true;
}

bool parse_session_header(
    const JsonValue& root,
    const TelemetryTraceReaderOptions& options,
    TelemetryTraceSession& session,
    std::string& error)
{
    std::string type;
    std::string format;
    std::uint64_t schema = 0;
    if (!read_string(root, "type", type, error) || type != "session" ||
        !read_unsigned(root, "schema", schema, error) ||
        !read_string(root, "build_id", session.build_id, error) ||
        !read_string(root, "format", format, error) ||
        !read_unsigned(root, "max_bytes", session.maximum_bytes, error))
    {
        if (error.empty()) error = "invalid trace session header";
        return false;
    }
    if (schema < 2 || schema > TelemetryTraceReader::CURRENT_SCHEMA_VERSION)
    {
        error = "unsupported trace schema " + std::to_string(schema) +
            "; schema " + std::to_string(TelemetryTraceReader::CURRENT_SCHEMA_VERSION) +
            " is required for deterministic replay";
        return false;
    }
    if (format != "jsonl" || session.build_id.empty() || session.maximum_bytes == 0)
    {
        error = "trace session header has invalid format, build_id, or max_bytes";
        return false;
    }
    session.schema_version = static_cast<std::uint32_t>(schema);
    if (!options.expected_build_id.empty() &&
        session.build_id != options.expected_build_id &&
        !options.allow_build_mismatch)
    {
        error = "trace build_id '" + session.build_id +
            "' does not match expected build '" + options.expected_build_id + "'";
        return false;
    }
    return true;
}

} // namespace

bool TelemetryTraceReader::read_file(
    const std::string& path,
    const TelemetryTraceReaderOptions& options,
    TelemetryTraceSession& session,
    std::string& error) const
{
    session = {};
    error.clear();
    if (path.empty())
    {
        error = "trace path is empty";
        return false;
    }

    std::ifstream input(native_path_from_utf8(path), std::ios::in | std::ios::binary);
    if (!input.is_open())
    {
        error = "could not open trace file";
        return false;
    }
    return read_stream(input, options, session, error);
}

bool TelemetryTraceReader::read_stream(
    std::istream& input,
    const TelemetryTraceReaderOptions& options,
    TelemetryTraceSession& session,
    std::string& error) const
{
    session = {};
    error.clear();
    if (options.maximum_frames == 0 || options.maximum_line_bytes == 0)
    {
        error = "trace reader limits must be non-zero";
        return false;
    }

    std::string line;
    std::size_t line_number = 0;
    bool header_seen = false;
    bool end_seen = false;
    std::uint64_t expected_frame_index = 1;

    while (std::getline(input, line))
    {
        ++line_number;
        if (line.size() > options.maximum_line_bytes)
        {
            error = "trace line " + std::to_string(line_number) + " exceeds the configured size limit";
            session = {};
            return false;
        }
        if (line.empty())
            continue;
        if (line_number == 1 &&
            line.size() >= 3 &&
            static_cast<unsigned char>(line[0]) == 0xef &&
            static_cast<unsigned char>(line[1]) == 0xbb &&
            static_cast<unsigned char>(line[2]) == 0xbf)
            line.erase(0, 3);

        if (end_seen)
        {
            error = "unexpected content after trace end record";
            session = {};
            return false;
        }

        JsonValue root;
        std::string parse_error;
        JsonParser parser(line);
        if (!parser.parse(root, parse_error))
        {
            error = "invalid JSON on trace line " + std::to_string(line_number) +
                ": " + parse_error;
            session = {};
            return false;
        }
        if (root.kind != JsonValue::Kind::object)
        {
            error = "trace line " + std::to_string(line_number) + " must contain a JSON object";
            session = {};
            return false;
        }

        std::string type;
        if (!read_string(root, "type", type, error))
        {
            error = "trace line " + std::to_string(line_number) + ": " + error;
            session = {};
            return false;
        }

        if (!header_seen)
        {
            if (!parse_session_header(root, options, session, error))
            {
                error = "trace line " + std::to_string(line_number) + ": " + error;
                session = {};
                return false;
            }
            header_seen = true;
            continue;
        }

        if (type == "frame")
        {
            if (session.frames.size() >= options.maximum_frames)
            {
                error = "trace exceeds the configured maximum frame count";
                session = {};
                return false;
            }
            TelemetryTraceFrame frame;
            if (!parse_frame(root, frame, error))
            {
                error = "trace line " + std::to_string(line_number) + ": " + error;
                session = {};
                return false;
            }
            if (frame.frame_index != expected_frame_index)
            {
                error = "trace frame indices are not contiguous from 1";
                session = {};
                return false;
            }
            ++expected_frame_index;
            session.frames.push_back(std::move(frame));
        }
        else if (type == "end")
        {
            std::uint64_t declared_frames = 0;
            if (!read_unsigned(root, "frames", declared_frames, error) ||
                declared_frames != session.frames.size())
            {
                error = "trace end marker frame count does not match parsed frames";
                session = {};
                return false;
            }
            end_seen = true;
        }
        else
        {
            error = "unknown trace record type '" + type + "'";
            session = {};
            return false;
        }
    }

    if (!input.eof() && input.fail())
    {
        error = "I/O error while reading trace";
        session = {};
        return false;
    }
    if (!header_seen)
    {
        error = "trace is empty and has no session header";
        session = {};
        return false;
    }
    if (!end_seen)
    {
        error = "trace is incomplete; the session end marker is missing";
        session = {};
        return false;
    }
    if (session.frames.empty())
    {
        error = "trace contains no telemetry frames";
        session = {};
        return false;
    }
    return true;
}

bool TelemetryTraceReader::make_processor_frame(
    const TelemetryTraceFrame& trace_frame,
    std::chrono::steady_clock::time_point sample_time,
    TelemetryTraceReplayFrame& replay_frame,
    std::string& error) const
{
    replay_frame = {};
    error.clear();

    if (trace_frame.status != "active")
    {
        error = "only active telemetry frames may be passed to the control processor";
        return false;
    }
    if (!trace_frame.required_telemetry_ready ||
        !trace_frame.truck_configuration_complete ||
        !trace_frame.input_device_active)
    {
        error = "trace frame is missing required live-control prerequisites";
        return false;
    }
    if (trace_frame.dropped_input_events != 0)
    {
        error = "trace frame lost emitted input events and cannot be replayed deterministically";
        return false;
    }

    TelemetryFrameInput& input = replay_frame.input;
    input.current_gear = trace_frame.gear; // Game-reported telemetry, never requested_gear.
    input.rpm = trace_frame.rpm;
    input.speed = trace_frame.speed_mps;
    input.speed_delta = trace_frame.speed_delta_mps;
    input.clutch = trace_frame.effective_clutch;
    input.clutch_sample_sequence = trace_frame.clutch_sample_sequence;
    input.brake = trace_frame.brake;
    input.brake_fresh = trace_frame.brake_fresh;
    input.speed_limit_fresh = trace_frame.speed_limit_fresh;
    input.retarder_fresh = trace_frame.retarder_fresh;
    input.motor_brake_fresh = trace_frame.motor_brake_fresh;
    input.driver_throttle = trace_frame.driver_throttle;
    input.sim_throttle = trace_frame.effective_throttle;
    input.driver_throttle_available = trace_frame.driver_throttle_fresh;
    input.throttle_active = trace_frame.throttle_active;
    input.minimum_gear_locked = trace_frame.minimum_gear_locked;
    input.cruise = trace_frame.cruise_target_mps;
    input.min_gear = trace_frame.minimum_gear;
    input.max_gear = trace_frame.maximum_gear;
    input.elapsed_updates = trace_frame.elapsed_updates;
    input.player_clutch_input = trace_frame.driver_clutch_fresh
        ? trace_frame.driver_clutch
        : -1.0f;
    input.selected_start_gear = trace_frame.selected_start_gear;
    input.dt_seconds = trace_frame.dt_seconds;
    input.fuel_litres = trace_frame.fuel_litres;
    input.sample_time = sample_time;

    replay_frame.config = trace_frame.config;
    replay_frame.previous_gear = trace_frame.previous_gear;
    replay_frame.previous_cruise_target_mps =
        trace_frame.previous_cruise_target_mps;

    PowertrainContext& context = replay_frame.context;
    context.forward_ratios.assign(
        trace_frame.forward_ratios.begin(),
        trace_frame.forward_ratios.begin() + trace_frame.forward_ratio_count);
    context.differential_ratio = trace_frame.differential_ratio;
    context.wheel_radius = trace_frame.wheel_radius;
    context.wheel_radius_calibrated = trace_frame.wheel_radius_calibrated;
    context.grade_percent = trace_frame.grade_percent;
    context.cargo_mass_kg = trace_frame.cargo_mass_kg;
    context.has_job = trace_frame.has_job;
    context.motor_brake_active = trace_frame.motor_brake_active;
    context.retarder_level = trace_frame.retarder_level;
    context.speed_limit_mps = trace_frame.speed_limit_mps;
    context.rpm_limit = trace_frame.rpm_limit;
    context.learned_upshift_rpm_bias = trace_frame.learned_upshift_rpm_bias;
    context.borrowed_cruise_rpm_floor_nudge =
        trace_frame.borrowed_cruise_rpm_floor_nudge;
    context.learned_load_downshift_rpm_bias =
        trace_frame.learned_load_downshift_rpm_bias;
    context.learned_upshift_confidence = trace_frame.learned_upshift_confidence;
    context.learned_downshift_confidence = trace_frame.learned_downshift_confidence;
    context.learned_upshift_samples = trace_frame.learned_upshift_samples;
    context.learned_downshift_samples = trace_frame.learned_downshift_samples;
    return true;
}

bool TelemetryTraceReader::process_frame(
    const TelemetryTraceFrame& trace_frame,
    TelemetryFrameProcessor& processor,
    std::chrono::steady_clock::time_point sample_time,
    const TelemetryFrameProcessor::Logger& logger,
    std::string& error) const
{
    TelemetryTraceReplayFrame replay_frame;
    if (!make_processor_frame(trace_frame, sample_time, replay_frame, error))
        return false;

    int previous_gear = replay_frame.previous_gear;
    float previous_cruise = replay_frame.previous_cruise_target_mps;
    processor.process(
        replay_frame.input,
        replay_frame.config,
        replay_frame.context,
        previous_gear,
        previous_cruise,
        logger);
    return true;
}

} // namespace ecodrive
