#pragma once
#include "scssdk.h"
#include <cstdint>
#include <iosfwd>
#include <string>

namespace ecodrive
{

class Config
{
public:
    Config();

    bool load(scs_log_t log);
    bool load_from_path(const std::string& path, scs_log_t log = nullptr);
    bool load_from_stream(std::istream& stream, scs_log_t log = nullptr);
    bool check_and_reload_if_modified(scs_log_t log);
    bool check_and_reload_if_modified(const std::string& path, scs_log_t log = nullptr);

    // Core RPM & Automatic Shifting
    float upshift_rpm;
    float downshift_rpm;
    float min_upshift_throttle;
    bool high_throttle_upshift_enabled;
    float high_throttle_upshift_throttle;
    float high_throttle_upshift_rpm;
    unsigned automatic_shift_cooldown_ms;

    // Gear Limits & Multi-Upshift
    int max_forward_gear;
    int takeoff_gear;
    bool multi_upshift_enabled;
    int multi_upshift_max_gear;
    float skip_upshift_rpm;
    float skip_upshift_max_cargo_kg;

    // In-gear coasting & neutral recovery
    // Monotonic operator acknowledgement counter; never changes the game mode itself.
    unsigned gearbox_mode_resync_request;
    bool in_gear_coasting_enabled;
    bool cruise_sailing_enabled;
    float cruise_sailing_max_overspeed_mps;
    float cruise_sailing_speed_limit_margin_mps;
    bool cruise_sailing_exit_on_brake;
    bool cruise_sailing_exit_on_retarder;
    unsigned cruise_sailing_exit_debounce_updates;
    bool cruise_sailing_resume_cruise_after_demand;
    unsigned coast_downshift_gears;
    unsigned coast_zero_throttle_delay_updates;
    float restore_throttle;
    unsigned restore_wait_updates;

    // Hill Climb & Heavy Load
    bool hillclimb_downshift_enabled;
    float hillclimb_throttle_threshold;
    float hillclimb_rpm_threshold;
    float load_downshift_rpm;

    // Cruise Control & Adaptive Learning
    bool cruise_economy_enabled;
    float cruise_economy_min_rpm;
    bool adaptive_learning_enabled;

    // Braking Assistance
    bool brake_downshift_enabled;
    float brake_downshift_threshold;
    bool brake_automatic_handoff_enabled;
    float brake_automatic_handoff_threshold;

    // Advanced Game Engine Powertrain Features
    bool grade_detection_enabled;
    bool retarder_downshift_enabled;
    bool load_adaptive_shifting_enabled;
    bool speed_limit_awareness_enabled;

    // Logging & Diagnostics
    bool telemetry_logging;
    bool shift_logging;
    unsigned trip_summary_interval_minutes;
    bool telemetry_trace_enabled;
    unsigned telemetry_trace_max_file_mb;
    // Monotonic operator counter; a newly increased value prints active truck
    // learning aggregates to the SCS and regular text logs.
    unsigned truck_knowledge_report_request;
    unsigned truck_knowledge_export_request;
    unsigned truck_knowledge_reset_request;

private:
    void set_defaults();

    bool write_default_file(
        const char* path,
        scs_log_t log);

    void write_log(
        scs_log_t log,
        const char* message) const;

    uint64_t last_file_write_time_ = 0;
    uint64_t last_file_size_ = 0;
    uint64_t pending_file_write_time_ = 0;
    uint64_t pending_file_size_ = 0;
    unsigned pending_file_stable_checks_ = 0;

    // FIX: throttle config file checks to avoid Windows API call every frame.
    unsigned frame_counter_ = 0;
    static constexpr unsigned FILE_CHECK_INTERVAL_FRAMES = 60;
};

}