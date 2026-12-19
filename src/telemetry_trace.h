#pragma once

#include "config.h"
#include "input_device.h"

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <fstream>
#include <mutex>
#include <string>
#include <thread>

namespace ecodrive
{

struct TelemetryTraceFrame
{
    std::uint64_t frame_index = 0;
    float elapsed_updates = 0.0f;
    float dt_seconds = 0.0f;
    std::string status;
    // Stable, machine-readable decision events captured on the frame where
    // they occur. Empty strings mean no new event in this frame.
    std::string shift_decision_code;
    std::string skip_shift_rejection_code;
    std::string sailing_transition_code;
    int sailing_phase_from = -1;
    int sailing_phase_to = -1;
    float previous_cruise_target_mps = 0.0f;
    bool throttle_active = false;
    bool minimum_gear_locked = false;
    int selected_start_gear = 0;

    std::string truck_id;
    std::string truck_brand;
    std::string truck_name;
    int forward_gears = 0;
    std::array<float, 32> forward_ratios{};
    std::size_t forward_ratio_count = 0;
    float differential_ratio = 0.0f;
    float rpm_limit = 0.0f;
    float wheel_radius = 0.0f;
    bool wheel_radius_calibrated = false;
    float grade_percent = 0.0f;
    float cargo_mass_kg = 0.0f;
    bool has_job = false;
    bool motor_brake_active = false;
    int retarder_level = 0;
    float speed_limit_mps = 0.0f;
    float learned_upshift_rpm_bias = 0.0f;
    float borrowed_cruise_rpm_floor_nudge = 0.0f;
    float learned_load_downshift_rpm_bias = 0.0f;
    float learned_upshift_confidence = 0.0f;
    float learned_downshift_confidence = 0.0f;
    std::uint64_t learned_upshift_samples = 0;
    std::uint64_t learned_downshift_samples = 0;

    float rpm = 0.0f;
    float speed_mps = 0.0f;
    float speed_delta_mps = 0.0f;
    float effective_throttle = 0.0f;
    float driver_throttle = 0.0f;
    float brake = 0.0f;
    float effective_clutch = 0.0f;
    float driver_clutch = -1.0f;
    float cruise_target_mps = 0.0f;
    float fuel_litres = 0.0f;
    float longitudinal_acceleration_mps2 = 0.0f;
    int gear = 0;
    int previous_gear = 0;
    int minimum_gear = 1;
    int maximum_gear = 1;
    float throttle_active_updates = 0.0f;
    float throttle_inactive_updates = 0.0f;
    std::uint64_t clutch_sample_sequence = 0;

    bool rpm_fresh = false;
    bool speed_fresh = false;
    bool effective_throttle_fresh = false;
    bool driver_throttle_available = false;
    bool driver_throttle_fresh = false;
    bool brake_fresh = false;
    bool driver_clutch_available = false;
    bool driver_clutch_fresh = false;
    bool effective_clutch_fresh = false;
    bool gear_fresh = false;
    bool fuel_available = false;
    bool fuel_fresh = false;
    bool acceleration_available = false;
    bool acceleration_fresh = false;
    bool cruise_available = false;
    bool cruise_fresh = false;
    bool speed_limit_available = false;
    bool grade_available = false;
    bool grade_fresh = false;
    bool speed_limit_fresh = false;
    bool retarder_available = false;
    bool retarder_fresh = false;
    bool motor_brake_available = false;
    bool motor_brake_fresh = false;
    bool required_telemetry_ready = false;
    bool truck_configuration_complete = false;
    bool input_device_active = false;

    bool shift_in_progress = false;
    int requested_gear = 0;
    int shift_purpose = 0;
    float shift_wait_updates = 0.0f;
    float post_shift_drive_grace_updates = 0.0f;
    bool brake_active = false;
    bool multi_shift_active = false;
    int multi_shift_start_gear = 0;

    bool in_gear_coasting = false;
    int coast_target_gear = 0;
    bool cruise_sailing = false;
    bool cruise_sailing_pending = false;
    bool restore_in_progress = false;
    bool automatic_gearbox_handoff = false;
    bool post_neutral_recovery = false;
    int remembered_gear = 0;
    float remembered_cruise_speed_mps = 0.0f;
    int restore_target_gear = 0;

    int pending_command = 0;
    int priority_gear_command = 0;
    bool gearbox_mode_toggle_pending = false;
    bool gear_drive_pending = false;
    bool clutch_hold_requested = false;
    bool cruise_resume_pending = false;
    std::uint64_t gearbox_mode_toggle_press_count = 0;
    std::uint64_t gear_drive_press_count = 0;
    std::uint64_t inactivity_generation = 0;

    Config config;
    std::array<InputEventRecord, 64> input_events{};
    std::size_t input_event_count = 0;
    std::uint64_t dropped_input_events = 0;
};

class TelemetryTraceRecorder
{
public:
    TelemetryTraceRecorder() = default;
    TelemetryTraceRecorder(const TelemetryTraceRecorder&) = delete;
    TelemetryTraceRecorder& operator=(const TelemetryTraceRecorder&) = delete;
    ~TelemetryTraceRecorder();

    bool start(
        const std::string& path,
        const std::string& build_id,
        std::uint64_t maximum_bytes,
        unsigned flush_interval_frames = 60);

    // Returns false when capture cannot continue (size cap, I/O failure, or
    // bounded-queue overflow). It never silently drops a trace frame.
    // Frames are moved into a bounded queue; the writer thread owns JSON
    // serialization and disk I/O. A full queue stops capture rather than
    // silently dropping a frame that would make replay misleading.
    bool write_frame(TelemetryTraceFrame frame);

    // Non-blocking stop request for telemetry callbacks. stop() joins the
    // worker and is reserved for lifecycle/shutdown paths.
    void request_stop();
    void stop();
    bool is_open() const { return accepting_frames_.load(std::memory_order_acquire); }
    bool size_limit_reached() const { return size_limit_reached_.load(std::memory_order_acquire); }
    bool failed() const { return failed_.load(std::memory_order_acquire); }
    bool is_flushing() const
    {
        return writer_thread_.joinable() &&
               !worker_finished_.load(std::memory_order_acquire);
    }
    std::uint64_t frames_written() const { return frames_written_.load(std::memory_order_acquire); }
    std::uint64_t bytes_written() const { return bytes_written_.load(std::memory_order_acquire); }
    std::string last_error() const;

private:
    void writer_loop();
    void set_error(const std::string& error);
    bool write_line(const std::string& line, bool allow_over_limit = false);
    static constexpr std::size_t MAX_PENDING_FRAMES = 120;

    std::ofstream output_;
    std::string path_;
    std::string build_id_;
    std::string last_error_;
    mutable std::mutex queue_mutex_;
    std::condition_variable queue_condition_;
    std::deque<TelemetryTraceFrame> pending_frames_;
    std::thread writer_thread_;
    bool stop_requested_ = false;
    bool queue_overflow_ = false;
    std::atomic<bool> accepting_frames_{false};
    std::atomic<bool> size_limit_reached_{false};
    std::atomic<bool> failed_{false};
    std::atomic<bool> worker_finished_{true};
    std::atomic<std::uint64_t> maximum_bytes_{0};
    std::atomic<std::uint64_t> bytes_written_{0};
    std::atomic<std::uint64_t> frames_written_{0};
    unsigned flush_interval_frames_ = 60;
};

} // namespace ecodrive
