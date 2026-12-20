#pragma once
#include "scssdk_telemetry.h"
#include "telemetry_registration.h"
#include "config.h"
#include "trip_tracker.h"
#include "adaptive_learner.h"
#include "truck_knowledge.h"
#include "coasting_controller.h"
#include "shifter.h"
#include "telemetry_trace.h"
#include "frame_processor.h"
#include "time_source.h"
#include "file_logger.h"
#include "persistence_store.h"
#include <chrono>
#include <cstdint>
#include <atomic>
#include <mutex>
#include <string>

namespace ecodrive
{

// Time-based grade smoothing with a stable response across SCS callback rates.
float update_grade_ema(float current_grade, float target_grade, float elapsed_seconds);
// Control/learning grade is usable only when explicitly enabled and fresh.
float effective_grade_percent(bool enabled, bool fresh, float pitch_grade_percent);

class InputDevice;

class Telemetry
{
public:
    explicit Telemetry(InputDevice& input_device);
    // Explicit config path supports deterministic end-to-end live-reload tests.
    Telemetry(InputDevice& input_device, std::string config_path);
    // Shared injectable clock for deterministic frame/input/learning replay.
    Telemetry(
        InputDevice& input_device,
        std::string config_path,
        std::shared_ptr<const TimeSource> time_source);

    int minimum_takeoff_gear() const noexcept
    {
        return minimum_gear_.load(std::memory_order_relaxed);
    }

    bool minimum_takeoff_gear_locked() const noexcept
    {
        return minimum_gear_locked_.load(std::memory_order_relaxed);
    }

    scs_result_t initialize(const scs_telemetry_init_params_v100_t& params);
    void shutdown();
    // The SCS Input API has its own lifecycle. If it shuts down while this
    // telemetry object remains alive, the gearbox mode can no longer be
    // preserved as an in-flight handoff.
    void on_input_device_shutdown();

    // Read-only diagnostic snapshot used by telemetry integration tests and logging.
    float estimated_grade_percent() const
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        return powertrain_context_.grade_percent;
    }

    float active_cargo_mass_kg() const
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        return powertrain_context_.cargo_mass_kg;
    }

    bool has_active_job() const
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        return powertrain_context_.has_job;
    }

    bool truck_configuration_incomplete() const noexcept
    {
        return truck_configuration_incomplete_.load(std::memory_order_acquire);
    }

    bool retarder_channel_available() const noexcept
    {
        return retarder_channel_available_.load(std::memory_order_acquire);
    }

private:
    friend struct TelemetryTestAccess;

    static SCSAPI_VOID telemetry_channel_callback(
        const scs_string_t name,
        const scs_u32_t index,
        const scs_value_t* const value,
        const scs_context_t context);

    static SCSAPI_VOID telemetry_configuration_callback(
        const scs_event_t event,
        const void* const event_info,
        const scs_context_t context);

    static SCSAPI_VOID telemetry_frame_end_callback(
        const scs_event_t event,
        const void* const event_info,
        const scs_context_t context);

    void handle_channel(
        const scs_string_t name,
        const scs_u32_t index,
        const scs_value_t* const value);

    void handle_configuration(const scs_telemetry_configuration_t* config);

    void on_frame_end();

    void reset_runtime_state();
    void reset_control_state_after_input_inactivity();
    void require_gearbox_mode_resync_after_input_interruption();
    bool process_gearbox_mode_resync_request(int current_gear, float current_speed);

    bool cruise_active() const;
    bool driver_wants_drive() const;
    bool manual_driver_wants_drive() const;

    int effective_max_gear() const;
    int calculate_dynamic_takeoff_gear() const;

    void log(
        const char* message,
        FileLogSeverity severity = FileLogSeverity::info);
    void open_file_log(
        const char* game_name,
        const char* game_id,
        scs_u32_t game_version);
    void close_file_log();
    void load_learning_for_truck(const std::string& truck_id);
    void load_borrowed_prior_for_card(
        std::size_t destination_card,
        const TruckKnowledgeSelection& selection);
    void save_learning_for_current_truck();
    void retry_pending_persistence_saves(bool force = false);
    void load_truck_knowledge_catalog();
    void save_truck_knowledge_catalog();
    void process_truck_knowledge_report_request();
    void process_truck_knowledge_export_request();
    void process_truck_knowledge_reset_request();
    void record_completed_shift_quality();
    void flush_active_truck_card();
    void record_trace_frame(
        const char* status,
        float elapsed_updates,
        const PowertrainContext* frame_context = nullptr);
    void stop_trace_recording();

    InputDevice& input_device_;
    std::string config_path_;
    std::shared_ptr<const TimeSource> time_source_;

    Config config_;
    PowertrainContext powertrain_context_{};

    TripTracker trip_tracker_;
    AdaptiveLearner adaptive_learner_;
    // Read-only donor evidence. Never saved as the active truck's learner.
    AdaptiveLearner borrowed_adaptive_prior_;
    std::size_t borrowed_prior_card_index_ =
        TruckKnowledgeCatalog::invalid_index();
    CoastingController coasting_;
    Shifter shifter_;
    TelemetryFrameProcessor frame_processor_;

    scs_telemetry_unregister_from_channel_t unregister_from_channel_ = nullptr;
    scs_telemetry_unregister_from_event_t unregister_from_event_ = nullptr;
    TelemetryRegistrationState registration_state_;

    scs_log_t log_ = nullptr;

    TelemetryTraceRecorder trace_recorder_;
    FileLogger file_logger_;
    PersistenceStore persistence_store_;
    std::string session_log_id_;
    std::string session_game_name_;
    std::string session_game_id_;
    scs_u32_t session_game_version_ = 0;
    std::atomic<bool> session_log_writing_enabled_{false};
    bool session_initial_sample_logged_ = false;
    std::atomic<std::uint64_t> session_log_event_count_{0};
    std::atomic<std::uint64_t> session_log_shift_event_count_{0};
    std::atomic<std::uint64_t> session_log_brake_event_count_{0};
    std::atomic<std::uint64_t> session_log_coast_event_count_{0};
    std::atomic<std::uint64_t> session_log_warning_count_{0};
    std::uint64_t trace_frame_index_ = 0;
    std::uint64_t trace_last_shift_decision_sequence_ = 0;
    std::uint64_t trace_last_skip_rejection_sequence_ = 0;
    std::uint64_t trace_last_sailing_transition_sequence_ = 0;
    float trace_dt_seconds_ = 0.0f;
    int trace_previous_gear_ = 0;
    float trace_previous_cruise_target_mps_ = 0.0f;
    bool trace_suppressed_until_disabled_ = false;
    bool trace_restart_authorized_ = false;
    bool trace_start_warning_logged_ = false;
    bool trace_stop_warning_logged_ = false;


    std::atomic<bool> initialized_{false};
    // An explicit partial SCS callback pauses control until truck metadata is usable.
    std::atomic<bool> truck_configuration_incomplete_{false};
    std::atomic<bool> retarder_channel_available_{false};
    std::atomic<bool> cruise_channel_available_{false};
    std::atomic<bool> motor_brake_channel_available_{false};
    std::atomic<bool> fuel_channel_available_{false};
    std::atomic<bool> input_throttle_channel_available_{false};
    std::atomic<bool> input_clutch_channel_available_{false};
    std::atomic<bool> speed_limit_channel_available_{false};
    std::atomic<bool> world_placement_channel_available_{false};

    mutable std::mutex state_mutex_;

    int detected_forward_gears_ = 0;

    // Job metadata is independent of truck metadata callbacks. SCS may refresh
    // truck configuration after the job callback during startup or truck swap.
    float active_job_cargo_mass_kg_ = 0.0f;
    bool active_job_valid_ = false;

    std::string truck_brand_;
    std::string truck_name_;
    std::string truck_id_;
    // Retain the last complete identity across partial SCS configuration
    // callbacks so a delayed truck-swap notification cannot reuse old ratios.
    std::string last_complete_truck_id_;
    std::string last_complete_truck_brand_;
    std::string last_complete_truck_name_;
    std::string learning_truck_id_;
    std::string learning_file_path_;
    TruckKnowledgeCatalog truck_knowledge_catalog_;
    std::string truck_knowledge_file_path_;
    std::size_t active_truck_card_index_ = TruckKnowledgeCatalog::invalid_index();
    bool truck_knowledge_loaded_ = false;
    unsigned last_processed_truck_knowledge_report_request_ = 0;
    unsigned last_processed_truck_knowledge_export_request_ = 0;
    unsigned last_processed_truck_knowledge_reset_request_ = 0;
    std::uint64_t last_catalog_observation_count_ = 0;
    std::uint64_t pending_catalog_observations_ = 0;
    double catalog_driving_seconds_remainder_ = 0.0;
    float last_catalog_wheel_radius_ = 0.0f;
    std::int64_t last_world_placement_update_ns_ = 0;
    std::chrono::steady_clock::time_point last_catalog_save_time_{};
    std::chrono::steady_clock::time_point last_gear_observation_time_{};

    std::atomic<float> rpm_{0.0f};
    std::atomic<float> speed_{0.0f};
    std::atomic<float> throttle_{0.0f};
    std::atomic<float> input_throttle_{0.0f};
    std::atomic<float> input_brake_{0.0f};
    std::atomic<float> input_clutch_{0.0f};
    std::atomic<float> clutch_{0.0f};
    std::atomic<std::uint64_t> clutch_sample_sequence_{0};
    std::atomic<int> gear_{0};
    std::atomic<float> cruise_control_{0.0f};
    std::atomic<float> fuel_{0.0f};
    // Defaults to 1.0 for games/maps that do not publish local.scale.
    std::atomic<float> map_scale_{1.0f};
    std::atomic<float> longitudinal_acceleration_{0.0f};
    std::atomic<bool> acceleration_channel_available_{false};

    std::atomic<std::int64_t> last_rpm_update_ns_{0};
    std::atomic<std::int64_t> last_speed_update_ns_{0};
    std::atomic<std::int64_t> last_cruise_update_ns_{0};
    std::atomic<std::int64_t> last_speed_limit_update_ns_{0};
    std::atomic<std::int64_t> last_retarder_update_ns_{0};
    std::atomic<std::int64_t> last_motor_brake_update_ns_{0};
    std::atomic<std::int64_t> last_throttle_update_ns_{0};
    std::atomic<std::int64_t> last_input_throttle_update_ns_{0};
    std::atomic<std::int64_t> last_brake_update_ns_{0};
    std::atomic<std::int64_t> last_input_clutch_update_ns_{0};
    std::atomic<std::int64_t> last_clutch_update_ns_{0};
    std::atomic<std::int64_t> last_fuel_update_ns_{0};
    std::atomic<std::int64_t> last_acceleration_update_ns_{0};
    std::atomic<std::int64_t> last_gear_update_ns_{0};
    bool telemetry_stale_warning_active_ = false;
    bool driver_throttle_warning_active_ = false;
    bool input_inactive_warning_active_ = false;
    bool gearbox_mode_resync_required_ = false;
    bool gearbox_mode_resync_block_logged_ = false;
    bool gearbox_mode_resync_token_initialized_ = false;
    unsigned last_processed_gearbox_mode_resync_request_ = 0;
    std::uint64_t handled_input_inactivity_generation_ = 0;

    std::atomic<int> minimum_gear_{0};

    bool engine_running_ = false;
    // Last forward gear selected while the engine was off. The game exposes
    // truck.engine.gear even with the engine stopped, so this preserves the
    // driver's intended launch gear across the engine-start transition.
    int selected_start_gear_ = 0;
    std::atomic<bool> minimum_gear_locked_{false};

    int previous_gear_ = 0;

    // FIX: now stores previous absolute speed.
    float previous_speed_ = 0.0f;
    float speed_delta_ = 0.0f;

    float previous_cruise_ = 0.0f;

    std::chrono::steady_clock::time_point last_frame_time_{};
    std::chrono::steady_clock::time_point last_learning_save_time_{};
    std::chrono::steady_clock::time_point last_pending_persistence_retry_time_{};

    bool throttle_active_ = false;
    float throttle_active_updates_ = 0.0f;
    float throttle_inactive_updates_ = 0.0f;

    unsigned telemetry_log_counter_ = 0;
};

}