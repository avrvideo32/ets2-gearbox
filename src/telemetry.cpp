#include "core_build_contract.h"
#include "telemetry.h"
#include "input_device.h"
#include "common/scssdk_telemetry_common_configs.h"
#include "common/scssdk_telemetry_common_channels.h"
#include "learning_storage.h"
#include "file_path_utils.h"
#include "telemetry_trace.h"
#include <algorithm>
#include <cmath>
#include <cctype>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <system_error>
#include <ctime>
#include <sstream>
#include <vector>
#include <utility>

#ifndef ECODRIVE_BUILD_ID
#define ECODRIVE_BUILD_ID "unknown"
#endif

namespace ecodrive
{
namespace
{
constexpr const char* CHANNEL_RPM = "truck.engine.rpm";
constexpr const char* CHANNEL_SPEED = "truck.speed";
constexpr const char* CHANNEL_LOCAL_ACCELERATION = "truck.local.acceleration.linear";
constexpr const char* CHANNEL_THROTTLE = "truck.effective.throttle";
constexpr const char* CHANNEL_INPUT_THROTTLE = "truck.input.throttle";
constexpr const char* CHANNEL_INPUT_BRAKE = "truck.input.brake";
constexpr const char* CHANNEL_INPUT_CLUTCH = "truck.input.clutch";
constexpr const char* CHANNEL_GEAR = "truck.engine.gear";
constexpr const char* CHANNEL_CLUTCH = "truck.effective.clutch";
constexpr const char* CHANNEL_CRUISE = "truck.cruise_control";
constexpr const char* CHANNEL_FUEL = "truck.fuel.amount";
constexpr const char* CHANNEL_LOCAL_SCALE = SCS_TELEMETRY_CHANNEL_local_scale;
constexpr const char* CHANNEL_WORLD_PLACEMENT = "truck.world.placement";
constexpr const char* CHANNEL_MOTOR_BRAKE = "truck.brake.motor";
constexpr const char* CHANNEL_RETARDER_LEVEL = "truck.brake.retarder";
constexpr const char* CHANNEL_SPEED_LIMIT = "truck.navigation.speed.limit";

constexpr float THROTTLE_ACTIVE_THRESHOLD = 0.05f;
constexpr float THROTTLE_RELEASE_THRESHOLD = 0.02f;
constexpr unsigned THROTTLE_DEBOUNCE_UPDATES = 3;
constexpr unsigned THROTTLE_DEBOUNCE_DOWN_UPDATES = 3;
constexpr float ENGINE_RUNNING_RPM_THRESHOLD = 300.0f;
constexpr float CRUISE_ACTIVE_SPEED_THRESHOLD = 0.10f;
constexpr float STANDSTILL_SPEED_THRESHOLD = 0.50f;
constexpr float GEARBOX_MODE_RESYNC_STANDSTILL_SPEED_MPS = 0.10f;

// Verbose snapshots are a periodic overview, not a per-second trace.
// Shift and safety events remain logged immediately when they occur.
constexpr unsigned TELEMETRY_SNAPSHOT_LOG_INTERVAL = 300;
constexpr float MAX_SPEED_DELTA_PER_FRAME = 0.5f;
constexpr float MAX_ELAPSED_TIMER_SECONDS = 0.25f;
// Matches the former 0.10-per-sample EMA at 60 Hz (~0.158 s time constant).
constexpr float GRADE_EMA_TIME_CONSTANT_SECONDS = 0.1582f;
constexpr std::int64_t REQUIRED_TELEMETRY_STALE_NS = 2000000000LL;


} // namespace

Telemetry::Telemetry(InputDevice& input_device)
    : Telemetry(input_device, {}, default_time_source())
{
}

float effective_grade_percent(
    bool enabled, bool fresh, float pitch_grade_percent)
{
    if (!enabled || !fresh || !std::isfinite(pitch_grade_percent))
        return 0.0f;
    return std::clamp(pitch_grade_percent, -25.0f, 25.0f);
}

float update_grade_ema(
    float current_grade,
    float target_grade,
    float elapsed_seconds)
{
    if (!std::isfinite(target_grade))
        return std::isfinite(current_grade) ? current_grade : 0.0f;
    if (!std::isfinite(current_grade))
        return target_grade;
    if (!std::isfinite(elapsed_seconds) || elapsed_seconds <= 0.0f)
        return current_grade;

    const float elapsed =
        std::clamp(elapsed_seconds, 0.0f, MAX_ELAPSED_TIMER_SECONDS);
    const float alpha =
        1.0f - std::exp(-elapsed / GRADE_EMA_TIME_CONSTANT_SECONDS);
    return current_grade + alpha * (target_grade - current_grade);
}

Telemetry::Telemetry(InputDevice& input_device, std::string config_path)
    : Telemetry(input_device, std::move(config_path), default_time_source())
{
}

Telemetry::Telemetry(
    InputDevice& input_device,
    std::string config_path,
    std::shared_ptr<const TimeSource> time_source)
    : input_device_(input_device),
      config_path_(std::move(config_path)),
      time_source_(time_source ? time_source : default_time_source()),
      frame_processor_(input_device_, shifter_, coasting_, adaptive_learner_, trip_tracker_)
{
    input_device_.set_time_source(time_source_);
    shifter_.set_time_source(time_source_);
    adaptive_learner_.set_time_source(time_source_);
    borrowed_adaptive_prior_.set_time_source(time_source_);
}

void Telemetry::reset_control_state_after_input_inactivity()
{
    require_gearbox_mode_resync_after_input_interruption();

    // Do not let a queued toggle, Drive selection, gear step, cruise-resume or
    // clutch hold survive an input-device interruption. The input callback
    // already clears the command slots; repeat it here to close any race with
    // a telemetry frame that was being processed at the same time.
    input_device_.cancel_pending_commands(false, false);
    shifter_.reset();
    coasting_.reset(false);
    adaptive_learner_.cancel_observation();

    previous_speed_ = std::fabs(speed_.load(std::memory_order_relaxed));
    previous_gear_ = gear_.load(std::memory_order_relaxed);
    previous_cruise_ = cruise_control_.load(std::memory_order_relaxed);
    speed_delta_ = 0.0f;
    throttle_active_ = false;
    throttle_active_updates_ = 0.0f;
    throttle_inactive_updates_ = 0.0f;

    log("EcoDrive: input inactivity discarded unsent commands and transient gearbox/coasting state; a prior Automatic handoff will not resume.");
}

void Telemetry::on_input_device_shutdown()
{
    require_gearbox_mode_resync_after_input_interruption();

    // The input API is going away independently of telemetry. Its shutdown
    // discards queued transemi/geardrive events, so the coasting controller
    // must not retain an Automatic-mode assumption across that boundary.
    input_device_.cancel_pending_commands(false, false);
    shifter_.reset();
    coasting_.reset(false);
    adaptive_learner_.cancel_observation();
    handled_input_inactivity_generation_ = input_device_.inactivity_generation();
}

void Telemetry::require_gearbox_mode_resync_after_input_interruption()
{
    // An input interruption while Automatic owns a neutral handoff loses the
    // only transaction context EcoDrive had for the game-side mode. Do not
    // resume Sequential commands merely because the semantic device returned.
    if (!coasting_.has_unresolved_gearbox_mode_handoff() ||
        gearbox_mode_resync_required_)
    {
        return;
    }

    gearbox_mode_resync_required_ = true;
    gearbox_mode_resync_block_logged_ = true;
    log(
        "EcoDrive: SCS input stopped during an unfinished Neutral/gearbox recovery; the actual ETS2 mode may be uncertain. Automatic shifting is locked out. Stop, confirm Sequential and a forward gear in-game, then increment gearbox_mode_resync_request.",
        FileLogSeverity::warning);
}

bool Telemetry::process_gearbox_mode_resync_request(
    int current_gear,
    float current_speed)
{
    const unsigned request = config_.gearbox_mode_resync_request;
    if (request == 0 ||
        request <= last_processed_gearbox_mode_resync_request_)
    {
        return false;
    }

    // Consume every newly observed token exactly once, including rejected
    // requests. A rejected request must be incremented again after the driver
    // has reached the safe recovery conditions.
    last_processed_gearbox_mode_resync_request_ = request;
    gearbox_mode_resync_required_ = true;
    gearbox_mode_resync_block_logged_ = false;

    // A request always discards unsent commands, even when its safety checks
    // fail. Otherwise an old queued transemi/gear event could escape the lockout.
    input_device_.cancel_pending_commands(false, false);

    const int maximum_gear = effective_max_gear();
    if (!input_device_.is_active() ||
        !std::isfinite(current_speed) ||
        current_speed > GEARBOX_MODE_RESYNC_STANDSTILL_SPEED_MPS ||
        current_gear < 1 ||
        current_gear > maximum_gear)
    {
        char message[384];
        std::snprintf(
            message, sizeof(message),
            "EcoDrive: gearbox mode resync request %u consumed but not accepted | gear %d / valid 1-%d | speed %.2f m/s | input %s. Stop, confirm Sequential and a forward gear in-game, then increase gearbox_mode_resync_request again. No gear or mode input was sent.",
            request, current_gear, maximum_gear, current_speed,
            input_device_.is_active() ? "active" : "inactive or unconfirmed");
        log(message, FileLogSeverity::warning);
        gearbox_mode_resync_block_logged_ = true;
        return true;
    }

    // This is an explicit operator acknowledgement, not an automatic mode
    // toggle. Any already-emitted press is still paired with its normal
    // release by InputDevice.
    shifter_.reset();
    coasting_.reset(false);
    adaptive_learner_.cancel_observation();

    gearbox_mode_resync_required_ = false;
    gearbox_mode_resync_block_logged_ = false;
    log(
        "EcoDrive: operator-confirmed gearbox resynchronization accepted; assuming Sequential from the driver's in-game confirmation. Pending commands and stale handoff state cleared; no gear or mode input was sent.");
    return true;
}

void Telemetry::reset_runtime_state()
{
    // This method is called only from telemetry initialization/shutdown,
    // never from the per-frame callback, so it can join an outstanding writer.
    trace_recorder_.stop();
    trace_frame_index_ = 0;
    trace_suppressed_until_disabled_ = false;
    trace_restart_authorized_ = false;
    trace_start_warning_logged_ = false;
    trace_stop_warning_logged_ = false;

    // A telemetry reinitialization with a live input device may preserve an
    // in-flight handoff. If the device is already inactive, abandon it just
    // like any other input interruption.
    const std::uint64_t inactivity_generation =
        input_device_.inactivity_generation();
    const bool inactivity_since_last_reset =
        inactivity_generation != handled_input_inactivity_generation_;
    const bool preserve_handoff =
        !input_device_.is_inactive() && !inactivity_since_last_reset;
    if (!preserve_handoff)
        require_gearbox_mode_resync_after_input_interruption();
    handled_input_inactivity_generation_ = inactivity_generation;
    input_device_.cancel_pending_commands(
        preserve_handoff, preserve_handoff);
    shifter_.reset();
    coasting_.reset(preserve_handoff);
    adaptive_learner_.cancel_observation();

    powertrain_context_ = {};
    detected_forward_gears_ = 0;
    truck_configuration_incomplete_.store(false, std::memory_order_release);
    retarder_channel_available_.store(false, std::memory_order_release);
    cruise_channel_available_.store(false, std::memory_order_release);
    motor_brake_channel_available_.store(false, std::memory_order_release);
    fuel_channel_available_.store(false, std::memory_order_release);
    input_throttle_channel_available_.store(false, std::memory_order_release);
    input_clutch_channel_available_.store(false, std::memory_order_release);
    speed_limit_channel_available_.store(false, std::memory_order_release);
    world_placement_channel_available_.store(false, std::memory_order_release);
    active_job_cargo_mass_kg_ = 0.0f;
    active_job_valid_ = false;
    truck_brand_.clear();
    truck_name_.clear();
    truck_id_.clear();

    rpm_.store(0.0f, std::memory_order_relaxed);
    speed_.store(0.0f, std::memory_order_relaxed);
    throttle_.store(0.0f, std::memory_order_relaxed);
    input_throttle_.store(0.0f, std::memory_order_relaxed);
    input_brake_.store(0.0f, std::memory_order_relaxed);
    input_clutch_.store(0.0f, std::memory_order_relaxed);
    clutch_.store(0.0f, std::memory_order_relaxed);
    clutch_sample_sequence_.store(0, std::memory_order_relaxed);
    gear_.store(0, std::memory_order_relaxed);
    cruise_control_.store(0.0f, std::memory_order_relaxed);
    fuel_.store(-1.0f, std::memory_order_relaxed);
    map_scale_.store(1.0f, std::memory_order_relaxed);
    trip_tracker_.reset_fuel_baseline();

    last_rpm_update_ns_.store(0, std::memory_order_relaxed);
    last_speed_update_ns_.store(0, std::memory_order_relaxed);
    last_cruise_update_ns_.store(0, std::memory_order_relaxed);
    last_speed_limit_update_ns_.store(0, std::memory_order_relaxed);
    last_retarder_update_ns_.store(0, std::memory_order_relaxed);
    last_motor_brake_update_ns_.store(0, std::memory_order_relaxed);
    last_throttle_update_ns_.store(0, std::memory_order_relaxed);
    last_input_throttle_update_ns_.store(0, std::memory_order_relaxed);
    last_brake_update_ns_.store(0, std::memory_order_relaxed);
    last_input_clutch_update_ns_.store(0, std::memory_order_relaxed);
    last_gear_update_ns_.store(0, std::memory_order_relaxed);
    last_clutch_update_ns_.store(0, std::memory_order_relaxed);
    last_fuel_update_ns_.store(0, std::memory_order_relaxed);
    last_world_placement_update_ns_ = 0;
    telemetry_stale_warning_active_ = false;
    driver_throttle_warning_active_ = false;
    input_inactive_warning_active_ = false;

    minimum_gear_.store(0, std::memory_order_relaxed);
    engine_running_ = false;
    selected_start_gear_ = 0;
    minimum_gear_locked_.store(false, std::memory_order_relaxed);
    previous_gear_ = 0;
    previous_speed_ = 0.0f;
    speed_delta_ = 0.0f;
    previous_cruise_ = 0.0f;
    last_frame_time_ = {};
    last_pending_persistence_retry_time_ = {};
    throttle_active_ = false;
    throttle_active_updates_ = 0.0f;
    throttle_inactive_updates_ = 0.0f;
    telemetry_log_counter_ = 0;
    last_gear_observation_time_ = {};
    longitudinal_acceleration_.store(0.0f, std::memory_order_relaxed);
    last_acceleration_update_ns_.store(0, std::memory_order_relaxed);
    acceleration_channel_available_.store(false, std::memory_order_relaxed);
}

scs_result_t Telemetry::initialize(const scs_telemetry_init_params_v100_t& params)
{
    if (initialized_.load(std::memory_order_acquire))
        return SCS_RESULT_already_registered;
    if (!params.register_for_channel || !params.unregister_from_channel ||
        !params.register_for_event || !params.unregister_from_event)
        return SCS_RESULT_invalid_parameter;

    reset_runtime_state();
    log_ = params.common.log;
    unregister_from_channel_ = params.unregister_from_channel;
    unregister_from_event_ = params.unregister_from_event;

    if (config_path_.empty())
        config_.load(log_);
    else
        config_.load_from_path(config_path_, log_);
    if (!gearbox_mode_resync_token_initialized_)
    {
        // A non-zero value present at startup is the saved counter baseline,
        // not an instruction to replay an old resynchronization request.
        last_processed_gearbox_mode_resync_request_ =
            config_.gearbox_mode_resync_request;
        gearbox_mode_resync_token_initialized_ = true;
    }
    // Existing values are the baseline, not a command to print a report at
    // startup or after the Telemetry API is reinitialized.
    last_processed_truck_knowledge_report_request_ =
        config_.truck_knowledge_report_request;
    last_processed_truck_knowledge_export_request_ =
        config_.truck_knowledge_export_request;
    last_processed_truck_knowledge_reset_request_ =
        config_.truck_knowledge_reset_request;
    input_device_.set_logger([this](const char* message) { this->log(message); });

    const char* game_name = params.common.game_name
        ? params.common.game_name
        : "Unknown SCS game";
    const char* game_id = params.common.game_id
        ? params.common.game_id
        : "unknown";
    open_file_log(game_name, game_id, params.common.game_version);
    char game_message[256];
    std::snprintf(
        game_message, sizeof(game_message),
        "EcoDrive: Game detected: %s (%s), SCS game-data version %u.%u.",
        game_name, game_id,
        SCS_GET_MAJOR_VERSION(params.common.game_version),
        SCS_GET_MINOR_VERSION(params.common.game_version));
    log(game_message);

    if (std::strcmp(game_id, "ats") == 0)
    {
        log(
            "EcoDrive: ATS requires the game to start in Sequential mode for automatic shifting; gear commands use the SCS semantic gearup/geardown inputs.");
    }

    // Control-critical telemetry must be available before automatic shifting is
    // enabled. Optional channels only disable the feature that depends on them.
    const TelemetryChannelRegistration channels[] =
    {
        { CHANNEL_RPM, SCS_VALUE_TYPE_float, SCS_TELEMETRY_CHANNEL_FLAG_each_frame, true },
        { CHANNEL_SPEED, SCS_VALUE_TYPE_float, SCS_TELEMETRY_CHANNEL_FLAG_each_frame, true },
        { CHANNEL_LOCAL_ACCELERATION, SCS_VALUE_TYPE_fvector, SCS_TELEMETRY_CHANNEL_FLAG_each_frame, false },
        { CHANNEL_THROTTLE, SCS_VALUE_TYPE_float, SCS_TELEMETRY_CHANNEL_FLAG_each_frame, true },
        { CHANNEL_INPUT_THROTTLE, SCS_VALUE_TYPE_float, SCS_TELEMETRY_CHANNEL_FLAG_each_frame, false },
        { CHANNEL_INPUT_BRAKE, SCS_VALUE_TYPE_float, SCS_TELEMETRY_CHANNEL_FLAG_each_frame, true },
        { CHANNEL_INPUT_CLUTCH, SCS_VALUE_TYPE_float, SCS_TELEMETRY_CHANNEL_FLAG_each_frame, false },
        { CHANNEL_GEAR, SCS_VALUE_TYPE_s32, SCS_TELEMETRY_CHANNEL_FLAG_each_frame, true },
        { CHANNEL_CLUTCH, SCS_VALUE_TYPE_float, SCS_TELEMETRY_CHANNEL_FLAG_each_frame, true },

        { CHANNEL_CRUISE, SCS_VALUE_TYPE_float, SCS_TELEMETRY_CHANNEL_FLAG_none, false },
        { CHANNEL_FUEL, SCS_VALUE_TYPE_float, SCS_TELEMETRY_CHANNEL_FLAG_each_frame, false },
        { CHANNEL_LOCAL_SCALE, SCS_VALUE_TYPE_float, SCS_TELEMETRY_CHANNEL_FLAG_each_frame, false },
        { CHANNEL_WORLD_PLACEMENT, SCS_VALUE_TYPE_dplacement, SCS_TELEMETRY_CHANNEL_FLAG_none, false },
        { CHANNEL_MOTOR_BRAKE, SCS_VALUE_TYPE_bool, SCS_TELEMETRY_CHANNEL_FLAG_none, false },
        { CHANNEL_RETARDER_LEVEL, SCS_VALUE_TYPE_u32, SCS_TELEMETRY_CHANNEL_FLAG_none, false },
        { CHANNEL_SPEED_LIMIT, SCS_VALUE_TYPE_float, SCS_TELEMETRY_CHANNEL_FLAG_each_frame, false },
    };

    const TelemetryEventRegistration events[] =
    {
        { SCS_TELEMETRY_EVENT_configuration, "configuration", false, telemetry_configuration_callback },
        { SCS_TELEMETRY_EVENT_frame_end, "frame_end", true, telemetry_frame_end_callback }
    };

    const scs_result_t registration_result = register_telemetry_callbacks(
        params.register_for_channel,
        params.unregister_from_channel,
        params.register_for_event,
        params.unregister_from_event,
        channels,
        sizeof(channels) / sizeof(channels[0]),
        events,
        sizeof(events) / sizeof(events[0]),
        telemetry_channel_callback,
        this,
        registration_state_,
        [this](const char* message) { this->log(message); });

    if (registration_result != SCS_RESULT_ok)
    {
        log("EcoDrive: telemetry initialization aborted; successfully registered callbacks were rolled back.");
        input_device_.set_logger({});
        close_file_log();
        log_ = nullptr;
        unregister_from_channel_ = nullptr;
        unregister_from_event_ = nullptr;
        return registration_result;
    }

    const auto channel_registered = [this](const char* name)
    {
        return std::any_of(
            registration_state_.channels.begin(),
            registration_state_.channels.end(),
            [name](const TelemetryChannelRegistration& channel)
            {
                return std::strcmp(channel.name, name) == 0;
            });
    };
    const bool retarder_registered = channel_registered(CHANNEL_RETARDER_LEVEL);
    const bool cruise_registered = channel_registered(CHANNEL_CRUISE);
    const bool motor_brake_registered = channel_registered(CHANNEL_MOTOR_BRAKE);
    const bool fuel_registered = channel_registered(CHANNEL_FUEL);
    const bool speed_limit_registered = channel_registered(CHANNEL_SPEED_LIMIT);
    const bool world_placement_registered = channel_registered(CHANNEL_WORLD_PLACEMENT);
    const bool acceleration_registered = channel_registered(CHANNEL_LOCAL_ACCELERATION);
    acceleration_channel_available_.store(acceleration_registered, std::memory_order_release);
    const bool input_throttle_registered = channel_registered(CHANNEL_INPUT_THROTTLE);
    const bool input_clutch_registered = channel_registered(CHANNEL_INPUT_CLUTCH);
    retarder_channel_available_.store(
        retarder_registered, std::memory_order_release);
    cruise_channel_available_.store(
        cruise_registered, std::memory_order_release);
    motor_brake_channel_available_.store(
        motor_brake_registered, std::memory_order_release);
    fuel_channel_available_.store(
        fuel_registered, std::memory_order_release);
    input_throttle_channel_available_.store(
        input_throttle_registered, std::memory_order_release);
    input_clutch_channel_available_.store(
        input_clutch_registered, std::memory_order_release);
    speed_limit_channel_available_.store(
        speed_limit_registered, std::memory_order_release);
    world_placement_channel_available_.store(
        world_placement_registered, std::memory_order_release);
    if (!input_clutch_registered)
        log("EcoDrive: player clutch-input telemetry unavailable; neutral recovery diagnostics cannot compare commanded input with effective clutch.");
    if (!retarder_registered)
        log("EcoDrive: retarder telemetry unavailable; retarder-dependent downshifts are disabled and snapshots will show N/A.");
    if (!motor_brake_registered)
        log("EcoDrive: motor-brake telemetry unavailable; motor-brake-dependent downshifts are disabled and snapshots will show N/A.");
    if (!cruise_registered)
        log("EcoDrive: cruise-control set-speed telemetry unavailable; cruise shifting and sailing cannot be verified.");
    if (!fuel_registered)
        log("EcoDrive: fuel amount telemetry unavailable; trip fuel consumption will be omitted.");
    if (!acceleration_registered)
        log("EcoDrive: local acceleration telemetry unavailable; powertrain observation logs will omit acceleration.");

    initialized_.store(true, std::memory_order_release);
    minimum_gear_.store(calculate_dynamic_takeoff_gear(), std::memory_order_relaxed);
    log("EcoDrive: Telemetry subsystem successfully initialized.");
    return SCS_RESULT_ok;
}

void Telemetry::shutdown()
{
    if (!initialized_.load(std::memory_order_acquire) &&
        registration_state_.empty() && !file_logger_.is_open() &&
        !trace_recorder_.is_open())
        return;

    // Make any late SDK callback a no-op before unregistering subscriptions.
    initialized_.store(false, std::memory_order_release);
    stop_trace_recording();
    registration_state_.unregister_all(
        unregister_from_channel_,
        unregister_from_event_,
        [this](const char* message) { this->log(message); });

    // Commit the latest fuel reading even when the last 60-second accounting
    // checkpoint was not reached before plugin shutdown.
    trip_tracker_.flush_pending_fuel_accounting();
    save_learning_for_current_truck();
    flush_active_truck_card();
    save_truck_knowledge_catalog();
    retry_pending_persistence_saves(true);
    const std::size_t unsaved_snapshots =
        persistence_store_.pending_snapshot_count();
    if (unsaved_snapshots > 0)
    {
        char message[192];
        std::snprintf(
            message, sizeof(message),
            "EcoDrive: %zu deferred persistence snapshot(s) remain unsaved after the final shutdown retry; they will be lost when the plugin unloads.",
            unsaved_snapshots);
        log(message, FileLogSeverity::warning);
    }
    // Write the final summary while the last telemetry snapshot is still
    // available; reset_runtime_state() deliberately clears gear/speed/RPM.
    close_file_log();
    reset_runtime_state();
    input_device_.set_logger({});
    unregister_from_channel_ = nullptr;
    unregister_from_event_ = nullptr;
    log_ = nullptr;
}

SCSAPI_VOID Telemetry::telemetry_channel_callback(const scs_string_t name, const scs_u32_t index, const scs_value_t* const value, const scs_context_t context)
{
    auto* self = static_cast<Telemetry*>(context);
    if (self) self->handle_channel(name, index, value);
}

SCSAPI_VOID Telemetry::telemetry_configuration_callback(const scs_event_t, const void* const event_info, const scs_context_t context)
{
    auto* self = static_cast<Telemetry*>(context);
    if (self &&
        self->initialized_.load(std::memory_order_acquire) &&
        event_info)
    {
        self->handle_configuration(
            static_cast<const scs_telemetry_configuration_t*>(event_info));
    }
}

SCSAPI_VOID Telemetry::telemetry_frame_end_callback(const scs_event_t, const void* const, const scs_context_t context)
{
    auto* self = static_cast<Telemetry*>(context);
    if (self && self->initialized_.load(std::memory_order_acquire))
        self->on_frame_end();
}

void Telemetry::handle_channel(const scs_string_t name, const scs_u32_t index, const scs_value_t* const value)
{
    if (!name || !value)
        return;

    const std::int64_t stamp = monotonic_time_ns(*time_source_);
    if (std::strcmp(name, CHANNEL_RPM) == 0 && value->type == SCS_VALUE_TYPE_float)
    {
        const float sample = value->value_float.value;
        if (std::isfinite(sample) && sample >= 0.0f && sample <= 20000.0f)
        {
            rpm_.store(sample, std::memory_order_relaxed);
            last_rpm_update_ns_.store(stamp, std::memory_order_relaxed);
        }
    }
    else if (std::strcmp(name, CHANNEL_SPEED) == 0 && value->type == SCS_VALUE_TYPE_float)
    {
        const float sample = value->value_float.value;
        if (std::isfinite(sample) && std::fabs(sample) <= 150.0f)
        {
            speed_.store(sample, std::memory_order_relaxed);
            last_speed_update_ns_.store(stamp, std::memory_order_relaxed);
        }
    }
    else if (std::strcmp(name, CHANNEL_THROTTLE) == 0 && value->type == SCS_VALUE_TYPE_float)
    {
        const float sample = value->value_float.value;
        if (std::isfinite(sample) && sample >= -0.02f && sample <= 1.02f)
        {
            throttle_.store(std::clamp(sample, 0.0f, 1.0f), std::memory_order_relaxed);
            last_throttle_update_ns_.store(stamp, std::memory_order_relaxed);
        }
    }
    else if (std::strcmp(name, CHANNEL_INPUT_THROTTLE) == 0 && value->type == SCS_VALUE_TYPE_float)
    {
        const float sample = value->value_float.value;
        if (std::isfinite(sample) && sample >= -0.02f && sample <= 1.02f)
        {
            input_throttle_.store(std::clamp(sample, 0.0f, 1.0f), std::memory_order_relaxed);
            last_input_throttle_update_ns_.store(stamp, std::memory_order_relaxed);
        }
    }
    else if (std::strcmp(name, CHANNEL_INPUT_BRAKE) == 0 && value->type == SCS_VALUE_TYPE_float)
    {
        const float sample = value->value_float.value;
        if (std::isfinite(sample) && sample >= -0.02f && sample <= 1.02f)
        {
            input_brake_.store(std::clamp(sample, 0.0f, 1.0f), std::memory_order_relaxed);
            last_brake_update_ns_.store(stamp, std::memory_order_relaxed);
        }
    }
    else if (std::strcmp(name, CHANNEL_INPUT_CLUTCH) == 0 && value->type == SCS_VALUE_TYPE_float)
    {
        const float sample = value->value_float.value;
        if (std::isfinite(sample) && sample >= -0.02f && sample <= 1.02f)
        {
            input_clutch_.store(std::clamp(sample, 0.0f, 1.0f), std::memory_order_relaxed);
            last_input_clutch_update_ns_.store(stamp, std::memory_order_relaxed);
        }
    }
    else if (std::strcmp(name, CHANNEL_GEAR) == 0 && value->type == SCS_VALUE_TYPE_s32)
    {
        const int sample = value->value_s32.value;
        if (sample >= -32 && sample <= 32)
        {
            gear_.store(sample, std::memory_order_relaxed);
            last_gear_update_ns_.store(stamp, std::memory_order_relaxed);
        }
    }
    else if (std::strcmp(name, CHANNEL_CLUTCH) == 0 && value->type == SCS_VALUE_TYPE_float)
    {
        const float sample = value->value_float.value;
        if (std::isfinite(sample) && sample >= -0.02f && sample <= 1.02f)
        {
            clutch_.store(std::clamp(sample, 0.0f, 1.0f), std::memory_order_relaxed);
            last_clutch_update_ns_.store(stamp, std::memory_order_relaxed);
            clutch_sample_sequence_.fetch_add(1, std::memory_order_release);
        }
    }
    else if (std::strcmp(name, CHANNEL_LOCAL_ACCELERATION) == 0 && value->type == SCS_VALUE_TYPE_fvector)
    {
        // SCS local coordinates: X right, Y up, Z backwards.
        // Negating Z therefore gives positive acceleration in the direction of travel.
        const float forward_acceleration = -value->value_fvector.z;
        if (std::isfinite(value->value_fvector.x) &&
            std::isfinite(value->value_fvector.y) &&
            std::isfinite(forward_acceleration) &&
            std::fabs(value->value_fvector.x) <= 100.0f &&
            std::fabs(value->value_fvector.y) <= 100.0f &&
            std::fabs(forward_acceleration) <= 100.0f)
        {
            longitudinal_acceleration_.store(forward_acceleration, std::memory_order_relaxed);
            last_acceleration_update_ns_.store(stamp, std::memory_order_relaxed);
        }
    }
    else if (std::strcmp(name, CHANNEL_CRUISE) == 0 && value->type == SCS_VALUE_TYPE_float)
    {
        const float sample = value->value_float.value;
        if (std::isfinite(sample) && sample >= 0.0f && sample <= 100.0f)
        {
            cruise_control_.store(sample, std::memory_order_relaxed);
            last_cruise_update_ns_.store(stamp, std::memory_order_relaxed);
        }
    }
    else if (std::strcmp(name, CHANNEL_FUEL) == 0 && value->type == SCS_VALUE_TYPE_float)
    {
        const float sample = value->value_float.value;
        if (std::isfinite(sample) && sample >= 0.0f && sample <= 10000.0f)
        {
            fuel_.store(sample, std::memory_order_relaxed);
            last_fuel_update_ns_.store(stamp, std::memory_order_relaxed);
        }
    }
    else if (std::strcmp(name, CHANNEL_LOCAL_SCALE) == 0 &&
             value->type == SCS_VALUE_TYPE_float)
    {
        // SCS local.scale is the simulated-time/distance multiplier for
        // non-1:1 maps. A missing channel on a 1:1 map intentionally defaults
        // to 1.0; reject invalid samples rather than corrupting trip distance.
        const float sample = value->value_float.value;
        if (std::isfinite(sample) && sample > 0.0f && sample <= 1000.0f)
            map_scale_.store(sample, std::memory_order_relaxed);
    }
    else if (std::strcmp(name, CHANNEL_WORLD_PLACEMENT) == 0 &&
             value->type == SCS_VALUE_TYPE_dplacement)
    {
        // The SCS Euler pitch is stored in turns: 0.25 represents +90 degrees.
        // Road grade is rise/run, so convert pitch to radians before applying tan().
        constexpr float TWO_PI = 6.28318530718f;
        constexpr float MAX_VALID_PITCH_UNITS = 0.125f; // Ignore pitches beyond +/-45 degrees.
        const float pitch_units = value->value_dplacement.orientation.pitch;
        if (std::isfinite(pitch_units) &&
            std::fabs(pitch_units) <= MAX_VALID_PITCH_UNITS)
        {
            const float pitch_radians = pitch_units * TWO_PI;
            const float grade = std::clamp(
                std::tan(pitch_radians) * 100.0f,
                -25.0f,
                25.0f);
            if (std::isfinite(grade))
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                const float elapsed_seconds =
                    last_world_placement_update_ns_ > 0 &&
                    stamp > last_world_placement_update_ns_
                        ? std::clamp(
                              static_cast<float>(
                                  stamp - last_world_placement_update_ns_) /
                                  1000000000.0f,
                              0.0f, MAX_ELAPSED_TIMER_SECONDS)
                        : 1.0f / 60.0f;
                last_world_placement_update_ns_ = stamp;
                powertrain_context_.grade_percent = update_grade_ema(
                    powertrain_context_.grade_percent,
                    grade,
                    elapsed_seconds);
            }
        }
    }
    else if (std::strcmp(name, CHANNEL_MOTOR_BRAKE) == 0 && value->type == SCS_VALUE_TYPE_bool)
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        powertrain_context_.motor_brake_active = value->value_bool.value != 0;
        last_motor_brake_update_ns_.store(stamp, std::memory_order_relaxed);
    }
    else if (std::strcmp(name, CHANNEL_RETARDER_LEVEL) == 0 && value->type == SCS_VALUE_TYPE_u32)
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        powertrain_context_.retarder_level = static_cast<int>(
            std::min<scs_u32_t>(value->value_u32.value, 20u));
        last_retarder_update_ns_.store(stamp, std::memory_order_relaxed);
    }
    else if (std::strcmp(name, CHANNEL_SPEED_LIMIT) == 0 && value->type == SCS_VALUE_TYPE_float)
    {
        const float sample = value->value_float.value;
        if (std::isfinite(sample) && sample >= 0.0f && sample <= 100.0f)
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            powertrain_context_.speed_limit_mps = sample;
            last_speed_limit_update_ns_.store(stamp, std::memory_order_relaxed);
        }
    }
}
void Telemetry::handle_configuration(const scs_telemetry_configuration_t* config)
{
    if (!config || !config->id)
        return;

    // Treat a null attribute list as an empty configuration snapshot. In
    // particular, it must not bypass the incomplete-truck safety gate.
    scs_named_value_t empty_attributes{};
    const scs_named_value_t* attributes =
        config->attributes ? config->attributes : &empty_attributes;

    const bool truck_configuration =
        std::strcmp(config->id, SCS_TELEMETRY_CONFIG_truck) == 0;
    const bool job_configuration =
        std::strcmp(config->id, SCS_TELEMETRY_CONFIG_job) == 0;

    if (!truck_configuration && !job_configuration)
        return;

    // Preserve the outgoing truck's final partial-session counters and wheel
    // calibration before the configuration callback resets its powertrain data.
    flush_active_truck_card();

    std::string configured_learning_key;
    TruckKnowledgeDescriptor configured_truck_descriptor;
    std::string truck_message;
    bool truck_metadata_ready = false;
    bool truck_identity_changed = false;
    std::string configured_truck_identity;
    std::string job_message;
    float configured_job_cargo_mass_kg = 0.0f;

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (truck_configuration)
        {
            truck_brand_.clear();
            truck_name_.clear();
            truck_id_.clear();
            powertrain_context_.forward_ratios.clear();
            powertrain_context_.differential_ratio = 0.0f;
            powertrain_context_.wheel_radius = 0.51f;
            powertrain_context_.wheel_radius_calibrated = false;
            powertrain_context_.rpm_limit = 2300.0f;
            powertrain_context_.grade_percent = 0.0f;
            // A truck-configuration refresh must not erase the active job:
            // SCS can deliver the job callback before a later truck refresh.
            powertrain_context_.cargo_mass_kg =
                active_job_valid_ ? active_job_cargo_mass_kg_ : 0.0f;
            powertrain_context_.has_job =
                active_job_valid_ && active_job_cargo_mass_kg_ > 0.1f;
            powertrain_context_.motor_brake_active = false;
            powertrain_context_.retarder_level = 0;
            powertrain_context_.speed_limit_mps = 0.0f;
            // These values were cleared above. Their old timestamps must not
            // make the next truck inherit fresh status from the previous one.
            last_motor_brake_update_ns_.store(0, std::memory_order_release);
            last_retarder_update_ns_.store(0, std::memory_order_release);
            last_speed_limit_update_ns_.store(0, std::memory_order_release);
            last_fuel_update_ns_.store(0, std::memory_order_release);
            last_world_placement_update_ns_ = 0;
            fuel_.store(-1.0f, std::memory_order_relaxed);
            detected_forward_gears_ = 0;

            for (const scs_named_value_t* current = attributes;
                 current->name != nullptr; ++current)
            {
                if (std::strcmp(current->name, SCS_TELEMETRY_CONFIG_ATTRIBUTE_brand) == 0 &&
                    current->value.type == SCS_VALUE_TYPE_string &&
                    current->value.value_string.value)
                    truck_brand_ = current->value.value_string.value;
                else if (std::strcmp(current->name, SCS_TELEMETRY_CONFIG_ATTRIBUTE_name) == 0 &&
                         current->value.type == SCS_VALUE_TYPE_string &&
                         current->value.value_string.value)
                    truck_name_ = current->value.value_string.value;
                else if (std::strcmp(current->name, SCS_TELEMETRY_CONFIG_ATTRIBUTE_id) == 0 &&
                         current->value.type == SCS_VALUE_TYPE_string &&
                         current->value.value_string.value)
                    truck_id_ = current->value.value_string.value;
                else if (std::strcmp(current->name, SCS_TELEMETRY_CONFIG_ATTRIBUTE_forward_gear_count) == 0 &&
                         current->value.type == SCS_VALUE_TYPE_u32)
                    detected_forward_gears_ = static_cast<int>(
                        std::min<scs_u32_t>(current->value.value_u32.value, 32u));
                else if (std::strcmp(current->name, SCS_TELEMETRY_CONFIG_ATTRIBUTE_rpm_limit) == 0 &&
                         current->value.type == SCS_VALUE_TYPE_float)
                {
                    const float value = current->value.value_float.value;
                    if (std::isfinite(value) && value >= 500.0f && value <= 20000.0f)
                    {
                        powertrain_context_.rpm_limit = value;
                    }
                }
                else if (std::strcmp(current->name, SCS_TELEMETRY_CONFIG_ATTRIBUTE_differential_ratio) == 0 &&
                         current->value.type == SCS_VALUE_TYPE_float)
                {
                    const float value = current->value.value_float.value;
                    if (std::isfinite(value) && value > 0.0f && value <= 20.0f)
                        powertrain_context_.differential_ratio = value;
                }
                else if (std::strcmp(current->name, SCS_TELEMETRY_CONFIG_ATTRIBUTE_forward_ratio) == 0 &&
                         current->value.type == SCS_VALUE_TYPE_float &&
                         current->index != SCS_U32_NIL &&
                         current->index < 32)
                {
                    const float value = current->value.value_float.value;
                    if (std::isfinite(value) && value > 0.0f && value <= 30.0f)
                    {
                        if (powertrain_context_.forward_ratios.size() <= current->index)
                            powertrain_context_.forward_ratios.resize(current->index + 1, 0.0f);
                        powertrain_context_.forward_ratios[current->index] = value;
                    }
                }
            }

            // Do not create a learning key from a transient empty/partial
            // startup callback. Identity plus a real forward-gear count are
            // the minimum metadata needed to identify a usable truck.
            const bool has_identity =
                !truck_id_.empty() ||
                (!truck_brand_.empty() && !truck_name_.empty());
            truck_metadata_ready =
                has_identity && detected_forward_gears_ > 0;
            if (truck_metadata_ready)
            {
                configured_truck_identity = !truck_id_.empty()
                    ? truck_id_
                    : truck_brand_ + "|" + truck_name_;

                const bool have_previous_complete_identity =
                    !last_complete_truck_id_.empty() ||
                    (!last_complete_truck_brand_.empty() &&
                     !last_complete_truck_name_.empty());
                if (have_previous_complete_identity)
                {
                    if (!last_complete_truck_id_.empty() &&
                        !truck_id_.empty())
                    {
                        truck_identity_changed =
                            last_complete_truck_id_ != truck_id_;
                    }
                    else if (!last_complete_truck_brand_.empty() &&
                             !last_complete_truck_name_.empty() &&
                             !truck_brand_.empty() && !truck_name_.empty())
                    {
                        truck_identity_changed =
                            last_complete_truck_brand_ != truck_brand_ ||
                            last_complete_truck_name_ != truck_name_;
                    }
                    else
                    {
                        // No comparable identity fields: fail closed rather
                        // than reuse another vehicle's cached gear ratios.
                        truck_identity_changed = true;
                    }
                }

                last_complete_truck_id_ = truck_id_;
                last_complete_truck_brand_ = truck_brand_;
                last_complete_truck_name_ = truck_name_;
            }
            const bool was_incomplete =
                truck_configuration_incomplete_.exchange(
                    !truck_metadata_ready, std::memory_order_acq_rel);

            if (truck_metadata_ready)
            {
                configured_learning_key = learning_profile_key(
                    configured_truck_identity,
                    detected_forward_gears_,
                    powertrain_context_.differential_ratio,
                    powertrain_context_.forward_ratios);
                configured_truck_descriptor.identity = configured_truck_identity;
                configured_truck_descriptor.brand = truck_brand_;
                configured_truck_descriptor.name = truck_name_;
                configured_truck_descriptor.forward_gears = detected_forward_gears_;
                configured_truck_descriptor.differential_ratio =
                    powertrain_context_.differential_ratio;
                configured_truck_descriptor.rpm_limit = powertrain_context_.rpm_limit;
                configured_truck_descriptor.forward_ratios =
                    powertrain_context_.forward_ratios;
                std::size_t usable_ratio_count = 0;
                std::size_t contiguous_ratio_count = 0;
                for (int gear = 1; gear <= detected_forward_gears_; ++gear)
                {
                    const float ratio = powertrain_context_.get_ratio(gear);
                    if (ratio > 0.0f)
                    {
                        ++usable_ratio_count;
                        if (static_cast<std::size_t>(gear) ==
                            contiguous_ratio_count + 1)
                            ++contiguous_ratio_count;
                    }
                }
                char message[320];
                std::snprintf(
                    message, sizeof(message),
                    "EcoDrive: Truck detected: %s %s (ID: %s, Forward Gears: %d, Diff: %.2f) | valid ratios %zu/%d, contiguous from gear 1: %zu/%d",
                    truck_brand_.c_str(), truck_name_.c_str(), truck_id_.c_str(),
                    detected_forward_gears_, powertrain_context_.differential_ratio,
                    usable_ratio_count, detected_forward_gears_,
                    contiguous_ratio_count, detected_forward_gears_);
                truck_message = message;
                if (was_incomplete)
                    truck_message += " | truck metadata complete; automatic control may resume.";
            }
            else if (!was_incomplete)
            {
                truck_message =
                    "EcoDrive: truck configuration incomplete (identity or forward-gear count missing); automatic shifting paused until valid metadata arrives.";
            }
        }
        else
        {
            active_job_valid_ = false;
            active_job_cargo_mass_kg_ = 0.0f;
            powertrain_context_.has_job = false;
            powertrain_context_.cargo_mass_kg = 0.0f;
            for (const scs_named_value_t* current = attributes;
                 current->name != nullptr; ++current)
            {
                if (std::strcmp(current->name, SCS_TELEMETRY_CONFIG_ATTRIBUTE_cargo_mass) == 0 &&
                    current->value.type == SCS_VALUE_TYPE_float)
                {
                    const float value = current->value.value_float.value;
                    if (std::isfinite(value) && value >= 0.0f && value <= 1000000.0f)
                    {
                        active_job_cargo_mass_kg_ = value;
                        active_job_valid_ = true;
                        powertrain_context_.cargo_mass_kg = value;
                        powertrain_context_.has_job = value > 0.1f;
                    }
                }
            }

            configured_job_cargo_mass_kg =
                powertrain_context_.cargo_mass_kg;
            if (powertrain_context_.has_job)
            {
                char message[128];
                std::snprintf(message, sizeof(message),
                    "EcoDrive: Active job cargo mass: %.0f kg",
                    powertrain_context_.cargo_mass_kg);
                job_message = message;
            }
        }
    }

    if (truck_configuration)
    {
        if (truck_identity_changed)
        {
            // The session launch preference and any pending standstill latch
            // belong to the outgoing truck and must not cross a vehicle swap.
            selected_start_gear_ = 0;
            shifter_.reset();
            coasting_.invalidate_cruise_sailing_ratio_snapshot();
            log("EcoDrive: truck identity changed; cleared the previous truck's session launch gear and invalidated its cruise-sailing ratio snapshot.");
        }
        bool restored_catalog_wheel_radius = false;
        // Fuel values belong to the selected vehicle. Wait for a fresh channel
        // sample instead of comparing the new tank against the previous truck.
        trip_tracker_.reset_fuel_baseline();
        if (truck_metadata_ready && !configured_learning_key.empty())
        {
            const bool same_learning_profile =
                configured_learning_key == learning_truck_id_;
            load_learning_for_truck(configured_learning_key);
            load_truck_knowledge_catalog();
            const TruckKnowledgeSelection prior_card =
                truck_knowledge_catalog_.find(configured_truck_descriptor);
            const auto now_wall = time_source_->wall_now().time_since_epoch();
            const std::uint64_t now_unix_seconds =
                static_cast<std::uint64_t>(
                    std::max<std::int64_t>(
                        0,
                        std::chrono::duration_cast<std::chrono::seconds>(
                            now_wall).count()));
            const std::string persisted_donor_fingerprint =
                prior_card.match == TruckKnowledgeMatch::exact &&
                prior_card.card_index <
                    truck_knowledge_catalog_.cards().size()
                    ? truck_knowledge_catalog_.cards()[prior_card.card_index]
                          .borrowed_source_profile_fingerprint
                    : std::string{};
            const TruckKnowledgeSelection compatible_prior =
                truck_knowledge_catalog_.find_compatible_prior(
                    configured_truck_descriptor, now_unix_seconds,
                    persisted_donor_fingerprint);
            active_truck_card_index_ =
                truck_knowledge_catalog_.upsert(configured_truck_descriptor);
            if (prior_card.match != TruckKnowledgeMatch::exact &&
                adaptive_learner_.has_data() &&
                active_truck_card_index_ !=
                    TruckKnowledgeCatalog::invalid_index())
            {
                // A pre-catalogue exact-key profile is already established;
                // persist that exemption so the next restart stays immediate.
                truck_knowledge_catalog_.cards()[active_truck_card_index_]
                    .warmup_complete = true;
            }
            if (prior_card.match == TruckKnowledgeMatch::exact &&
                active_truck_card_index_ != TruckKnowledgeCatalog::invalid_index())
            {
                const TruckKnowledgeCard& card =
                    truck_knowledge_catalog_.cards()[active_truck_card_index_];
                if (card.wheel_radius_samples > 0)
                {
                    std::lock_guard<std::mutex> lock(state_mutex_);
                    powertrain_context_.wheel_radius =
                        card.calibrated_wheel_radius;
                    powertrain_context_.wheel_radius_calibrated = true;
                    last_catalog_wheel_radius_ =
                        card.calibrated_wheel_radius;
                    restored_catalog_wheel_radius = true;
                    log("EcoDrive: restored calibrated wheel radius from the exact truck card.");
                }
            }
            // Existing exact adaptive files remain immediately useful. A new
            // profile records observations during its warm-up, but its learned
            // recommendations stay disabled until time and sample thresholds
            // have both been satisfied.
            if (!same_learning_profile)
            {
                const bool saved_card_completed =
                    prior_card.match == TruckKnowledgeMatch::exact &&
                    truck_knowledge_catalog_.training_complete(
                        prior_card.card_index);
                adaptive_learner_.set_recommendations_enabled(
                    should_enable_truck_recommendations(
                        prior_card.match,
                        adaptive_learner_.has_data(),
                        saved_card_completed));
            }
            if (active_truck_card_index_ !=
                TruckKnowledgeCatalog::invalid_index())
            {
                const bool local_warmup_complete =
                    truck_knowledge_catalog_.training_complete(
                        active_truck_card_index_);
                const bool keep_loaded_prior =
                    same_learning_profile &&
                    borrowed_adaptive_prior_.has_data() &&
                    !local_warmup_complete;

                if (local_warmup_complete)
                {
                    // Retain the donor provenance as history, but stop applying
                    // its hint once destination-local training has completed.
                    borrowed_adaptive_prior_.reset();
                    borrowed_prior_card_index_ =
                        TruckKnowledgeCatalog::invalid_index();
                }
                else if (!keep_loaded_prior)
                {
                    borrowed_adaptive_prior_.reset();
                    borrowed_prior_card_index_ =
                        TruckKnowledgeCatalog::invalid_index();
                    TruckKnowledgeCard& destination =
                        truck_knowledge_catalog_.cards()[active_truck_card_index_];
                    destination.borrowed_source_identity.clear();
                    destination.borrowed_source_profile_fingerprint.clear();
                    destination.borrowed_similarity_score = 0.0f;
                    destination.borrowed_confidence = 0.0f;
                    destination.borrowed_evidence_timestamp_unix_seconds = 0;
                    destination.borrowed_evidence_age_seconds = 0;

                    if (compatible_prior.match == TruckKnowledgeMatch::similar)
                    {
                        load_borrowed_prior_for_card(
                            active_truck_card_index_, compatible_prior);
                    }
                }
            }

            last_catalog_observation_count_ =
                truck_knowledge_catalog_.total_gear_observations(
                    active_truck_card_index_);
            last_gear_observation_time_ = {};
            if (active_truck_card_index_ !=
                TruckKnowledgeCatalog::invalid_index())
            {
                auto& card =
                    truck_knowledge_catalog_.cards()[active_truck_card_index_];
                card.accepted_observations = std::max(
                    card.accepted_observations,
                    last_catalog_observation_count_);
            }
            pending_catalog_observations_ = 0;
            if (!same_learning_profile)
                catalog_driving_seconds_remainder_ = 0.0;
            // Keep an exact-card calibration as the de-duplication baseline.
            // Reset only when this profile has no saved radius to restore.
            if (!restored_catalog_wheel_radius)
                last_catalog_wheel_radius_ = 0.0f;
            save_truck_knowledge_catalog();
        }
        else
        {
            // Never load or save a profile under an incomplete/empty truck
            // identity. Preserve any previous profile on disk, but clear the
            // in-memory learner while the current truck is unidentified.
            save_learning_for_current_truck();
            adaptive_learner_.reset();
            learning_truck_id_.clear();
            learning_file_path_.clear();
            active_truck_card_index_ = TruckKnowledgeCatalog::invalid_index();
        }
        if (truck_metadata_ready && file_logger_.is_open())
        {
            std::size_t valid_ratios = 0;
            for (int gear = 1; gear <= detected_forward_gears_; ++gear)
            {
                if (powertrain_context_.get_ratio(gear) > 0.0f)
                    ++valid_ratios;
            }
            char session_context[768];
            std::snprintf(session_context, sizeof(session_context),
                "EcoDrive: SESSION TRUCK CONTEXT | truck=%s %s | id=%s | forward_gears=%d | valid_ratios=%zu | differential=%.3f | rpm_limit=%.0f | configured_launch_gear=%d | effective_launch_gear=%d | adaptive_learning=%s | local_observations=%llu | local_profile_has_data=%s | cargo_kg=%.0f",
                truck_brand_.c_str(), truck_name_.c_str(), truck_id_.c_str(),
                detected_forward_gears_, valid_ratios,
                powertrain_context_.differential_ratio,
                powertrain_context_.rpm_limit,
                config_.takeoff_gear, calculate_dynamic_takeoff_gear(),
                config_.adaptive_learning_enabled ? "on" : "off",
                static_cast<unsigned long long>(adaptive_learner_.total_observations()),
                adaptive_learner_.has_data() ? "yes" : "no",
                powertrain_context_.cargo_mass_kg);
            log(session_context);
        }
        if (!truck_message.empty())
            log(truck_message.c_str());
        minimum_gear_.store(calculate_dynamic_takeoff_gear(), std::memory_order_relaxed);
        minimum_gear_locked_.store(false, std::memory_order_relaxed);
    }
    else
    {
        // Each job configuration event starts a new job summary. The session
        // accumulator remains intact across deliveries and cargo changes.
        if (trip_tracker_.has_activity())
        {
            auto logger = [this](const char* message) { this->log(message); };
            trip_tracker_.log_report(
                truck_brand_, truck_name_, truck_id_, effective_max_gear(), logger);
        }
        trip_tracker_.reset_job();
        // Look up this delivery's cargo band on the active truck card before
        // recording the new job. Existing outcomes remain separate from the
        // base transmission profile; an unseen band starts with no prior.
        if (active_truck_card_index_ !=
            TruckKnowledgeCatalog::invalid_index())
        {
            const TruckJobKnowledge* prior =
                truck_knowledge_catalog_.job_history(
                    active_truck_card_index_, configured_job_cargo_mass_kg);
            if (prior && prior->observations > 0)
            {
                char history_message[192];
                std::snprintf(
                    history_message, sizeof(history_message),
                    "EcoDrive: found prior cargo-band history: %llu observations, average speed loss %.2f m/s.",
                    static_cast<unsigned long long>(prior->observations),
                    prior->average_speed_loss);
                log(history_message);
            }
            else
                log("EcoDrive: no prior outcomes for this cargo band; using conservative load defaults.");
            truck_knowledge_catalog_.begin_job(
                active_truck_card_index_, configured_job_cargo_mass_kg);
        }
        // Job changes do not reset truck learning; persist the catalogue at
        // this boundary so a game crash cannot lose the previous delivery's
        // accumulated calibration metadata.
        save_truck_knowledge_catalog();
        if (!job_message.empty())
            log(job_message.c_str());
        minimum_gear_.store(calculate_dynamic_takeoff_gear(), std::memory_order_relaxed);
        minimum_gear_locked_.store(false, std::memory_order_relaxed);
    }
}


void Telemetry::stop_trace_recording()
{
    const bool was_open = trace_recorder_.is_open();
    // Do not join the writer from the SCS frame-end callback. It drains its
    // bounded queue and closes the file in the background; lifecycle reset
    // and shutdown perform the final join.
    trace_recorder_.request_stop();
    trace_frame_index_ = 0;
    trace_suppressed_until_disabled_ = false;
    trace_restart_authorized_ = true;
    trace_start_warning_logged_ = false;
    if (was_open && !trace_stop_warning_logged_)
    {
        log("EcoDrive: telemetry trace stopped; the background writer is flushing buffered frames.");
        trace_stop_warning_logged_ = true;
    }
}

void Telemetry::record_trace_frame(
    const char* status,
    float elapsed_updates,
    const PowertrainContext* frame_context)
{
    if (!config_.telemetry_trace_enabled || trace_suppressed_until_disabled_)
    {
        // Keep the event cursors current while capture is disabled so enabling
        // tracing does not replay stale decisions from earlier gameplay.
        trace_last_shift_decision_sequence_ = shifter_.trace_decision_sequence();
        trace_last_skip_rejection_sequence_ = shifter_.trace_skip_rejection_sequence();
        trace_last_sailing_transition_sequence_ = coasting_.sailing_transition_sequence();
        return;
    }

    // The writer can detect a file-size or I/O failure asynchronously. Do
    // not rotate the partial capture and silently restart on the next frame;
    // require the user to cycle the config switch before another attempt.
    if (!trace_recorder_.is_open() &&
        (trace_recorder_.size_limit_reached() || trace_recorder_.failed()) &&
        !trace_restart_authorized_)
    {
        trace_suppressed_until_disabled_ = true;
        if (!trace_stop_warning_logged_)
        {
            char message[320];
            if (trace_recorder_.size_limit_reached())
            {
                std::snprintf(
                    message, sizeof(message),
                    "EcoDrive: telemetry trace reached its %u MB size cap after %llu frames; capture stopped safely. Disable then re-enable telemetry_trace_enabled to start a new capture.",
                    config_.telemetry_trace_max_file_mb,
                    static_cast<unsigned long long>(trace_recorder_.frames_written()));
            }
            else
            {
                std::snprintf(
                    message, sizeof(message),
                    "EcoDrive: telemetry trace stopped (%s); disable then re-enable telemetry_trace_enabled to retry.",
                    trace_recorder_.last_error().c_str());
            }
            log(message);
            trace_stop_warning_logged_ = true;
        }
        return;
    }

    if (!trace_recorder_.is_open())
    {
        // The previous capture may still be draining after a live config
        // toggle. Let the writer finish in the background; do not join it or
        // rotate its file from the telemetry callback.
        if (trace_recorder_.is_flushing())
            return;

        const std::string& module_path = persistence_store_.module_path();
        const std::size_t separator = module_path.find_last_of("\\/");
        if (separator == std::string::npos)
        {
            trace_suppressed_until_disabled_ = true;
            if (!trace_start_warning_logged_)
            {
                log("EcoDrive: telemetry trace could not determine the plugin directory; tracing disabled until the config toggle is cycled.");
                trace_start_warning_logged_ = true;
            }
            return;
        }

        const std::string trace_path =
            module_path.substr(0, separator + 1) + "ecodrive-trace.jsonl";
        const std::uint64_t maximum_bytes =
            static_cast<std::uint64_t>(config_.telemetry_trace_max_file_mb) *
            1024ull * 1024ull;
        if (!trace_recorder_.start(
                trace_path, ECODRIVE_BUILD_ID, maximum_bytes, 60))
        {
            trace_suppressed_until_disabled_ = true;
            if (!trace_start_warning_logged_)
            {
                char message[256];
                std::snprintf(
                    message, sizeof(message),
                    "EcoDrive: telemetry trace could not start (%s); tracing disabled until the config toggle is cycled.",
                    trace_recorder_.last_error().c_str());
                log(message);
                trace_start_warning_logged_ = true;
            }
            return;
        }

        trace_frame_index_ = 0;
        trace_restart_authorized_ = false;
        trace_stop_warning_logged_ = false;

        // Start a new capture boundary. Do not mix input pulses emitted before
        // the user enabled tracing into the first recorded telemetry frame.
        InputEventRecord discarded_events[64]{};
        std::uint64_t discarded_event_count = 0;
        input_device_.drain_emitted_events(
            discarded_events, 64, discarded_event_count);

        log("EcoDrive: bounded telemetry trace started at ecodrive-trace.jsonl; the previous capture, if any, was rotated to ecodrive-trace.jsonl.previous.");
    }

    const std::int64_t now_ns = monotonic_time_ns(*time_source_);
    const auto fresh = [now_ns](const std::atomic<std::int64_t>& updated)
    {
        const std::int64_t stamp = updated.load(std::memory_order_relaxed);
        return stamp > 0 && now_ns >= stamp &&
               now_ns - stamp <= REQUIRED_TELEMETRY_STALE_NS;
    };

    const bool rpm_fresh = fresh(last_rpm_update_ns_);
    const bool speed_fresh = fresh(last_speed_update_ns_);
    const bool effective_throttle_fresh = fresh(last_throttle_update_ns_);
    const bool brake_fresh = fresh(last_brake_update_ns_);
    const bool effective_clutch_fresh = fresh(last_clutch_update_ns_);
    const bool gear_fresh = fresh(last_gear_update_ns_);
    const bool driver_throttle_fresh =
        input_throttle_channel_available_.load(std::memory_order_acquire) &&
        fresh(last_input_throttle_update_ns_);
    const bool driver_clutch_available =
        input_clutch_channel_available_.load(std::memory_order_acquire);
    const bool driver_clutch_fresh =
        driver_clutch_available && fresh(last_input_clutch_update_ns_);
    const bool fuel_available =
        fuel_channel_available_.load(std::memory_order_acquire);
    const bool fuel_fresh = fuel_available && fresh(last_fuel_update_ns_);
    const bool acceleration_available =
        acceleration_channel_available_.load(std::memory_order_acquire);
    const bool acceleration_fresh =
        acceleration_available && fresh(last_acceleration_update_ns_);
    const bool cruise_fresh =
        cruise_channel_available_.load(std::memory_order_acquire) &&
        fresh(last_cruise_update_ns_);
    const bool speed_limit_fresh =
        speed_limit_channel_available_.load(std::memory_order_acquire) &&
        fresh(last_speed_limit_update_ns_);
    const bool retarder_fresh =
        retarder_channel_available_.load(std::memory_order_acquire) &&
        fresh(last_retarder_update_ns_);
    const bool motor_brake_fresh =
        motor_brake_channel_available_.load(std::memory_order_acquire) &&
        fresh(last_motor_brake_update_ns_);
    const bool required_ready =
        rpm_fresh && speed_fresh && effective_throttle_fresh &&
        brake_fresh && gear_fresh && effective_clutch_fresh;

    TelemetryTraceFrame frame;
    frame.frame_index = ++trace_frame_index_;
    frame.elapsed_updates = elapsed_updates;
    frame.dt_seconds = trace_dt_seconds_;
    frame.previous_cruise_target_mps = trace_previous_cruise_target_mps_;
    frame.throttle_active = throttle_active_;
    frame.minimum_gear_locked =
        minimum_gear_locked_.load(std::memory_order_relaxed);
    frame.selected_start_gear = selected_start_gear_;
    frame.status = status ? status : "unknown";

    const std::uint64_t shift_sequence = shifter_.trace_decision_sequence();
    if (shift_sequence != trace_last_shift_decision_sequence_)
    {
        frame.shift_decision_code = shifter_.last_trace_decision_code();
        trace_last_shift_decision_sequence_ = shift_sequence;
    }
    const std::uint64_t skip_rejection_sequence =
        shifter_.trace_skip_rejection_sequence();
    if (skip_rejection_sequence != trace_last_skip_rejection_sequence_)
    {
        frame.skip_shift_rejection_code =
            shifter_.last_trace_skip_rejection_code();
        trace_last_skip_rejection_sequence_ = skip_rejection_sequence;
    }
    const std::uint64_t sailing_sequence =
        coasting_.sailing_transition_sequence();
    if (sailing_sequence != trace_last_sailing_transition_sequence_)
    {
        frame.sailing_transition_code =
            coasting_.last_sailing_transition_code();
        frame.sailing_phase_from = coasting_.last_sailing_phase_from();
        frame.sailing_phase_to = coasting_.last_sailing_phase_to();
        trace_last_sailing_transition_sequence_ = sailing_sequence;
    }

    PowertrainContext context;
    bool grade_fresh = false;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        const std::int64_t grade_stamp = last_world_placement_update_ns_;
        grade_fresh =
            grade_stamp > 0 && now_ns >= grade_stamp &&
            now_ns - grade_stamp <= REQUIRED_TELEMETRY_STALE_NS;
        context = frame_context ? *frame_context : powertrain_context_;
        frame.truck_brand = truck_brand_;
        frame.truck_name = truck_name_;
        frame.truck_id = truck_id_;
        frame.forward_gears = detected_forward_gears_;
    }

    frame.forward_ratio_count =
        std::min(context.forward_ratios.size(), frame.forward_ratios.size());
    for (std::size_t i = 0; i < frame.forward_ratio_count; ++i)
        frame.forward_ratios[i] = context.forward_ratios[i];
    frame.differential_ratio = context.differential_ratio;
    frame.rpm_limit = context.rpm_limit;
    frame.wheel_radius = context.wheel_radius;
    frame.wheel_radius_calibrated = context.wheel_radius_calibrated;
    frame.grade_percent = context.grade_percent;
    frame.cargo_mass_kg = context.cargo_mass_kg;
    frame.has_job = context.has_job;
    frame.motor_brake_active = context.motor_brake_active;
    frame.retarder_level = context.retarder_level;
    frame.speed_limit_mps = context.speed_limit_mps;
    frame.learned_upshift_rpm_bias = context.learned_upshift_rpm_bias;
    frame.borrowed_cruise_rpm_floor_nudge = context.borrowed_cruise_rpm_floor_nudge;
    frame.learned_load_downshift_rpm_bias = context.learned_load_downshift_rpm_bias;
    frame.learned_upshift_confidence = context.learned_upshift_confidence;
    frame.learned_downshift_confidence = context.learned_downshift_confidence;
    frame.learned_upshift_samples = context.learned_upshift_samples;
    frame.learned_downshift_samples = context.learned_downshift_samples;

    const float sim_throttle = throttle_.load(std::memory_order_relaxed);
    frame.rpm = rpm_.load(std::memory_order_relaxed);
    frame.speed_mps = speed_.load(std::memory_order_relaxed);
    frame.speed_delta_mps = speed_delta_;
    frame.effective_throttle = sim_throttle;
    frame.driver_throttle = driver_throttle_fresh
        ? input_throttle_.load(std::memory_order_relaxed)
        : sim_throttle;
    frame.brake = input_brake_.load(std::memory_order_relaxed);
    frame.effective_clutch = clutch_.load(std::memory_order_relaxed);
    frame.driver_clutch = driver_clutch_fresh
        ? input_clutch_.load(std::memory_order_relaxed)
        : -1.0f;
    frame.cruise_target_mps = cruise_control_.load(std::memory_order_relaxed);
    frame.fuel_litres = fuel_.load(std::memory_order_relaxed);
    frame.longitudinal_acceleration_mps2 = acceleration_fresh
        ? longitudinal_acceleration_.load(std::memory_order_relaxed)
        : 0.0f;
    frame.gear = gear_.load(std::memory_order_relaxed);
    frame.previous_gear = trace_previous_gear_;
    frame.minimum_gear = minimum_gear_.load(std::memory_order_relaxed);
    frame.maximum_gear = effective_max_gear();
    frame.throttle_active_updates = throttle_active_updates_;
    frame.throttle_inactive_updates = throttle_inactive_updates_;
    frame.clutch_sample_sequence =
        clutch_sample_sequence_.load(std::memory_order_acquire);

    frame.rpm_fresh = rpm_fresh;
    frame.speed_fresh = speed_fresh;
    frame.effective_throttle_fresh = effective_throttle_fresh;
    frame.driver_throttle_available =
        input_throttle_channel_available_.load(std::memory_order_acquire);
    frame.driver_throttle_fresh = driver_throttle_fresh;
    frame.brake_fresh = brake_fresh;
    frame.driver_clutch_available = driver_clutch_available;
    frame.driver_clutch_fresh = driver_clutch_fresh;
    frame.effective_clutch_fresh = effective_clutch_fresh;
    frame.gear_fresh = gear_fresh;
    frame.fuel_available = fuel_available;
    frame.fuel_fresh = fuel_fresh;
    frame.acceleration_available = acceleration_available;
    frame.acceleration_fresh = acceleration_fresh;
    frame.cruise_available =
        cruise_channel_available_.load(std::memory_order_acquire);
    frame.cruise_fresh = cruise_fresh;
    frame.speed_limit_available =
        speed_limit_channel_available_.load(std::memory_order_acquire);
    frame.speed_limit_fresh = speed_limit_fresh;
    frame.grade_available =
        world_placement_channel_available_.load(std::memory_order_acquire);
    frame.grade_fresh = frame.grade_available && grade_fresh;
    frame.retarder_available =
        retarder_channel_available_.load(std::memory_order_acquire);
    frame.retarder_fresh = retarder_fresh;
    frame.motor_brake_available =
        motor_brake_channel_available_.load(std::memory_order_acquire);
    frame.motor_brake_fresh = motor_brake_fresh;
    frame.required_telemetry_ready = required_ready;
    frame.truck_configuration_complete =
        !truck_configuration_incomplete_.load(std::memory_order_acquire);
    frame.input_device_active = !input_device_.is_inactive();

    frame.shift_in_progress = shifter_.is_shift_in_progress();
    frame.requested_gear = shifter_.requested_gear();
    frame.shift_purpose = static_cast<int>(shifter_.shift_purpose());
    frame.shift_wait_updates = shifter_.shift_wait_updates();
    frame.post_shift_drive_grace_updates =
        shifter_.post_shift_drive_grace_updates();
    frame.brake_active = shifter_.is_brake_active();
    frame.multi_shift_active = shifter_.is_multi_shift_active();
    frame.multi_shift_start_gear = shifter_.multi_shift_start_gear();

    frame.in_gear_coasting = coasting_.is_in_gear_coasting();
    frame.coast_target_gear = coasting_.coast_target_gear();
    frame.cruise_sailing = coasting_.is_cruise_sailing();
    frame.cruise_sailing_pending = coasting_.is_cruise_sailing_pending();
    frame.restore_in_progress = coasting_.is_restore_in_progress();
    frame.automatic_gearbox_handoff =
        coasting_.is_automatic_gearbox_handoff();
    frame.post_neutral_recovery = coasting_.is_post_neutral_recovery();
    frame.remembered_gear = coasting_.remembered_gear();
    frame.remembered_cruise_speed_mps =
        coasting_.remembered_cruise_speed();
    frame.restore_target_gear = coasting_.restore_target_gear();

    frame.pending_command =
        static_cast<int>(input_device_.pending_command());
    frame.priority_gear_command =
        static_cast<int>(input_device_.priority_gear_command());
    frame.gearbox_mode_toggle_pending =
        input_device_.is_gearbox_mode_toggle_pending();
    frame.gear_drive_pending = input_device_.is_gear_drive_pending();
    frame.clutch_hold_requested = input_device_.is_clutch_held();
    frame.cruise_resume_pending = input_device_.cruise_resume_pending();
    frame.gearbox_mode_toggle_press_count =
        input_device_.gearbox_mode_toggle_press_count();
    frame.gear_drive_press_count =
        input_device_.gear_drive_press_count();
    frame.inactivity_generation =
        input_device_.inactivity_generation();
    frame.config = config_;

    frame.input_event_count = input_device_.drain_emitted_events(
        frame.input_events.data(),
        frame.input_events.size(),
        frame.dropped_input_events);

    if (trace_recorder_.write_frame(std::move(frame)))
        return;

    trace_suppressed_until_disabled_ = true;
    char message[256];
    if (trace_recorder_.size_limit_reached())
    {
        std::snprintf(
            message, sizeof(message),
            "EcoDrive: telemetry trace reached its %u MB size cap after %llu frames; capture stopped safely. Disable then re-enable telemetry_trace_enabled to start a new capture.",
            config_.telemetry_trace_max_file_mb,
            static_cast<unsigned long long>(trace_recorder_.frames_written()));
    }
    else
    {
        std::snprintf(
            message, sizeof(message),
            "EcoDrive: telemetry trace stopped (%s); disable then re-enable telemetry_trace_enabled to retry.",
            trace_recorder_.last_error().c_str());
    }
    log(message);
}

void Telemetry::on_frame_end()
{
    const auto now = time_source_->monotonic_now();
    retry_pending_persistence_saves();
    float dt = 0.0f;
    if (last_frame_time_.time_since_epoch().count() > 0)
        dt = std::chrono::duration<float>(now - last_frame_time_).count();
    last_frame_time_ = now;
    trace_dt_seconds_ = dt;
    trace_previous_gear_ = previous_gear_;
    trace_previous_cruise_target_mps_ = previous_cruise_;
    // Legacy tuning thresholds are expressed in 60 Hz update-equivalents.
    // Scale them using actual frame time so behavior remains stable at other
    // frame rates; cap long pauses to avoid timers expiring on resume.
    const float elapsed_updates =
        std::clamp(dt, 0.0f, MAX_ELAPSED_TIMER_SECONDS) * 60.0f;

    const bool config_reloaded = config_path_.empty()
        ? config_.check_and_reload_if_modified(log_)
        : config_.check_and_reload_if_modified(config_path_, log_);
    if (config_reloaded)
    {
        if (!config_.telemetry_logging && !config_.shift_logging)
            session_log_writing_enabled_.store(false, std::memory_order_release);
        else
            open_file_log(
                session_game_name_.c_str(),
                session_game_id_.c_str(),
                session_game_version_);
        // Export precedes reset, so one config save can archive a profile and
        // then clear it deliberately.
        process_truck_knowledge_report_request();
        process_truck_knowledge_export_request();
        process_truck_knowledge_reset_request();
    }

    // Observe the disabled state even when the writer has already stopped
    // asynchronously but the frame callback has not seen its failure yet.
    // This makes one explicit off/on cycle sufficient to re-arm capture.
    if (!config_.telemetry_trace_enabled &&
        (trace_recorder_.is_open() ||
         trace_suppressed_until_disabled_ ||
         !trace_restart_authorized_))
        stop_trace_recording();

    // The callback generation catches a brief deactivate/reactivate cycle
    // even when telemetry never receives a frame while the device is inactive.
    const auto clear_new_input_inactivity = [this]()
    {
        const std::uint64_t generation = input_device_.inactivity_generation();
        if (generation == handled_input_inactivity_generation_)
            return;

        handled_input_inactivity_generation_ = generation;
        reset_control_state_after_input_inactivity();
    };
    clear_new_input_inactivity();

    if (input_device_.is_inactive())
    {
        // Close the race where the inactive callback arrives after the first
        // generation sample but before this frame's activity check.
        clear_new_input_inactivity();
        // Consume a newly edited resync token while inactive as a rejected
        // request; it must not become an accidental delayed acknowledgement
        // when the semantic device later reactivates.
        (void)process_gearbox_mode_resync_request(
            gear_.load(std::memory_order_relaxed),
            std::fabs(speed_.load(std::memory_order_relaxed)));
        if (!input_inactive_warning_active_)
        {
            log("EcoDrive: semantic input device inactive; automatic control paused.");
            input_inactive_warning_active_ = true;
        }
        record_trace_frame("input_inactive", elapsed_updates);
        return;
    }

    if (input_inactive_warning_active_)
    {
        log("EcoDrive: semantic input device active again; automatic control resumed.");
        input_inactive_warning_active_ = false;
    }

    const std::int64_t now_ns = monotonic_time_ns(*time_source_);
    const auto fresh = [now_ns](const std::atomic<std::int64_t>& updated)
    {
        const std::int64_t stamp = updated.load(std::memory_order_relaxed);
        return stamp > 0 && now_ns >= stamp &&
               now_ns - stamp <= REQUIRED_TELEMETRY_STALE_NS;
    };

    const bool telemetry_ready =
        fresh(last_rpm_update_ns_) &&
        fresh(last_speed_update_ns_) &&
        fresh(last_throttle_update_ns_) &&
        fresh(last_brake_update_ns_) &&
        fresh(last_gear_update_ns_) &&
        fresh(last_clutch_update_ns_);

    if (!telemetry_ready)
    {
        if (!telemetry_stale_warning_active_)
        {
            log("EcoDrive: required telemetry is missing or stale; automatic control paused.");
            telemetry_stale_warning_active_ = true;
        }

        input_device_.cancel_pending_commands(true, true);
        shifter_.reset();
        coasting_.reset(true);
        adaptive_learner_.cancel_observation();

        // Re-establish sample baselines while paused, so the first recovered
        // frame does not look like a sudden acceleration or gear transition.
        previous_speed_ = std::fabs(speed_.load(std::memory_order_relaxed));
        previous_gear_ = gear_.load(std::memory_order_relaxed);
        previous_cruise_ = cruise_control_.load(std::memory_order_relaxed);
        speed_delta_ = 0.0f;
        throttle_active_ = false;
        throttle_active_updates_ = 0.0f;
        throttle_inactive_updates_ = 0.0f;
        record_trace_frame("required_telemetry_stale", elapsed_updates);
        return;
    }
    if (telemetry_stale_warning_active_)
    {
        log("EcoDrive: telemetry is current again; automatic control resumed.");
        telemetry_stale_warning_active_ = false;
    }

    if (!session_initial_sample_logged_ &&
        session_log_writing_enabled_.load(std::memory_order_acquire))
    {
        char initial_sample[512];
        std::snprintf(initial_sample, sizeof(initial_sample),
            "EcoDrive: SESSION FIRST SAMPLE | gear=%d | speed_mps=%.2f | rpm=%.0f | effective_throttle=%.3f | pedal_throttle=%.3f | brake=%.3f | pedal_clutch=%.3f | effective_clutch=%.3f | cruise_target_mps=%.2f",
            gear_.load(std::memory_order_relaxed),
            std::fabs(speed_.load(std::memory_order_relaxed)),
            rpm_.load(std::memory_order_relaxed),
            throttle_.load(std::memory_order_relaxed),
            input_throttle_.load(std::memory_order_relaxed),
            input_brake_.load(std::memory_order_relaxed),
            input_clutch_.load(std::memory_order_relaxed),
            clutch_.load(std::memory_order_relaxed),
            cruise_control_.load(std::memory_order_relaxed));
        log(initial_sample);
        session_initial_sample_logged_ = true;
    }

    // SCS can emit a placeholder truck configuration before the real truck
    // metadata. Do not let fallback gear limits or an empty profile identity
    // drive automatic commands during that interval.
    if (truck_configuration_incomplete_.load(std::memory_order_acquire))
    {
        input_device_.cancel_pending_commands();
        shifter_.reset();
        coasting_.reset();
        adaptive_learner_.cancel_observation();
        previous_speed_ = std::fabs(speed_.load(std::memory_order_relaxed));
        previous_gear_ = gear_.load(std::memory_order_relaxed);
        previous_cruise_ = cruise_control_.load(std::memory_order_relaxed);
        speed_delta_ = 0.0f;
        throttle_active_ = false;
        throttle_active_updates_ = 0.0f;
        throttle_inactive_updates_ = 0.0f;
        engine_running_ =
            rpm_.load(std::memory_order_relaxed) >= ENGINE_RUNNING_RPM_THRESHOLD;
        record_trace_frame("truck_configuration_incomplete", elapsed_updates);
        return;
    }

    const bool driver_throttle_available = fresh(last_input_throttle_update_ns_);
    if (!driver_throttle_available && !driver_throttle_warning_active_)
    {
        log("EcoDrive: driver-throttle telemetry unavailable or stale; using effective throttle fallback and disabling cruise sailing.");
        driver_throttle_warning_active_ = true;
    }
    else if (driver_throttle_available && driver_throttle_warning_active_)
    {
        log("EcoDrive: driver-throttle telemetry is current again.");
        driver_throttle_warning_active_ = false;
    }

    const float rpm = rpm_.load(std::memory_order_relaxed);
    const float raw_speed = speed_.load(std::memory_order_relaxed);
    const float sim_throttle = throttle_.load(std::memory_order_relaxed);
    // Effective throttle includes cruise-control demand. When the separate
    // physical-pedal channel is unavailable, it is the safest fallback for
    // ordinary shifting/coasting decisions.
    const float driver_throttle = driver_throttle_available
        ? input_throttle_.load(std::memory_order_relaxed)
        : sim_throttle;
    const float brake = input_brake_.load(std::memory_order_relaxed);
    const bool brake_fresh = fresh(last_brake_update_ns_);
    const bool retarder_fresh =
        retarder_channel_available_.load(std::memory_order_acquire) &&
        fresh(last_retarder_update_ns_);
    const bool motor_brake_fresh =
        motor_brake_channel_available_.load(std::memory_order_acquire) &&
        fresh(last_motor_brake_update_ns_);
    const bool speed_limit_fresh =
        speed_limit_channel_available_.load(std::memory_order_acquire) &&
        fresh(last_speed_limit_update_ns_);
    // Acquire the sequence before reading its associated value. The channel
    // callback publishes the value before its release-increment of the sequence.
    const std::uint64_t clutch_sample_sequence =
        clutch_sample_sequence_.load(std::memory_order_acquire);
    const float clutch = clutch_.load(std::memory_order_relaxed);
    const bool player_clutch_input_fresh =
        input_clutch_channel_available_.load(std::memory_order_acquire) &&
        fresh(last_input_clutch_update_ns_);
    const float player_clutch_input = player_clutch_input_fresh
        ? input_clutch_.load(std::memory_order_relaxed)
        : -1.0f;
    const float cruise = cruise_control_.load(std::memory_order_relaxed);
    const float fuel = fuel_.load(std::memory_order_relaxed);
    const int current_gear = gear_.load(std::memory_order_relaxed);
    const bool gear_stable_for_learning = current_gear == previous_gear_;
    const float speed_abs = std::fabs(raw_speed);
    const bool acceleration_fresh =
        acceleration_channel_available_.load(std::memory_order_acquire) &&
        fresh(last_acceleration_update_ns_);
    const float longitudinal_acceleration = acceleration_fresh
        ? longitudinal_acceleration_.load(std::memory_order_relaxed)
        : 0.0f;

    const float raw_delta = speed_abs - previous_speed_;
    speed_delta_ = elapsed_updates > 0.001f
        ? std::clamp(raw_delta / elapsed_updates,
                     -MAX_SPEED_DELTA_PER_FRAME, MAX_SPEED_DELTA_PER_FRAME)
        : 0.0f;
    previous_speed_ = speed_abs;

    const bool engine_was_running = engine_running_;
    engine_running_ = rpm >= ENGINE_RUNNING_RPM_THRESHOLD;
    if (!engine_was_running && engine_running_)
        shifter_.begin_startup_launch_selection();

    auto logger = [this](const char* msg) { this->log(msg); };

    if (driver_throttle >= THROTTLE_ACTIVE_THRESHOLD)
    {
        throttle_active_updates_ += elapsed_updates;
        throttle_inactive_updates_ = 0;
        if (throttle_active_updates_ >= THROTTLE_DEBOUNCE_UPDATES) throttle_active_ = true;
    }
    else if (driver_throttle <= THROTTLE_RELEASE_THRESHOLD)
    {
        throttle_inactive_updates_ += elapsed_updates;
        throttle_active_updates_ = 0;
        if (throttle_inactive_updates_ >= THROTTLE_DEBOUNCE_DOWN_UPDATES) throttle_active_ = false;
    }

    const int max_gear = effective_max_gear();
    // If EcoDrive attached after the engine was already started and therefore
    // saw no engine-off gear sample, preserve the current game-selected gear.
    if (!engine_was_running &&
        selected_start_gear_ == 0 &&
        current_gear >= 1 && current_gear <= max_gear)
    {
        selected_start_gear_ = current_gear;
    }

    // Process operator acknowledgement before the shifter/coasting controllers
    // can enqueue any new command. A resync never emits transemi or a gear mix.
    const bool resync_request_observed =
        process_gearbox_mode_resync_request(current_gear, speed_abs);
    if (resync_request_observed || gearbox_mode_resync_required_)
    {
        previous_speed_ = speed_abs;
        previous_gear_ = current_gear;
        previous_cruise_ = cruise;
        speed_delta_ = 0.0f;
        throttle_active_ = false;
        throttle_active_updates_ = 0.0f;
        throttle_inactive_updates_ = 0.0f;
        if (gearbox_mode_resync_required_ &&
            !gearbox_mode_resync_block_logged_)
        {
            log("EcoDrive: gearbox mode is unverified; automatic shifting remains paused until Sequential mode and a forward gear are confirmed in-game and a new gearbox_mode_resync_request is submitted.", FileLogSeverity::warning);
            gearbox_mode_resync_block_logged_ = true;
        }
        record_trace_frame(
            gearbox_mode_resync_required_
                ? "gearbox_mode_resync_required"
                : "gearbox_mode_resynchronized",
            elapsed_updates);
        return;
    }

    if (!engine_running_)
    {
        if (engine_was_running)
        {
            input_device_.cancel_pending_commands();
            coasting_.reset();
            shifter_.reset();
            adaptive_learner_.cancel_observation();
            minimum_gear_locked_.store(false, std::memory_order_relaxed);
            minimum_gear_.store(calculate_dynamic_takeoff_gear(), std::memory_order_relaxed);
        }
        // The session launch preference survives an engine stop/restart.
        // While the engine is off, only a new gear readback (or the absence
        // of any previous selection) changes that preference; an unchanged
        // tall gear at a red light must not replace the original launch gear.
        if (current_gear >= 1 &&
            current_gear <= effective_max_gear() &&
            (selected_start_gear_ == 0 || current_gear != previous_gear_))
        {
            selected_start_gear_ = current_gear;
        }

        previous_gear_ = current_gear;
        previous_cruise_ = cruise;
        previous_speed_ = speed_abs;
        speed_delta_ = 0.0f;
        record_trace_frame("engine_stopped", elapsed_updates);
        return;
    }

    // selected_start_gear_ intentionally remains unchanged while this truck
    // is powered. It is the session launch preference for ordinary standstill
    // starts; managed Neutral cruise coasting uses a separate ratio/speed-
    // matched recovery selector.

    if (current_gear > 0 && current_gear >= minimum_gear_.load(std::memory_order_relaxed)) minimum_gear_locked_.store(true, std::memory_order_relaxed);
    if (speed_abs <= STANDSTILL_SPEED_THRESHOLD && !throttle_active_)
    {
        minimum_gear_.store(calculate_dynamic_takeoff_gear(), std::memory_order_relaxed);
        minimum_gear_locked_.store(false, std::memory_order_relaxed);
    }

    const int min_gear = minimum_gear_.load(std::memory_order_relaxed);
    PowertrainContext context;
    bool grade_fresh = false;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        context = powertrain_context_;
        const std::int64_t grade_stamp = last_world_placement_update_ns_;
        const std::int64_t current_stamp = monotonic_time_ns(*time_source_);
        grade_fresh =
            grade_stamp > 0 && current_stamp >= grade_stamp &&
            current_stamp - grade_stamp <= REQUIRED_TELEMETRY_STALE_NS;
    }
    // Quality feedback is valid only for the current stable, powered frame.
    // Never carry a prior frame's nudge through braking, shifting or stale data.
    context.shift_quality_cruise_rpm_nudge = 0.0f;
    context.shift_quality_cruise_rpm_qualified = false;
    const float pitch_grade_percent = context.grade_percent;
    // Sanitize the context once at the telemetry boundary. Every controller and
    // learner downstream sees zero when grade is disabled, stale or invalid;
    // raw pitch remains available separately for diagnostics and trace capture.
    context.grade_percent = effective_grade_percent(
        config_.grade_detection_enabled, grade_fresh, pitch_grade_percent);

    // A compatible donor may provide only a small RPM-floor hint during
    // destination warm-up. It cannot directly request a gear, populate local
    // counters, or bypass the current truck's live ratio/RPM safety checks.
    if (config_.adaptive_learning_enabled &&
        config_.cruise_economy_enabled &&
        config_.grade_detection_enabled &&
        active_truck_card_index_ != TruckKnowledgeCatalog::invalid_index() &&
        !truck_knowledge_catalog_.training_complete(active_truck_card_index_) &&
        borrowed_adaptive_prior_.has_data() &&
        !shifter_.is_shift_in_progress() &&
        !coasting_.is_cruise_sailing() &&
        cruise > CRUISE_ACTIVE_SPEED_THRESHOLD &&
        current_gear >= 1 && current_gear < effective_max_gear() &&
        context.has_ratio_for_gear(current_gear + 1) &&
        grade_fresh && acceleration_fresh && gear_stable_for_learning &&
        speed_abs >= 5.0f && sim_throttle >= 0.10f &&
        clutch <= 0.05f && brake <= 0.02f &&
        !context.motor_brake_active && context.retarder_level == 0)
    {
        const TruckKnowledgeCard& destination =
            truck_knowledge_catalog_.cards()[active_truck_card_index_];
        if (!destination.borrowed_source_identity.empty() &&
            destination.borrowed_confidence >= 0.50f)
        {
            const float time_progress = std::clamp(
                static_cast<float>(destination.valid_driving_seconds) /
                    static_cast<float>(
                        TruckKnowledgeCatalog::NEW_TRUCK_TRAINING_SECONDS),
                0.0f, 1.0f);
            const float sample_progress = std::clamp(
                static_cast<float>(destination.accepted_observations) /
                    static_cast<float>(
                        TruckKnowledgeCatalog::NEW_TRUCK_MIN_OBSERVATIONS),
                0.0f, 1.0f);
            const float local_progress =
                std::min(time_progress, sample_progress);
            float destination_rpm_scale = 1.0f;
            if (borrowed_prior_card_index_ <
                    truck_knowledge_catalog_.cards().size())
            {
                const auto& source_descriptor =
                    truck_knowledge_catalog_.cards()[
                        borrowed_prior_card_index_].descriptor;
                const auto& destination_descriptor =
                    destination.descriptor;
                const std::size_t ratio_index =
                    static_cast<std::size_t>(current_gear);
                if (ratio_index < source_descriptor.forward_ratios.size() &&
                    ratio_index < destination_descriptor.forward_ratios.size())
                {
                    const float source_overall_ratio =
                        source_descriptor.differential_ratio *
                        source_descriptor.forward_ratios[ratio_index];
                    const float destination_overall_ratio =
                        destination_descriptor.differential_ratio *
                        destination_descriptor.forward_ratios[ratio_index];
                    if (std::isfinite(source_overall_ratio) &&
                        std::isfinite(destination_overall_ratio) &&
                        source_overall_ratio > 0.001f &&
                        destination_overall_ratio > 0.001f)
                    {
                        destination_rpm_scale =
                            destination_overall_ratio / source_overall_ratio;
                    }
                }
            }
            const auto now_wall = time_source_->wall_now().time_since_epoch();
            const std::uint64_t now_unix_seconds =
                static_cast<std::uint64_t>(
                    std::max<std::int64_t>(
                        0,
                        std::chrono::duration_cast<std::chrono::seconds>(
                            now_wall).count()));
            context.borrowed_cruise_rpm_floor_nudge =
                borrowed_adaptive_prior_.calculate_borrowed_cruise_rpm_floor_nudge(
                    current_gear, speed_delta_, sim_throttle,
                    context.cargo_mass_kg, context.grade_percent,
                    cruise, context.rpm_limit,
                    destination.borrowed_confidence,
                    local_progress, now_unix_seconds,
                    destination_rpm_scale);
        }
    }

    // Apply learned guidance only for a warmed-up exact truck card and fresh,
    // steady, powered telemetry. Cargo and grade are matched to the same bands
    // used by observation collection; missing context simply falls back.
    if (config_.adaptive_learning_enabled &&
        config_.grade_detection_enabled &&
        active_truck_card_index_ != TruckKnowledgeCatalog::invalid_index() &&
        truck_knowledge_catalog_.training_complete(active_truck_card_index_) &&
        grade_fresh && acceleration_fresh &&
        gear_stable_for_learning && current_gear >= 1 &&
        current_gear <= effective_max_gear() &&
        speed_abs >= 5.0f && sim_throttle >= 0.10f &&
        clutch <= 0.05f && brake <= 0.02f &&
        !shifter_.is_shift_in_progress() &&
        !coasting_.is_cruise_sailing() &&
        !context.motor_brake_active && context.retarder_level == 0)
    {
        const float lower_landing_rpm =
            context.has_ratio_for_gear(current_gear - 1)
                ? context.calculate_engine_rpm(current_gear - 1, speed_abs)
                : 0.0f;
        const float higher_landing_rpm =
            context.has_ratio_for_gear(current_gear + 1)
                ? context.calculate_engine_rpm(current_gear + 1, speed_abs)
                : 0.0f;
        const TruckGearShiftAdjustment learned =
            truck_knowledge_catalog_.estimate_shift_adjustment(
                active_truck_card_index_, current_gear,
                context.cargo_mass_kg, context.grade_percent,
                sim_throttle, rpm, lower_landing_rpm, higher_landing_rpm,
                longitudinal_acceleration, speed_delta_);
        context.learned_upshift_rpm_bias = learned.upshift_rpm_bias;
        context.learned_load_downshift_rpm_bias =
            learned.load_downshift_rpm_bias;
        context.learned_upshift_confidence = learned.upshift_confidence;
        context.learned_downshift_confidence = learned.downshift_confidence;
        context.learned_upshift_samples =
            static_cast<std::uint64_t>(learned.upshift_samples);
        context.learned_downshift_samples =
            static_cast<std::uint64_t>(learned.downshift_samples);
    }

    // Shift-quality guidance is also valid when grade detection is disabled:
    // the grade sanitizer supplies the neutral 0% band. Do not require a fresh
    // pitch sample in that mode, but keep all other stable/powered-frame gates.
    if (config_.adaptive_learning_enabled &&
        config_.cruise_economy_enabled &&
        active_truck_card_index_ != TruckKnowledgeCatalog::invalid_index() &&
        truck_knowledge_catalog_.training_complete(active_truck_card_index_) &&
        (!config_.grade_detection_enabled || grade_fresh) &&
        acceleration_fresh && gear_stable_for_learning &&
        current_gear >= 1 && current_gear < effective_max_gear() &&
        speed_abs >= 5.0f && cruise > CRUISE_ACTIVE_SPEED_THRESHOLD &&
        sim_throttle >= 0.10f && clutch <= 0.05f && brake <= 0.02f &&
        !shifter_.is_shift_in_progress() &&
        !coasting_.is_cruise_sailing() &&
        !context.motor_brake_active && context.retarder_level == 0)
    {
        context.shift_quality_cruise_rpm_nudge =
            truck_knowledge_catalog_.cruise_quality_rpm_nudge(
                active_truck_card_index_, current_gear, current_gear + 1,
                context.grade_percent, context.cargo_mass_kg,
                &context.shift_quality_cruise_rpm_qualified);
    }

    // Observe real gear changes, including driver-selected shifts. These samples
    // are diagnostic only until their behavior is validated in-game.
    if (current_gear > 0 && previous_gear_ > 0 && current_gear != previous_gear_)
    {
        char observation[480];
        char acceleration_sample[48];
        if (acceleration_fresh)
            std::snprintf(
                acceleration_sample, sizeof(acceleration_sample),
                "%.3f m/s2", longitudinal_acceleration);
        else
            std::snprintf(acceleration_sample, sizeof(acceleration_sample), "N/A");
        const float from_ratio = context.get_ratio(previous_gear_);
        const float to_ratio = context.get_ratio(current_gear);
        std::snprintf(
            observation, sizeof(observation),
            "EcoDrive shift observation: %d->%d | RPM %.0f | speed %.2f m/s | accel %s | effective throttle %.2f | pedal throttle %.2f | cargo %.0f kg | grade %.2f%% | ratios %.4f->%.4f",
            previous_gear_, current_gear, rpm, speed_abs,
            acceleration_sample, sim_throttle, driver_throttle,
            context.cargo_mass_kg, context.grade_percent, from_ratio, to_ratio);
        log(observation);
    }

    TelemetryFrameInput frame;
    frame.current_gear = current_gear;
    frame.rpm = rpm;
    frame.speed = speed_abs;
    frame.speed_delta = speed_delta_;
    frame.clutch = clutch;
    frame.clutch_sample_sequence = clutch_sample_sequence;
    frame.brake = brake;
    frame.brake_fresh = brake_fresh;
    frame.speed_limit_fresh = speed_limit_fresh;
    frame.retarder_fresh = retarder_fresh;
    frame.motor_brake_fresh = motor_brake_fresh;
    frame.driver_throttle = driver_throttle;
    frame.sim_throttle = sim_throttle;
    frame.driver_throttle_available = driver_throttle_available;
    frame.throttle_active = throttle_active_;
    frame.minimum_gear_locked =
        minimum_gear_locked_.load(std::memory_order_relaxed);
    frame.cruise = cruise;
    frame.min_gear = min_gear;
    frame.max_gear = max_gear;
    frame.elapsed_updates = elapsed_updates;
    frame.player_clutch_input = player_clutch_input;
    frame.selected_start_gear = selected_start_gear_;
    frame.dt_seconds = dt;
    frame.fuel_litres = fuel;
    frame.map_scale = map_scale_.load(std::memory_order_relaxed);
    frame.sample_time = now;
    frame_processor_.process(
        frame, config_, context, previous_gear_, previous_cruise_, logger);

    record_completed_shift_quality();

    // Drain after both shift-confirmation and automatic-shift processing so
    // every completed observation is attributed in the same telemetry frame.
    for (const AdaptiveLearner::CompletedObservation& observation :
         adaptive_learner_.take_completed_observations())
    {
        if (active_truck_card_index_ !=
            TruckKnowledgeCatalog::invalid_index())
        {
            truck_knowledge_catalog_.record_job(
                active_truck_card_index_,
                observation.cargo_mass_kg,
                observation.speed_loss,
                1);
        }
    }

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        powertrain_context_.wheel_radius = context.wheel_radius;
        powertrain_context_.wheel_radius_calibrated = context.wheel_radius_calibrated;
    }

    if (trip_tracker_.check_periodic_report(now, config_.trip_summary_interval_minutes))
        trip_tracker_.log_report(truck_brand_, truck_name_, truck_id_, max_gear, logger);

    if (!learning_file_path_.empty() &&
        adaptive_learner_.has_data() &&
        (last_learning_save_time_.time_since_epoch().count() == 0 ||
         now - last_learning_save_time_ >= std::chrono::minutes(1)))
    {
        save_learning_for_current_truck();
    }

    // Count only reliable, steady, in-gear driving toward the new-card
    // calibration window. Pauses, neutral sailing, braking, shifts and stale
    // telemetry have already been excluded by the guards above or below.
    if (active_truck_card_index_ != TruckKnowledgeCatalog::invalid_index() &&
        speed_abs >= 5.0f && current_gear > 0 && gear_stable_for_learning &&
        clutch <= 0.05f && brake <= 0.02f &&
        !context.motor_brake_active && context.retarder_level == 0 &&
        !shifter_.is_shift_in_progress() && !coasting_.is_cruise_sailing())
    {
        const std::uint64_t observations =
            truck_knowledge_catalog_.total_gear_observations(
                active_truck_card_index_);
        if (observations >= last_catalog_observation_count_)
            pending_catalog_observations_ +=
                observations - last_catalog_observation_count_;
        last_catalog_observation_count_ = observations;
        catalog_driving_seconds_remainder_ +=
            static_cast<double>(elapsed_updates) / 60.0;
        if (catalog_driving_seconds_remainder_ >= 1.0)
        {
            const auto whole_seconds = static_cast<std::uint64_t>(
                catalog_driving_seconds_remainder_);
            truck_knowledge_catalog_.record_valid_driving(
                active_truck_card_index_,
                static_cast<double>(whole_seconds),
                pending_catalog_observations_);
            pending_catalog_observations_ = 0;
            catalog_driving_seconds_remainder_ -= whole_seconds;
            if (truck_knowledge_catalog_.training_complete(
                    active_truck_card_index_) &&
                !adaptive_learner_.recommendations_enabled())
            {
                truck_knowledge_catalog_.cards()[active_truck_card_index_]
                    .warmup_complete = true;
                adaptive_learner_.set_recommendations_enabled(true);
                save_truck_knowledge_catalog();
                log("EcoDrive: new truck profile completed its valid-driving warm-up; learned recommendations enabled.");
            }
        }
    }

    // Build a per-gear empirical profile from steady, powered driving. Each
    // sample is kept separate by cargo band and uphill/level/downhill context.
    // These measurements are diagnostic/learning data only; they do not yet
    // alter shift decisions.
    const bool valid_gear_observation =
        active_truck_card_index_ != TruckKnowledgeCatalog::invalid_index() &&
        (!config_.grade_detection_enabled || grade_fresh) && acceleration_fresh &&
        current_gear > 0 && gear_stable_for_learning &&
        speed_abs >= 5.0f && sim_throttle >= 0.10f &&
        clutch <= 0.05f && brake <= 0.02f &&
        !context.motor_brake_active && context.retarder_level == 0 &&
        !shifter_.is_shift_in_progress() && !coasting_.is_cruise_sailing();
    if (valid_gear_observation)
    {
        if (last_gear_observation_time_.time_since_epoch().count() == 0 ||
            now - last_gear_observation_time_ >= std::chrono::seconds(1))
        {
            if (truck_knowledge_catalog_.record_gear_observation(
                    active_truck_card_index_, current_gear,
                    context.cargo_mass_kg, longitudinal_acceleration,
                    rpm, speed_abs, sim_throttle, context.grade_percent))
                last_gear_observation_time_ = now;
        }
    }
    else
        last_gear_observation_time_ = {};

    if (active_truck_card_index_ != TruckKnowledgeCatalog::invalid_index() &&
        (last_catalog_save_time_.time_since_epoch().count() == 0 ||
         now - last_catalog_save_time_ >= std::chrono::minutes(1)))
    {
        if (context.wheel_radius_calibrated &&
            std::fabs(context.wheel_radius - last_catalog_wheel_radius_) >= 0.0005f)
        {
            truck_knowledge_catalog_.record_wheel_radius(
                active_truck_card_index_, context.wheel_radius);
            last_catalog_wheel_radius_ = context.wheel_radius;
        }
        truck_knowledge_catalog_.cards()[active_truck_card_index_]
            .last_used_unix_seconds =
                static_cast<std::uint64_t>(std::max<std::time_t>(0, std::chrono::system_clock::to_time_t(time_source_->wall_now())));
        save_truck_knowledge_catalog();
    }

    if (config_.telemetry_logging && ++telemetry_log_counter_ >= TELEMETRY_SNAPSHOT_LOG_INTERVAL)
    {
        telemetry_log_counter_ = 0;
        const bool effective_power_request = sim_throttle > THROTTLE_RELEASE_THRESHOLD;
        const bool coast_state = !throttle_active_ && !effective_power_request && !shifter_.is_brake_active();
        const char* mode = "DRIVE";
        if (shifter_.is_brake_active()) mode = "BRAKE";
        else if (cruise_active()) mode = "CRUISE_ECO";
        else if (coast_state) mode = "COAST";

        char b[1024];
        char driver_throttle_text[40];
        char input_clutch_text[40];
        char cruise_target_text[40];
        char motor_brake_text[16];
        char retarder_text[16];
        char fuel_amount_text[40];
        char fuel_delta_text[40];
        char trip_fuel_text[40];
        char acceleration_text[48];
        char pitch_grade_text[48];
        if (!config_.grade_detection_enabled && grade_fresh)
            std::snprintf(pitch_grade_text, sizeof(pitch_grade_text),
                "%.1f%% (disabled; unvalidated)", pitch_grade_percent);
        else if (!config_.grade_detection_enabled)
            std::snprintf(pitch_grade_text, sizeof(pitch_grade_text),
                "N/A (disabled; unvalidated)");
        else if (grade_fresh)
            std::snprintf(pitch_grade_text, sizeof(pitch_grade_text),
                "%.1f%% (unvalidated)", pitch_grade_percent);
        else
            std::snprintf(pitch_grade_text, sizeof(pitch_grade_text),
                "N/A (unvalidated)");
        if (acceleration_fresh)
            std::snprintf(acceleration_text, sizeof(acceleration_text), "%.3f m/s2", longitudinal_acceleration);
        else
            std::snprintf(acceleration_text, sizeof(acceleration_text), "N/A");
        char gear_learning_text[112];
        if (active_truck_card_index_ != TruckKnowledgeCatalog::invalid_index() &&
            current_gear > 0 && current_gear <= 32)
        {
            const std::size_t load_band = TruckKnowledgeCatalog::load_band(context.cargo_mass_kg);
            const std::size_t grade_band = context.grade_percent < -1.0f ? 0u
                : (context.grade_percent > 1.0f ? 2u : 1u);
            const auto& learned = truck_knowledge_catalog_.cards()[active_truck_card_index_]
                .gear_performance[static_cast<std::size_t>(current_gear - 1)][load_band][grade_band];
            std::snprintf(gear_learning_text, sizeof(gear_learning_text),
                "%llu samples/%.3f m/s2 avg",
                static_cast<unsigned long long>(learned.samples),
                learned.average_acceleration_mps2);
        }
        else
            std::snprintf(gear_learning_text, sizeof(gear_learning_text), "N/A");
        char learned_shift_text[144];
        std::snprintf(
            learned_shift_text, sizeof(learned_shift_text),
            "up %+.0f rpm (%.2f/%llu) down +%.0f rpm (%.2f/%llu)",
            context.learned_upshift_rpm_bias,
            context.learned_upshift_confidence,
            static_cast<unsigned long long>(context.learned_upshift_samples),
            context.learned_load_downshift_rpm_bias,
            context.learned_downshift_confidence,
            static_cast<unsigned long long>(context.learned_downshift_samples));
        unsigned long long fuel_samples = 0;
        if (driver_throttle_available)
            std::snprintf(
                driver_throttle_text, sizeof(driver_throttle_text), "%.2f",
                driver_throttle);
        else
            std::snprintf(
                driver_throttle_text, sizeof(driver_throttle_text),
                "STALE/FALLBACK %.2f", driver_throttle);
        if (input_clutch_channel_available_.load(std::memory_order_acquire) &&
            fresh(last_input_clutch_update_ns_))
            std::snprintf(
                input_clutch_text, sizeof(input_clutch_text), "%.2f",
                input_clutch_.load(std::memory_order_relaxed));
        else
            std::snprintf(input_clutch_text, sizeof(input_clutch_text), "N/A");
        if (cruise_channel_available_.load(std::memory_order_acquire))
            std::snprintf(
                cruise_target_text, sizeof(cruise_target_text), "%.2f m/s",
                cruise);
        else
            std::snprintf(
                cruise_target_text, sizeof(cruise_target_text), "N/A");
        if (motor_brake_channel_available_.load(std::memory_order_acquire))
            std::snprintf(
                motor_brake_text, sizeof(motor_brake_text), "%s",
                context.motor_brake_active ? "ON" : "OFF");
        else
            std::snprintf(motor_brake_text, sizeof(motor_brake_text), "N/A");
        if (retarder_channel_available_.load(std::memory_order_acquire))
            std::snprintf(retarder_text, sizeof(retarder_text), "%d", context.retarder_level);
        else
            std::snprintf(retarder_text, sizeof(retarder_text), "N/A");
        if (fuel_channel_available_.load(std::memory_order_acquire) &&
            fresh(last_fuel_update_ns_))
        {
            std::snprintf(
                fuel_amount_text, sizeof(fuel_amount_text), "%.2f L",
                fuel);
            const auto& fuel_metrics = trip_tracker_.metrics();
            std::snprintf(
                trip_fuel_text, sizeof(trip_fuel_text), "%.3f L",
                fuel_metrics.fuel_consumed);
            std::snprintf(
                fuel_delta_text, sizeof(fuel_delta_text), "%.4f L",
                fuel_metrics.last_fuel_delta);
            fuel_samples = trip_tracker_.session_metrics().fuel_sample_count;
        }
        else
        {
            std::snprintf(fuel_amount_text, sizeof(fuel_amount_text), "N/A");
            std::snprintf(fuel_delta_text, sizeof(fuel_delta_text), "N/A");
            std::snprintf(trip_fuel_text, sizeof(trip_fuel_text), "N/A");
        }
        std::snprintf(
            b, sizeof(b),
            "EcoDrive telemetry: Mode %s | RPM %.0f | Speed %.2f m/s | dSpeed %.3f | AccelForward %s | GearLearning %s | LearnedShift %s | EffectiveThrottle %.2f | PedalThrottle %s | Brake %.2f | Clutch %.2f | InputClutch %s | Gear %d | CruiseTarget %s | PitchGrade %s | MotorBrake %s | Retarder %s | FuelAmount %s | FuelMinuteDelta %s | FuelMinuteSamples %llu | TripFuel %s | Cargo %.1ft | Limit %.0f km/h",
            mode, rpm, speed_abs, speed_delta_, acceleration_text, gear_learning_text, learned_shift_text, sim_throttle,
            driver_throttle_text, brake, clutch, input_clutch_text, current_gear,
            cruise_target_text, pitch_grade_text, motor_brake_text,
            retarder_text, fuel_amount_text, fuel_delta_text,
            fuel_samples, trip_fuel_text,
            context.cargo_mass_kg / 1000.0f,
            context.speed_limit_mps * 3.6f);
        log(b);
    }

    record_trace_frame("active", elapsed_updates, &context);
}

bool Telemetry::cruise_active() const
{
    return cruise_control_.load(std::memory_order_relaxed) > CRUISE_ACTIVE_SPEED_THRESHOLD;
}

bool Telemetry::driver_wants_drive() const
{
    return throttle_active_ || cruise_active();
}

bool Telemetry::manual_driver_wants_drive() const
{
    return throttle_active_;
}

int Telemetry::effective_max_gear() const
{
    if (detected_forward_gears_ > 0) return std::min(config_.max_forward_gear, detected_forward_gears_);
    return config_.max_forward_gear;
}

int Telemetry::calculate_dynamic_takeoff_gear() const
{
    int base_takeoff = config_.takeoff_gear;
    const int max_gear = effective_max_gear();
    if (base_takeoff < 1) base_takeoff = 1;
    if (base_takeoff > max_gear) base_takeoff = max_gear;

    if (config_.load_adaptive_shifting_enabled && powertrain_context_.has_job)
    {
        if (powertrain_context_.cargo_mass_kg > 25000.0f && base_takeoff > 1) base_takeoff = 1;
        else if (powertrain_context_.cargo_mass_kg > 15000.0f && base_takeoff > 2) base_takeoff = 2;
    }
    return base_takeoff;
}

void Telemetry::load_learning_for_truck(const std::string& truck_id)
{
    if (truck_id.empty() || truck_id == learning_truck_id_)
        return;

    save_learning_for_current_truck();
    adaptive_learner_.reset();
    last_learning_save_time_ = time_source_->monotonic_now();
    learning_truck_id_ = truck_id;
    learning_file_path_ = persistence_store_.learning_path_for_id(truck_id);

    if (learning_file_path_.empty())
    {
        log("EcoDrive: could not determine a path for adaptive learning data.", FileLogSeverity::warning);
        return;
    }

    bool invalid_file_found = false;
    const auto log_recovered_records =
        [this](const char* label, const PersistenceLoadReport& report)
    {
        char message[256];
        std::snprintf(
            message, sizeof(message),
            "EcoDrive: partially recovered %s | retained %zu records | rejected %zu rows; sanitized snapshot will be saved atomically.",
            label, report.retained_records, report.rejected_records);
        log(message);
    };
    const auto discard_out_of_range_learning = [this]()
    {
        const std::size_t discarded =
            adaptive_learner_.discard_observations_above_rpm(
                powertrain_context_.rpm_limit);
        if (discarded > 0)
        {
            char message[160];
            std::snprintf(
                message, sizeof(message),
                "EcoDrive: discarded %zu adaptive learning buckets above this truck's %.0f RPM limit.",
                discarded, powertrain_context_.rpm_limit);
            log(message);
        }
    };

    // A previous write may have failed just before switching away from this
    // truck. Prefer that newer in-memory snapshot over the older disk copy.
    std::string pending_learning_snapshot;
    if (persistence_store_.read_pending_snapshot(
            learning_file_path_, pending_learning_snapshot))
    {
        std::istringstream input(pending_learning_snapshot);
        if (adaptive_learner_.load_from_stream(input))
        {
            discard_out_of_range_learning();
            const PersistenceLoadReport report =
                adaptive_learner_.last_load_report();
            if (report.needs_sanitization())
            {
                log_recovered_records("deferred adaptive learning", report);
                save_learning_for_current_truck();
            }
            else
                log("EcoDrive: restored deferred adaptive learning for this truck.");
            return;
        }
        invalid_file_found = true;
        persistence_store_.discard_pending_snapshot(learning_file_path_);
        adaptive_learner_.reset();
    }

    const auto try_load = [
        this, &invalid_file_found, &discard_out_of_range_learning,
        &log_recovered_records](
        const std::string& path, bool legacy) -> bool
    {
        if (path.empty())
            return false;

        std::string contents;
        if (!persistence_store_.read_file(path, contents))
            return false;
        std::istringstream input(contents);

        if (adaptive_learner_.load_from_stream(input))
        {
            discard_out_of_range_learning();
            const PersistenceLoadReport report =
                adaptive_learner_.last_load_report();
            if (report.needs_sanitization())
            {
                log_recovered_records(
                    legacy ? "legacy adaptive learning" : "adaptive learning",
                    report);
                save_learning_for_current_truck();
            }
            else
                log(legacy
                    ? "EcoDrive: loaded legacy adaptive learning data; it will be migrated to the plugin directory."
                    : "EcoDrive: loaded saved adaptive learning for this truck.");
            return true;
        }

        invalid_file_found = true;
        adaptive_learner_.reset();
        return false;
    };

    if (try_load(learning_file_path_, false))
        return;

    // Earlier versions wrote with a truncated FNV offset beside the plugin
    // DLL, or beside the game executable when the DLL name was not found.
    // Read those locations as a fallback, but always save to the new stable
    // module-relative path.
    for (const std::string& legacy_path : persistence_store_.legacy_learning_paths_for_id(truck_id))
    {
        if (legacy_path == learning_file_path_)
            continue;
        if (try_load(legacy_path, true))
            return;
    }

    if (invalid_file_found)
        log("EcoDrive: saved adaptive learning data was invalid; starting fresh.");
    else
        log("EcoDrive: no saved adaptive learning for this truck; starting fresh.");
}

void Telemetry::save_learning_for_current_truck()
{
    if (learning_file_path_.empty() || !adaptive_learner_.has_data())
        return;

    // Serialize before any truck/transmission switch can reset the learner.
    // If the destination is temporarily unavailable, retain this exact
    // snapshot in memory and retry it later.
    std::ostringstream serialized;
    if (!adaptive_learner_.save_to_stream(serialized))
    {
        last_learning_save_time_ = time_source_->monotonic_now();
        log("EcoDrive: failed to serialize adaptive learning data.", FileLogSeverity::warning);
        return;
    }

    const std::string snapshot = serialized.str();
    last_learning_save_time_ = time_source_->monotonic_now();
    if (!persistence_store_.save_snapshot(learning_file_path_, snapshot))
    {
        log("EcoDrive: failed to save adaptive learning data; queued snapshot for retry.", FileLogSeverity::warning);
        return;
    }

    log("EcoDrive: saved adaptive learning for this truck.");
}

void Telemetry::retry_pending_persistence_saves(bool force)
{
    if (!persistence_store_.has_pending_snapshots())
        return;

    const auto now = time_source_->monotonic_now();
    if (!force &&
        last_pending_persistence_retry_time_.time_since_epoch().count() != 0 &&
        now - last_pending_persistence_retry_time_ < std::chrono::minutes(1))
        return;

    last_pending_persistence_retry_time_ = now;
    const std::size_t saved =
        persistence_store_.retry_pending_snapshots();
    if (saved > 0)
    {
        char message[128];
        std::snprintf(
            message, sizeof(message),
            "EcoDrive: recovered %zu deferred persistence snapshot(s).",
            saved);
        log(message);
    }
}

void Telemetry::load_borrowed_prior_for_card(
    std::size_t destination_card,
    const TruckKnowledgeSelection& selection)
{
    borrowed_adaptive_prior_.reset();
    borrowed_adaptive_prior_.set_time_source(time_source_);
    borrowed_prior_card_index_ = TruckKnowledgeCatalog::invalid_index();

    if (destination_card >= truck_knowledge_catalog_.cards().size() ||
        selection.match != TruckKnowledgeMatch::similar ||
        selection.card_index >= truck_knowledge_catalog_.cards().size() ||
        selection.card_index == destination_card ||
        !std::isfinite(selection.confidence) ||
        selection.confidence < 0.50f ||
        selection.evidence_timestamp_unix_seconds == 0)
        return;

    const TruckKnowledgeCard& donor =
        truck_knowledge_catalog_.cards()[selection.card_index];
    TruckKnowledgeCard& destination =
        truck_knowledge_catalog_.cards()[destination_card];
    const TruckKnowledgeDescriptor& descriptor = donor.descriptor;

    const std::string donor_profile_key = learning_profile_key(
        descriptor.identity, descriptor.forward_gears,
        descriptor.differential_ratio, descriptor.forward_ratios);
    const std::string donor_path = persistence_store_.learning_path_for_id(donor_profile_key);
    if (donor_profile_key.empty() || donor_path.empty() ||
        donor_path == learning_file_path_)
        return;

    bool loaded = false;
    std::string pending_donor_snapshot;
    if (persistence_store_.read_pending_snapshot(
            donor_path, pending_donor_snapshot))
    {
        std::istringstream input(pending_donor_snapshot);
        loaded = borrowed_adaptive_prior_.load_from_stream(input);
    }

    const auto try_load_file = [this](const std::string& path)
    {
        if (path.empty())
            return false;
        std::string contents;
        if (!persistence_store_.read_file(path, contents))
            return false;
        std::istringstream input(contents);
        return borrowed_adaptive_prior_.load_from_stream(input);
    };

    if (!loaded)
        loaded = try_load_file(donor_path);

    // Keep old profile locations read-only for migration. New destination
    // and donor snapshots always use the canonical module-relative path.
    if (!loaded)
    {
        for (const std::string& legacy_path :
             persistence_store_.legacy_learning_paths_for_id(donor_profile_key))
        {
            if (legacy_path == donor_path)
                continue;
            if (try_load_file(legacy_path))
            {
                loaded = true;
                break;
            }
        }
    }

    if (!loaded || !borrowed_adaptive_prior_.has_data() ||
        borrowed_adaptive_prior_.total_observations() == 0)
    {
        borrowed_adaptive_prior_.reset();
        return;
    }

    // A donor profile is evaluated against the destination engine limit in a
    // separate in-memory copy. The donor file and source card are untouched.
    const std::size_t unsafe_buckets =
        borrowed_adaptive_prior_.discard_observations_above_rpm(
            powertrain_context_.rpm_limit);
    if (!borrowed_adaptive_prior_.has_data() ||
        borrowed_adaptive_prior_.total_observations() == 0)
    {
        borrowed_adaptive_prior_.reset();
        char message[192];
        std::snprintf(
            message, sizeof(message),
            "EcoDrive: compatible prior from %s was rejected; no shift buckets remain below the destination %.0f RPM limit.",
            descriptor.identity.c_str(), powertrain_context_.rpm_limit);
        log(message);
        return;
    }

    const auto now_wall = time_source_->wall_now().time_since_epoch();
    const std::uint64_t now_unix_seconds =
        static_cast<std::uint64_t>(
            std::max<std::int64_t>(
                0,
                std::chrono::duration_cast<std::chrono::seconds>(
                    now_wall).count()));
    if (now_unix_seconds < selection.evidence_timestamp_unix_seconds ||
        now_unix_seconds - selection.evidence_timestamp_unix_seconds >
            180ULL * 24ULL * 60ULL * 60ULL)
    {
        borrowed_adaptive_prior_.reset();
        return;
    }

    destination.borrowed_source_identity = descriptor.identity;
    destination.borrowed_source_profile_fingerprint =
        TruckKnowledgeCatalog::descriptor_fingerprint(descriptor);
    destination.borrowed_similarity_score = selection.similarity_score;
    destination.borrowed_confidence = selection.confidence;
    destination.borrowed_evidence_timestamp_unix_seconds =
        selection.evidence_timestamp_unix_seconds;
    destination.borrowed_evidence_age_seconds =
        selection.evidence_age_seconds;
    borrowed_prior_card_index_ = selection.card_index;

    char message[256];
    std::snprintf(
        message, sizeof(message),
        "EcoDrive: loaded isolated shift prior from %s | geometry distance %.3f | confidence %.2f | evidence age %llu days | pruned %zu destination-RPM-unsafe buckets; local warm-up remains active.",
        descriptor.identity.c_str(), selection.similarity_score,
        selection.confidence,
        static_cast<unsigned long long>(
            selection.evidence_age_seconds / 86400ULL),
        unsafe_buckets);
    log(message);
}

void Telemetry::load_truck_knowledge_catalog()
{
    if (truck_knowledge_loaded_)
        return;

    truck_knowledge_file_path_ = persistence_store_.truck_knowledge_path();
    truck_knowledge_loaded_ = true;
    if (truck_knowledge_file_path_.empty())
    {
        log("EcoDrive: could not determine a path for the truck knowledge catalogue.", FileLogSeverity::warning);
        return;
    }

    const auto log_recovered_catalogue =
        [this](const PersistenceLoadReport& report)
    {
        char message[256];
        std::snprintf(
            message, sizeof(message),
            "EcoDrive: partially recovered truck knowledge catalogue | retained %zu records | rejected %zu rows (%zu dependent JOB/GEAR rows skipped); saving sanitized snapshot atomically.",
            report.retained_records, report.rejected_records,
            report.skipped_dependent_records);
        log(message);
    };

    std::string pending_catalogue_snapshot;
    if (persistence_store_.read_pending_snapshot(
            truck_knowledge_file_path_, pending_catalogue_snapshot))
    {
        std::istringstream input(pending_catalogue_snapshot);
        if (truck_knowledge_catalog_.load_from_stream(input))
        {
            // Keep a valid deferred snapshot queued until an atomic retry
            // commits it to disk. Loading it into memory alone is not durable:
            // a crash before the next save would otherwise lose this copy.
            const PersistenceLoadReport report =
                truck_knowledge_catalog_.last_load_report();
            if (report.needs_sanitization())
            {
                log_recovered_catalogue(report);
                save_truck_knowledge_catalog();
            }
            else
                log("EcoDrive: restored deferred truck knowledge catalogue.");
            return;
        }
        // Never allow an invalid deferred snapshot to be retried later over a
        // good on-disk catalogue. Fall back to the last atomic disk snapshot.
        persistence_store_.discard_pending_snapshot(truck_knowledge_file_path_);
    }

    std::string catalogue_contents;
    if (!persistence_store_.read_file(
            truck_knowledge_file_path_, catalogue_contents))
        return;
    std::istringstream input(catalogue_contents);
    if (!truck_knowledge_catalog_.load_from_stream(input))
    {
        // load_from_stream is transactional. Keep any existing in-memory
        // catalogue and never replace the on-disk file with an empty snapshot
        // when the schema/header is invalid or no row can be recovered.
        log("EcoDrive: truck knowledge catalogue could not be safely recovered; preserving in-memory data and leaving the source file untouched.");
    }
    else
    {
        const PersistenceLoadReport report =
            truck_knowledge_catalog_.last_load_report();
        if (report.needs_sanitization())
        {
            log_recovered_catalogue(report);
            save_truck_knowledge_catalog();
        }
        else
            log("EcoDrive: loaded persistent truck knowledge catalogue.");
    }
}

void Telemetry::process_truck_knowledge_report_request()
{
    const unsigned request = config_.truck_knowledge_report_request;
    if (request == last_processed_truck_knowledge_report_request_)
        return;

    if (request < last_processed_truck_knowledge_report_request_)
    {
        last_processed_truck_knowledge_report_request_ = request;
        log("EcoDrive: truck_knowledge_report_request decreased; its value is now the counter baseline. Increase it to request the next report.", FileLogSeverity::warning);
        return;
    }

    last_processed_truck_knowledge_report_request_ = request;
    if (truck_configuration_incomplete_.load(std::memory_order_acquire) ||
        active_truck_card_index_ ==
            TruckKnowledgeCatalog::invalid_index())
    {
        log("EcoDrive: truck knowledge report not available yet; wait for complete truck/transmission configuration, then increase truck_knowledge_report_request again.", FileLogSeverity::warning);
        return;
    }

    std::ostringstream report;
    if (!truck_knowledge_catalog_.write_card_diagnostics(
            active_truck_card_index_, report))
    {
        log("EcoDrive: could not render the active truck knowledge report.", FileLogSeverity::warning);
        return;
    }

    log("EcoDrive: read-only truck knowledge report follows (aggregated learning only; no raw telemetry).");
    std::istringstream lines(report.str());
    std::string line;
    while (std::getline(lines, line))
        log(line.c_str());
    file_logger_.flush();
}


void Telemetry::process_truck_knowledge_export_request()
{
    const unsigned request = config_.truck_knowledge_export_request;
    if (request == last_processed_truck_knowledge_export_request_)
        return;

    if (request < last_processed_truck_knowledge_export_request_)
    {
        last_processed_truck_knowledge_export_request_ = request;
        log("EcoDrive: truck_knowledge_export_request decreased; its value is now the counter baseline. Increase it to request the next export.", FileLogSeverity::warning);
        return;
    }
    last_processed_truck_knowledge_export_request_ = request;

    if (truck_configuration_incomplete_.load(std::memory_order_acquire) ||
        active_truck_card_index_ >= truck_knowledge_catalog_.cards().size() ||
        learning_file_path_.empty())
    {
        log("EcoDrive: active truck profile export unavailable; wait for complete truck/transmission metadata and a saved profile path, then increase truck_knowledge_export_request again.", FileLogSeverity::warning);
        return;
    }

    const std::string export_root =
        persistence_store_.export_directory_path();
    if (export_root.empty())
    {
        log("EcoDrive: could not determine the module-relative export directory.", FileLogSeverity::warning);
        return;
    }

    const std::filesystem::path profile_path =
        native_path_from_utf8(learning_file_path_);
    const std::string profile_filename =
        profile_path.filename().u8string();
    const std::string profile_prefix = "ecodrive-learning-";
    constexpr std::size_t PROFILE_HASH_HEX_DIGITS = 16;
    constexpr std::string::size_type PROFILE_SUFFIX_SIZE = 4;
    if (profile_filename.size() !=
            profile_prefix.size() + PROFILE_HASH_HEX_DIGITS + PROFILE_SUFFIX_SIZE ||
        profile_filename.compare(0, profile_prefix.size(), profile_prefix) != 0 ||
        profile_filename.compare(
            profile_filename.size() - PROFILE_SUFFIX_SIZE,
            PROFILE_SUFFIX_SIZE, ".dat") != 0)
    {
        log("EcoDrive: active profile export refused because its canonical learning filename is invalid.", FileLogSeverity::warning);
        return;
    }
    const std::string hash_text = profile_filename.substr(
        profile_prefix.size(), PROFILE_HASH_HEX_DIGITS);
    const bool valid_hash = std::all_of(
        hash_text.begin(), hash_text.end(),
        [](unsigned char character) { return std::isxdigit(character) != 0; });
    if (!valid_hash)
    {
        log("EcoDrive: active profile export refused because its profile hash is invalid.", FileLogSeverity::warning);
        return;
    }

    const std::string export_folder_name =
        "request-" + std::to_string(request) + "-" +
        profile_filename.substr(0, profile_filename.size() - PROFILE_SUFFIX_SIZE);
    const std::string export_directory =
        export_root + export_folder_name + "\\";
    const std::filesystem::path native_export_root =
        native_path_from_utf8(export_root);
    const std::filesystem::path native_export_directory =
        native_path_from_utf8(export_directory);
    std::error_code directory_error;
    // Create the parent first. On Windows, checking a child below a missing
    // parent may report ERROR_PATH_NOT_FOUND instead of a clean "not exists".
    (void)std::filesystem::create_directories(
        native_export_root, directory_error);
    if (directory_error)
    {
        log("EcoDrive: could not create the active profile export root.", FileLogSeverity::warning);
        return;
    }

    directory_error.clear();
    const bool export_directory_exists =
        std::filesystem::exists(native_export_directory, directory_error);
    if (directory_error || export_directory_exists)
    {
        log("EcoDrive: export folder already exists or could not be inspected; refusing to overwrite an earlier profile archive.", FileLogSeverity::warning);
        return;
    }

    directory_error.clear();
    if (!std::filesystem::create_directory(
            native_export_directory, directory_error) || directory_error)
    {
        log("EcoDrive: could not create the active profile export directory.", FileLogSeverity::warning);
        return;
    }

    std::ostringstream adaptive_snapshot;
    if (!adaptive_learner_.save_to_stream(adaptive_snapshot))
    {
        log("EcoDrive: could not serialize the active adaptive profile for export.", FileLogSeverity::warning);
        return;
    }

    std::ostringstream card_snapshot;
    if (!truck_knowledge_catalog_.save_card_to_stream(
            active_truck_card_index_, card_snapshot))
    {
        log("EcoDrive: could not serialize the active truck card for export.", FileLogSeverity::warning);
        return;
    }

    std::ostringstream report;
    if (!truck_knowledge_catalog_.write_card_diagnostics(
            active_truck_card_index_, report))
    {
        log("EcoDrive: could not render the active truck report for export.", FileLogSeverity::warning);
        return;
    }

    const TruckKnowledgeCard& card =
        truck_knowledge_catalog_.cards()[active_truck_card_index_];
    std::ostringstream manifest;
    manifest
        << "EcoDrive active truck profile export\n"
        << "Export request: " << request << '\n'
        << "Truck identity: " << std::quoted(card.descriptor.identity) << '\n'
        << "Brand/model: " << std::quoted(card.descriptor.brand) << " / "
        << std::quoted(card.descriptor.name) << '\n'
        << "Adaptive file: " << profile_filename
        << " (ECODRIVE_LEARNING 3)\n"
        << "Truck card file: ecodrive-truck-card.dat "
        << "(ECODRIVE_TRUCK_KNOWLEDGE "
        << TruckKnowledgeCatalog::SCHEMA_VERSION << ", one card only)\n"
        << "The one-card file is an archive, not a replacement for the live "
        << "multi-truck ecodrive-trucks.dat catalogue.\n"
        << "Raw frame telemetry is not exported.\n";

    // The manifest is committed last and is the marker that every export
    // component was written successfully. The directory is unique per request.
    const std::string adaptive_path =
        export_directory + profile_filename;
    const std::string card_path =
        export_directory + "ecodrive-truck-card.dat";
    const std::string report_path =
        export_directory + "truck-knowledge-report.txt";
    const std::string manifest_path =
        export_directory + "README.txt";

    const bool adaptive_saved = persistence_store_.write_atomically(
        adaptive_path, adaptive_snapshot.str());
    const bool card_saved = adaptive_saved &&
        persistence_store_.write_atomically(card_path, card_snapshot.str());
    const bool report_saved = card_saved &&
        persistence_store_.write_atomically(report_path, report.str());
    const bool manifest_saved = report_saved &&
        persistence_store_.write_atomically(manifest_path, manifest.str());
    if (!manifest_saved)
    {
        log("EcoDrive: active truck export was incomplete; no complete-export manifest was written.", FileLogSeverity::warning);
        return;
    }

    const std::string message =
        "EcoDrive: exported the active adaptive profile and one-card truck snapshot to " +
        export_directory;
    log(message.c_str());
    file_logger_.flush();
}

void Telemetry::process_truck_knowledge_reset_request()
{
    const unsigned request = config_.truck_knowledge_reset_request;
    if (request == last_processed_truck_knowledge_reset_request_)
        return;

    if (request < last_processed_truck_knowledge_reset_request_)
    {
        last_processed_truck_knowledge_reset_request_ = request;
        log("EcoDrive: truck_knowledge_reset_request decreased; its value is now the counter baseline. Increase it to request the next reset.", FileLogSeverity::warning);
        return;
    }
    last_processed_truck_knowledge_reset_request_ = request;

    if (truck_configuration_incomplete_.load(std::memory_order_acquire) ||
        active_truck_card_index_ >= truck_knowledge_catalog_.cards().size() ||
        learning_file_path_.empty() ||
        truck_knowledge_file_path_.empty())
    {
        log("EcoDrive: active truck profile reset refused because complete truck/transmission metadata or canonical persistence paths are unavailable.", FileLogSeverity::warning);
        return;
    }

    // Discard any result completed before the operator's reset so it cannot be
    // attributed to the freshly cleared card later in the same frame.
    (void)shifter_.take_completed_quality_scores();
    shifter_.reset_shift_quality_learning();
    (void)adaptive_learner_.take_completed_observations();

    if (!truck_knowledge_catalog_.reset_card(active_truck_card_index_))
    {
        log("EcoDrive: active truck card could not be reset.", FileLogSeverity::warning);
        return;
    }

    adaptive_learner_.reset();
    adaptive_learner_.set_recommendations_enabled(false);
    borrowed_adaptive_prior_.reset();
    borrowed_prior_card_index_ = TruckKnowledgeCatalog::invalid_index();

    last_catalog_observation_count_ = 0;
    pending_catalog_observations_ = 0;
    catalog_driving_seconds_remainder_ = 0.0;
    last_catalog_wheel_radius_ = 0.0f;
    last_gear_observation_time_ = {};
    last_learning_save_time_ = time_source_->monotonic_now();

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        const PowertrainContext defaults{};
        powertrain_context_.wheel_radius = defaults.wheel_radius;
        powertrain_context_.wheel_radius_calibrated = false;
        powertrain_context_.learned_upshift_rpm_bias = 0.0f;
        powertrain_context_.borrowed_cruise_rpm_floor_nudge = 0.0f;
        powertrain_context_.learned_load_downshift_rpm_bias = 0.0f;
        powertrain_context_.learned_upshift_confidence = 0.0f;
        powertrain_context_.learned_downshift_confidence = 0.0f;
        powertrain_context_.learned_upshift_samples = 0;
        powertrain_context_.learned_downshift_samples = 0;
    }

    // Explicitly write a valid empty profile snapshot. save_learning_for_current_truck()
    // skips empty learners, which would allow the old file to return next launch.
    std::ostringstream empty_adaptive_snapshot;
    if (!adaptive_learner_.save_to_stream(empty_adaptive_snapshot) ||
        !persistence_store_.save_snapshot(
            learning_file_path_, empty_adaptive_snapshot.str()))
    {
        log("EcoDrive: reset adaptive profile queued for durable retry.", FileLogSeverity::warning);
    }

    save_truck_knowledge_catalog();
    log("EcoDrive: reset learned data for the active truck/transmission profile only. Its identity and ratios, other truck cards, and legacy profile files were preserved.");
}

void Telemetry::record_completed_shift_quality()
{
    // Always drain on this frame. If there is no complete truck card yet,
    // discard the orphaned result rather than attribute it to a later truck.
    const auto completed = shifter_.take_completed_quality_scores();
    if (active_truck_card_index_ ==
        TruckKnowledgeCatalog::invalid_index())
        return;

    for (const ShiftQualityEvaluator::CompletedScore& score : completed)
    {
        // Attribute outcomes only to the exact active truck/transmission
        // card. The catalogue rejects malformed or unsupported evidence.
        truck_knowledge_catalog_.record_shift_quality(
            active_truck_card_index_, score);
    }
}

void Telemetry::flush_active_truck_card()
{
    if (active_truck_card_index_ ==
        TruckKnowledgeCatalog::invalid_index())
        return;

    record_completed_shift_quality();

    // A configuration callback can arrive between frame-end callbacks.
    // Preserve any just-completed cargo-tagged observations before switching.
    for (const AdaptiveLearner::CompletedObservation& observation :
         adaptive_learner_.take_completed_observations())
    {
        truck_knowledge_catalog_.record_job(
            active_truck_card_index_,
            observation.cargo_mass_kg,
            observation.speed_loss,
            1);
    }

    const std::uint64_t observations =
        truck_knowledge_catalog_.total_gear_observations(
            active_truck_card_index_);
    if (observations >= last_catalog_observation_count_)
        pending_catalog_observations_ +=
            observations - last_catalog_observation_count_;
    last_catalog_observation_count_ = observations;

    const auto whole_seconds = static_cast<std::uint64_t>(
        catalog_driving_seconds_remainder_);
    truck_knowledge_catalog_.record_valid_driving(
        active_truck_card_index_,
        static_cast<double>(whole_seconds),
        pending_catalog_observations_);
    if (truck_knowledge_catalog_.training_complete(
            active_truck_card_index_) &&
        !adaptive_learner_.recommendations_enabled())
    {
        truck_knowledge_catalog_.cards()[active_truck_card_index_]
            .warmup_complete = true;
        adaptive_learner_.set_recommendations_enabled(true);
        log("EcoDrive: new truck profile completed its valid-driving warm-up; learned recommendations enabled.");
    }
    catalog_driving_seconds_remainder_ -= whole_seconds;
    pending_catalog_observations_ = 0;

    PowertrainContext context;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        context = powertrain_context_;
    }
    if (context.wheel_radius_calibrated &&
        std::fabs(context.wheel_radius - last_catalog_wheel_radius_) >= 0.0005f)
    {
        truck_knowledge_catalog_.record_wheel_radius(
            active_truck_card_index_, context.wheel_radius);
        last_catalog_wheel_radius_ = context.wheel_radius;
    }
    truck_knowledge_catalog_.cards()[active_truck_card_index_]
        .last_used_unix_seconds =
            static_cast<std::uint64_t>(
                std::max<std::time_t>(0, std::chrono::system_clock::to_time_t(time_source_->wall_now())));
    save_truck_knowledge_catalog();
}

void Telemetry::save_truck_knowledge_catalog()
{
    if (truck_knowledge_catalog_.cards().empty())
        return;
    if (truck_knowledge_file_path_.empty())
        truck_knowledge_file_path_ = persistence_store_.truck_knowledge_path();
    if (truck_knowledge_file_path_.empty())
        return;

    std::ostringstream serialized;
    if (!truck_knowledge_catalog_.save_to_stream(serialized))
    {
        log("EcoDrive: failed to serialize truck knowledge catalogue.", FileLogSeverity::warning);
        return;
    }

    const std::string snapshot = serialized.str();
    last_catalog_save_time_ = time_source_->monotonic_now();
    if (!persistence_store_.save_snapshot(
            truck_knowledge_file_path_, snapshot))
    {
        log("EcoDrive: failed to save truck knowledge catalogue; queued snapshot for retry.", FileLogSeverity::warning);
        return;
    }
}

void Telemetry::log(const char* message, FileLogSeverity severity)
{
    if (!message)
        return;

    if (session_log_writing_enabled_.load(std::memory_order_acquire))
    {
        session_log_event_count_.fetch_add(1, std::memory_order_relaxed);
        if (severity != FileLogSeverity::info)
            session_log_warning_count_.fetch_add(1, std::memory_order_relaxed);
        if (std::strstr(message, "shift") || std::strstr(message, "SHIFT"))
            session_log_shift_event_count_.fetch_add(1, std::memory_order_relaxed);
        if (std::strstr(message, "brake") || std::strstr(message, "BRAKE"))
            session_log_brake_event_count_.fetch_add(1, std::memory_order_relaxed);
        if (std::strstr(message, "coast") || std::strstr(message, "COAST") ||
            std::strstr(message, "sailing") || std::strstr(message, "SAILING"))
            session_log_coast_event_count_.fetch_add(1, std::memory_order_relaxed);
        file_logger_.write(message, severity);
    }

    if (log_)
    {
        if (severity == FileLogSeverity::info)
            log_(SCS_LOG_TYPE_message, message);
        else
            log_(SCS_LOG_TYPE_warning, message);
    }
}

void Telemetry::open_file_log(
    const char* game_name,
    const char* game_id,
    scs_u32_t game_version)
{
    session_game_name_ = game_name ? game_name : "Unknown SCS game";
    session_game_id_ = game_id ? game_id : "unknown";
    session_game_version_ = game_version;

    if (!config_.telemetry_logging && !config_.shift_logging)
    {
        session_log_writing_enabled_.store(false, std::memory_order_release);
        return;
    }

    if (file_logger_.is_open())
    {
        const bool was_enabled =
            session_log_writing_enabled_.exchange(true, std::memory_order_acq_rel);
        if (!was_enabled)
            log("EcoDrive: SESSION LOGGING RESUMED after a configuration change; continuing in the same session file.");
        return;
    }

    constexpr std::uint64_t MAXIMUM_SESSION_LOG_BYTES = 32ull * 1024ull * 1024ull;
    const std::string path = persistence_store_.create_session_log_path();
    if (path.empty())
    {
        if (log_)
            log_(SCS_LOG_TYPE_warning,
                 "EcoDrive: could not reserve a unique session log under the plugin logs directory.");
        return;
    }

    if (!file_logger_.open(path, MAXIMUM_SESSION_LOG_BYTES, false))
    {
        session_log_writing_enabled_.store(false, std::memory_order_release);
        const std::string error = file_logger_.last_error();
        if (log_)
            log_(SCS_LOG_TYPE_warning,
                 error.empty() ? "EcoDrive: failed to open the session log." : error.c_str());
        return;
    }

    const std::filesystem::path log_path = native_path_from_utf8(path);
    session_log_id_ = log_path.stem().u8string();
    session_log_event_count_.store(0, std::memory_order_relaxed);
    session_log_shift_event_count_.store(0, std::memory_order_relaxed);
    session_log_brake_event_count_.store(0, std::memory_order_relaxed);
    session_log_coast_event_count_.store(0, std::memory_order_relaxed);
    session_log_warning_count_.store(0, std::memory_order_relaxed);
    session_initial_sample_logged_ = false;

    const std::time_t now = std::time(nullptr);
    std::tm local_time{};
    char timestamp[64] = "unknown";
    if (localtime_s(&local_time, &now) == 0)
        std::strftime(timestamp, sizeof(timestamp), "%Y-%m-%d %H:%M:%S", &local_time);

    char line[768];
    file_logger_.write("=== ECODRIVE SESSION START ===", FileLogSeverity::warning);
    std::snprintf(line, sizeof(line),
        "Session: %s | Started local time: %s", session_log_id_.c_str(), timestamp);
    file_logger_.write(line, FileLogSeverity::info);
    std::snprintf(line, sizeof(line),
        "Plugin build: %s | Game: %s (%s) | SCS game-data version: %u.%u",
        ECODRIVE_BUILD_ID,
        game_name ? game_name : "Unknown",
        game_id ? game_id : "unknown",
        SCS_GET_MAJOR_VERSION(game_version),
        SCS_GET_MINOR_VERSION(game_version));
    file_logger_.write(line, FileLogSeverity::info);
    file_logger_.write(
        "Transmission assumption: Sequential (EcoDrive gear commands require Sequential mode).",
        FileLogSeverity::info);
    std::snprintf(line, sizeof(line),
        "Shift config: upshift_rpm=%.0f | downshift_rpm=%.0f | min_upshift_throttle=%.2f | cooldown_ms=%u | max_forward_gear=%d | launch_gear=%d | multi_upshift=%s | multi_upshift_max_gear=%d",
        config_.upshift_rpm, config_.downshift_rpm,
        config_.min_upshift_throttle, config_.automatic_shift_cooldown_ms,
        config_.max_forward_gear, config_.takeoff_gear,
        config_.multi_upshift_enabled ? "on" : "off",
        config_.multi_upshift_max_gear);
    file_logger_.write(line, FileLogSeverity::info);
    std::snprintf(line, sizeof(line),
        "Assistance config: brake_downshift=%s | brake_automatic_handoff=%s | in_gear_coasting=%s | cruise_sailing=%s | grade_detection=%s | load_adaptive=%s | adaptive_learning=%s",
        config_.brake_downshift_enabled ? "on" : "off",
        config_.brake_automatic_handoff_enabled ? "on" : "off",
        config_.in_gear_coasting_enabled ? "on" : "off",
        config_.cruise_sailing_enabled ? "on" : "off",
        config_.grade_detection_enabled ? "on" : "off",
        config_.load_adaptive_shifting_enabled ? "on" : "off",
        config_.adaptive_learning_enabled ? "on" : "off");
    file_logger_.write(line, FileLogSeverity::info);
    std::snprintf(line, sizeof(line),
        "Additional config: brake_threshold=%.2f | brake_automatic_handoff_threshold=%.2f | coast_downshift_gears=%u | coast_zero_throttle_delay_updates=%u | restore_throttle=%.2f | restore_wait_updates=%u | hillclimb_downshift=%s | hillclimb_rpm=%.0f | load_downshift_rpm=%.0f | cruise_economy_min_rpm=%.0f",
        config_.brake_downshift_threshold,
        config_.brake_automatic_handoff_threshold,
        config_.coast_downshift_gears,
        config_.coast_zero_throttle_delay_updates, config_.restore_throttle,
        config_.restore_wait_updates,
        config_.hillclimb_downshift_enabled ? "on" : "off",
        config_.hillclimb_rpm_threshold, config_.load_downshift_rpm,
        config_.cruise_economy_min_rpm);
    file_logger_.write(line, FileLogSeverity::info);
    file_logger_.write(
        "Initial telemetry: first valid SCS sample and truck/transmission/learning context will be recorded as they arrive.",
        FileLogSeverity::info);
    file_logger_.flush();
    session_log_writing_enabled_.store(true, std::memory_order_release);
}

void Telemetry::close_file_log()
{
    session_log_writing_enabled_.store(false, std::memory_order_release);
    if (!file_logger_.is_open())
        return;

    char summary[512];
    std::snprintf(summary, sizeof(summary),
        "EcoDrive: SESSION SUMMARY | id=%s | events=%llu | shift_related=%llu | brake_related=%llu | coast_sailing_related=%llu | warnings_errors=%llu | final_gear=%d | final_speed_mps=%.2f | final_rpm=%.0f",
        session_log_id_.empty() ? "unknown" : session_log_id_.c_str(),
        static_cast<unsigned long long>(session_log_event_count_.load(std::memory_order_relaxed)),
        static_cast<unsigned long long>(session_log_shift_event_count_.load(std::memory_order_relaxed)),
        static_cast<unsigned long long>(session_log_brake_event_count_.load(std::memory_order_relaxed)),
        static_cast<unsigned long long>(session_log_coast_event_count_.load(std::memory_order_relaxed)),
        static_cast<unsigned long long>(session_log_warning_count_.load(std::memory_order_relaxed)),
        gear_.load(std::memory_order_relaxed),
        speed_.load(std::memory_order_relaxed),
        rpm_.load(std::memory_order_relaxed));
    file_logger_.write(summary, FileLogSeverity::warning);
    file_logger_.close();
    session_log_id_.clear();
}

}