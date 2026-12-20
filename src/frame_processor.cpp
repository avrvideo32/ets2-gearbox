#include "frame_processor.h"

#include <cstdio>

namespace ecodrive
{
namespace
{
constexpr float THROTTLE_RELEASE_THRESHOLD = 0.02f;
constexpr float CRUISE_ACTIVE_SPEED_THRESHOLD = 0.10f;
} // namespace

TelemetryFrameProcessor::TelemetryFrameProcessor(
    InputDevice& input,
    Shifter& shifter,
    CoastingController& coasting,
    AdaptiveLearner& learner,
    TripTracker& trip_tracker)
    : input_device_(input),
      shifter_(shifter),
      coasting_(coasting),
      adaptive_learner_(learner),
      trip_tracker_(trip_tracker)
{
}

void TelemetryFrameProcessor::process(
    const TelemetryFrameInput& frame,
    const Config& config,
    PowertrainContext& context,
    int& previous_gear,
    float& previous_cruise,
    const Logger& logger)
{
    const bool cruise_active =
        frame.cruise > CRUISE_ACTIVE_SPEED_THRESHOLD;
    const bool driver_wants_drive = frame.throttle_active || cruise_active;
    const bool manual_driver_wants_drive = frame.throttle_active;

    // This sample sequence is part of the production recovery handshake:
    // restoration may only proceed after a fresh effective-clutch readback.
    coasting_.observe_effective_clutch(
        frame.clutch, frame.clutch_sample_sequence);
    shifter_.on_rpm_tick(frame.elapsed_updates);

    // The telemetry value is the selected cruise speed (zero means disabled).
    // Once active, cancel pending/retrying resume inputs.
    if (cruise_active)
        input_device_.notify_cruise_active();

    coasting_.on_cruise_target_sample(
        previous_cruise, frame.cruise, frame.elapsed_updates);
    if (frame.cruise != previous_cruise)
    {
        shifter_.on_cruise_changed(
            previous_cruise, frame.cruise, config, logger);
        previous_cruise = frame.cruise;
    }

    shifter_.on_brake_sample(
        frame.brake, config, frame.elapsed_updates);
    shifter_.on_speed_sample(
        frame.speed, frame.speed_delta, frame.sim_throttle,
        frame.cruise, frame.current_gear, frame.rpm,
        config, adaptive_learner_, logger, frame.elapsed_updates,
        context.rpm_limit, context);
    context.calibrate_wheel_radius(
        frame.current_gear, frame.speed, frame.rpm, frame.clutch,
        shifter_.is_shift_in_progress(),
        frame.current_gear == previous_gear);
    trip_tracker_.on_rpm_sample(
        frame.rpm, frame.speed, frame.current_gear, frame.dt_seconds,
        frame.map_scale);
    trip_tracker_.on_fuel_sample(frame.fuel_litres, frame.sample_time);

    coasting_.on_throttle_sample(
        frame.sim_throttle, frame.driver_throttle, frame.current_gear,
        shifter_.is_shift_in_progress(), config, frame.elapsed_updates);

    if (coasting_.should_start_coasting(
            manual_driver_wants_drive,
            shifter_.post_shift_drive_grace_updates(),
            shifter_.is_brake_active(),
            frame.sim_throttle,
            frame.current_gear,
            frame.speed,
            config,
            context,
            cruise_active))
    {
        coasting_.start_coasting(
            frame.current_gear, frame.speed, frame.rpm,
            frame.min_gear, frame.max_gear,
            config, context, logger);
    }

    // Tick shift confirmation every frame, including frames with no gear change.
    shifter_.on_gear_update(
        input_device_,
        frame.current_gear,
        previous_gear,
        frame.max_gear,
        config,
        coasting_,
        adaptive_learner_,
        trip_tracker_,
        logger,
        frame.elapsed_updates,
        frame.speed,
        context);

    // Keep Sequential gear commands blocked until SCS has actually emitted
    // the return-to-Sequential transemi press, not merely queued it.
    coasting_.update_automatic_gearbox_mode(input_device_, config, logger);
    previous_gear = frame.current_gear;
    coasting_.observe_cruise_state(cruise_active);
    if (cruise_active)
        input_device_.notify_cruise_active();

    update_shift_control(
        frame, config, context, cruise_active,
        driver_wants_drive, manual_driver_wants_drive, logger);

    // Status only: the diagnostic tick never changes the handoff or gear state.
    coasting_.update_automatic_handoff_diagnostics(
        input_device_, frame.current_gear, frame.speed,
        frame.elapsed_updates, config, logger);
}

void TelemetryFrameProcessor::update_shift_control(
    const TelemetryFrameInput& frame,
    const Config& config,
    const PowertrainContext& context,
    bool cruise_active,
    bool driver_wants_drive,
    bool manual_driver_wants_drive,
    const Logger& logger)
{
    const int current_gear = frame.current_gear;
    const float rpm = frame.rpm;
    const float speed_abs = frame.speed;
    const float speed_delta = frame.speed_delta;
    const float clutch = frame.clutch;
    const float driver_throttle = frame.driver_throttle;
    const float sim_throttle = frame.sim_throttle;
    const bool driver_throttle_available = frame.driver_throttle_available;
    const bool throttle_active = frame.throttle_active;
    const bool minimum_gear_locked = frame.minimum_gear_locked;
    const float cruise = frame.cruise;
    const int min_gear = frame.min_gear;
    const int max_gear = frame.max_gear;
    const float elapsed_updates = frame.elapsed_updates;
    const float player_clutch_input = frame.player_clutch_input;
    const int selected_start_gear = frame.selected_start_gear;

    bool shift_prog = shifter_.is_shift_in_progress();
    int req_gear = shifter_.requested_gear();
    ShiftPurpose purpose = shifter_.shift_purpose();
    float wait_updates = shifter_.shift_wait_updates();

    const bool coast_shift_in_progress =
        shift_prog && purpose == ShiftPurpose::coast_downshift;
    const bool brake_takes_over_coast =
        shifter_.is_brake_active();
    const bool driver_takes_over_coast =
        driver_throttle > THROTTLE_RELEASE_THRESHOLD ||
        (!coast_shift_in_progress &&
         sim_throttle > THROTTLE_RELEASE_THRESHOLD) ||
        (cruise_active && !brake_takes_over_coast);
    if (coasting_.is_in_gear_coasting() &&
        (driver_takes_over_coast || brake_takes_over_coast))
    {
        coasting_.stop_gear_coasting();
        if (coast_shift_in_progress && driver_takes_over_coast)
        {
            // A physical-pedal or cruise takeover cancels any remaining
            // coast sequence. A pulse already emitted cannot be recalled.
            input_device_.cancel_gear_command();
            shifter_.set_multi_shift_active(false, 0);
        }
        else if (coast_shift_in_progress &&
                 brake_takes_over_coast && logger)
        {
            // Braking uses the same safe downshift direction. Let the already
            // armed, ratio-checked sequence finish; the brake controller will
            // resume from its confirmed destination on the next frame.
            logger("EcoDrive: braking began during in-gear coasting; completing the already-selected safe downshift before brake control resumes.");
        }
    }

    const bool cruise_sailing_candidate =
        driver_throttle_available &&
        coasting_.should_start_cruise_sailing(
            shift_prog,
            shifter_.post_shift_drive_grace_updates(),
            shifter_.is_brake_active(),
            sim_throttle,
            driver_throttle,
            current_gear,
            speed_abs,
            cruise,
            cruise_active,
            config,
            context);

    if (cruise_sailing_candidate)
    {
        if (!context.has_complete_forward_ratios(max_gear))
        {
            // Do not enter Neutral unless every forward ratio up to this
            // truck's effective limit can validate the game's Automatic pick.
            if (!cruise_sailing_ratio_warning_active_)
                logger("EcoDrive: cruise sailing withheld; forward transmission ratios are incomplete, so an Automatic recovery gear cannot be verified.");
            cruise_sailing_ratio_warning_active_ = true;
        }
        else
        {
            cruise_sailing_ratio_warning_active_ = false;
            if (coasting_.start_cruise_sailing(
                    input_device_, current_gear, speed_abs, rpm, cruise,
                    config, logger, context, max_gear))
            {
                shift_prog = true;
                req_gear = 0;
                purpose = ShiftPurpose::neutralize;
                wait_updates = 0.0f;
                shifter_.set_shift_in_progress(true);
                shifter_.set_requested_gear(0);
                shifter_.set_shift_purpose(ShiftPurpose::neutralize);
                shifter_.set_shift_wait_updates(0.0f);
                shifter_.set_multi_shift_active(false, 0);
            }
        }
    }
    else if (!coasting_.is_cruise_sailing_pending() &&
             !coasting_.is_cruise_sailing())
    {
        cruise_sailing_ratio_warning_active_ = false;
    }

    if (coasting_.is_in_gear_coasting())
    {
        const bool coast_shift_was_active = shift_prog;
        coasting_.update_gear_coasting(
            input_device_,
            current_gear,
            speed_abs,
            rpm,
            min_gear,
            max_gear,
            shifter_.post_shift_drive_grace_updates(),
            config,
            logger,
            shift_prog,
            req_gear,
            purpose,
            wait_updates,
            context,
            elapsed_updates);
        if (!coast_shift_was_active && shift_prog &&
            purpose == ShiftPurpose::coast_downshift)
        {
            const bool multi_step = req_gear < current_gear - 1;
            shifter_.set_multi_shift_active(multi_step, current_gear);
            if (multi_step && config.shift_logging)
            {
                char message[200];
                std::snprintf(
                    message, sizeof(message),
                    "EcoDrive: COAST multi-step downshift %d -> %d armed; next pulse waits for gear telemetry.",
                    current_gear, req_gear);
                logger(message);
            }
        }
        shifter_.set_shift_in_progress(shift_prog);
        shifter_.set_requested_gear(req_gear);
        shifter_.set_shift_purpose(purpose);
        shifter_.set_shift_wait_updates(wait_updates);
    }
    else if (coasting_.is_restore_in_progress() || current_gear == 0)
    {
        if (coasting_.is_cruise_sailing())
        {
            const bool driver_exit =
                manual_driver_wants_drive ||
                driver_throttle > THROTTLE_RELEASE_THRESHOLD;
            const bool cruise_demand_exit =
                cruise_active && sim_throttle > 0.05f;
            const bool cruise_cancel_exit =
                coasting_.cruise_was_active_during_sailing() && !cruise_active;

            const char* restore_reason = nullptr;
            bool opt_in_safety_exit = false;
            if (coasting_.should_restore_from_cruise_sailing(
                    current_gear,
                    speed_abs,
                    driver_throttle,
                    sim_throttle,
                    manual_driver_wants_drive,
                    cruise_active,
                    frame.brake > 0.02f,
                    context,
                    config,
                    elapsed_updates,
                    frame.brake_fresh,
                    frame.retarder_fresh,
                    frame.motor_brake_fresh,
                    &restore_reason,
                    &opt_in_safety_exit,
                    frame.speed_limit_fresh,
                    frame.speed_delta))
            {
                const bool resume_cruise =
                    !cruise_cancel_exit &&
                    (driver_exit || cruise_demand_exit);
                const bool force_restore =
                    driver_exit || cruise_demand_exit || cruise_cancel_exit ||
                    opt_in_safety_exit;

                if (!restore_reason)
                    restore_reason = "effective-torque or low-speed safety request";

                coasting_.start_restore_if_needed(
                    input_device_, current_gear, speed_abs, driver_throttle,
                    cruise_active, manual_driver_wants_drive, shift_prog,
                    min_gear, max_gear, config, logger, context,
                    force_restore, resume_cruise, restore_reason);
            }
        }
        else if (coasting_.should_restore_from_neutral(
                     current_gear,
                     driver_throttle,
                     driver_wants_drive,
                     cruise_active,
                     config))
        {
            const bool drive_request =
                driver_wants_drive ||
                driver_throttle >= config.restore_throttle;
            coasting_.start_restore_if_needed(
                input_device_, current_gear, speed_abs, driver_throttle,
                cruise_active, drive_request, shift_prog,
                min_gear, max_gear, config, logger, context, false);
        }

        coasting_.update_restore_logic(
            input_device_, current_gear, driver_wants_drive, max_gear,
            config, logger, shift_prog, req_gear, purpose, wait_updates,
            elapsed_updates);
        shifter_.set_shift_in_progress(shift_prog);
        shifter_.set_requested_gear(req_gear);
        shifter_.set_shift_purpose(purpose);
        shifter_.set_shift_wait_updates(wait_updates);
    }
    else
    {
        shifter_.update_automatic_shifter(
            input_device_, current_gear, rpm, speed_abs, speed_delta,
            sim_throttle, clutch, cruise_active, cruise, throttle_active,
            min_gear, minimum_gear_locked,
            max_gear, config, coasting_, adaptive_learner_, logger,
            context, elapsed_updates, player_clutch_input,
            frame.selected_start_gear,
            frame.driver_throttle, frame.driver_throttle_available);
    }
}

} // namespace ecodrive
