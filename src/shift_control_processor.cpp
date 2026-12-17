#include "shift_control_processor.h"

#include "adaptive_learner.h"
#include "coasting_controller.h"
#include "shifter.h"
#include "telemetry_trace.h"

namespace ecodrive
{
namespace
{
constexpr float THROTTLE_RELEASE_THRESHOLD = 0.02f;
constexpr float CRUISE_ACTIVE_SPEED_THRESHOLD = 0.10f;
}
 
ShiftControlFrame ShiftControlProcessor::from_trace_frame(
    const TelemetryTraceFrame& trace)
{
    ShiftControlFrame frame;
    frame.current_gear = trace.gear;
    frame.rpm = trace.rpm;
    frame.speed = trace.speed_mps;
    frame.speed_delta = trace.speed_delta_mps;
    frame.clutch = trace.effective_clutch;
    frame.driver_throttle = trace.driver_throttle;
    frame.sim_throttle = trace.effective_throttle;
    frame.driver_throttle_available =
        trace.driver_throttle_available && trace.driver_throttle_fresh;
    frame.throttle_active = trace.throttle_active;
    frame.minimum_gear_locked = trace.minimum_gear_locked;
    frame.cruise = trace.cruise_target_mps;
    frame.min_gear = trace.minimum_gear;
    frame.max_gear = trace.maximum_gear;
    frame.elapsed_updates = trace.elapsed_updates;
    frame.player_clutch_input = trace.driver_clutch;
    frame.context.differential_ratio = trace.differential_ratio;
    frame.context.wheel_radius = trace.wheel_radius;
    frame.context.wheel_radius_calibrated = trace.wheel_radius_calibrated;
    frame.context.grade_percent = trace.grade_percent;
    frame.context.cargo_mass_kg = trace.cargo_mass_kg;
    frame.context.has_job = trace.has_job;
    frame.context.motor_brake_active = trace.motor_brake_active;
    frame.context.retarder_level = trace.retarder_level;
    frame.context.speed_limit_mps = trace.speed_limit_mps;
    frame.context.rpm_limit = trace.rpm_limit;
    const std::size_t ratio_count =
        std::min(trace.forward_ratio_count, trace.forward_ratios.size());
    frame.context.forward_ratios.assign(
        trace.forward_ratios.begin(),
        trace.forward_ratios.begin() + ratio_count);
    return frame;
}

void ShiftControlProcessor::update(
    InputDevice& input_device,
    Shifter& shifter,
    CoastingController& coasting,
    AdaptiveLearner& adaptive_learner,
    const Config& config,
    const ShiftControlFrame& frame,
    const std::function<void(const char*)>& logger)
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
    const PowertrainContext& context = frame.context;
    const bool cruise_active = cruise > CRUISE_ACTIVE_SPEED_THRESHOLD;
    const bool driver_wants_drive = throttle_active || cruise_active;
    const bool manual_driver_wants_drive = throttle_active;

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
    const PowertrainContext& context = frame.context;
    const auto write_log = [&write_log](const char* message)
    {
        if (write_log)
            write_log(message);
    };

    bool shift_prog = shifter.is_shift_in_progress();
    int req_gear = shifter.requested_gear();
    ShiftPurpose purpose = shifter.shift_purpose();
    float wait_updates = shifter.shift_wait_updates();

    const bool coast_shift_in_progress =
        shift_prog && purpose == ShiftPurpose::coast_downshift;
    if (coasting.is_in_gear_coasting() &&
        (driver_throttle > THROTTLE_RELEASE_THRESHOLD ||
         (!coast_shift_in_progress &&
          sim_throttle > THROTTLE_RELEASE_THRESHOLD) ||
         cruise_active ||
         shifter.is_brake_active()))
    {
        coasting.stop_gear_coasting();
        if (coast_shift_in_progress)
        {
            // Let any delivered pulse release normally, but do not continue
            // the remaining sequence after the driver or brakes intervene.
            input_device.cancel_gear_command();
            shifter.set_multi_shift_active(false, 0);
        }
    }

    if (driver_throttle_available &&
        coasting.should_start_cruise_sailing(
            shift_prog,
            shifter.post_shift_drive_grace_updates(),
            shifter.is_brake_active(),
            sim_throttle,
            driver_throttle,
            current_gear,
            speed_abs,
            cruise,
            cruise_active,
            config,
            context) &&
        coasting.start_cruise_sailing(
            input_device, current_gear, speed_abs, rpm, cruise, config, write_log))
    {
        shift_prog = true;
        req_gear = 0;
        purpose = ShiftPurpose::neutralize;
        wait_updates = 0.0f;
        shifter.set_shift_in_progress(true);
        shifter.set_requested_gear(0);
        shifter.set_shift_purpose(ShiftPurpose::neutralize);
        shifter.set_shift_wait_updates(0.0f);
        shifter.set_multi_shift_active(false, 0);
    }

    if (coasting.is_in_gear_coasting())
    {
        const bool coast_shift_was_active = shift_prog;
        coasting.update_gear_coasting(
            input_device,
            current_gear,
            speed_abs,
            rpm,
            min_gear,
            max_gear,
            shifter.post_shift_drive_grace_updates(),
            config,
            write_log,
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
            shifter.set_multi_shift_active(multi_step, current_gear);
            if (multi_step && config.shift_logging)
            {
                char message[200];
                std::snprintf(
                    message, sizeof(message),
                    "EcoDrive: COAST multi-step downshift %d -> %d armed; next pulse waits for gear telemetry.",
                    current_gear, req_gear);
                write_log(message);
            }
        }
        shifter.set_shift_in_progress(shift_prog);
        shifter.set_requested_gear(req_gear);
        shifter.set_shift_purpose(purpose);
        shifter.set_shift_wait_updates(wait_updates);
    }
    else if (coasting.is_restore_in_progress() || current_gear == 0)
    {
        if (coasting.is_cruise_sailing())
        {
            const float cruise_target = coasting.remembered_cruise_speed();
            const bool overspeed_exit = cruise_target > 0.1f &&
                speed_abs >= cruise_target + CoastingController::CRUISE_SAILING_MAX_OVERSPEED_MPS;
            const bool driver_exit =
                manual_driver_wants_drive ||
                driver_throttle > THROTTLE_RELEASE_THRESHOLD;
            const bool brake_exit =
                shifter.is_brake_active() ||
                context.motor_brake_active ||
                context.retarder_level > 0;
            const bool cruise_demand_exit =
                cruise_active && sim_throttle > 0.05f;
            const bool cruise_cancel_exit =
                coasting.cruise_was_active_during_sailing() && !cruise_active;

            if (coasting.should_restore_from_cruise_sailing(
                    current_gear,
                    speed_abs,
                    driver_throttle,
                    sim_throttle,
                    manual_driver_wants_drive,
                    cruise_active,
                    shifter.is_brake_active(),
                    context))
            {
                const bool resume_cruise =
                    !driver_exit && !brake_exit && !cruise_cancel_exit &&
                    overspeed_exit;
                const bool force_restore =
                    driver_exit || brake_exit || cruise_demand_exit ||
                    cruise_cancel_exit || overspeed_exit;

                const char* restore_reason = nullptr;
                if (driver_exit)
                    restore_reason = "driver pedal request";
                else if (brake_exit)
                    restore_reason = "brake/retarder safety exit";
                else if (cruise_demand_exit)
                    restore_reason = "cruise-control torque demand";
                else if (cruise_cancel_exit)
                    restore_reason = "cruise control cancelled";
                else if (overspeed_exit)
                    restore_reason = "cruise overspeed safety threshold";
                else
                    restore_reason = "effective-torque or low-speed safety request";

                coasting.start_restore_if_needed(
                    input_device, current_gear, speed_abs, driver_throttle,
                    cruise_active, manual_driver_wants_drive, shift_prog,
                    min_gear, max_gear, config, write_log, context,
                    force_restore, resume_cruise, restore_reason);
            }
        }
        else if (coasting.should_restore_from_neutral(
                     current_gear,
                     driver_throttle,
                     driver_wants_drive,
                     cruise_active,
                     config))
        {
            const bool drive_request =
                driver_wants_drive ||
                driver_throttle >= config.restore_throttle;
            coasting.start_restore_if_needed(
                input_device, current_gear, speed_abs, driver_throttle,
                cruise_active, drive_request, shift_prog,
                min_gear, max_gear, config, write_log, context, false);
        }

        coasting.update_restore_logic(
            input_device, current_gear, driver_wants_drive, max_gear,
            config, write_log, shift_prog, req_gear, purpose, wait_updates,
            elapsed_updates);
        shifter.set_shift_in_progress(shift_prog);
        shifter.set_requested_gear(req_gear);
        shifter.set_shift_purpose(purpose);
        shifter.set_shift_wait_updates(wait_updates);
    }
    else
    {
        shifter.update_automatic_shifter(
            input_device, current_gear, rpm, speed_abs, speed_delta,
            sim_throttle, clutch, cruise_active, cruise, throttle_active,
            min_gear, minimum_gear_locked,
            max_gear, config, coasting, adaptive_learner, write_log,
            context, elapsed_updates, player_clutch_input);
    }


} // namespace ecodrive
