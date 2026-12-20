#include "input_device.h"

#include <cstdio>
#include <utility>

namespace ecodrive
{
    namespace
    {
        constexpr unsigned CRUISE_RESUME_MAX_ATTEMPTS = 12;
        constexpr std::int64_t CRUISE_RESUME_INITIAL_DELAY_NS = 16500000LL;
        constexpr std::int64_t CRUISE_RESUME_RETRY_COOLDOWN_NS = 34000000LL;

    }

    InputDevice::InputDevice()
    {
        inputs_[INPUT_GEAR_UP].name = "gearup";
        inputs_[INPUT_GEAR_UP].display_name = "EcoDrive Gear Up";
        inputs_[INPUT_GEAR_UP].value_type = SCS_VALUE_TYPE_bool;

        inputs_[INPUT_GEAR_DOWN].name = "geardown";
        inputs_[INPUT_GEAR_DOWN].display_name = "EcoDrive Gear Down";
        inputs_[INPUT_GEAR_DOWN].value_type = SCS_VALUE_TYPE_bool;

        inputs_[INPUT_NEUTRAL].name = "gear0";
        inputs_[INPUT_NEUTRAL].display_name = "EcoDrive Neutral";
        inputs_[INPUT_NEUTRAL].value_type = SCS_VALUE_TYPE_bool;

        inputs_[INPUT_CRUISE_RESUME].name = "cruiectrlres";
        inputs_[INPUT_CRUISE_RESUME].display_name = "EcoDrive Cruise Resume";
        inputs_[INPUT_CRUISE_RESUME].value_type = SCS_VALUE_TYPE_bool;

        inputs_[INPUT_CLUTCH].name = "dclutch";
        inputs_[INPUT_CLUTCH].display_name = "EcoDrive Clutch";
        inputs_[INPUT_CLUTCH].value_type = SCS_VALUE_TYPE_bool;

        inputs_[INPUT_GEARBOX_MODE_TOGGLE].name = "transemi";
        inputs_[INPUT_GEARBOX_MODE_TOGGLE].display_name = "EcoDrive Gearbox Mode";
        inputs_[INPUT_GEARBOX_MODE_TOGGLE].value_type = SCS_VALUE_TYPE_bool;

        // This is distinct from transemi: it selects Drive after the gearbox
        // has entered Automatic mode. It is intentionally not sent on Neutral
        // entry, because that would terminate the free-coasting phase.
        inputs_[INPUT_GEAR_DRIVE].name = "geardrive";
        inputs_[INPUT_GEAR_DRIVE].display_name = "EcoDrive Select Drive";
        inputs_[INPUT_GEAR_DRIVE].value_type = SCS_VALUE_TYPE_bool;

        device_.name = "ecodrive";
        device_.display_name = "EcoDrive";
        device_.type = SCS_INPUT_DEVICE_TYPE_semantical;
        device_.input_count = INPUT_COUNT;
        device_.inputs = inputs_;
        device_.callback_context = this;
        device_.input_active_callback = input_active_callback;
        device_.input_event_callback = input_event_callback;
    }

    scs_result_t InputDevice::register_device(
        scs_input_register_device_t register_device)
    {
        if (!register_device)
            return SCS_RESULT_invalid_parameter;

        bool expected = false;
        if (!registered_.compare_exchange_strong(
                expected, true,
                std::memory_order_acq_rel,
                std::memory_order_acquire))
            return SCS_RESULT_already_registered;

        const scs_result_t result = register_device(&device_);
        if (result == SCS_RESULT_ok)
        {
            shutdown_.store(false, std::memory_order_release);
            active_state_known_.store(false, std::memory_order_release);
            active_.store(false, std::memory_order_release);
        }
        else
        {
            registered_.store(false, std::memory_order_release);
        }

        return result;
    }

    bool InputDevice::request_command(Command command)
    {
        if (command == Command::none)
            return false;

        std::lock_guard<std::mutex> lock(event_mutex_);
        if (shutdown_.load(std::memory_order_acquire) ||
            (active_state_known_.load(std::memory_order_acquire) &&
             !active_.load(std::memory_order_acquire)) ||
            gear_burst_active_.load(std::memory_order_acquire))
        {
            return false;
        }

        // The gearbox mode mix is a toggle, not a set-to-mode command. Keep it
        // in a dedicated slot so it cannot collide with gear/cruise commands.
        if (command == Command::gearbox_mode_toggle)
        {
            bool expected = false;
            const bool accepted = gearbox_mode_toggle_pending_.compare_exchange_strong(
                expected, true, std::memory_order_acq_rel);
            if (accepted) record_command_intent_locked(command);
            return accepted;
        }

        if (command == Command::gear_drive)
        {
            bool expected = false;
            const bool accepted = gear_drive_pending_.compare_exchange_strong(
                expected, true, std::memory_order_acq_rel);
            if (accepted) record_command_intent_locked(command);
            return accepted;
        }

        // During cruise re-engagement, normal gearbox commands remain blocked
        // until cruise resume is acknowledged. A separate recovery-priority
        // slot carries exactly one gear step at a time when required.
        if (cruise_resume_pending_.load(std::memory_order_acquire) ||
            cruise_resume_attempts_left_.load(std::memory_order_acquire) > 0)
        {
            if (command == Command::gear_up ||
                command == Command::gear_down ||
                command == Command::neutral)
            {
                return false;
            }
        }

        if (command == Command::cruise_resume)
        {
            cruise_resume_pending_.store(true, std::memory_order_release);
            record_command_intent_locked(command);
            return true;
        }

        if (priority_gear_command_.load(std::memory_order_acquire) !=
            static_cast<int>(Command::none))
        {
            return false;
        }

        int expected = static_cast<int>(Command::none);
        const bool accepted = pending_command_.compare_exchange_strong(
            expected,
            static_cast<int>(command),
            std::memory_order_acq_rel);
        if (accepted) record_command_intent_locked(command);
        return accepted;
    }

    bool InputDevice::request_priority_gear_step(Command command)
    {
        if (command != Command::gear_up && command != Command::gear_down)
            return false;

        std::lock_guard<std::mutex> lock(event_mutex_);
        if (shutdown_.load(std::memory_order_acquire) ||
            (active_state_known_.load(std::memory_order_acquire) &&
             !active_.load(std::memory_order_acquire)) ||
            gear_burst_active_.load(std::memory_order_acquire))
        {
            return false;
        }

        if (pending_command_.load(std::memory_order_acquire) !=
            static_cast<int>(Command::none))
        {
            return false;
        }

        int expected = static_cast<int>(Command::none);
        const bool accepted = priority_gear_command_.compare_exchange_strong(
            expected,
            static_cast<int>(command),
            std::memory_order_acq_rel);
        if (accepted) record_command_intent_locked(command, 1, true);
        return accepted;
    }

    bool InputDevice::request_gear_burst(Command command, unsigned steps)
    {
        if ((command != Command::gear_up && command != Command::gear_down) ||
            steps < 2 ||
            steps > MAX_GEAR_BURST_STEPS)
        {
            return false;
        }

        std::lock_guard<std::mutex> lock(event_mutex_);
        if (shutdown_.load(std::memory_order_acquire) ||
            (active_state_known_.load(std::memory_order_acquire) &&
             !active_.load(std::memory_order_acquire)) ||
            gear_burst_active_.load(std::memory_order_acquire) ||
            clutch_hold_.load(std::memory_order_acquire) ||
            clutch_applied_ ||
            release_pending_ ||
            pending_command_.load(std::memory_order_acquire) !=
                static_cast<int>(Command::none) ||
            priority_gear_command_.load(std::memory_order_acquire) !=
                static_cast<int>(Command::none) ||
            cruise_resume_pending_.load(std::memory_order_acquire) ||
            cruise_resume_attempts_left_.load(std::memory_order_acquire) > 0 ||
            gearbox_mode_toggle_pending_.load(std::memory_order_acquire) ||
            gear_drive_pending_.load(std::memory_order_acquire))
        {
            return false;
        }

        // Claim the clutch atomically with burst ownership. Because this is
        // inside event_mutex_, SCS cannot emit an ordinary event between
        // the clutch request and activation of the burst state.
        clutch_hold_.store(true, std::memory_order_release);
        gear_burst_command_ = command;
        gear_burst_steps_remaining_.store(steps, std::memory_order_release);
        gear_burst_pulses_complete_.store(false, std::memory_order_release);
        gear_burst_next_action_ns_ = 0;
        gear_burst_stage_ = GearBurstStage::waiting_for_clutch;
        gear_burst_active_.store(true, std::memory_order_release);
        record_command_intent_locked(command, steps);
        return true;
    }

    bool InputDevice::gear_commands_idle() const
    {
        std::lock_guard<std::mutex> lock(event_mutex_);
        return !shutdown_.load(std::memory_order_acquire) &&
            (!active_state_known_.load(std::memory_order_acquire) ||
             active_.load(std::memory_order_acquire)) &&
            !gear_burst_active_.load(std::memory_order_acquire) &&
            !release_pending_ &&
            !clutch_hold_.load(std::memory_order_acquire) &&
            !clutch_applied_ &&
            pending_command_.load(std::memory_order_acquire) ==
                static_cast<int>(Command::none) &&
            priority_gear_command_.load(std::memory_order_acquire) ==
                static_cast<int>(Command::none) &&
            !cruise_resume_pending_.load(std::memory_order_acquire) &&
            cruise_resume_attempts_left_.load(std::memory_order_acquire) == 0 &&
            !gearbox_mode_toggle_pending_.load(std::memory_order_acquire) &&
            !gear_drive_pending_.load(std::memory_order_acquire);
    }

    void InputDevice::reset_gear_burst_locked()
    {
        gear_burst_active_.store(false, std::memory_order_release);
        gear_burst_command_ = Command::none;
        gear_burst_pulses_complete_.store(false, std::memory_order_release);
        gear_burst_steps_remaining_.store(0, std::memory_order_release);
        gear_burst_next_action_ns_ = 0;
        gear_burst_stage_ = GearBurstStage::idle;
    }

    void InputDevice::complete_gear_burst()
    {
        std::lock_guard<std::mutex> lock(event_mutex_);
        // Do not clear release_pending_: any gear PRESS already delivered
        // to SCS still requires its next-frame RELEASE even when the shifter
        // completes early after receiving the target-gear readback.
        reset_gear_burst_locked();
    }

    void InputDevice::cancel_gear_burst()
    {
        std::lock_guard<std::mutex> lock(event_mutex_);
        // Cancellation abandons future pulses but preserves an already
        // emitted button press's normal next-frame release.
        reset_gear_burst_locked();
    }

    void InputDevice::cancel_gear_command()
    {
        std::lock_guard<std::mutex> lock(event_mutex_);
        int pending = pending_command_.load(std::memory_order_acquire);
        while (pending == static_cast<int>(Command::gear_up) ||
               pending == static_cast<int>(Command::gear_down) ||
               pending == static_cast<int>(Command::neutral))
        {
            if (pending_command_.compare_exchange_weak(
                    pending,
                    static_cast<int>(Command::none),
                    std::memory_order_acq_rel,
                    std::memory_order_acquire))
            {
                break;
            }
        }

        priority_gear_command_.store(
            static_cast<int>(Command::none), std::memory_order_release);
        reset_gear_burst_locked();
    }

    void InputDevice::cancel_gear_drive_command()
    {
        std::lock_guard<std::mutex> lock(event_mutex_);
        gear_drive_pending_.store(false, std::memory_order_release);
    }

    void InputDevice::notify_cruise_active()
    {
        if (shutdown_.load(std::memory_order_acquire))
            return;

        bool cancelled_retries = false;
        {
            // Serialize with handle_event so an in-flight retry cannot race
            // with the telemetry acknowledgement. Keep release_pending_ intact:
            // a cruise button press already delivered to SCS still needs its
            // normal next-frame release.
            std::lock_guard<std::mutex> lock(event_mutex_);
            cancelled_retries =
                cruise_resume_pending_.exchange(false, std::memory_order_acq_rel);
            cancelled_retries =
                cruise_resume_attempts_left_.exchange(
                    0, std::memory_order_acq_rel) > 0 || cancelled_retries;
            cruise_resume_next_attempt_ns_.store(0, std::memory_order_release);
        }

        if (cancelled_retries)
            log_message("EcoDrive: cruise confirmed active; remaining resume retries cancelled.");
    }

    void InputDevice::cancel_pending_commands(
        bool preserve_gearbox_mode_toggle,
        bool preserve_gear_drive)
    {
        std::lock_guard<std::mutex> lock(event_mutex_);
        pending_command_.store(static_cast<int>(Command::none), std::memory_order_release);
        priority_gear_command_.store(
            static_cast<int>(Command::none), std::memory_order_release);
        reset_gear_burst_locked();
        cruise_resume_pending_.store(false, std::memory_order_release);
        cruise_resume_attempts_left_.store(0, std::memory_order_release);
        cruise_resume_next_attempt_ns_.store(0, std::memory_order_release);
        if (!preserve_gearbox_mode_toggle)
            gearbox_mode_toggle_pending_.store(false, std::memory_order_release);
        if (!preserve_gear_drive)
            gear_drive_pending_.store(false, std::memory_order_release);
        // Temporary inactivity keeps queued transemi/geardrive presses
        // aligned with the coasting controller's preserved handoff state. A
        // true lifecycle reset explicitly opts out and drops unsent inputs.
        set_clutch_hold(false);
    }

    void InputDevice::set_time_source(
        std::shared_ptr<const TimeSource> time_source)
    {
        std::lock_guard<std::mutex> lock(event_mutex_);
        time_source_ = time_source ? time_source : default_time_source();
    }

    void InputDevice::set_logger(std::function<void(const char*)> logger)
    {
        std::lock_guard<std::mutex> lock(logger_mutex_);
        logger_ = std::move(logger);
    }

    void InputDevice::log_message(const char* message) const
    {
        std::function<void(const char*)> logger;
        {
            std::lock_guard<std::mutex> lock(logger_mutex_);
            logger = logger_;
        }
        if (logger && message)
            logger(message);
    }

    void InputDevice::on_active(scs_u8_t active)
    {
        const bool is_active = active != 0;
        active_state_known_.store(true, std::memory_order_release);
        active_.store(is_active, std::memory_order_release);

        if (!is_active)
        {
            // Abandon every command that has not yet reached SCS, including
            // transemi and geardrive. Keep only release_pending_ / the
            // applied clutch state so a press already delivered to SCS can
            // still be released after the device becomes active again.
            inactivity_generation_.fetch_add(1, std::memory_order_acq_rel);
            cancel_pending_commands(false, false);
            log_message("EcoDrive: SCS semantic input device INACTIVE; unsent commands and handoff inputs discarded.");
            return;
        }

        log_message("EcoDrive: SCS semantic input device ACTIVE; input events will be polled.");
    }

    bool InputDevice::is_inactive() const
    {
        return shutdown_.load(std::memory_order_acquire) ||
            (active_state_known_.load(std::memory_order_acquire) &&
             !active_.load(std::memory_order_acquire));
    }

    bool InputDevice::is_active() const
    {
        return !shutdown_.load(std::memory_order_acquire) &&
            active_state_known_.load(std::memory_order_acquire) &&
            active_.load(std::memory_order_acquire);
    }

    void InputDevice::shutdown()
    {
        {
            std::lock_guard<std::mutex> lock(event_mutex_);
            shutdown_.store(true, std::memory_order_release);
            pending_command_.store(static_cast<int>(Command::none), std::memory_order_release);
            priority_gear_command_.store(static_cast<int>(Command::none), std::memory_order_release);
            cruise_resume_pending_.store(false, std::memory_order_release);
            cruise_resume_attempts_left_.store(0, std::memory_order_release);
            cruise_resume_next_attempt_ns_.store(0, std::memory_order_release);
            gearbox_mode_toggle_pending_.store(false, std::memory_order_release);
            gear_drive_pending_.store(false, std::memory_order_release);
            reset_gear_burst_locked();
            clutch_hold_.store(false, std::memory_order_release);

            // The SDK removes the device before scs_input_shutdown. There is
            // no future input poll to deliver a release, so fully reset the
            // per-registration button state here.
            clutch_applied_ = false;
            release_pending_ = false;
            release_input_index_ = INPUT_GEAR_UP;
            registered_.store(false, std::memory_order_release);
            active_state_known_.store(false, std::memory_order_release);
            active_.store(false, std::memory_order_release);
        }

        set_logger({});
    }

    SCSAPI_VOID InputDevice::input_active_callback(
        const scs_u8_t active,
        const scs_context_t context)
    {
        auto* device = static_cast<InputDevice*>(context);
        if (device)
            device->on_active(active);
    }

    void InputDevice::record_command_intent_locked(
        Command command, unsigned steps, bool priority)
    {
        if (command_intent_write_ - command_intent_read_ >= COMMAND_INTENT_CAPACITY)
        {
            ++command_intent_read_;
            ++command_intent_dropped_;
        }
        InputCommandIntentRecord& record =
            command_intent_ring_[command_intent_write_ % COMMAND_INTENT_CAPACITY];
        record.sequence = ++command_intent_sequence_;
        record.command = static_cast<int>(command);
        record.steps = steps;
        record.priority = priority;
        ++command_intent_write_;
    }

    std::size_t InputDevice::drain_command_intents(
        InputCommandIntentRecord* destination,
        std::size_t capacity,
        std::uint64_t& dropped_since_last_drain)
    {
        std::lock_guard<std::mutex> lock(event_mutex_);
        dropped_since_last_drain =
            command_intent_dropped_ - command_intent_dropped_reported_;
        command_intent_dropped_reported_ = command_intent_dropped_;
        if (!destination || capacity == 0) return 0;
        std::size_t count = 0;
        while (command_intent_read_ < command_intent_write_ && count < capacity)
        {
            destination[count++] =
                command_intent_ring_[command_intent_read_ % COMMAND_INTENT_CAPACITY];
            ++command_intent_read_;
        }
        return count;
    }

    void InputDevice::record_emitted_event(unsigned input_index, bool pressed)
    {
        if (emitted_event_write_ - emitted_event_read_ >= EMITTED_EVENT_CAPACITY)
        {
            ++emitted_event_read_;
            ++emitted_event_dropped_;
        }

        InputEventRecord& record =
            emitted_event_ring_[emitted_event_write_ % EMITTED_EVENT_CAPACITY];
        record.sequence = ++emitted_event_sequence_;
        record.input_index = input_index;
        record.pressed = pressed;
        ++emitted_event_write_;
    }

    std::size_t InputDevice::drain_emitted_events(
        InputEventRecord* destination,
        std::size_t capacity,
        std::uint64_t& dropped_since_last_drain)
    {
        std::lock_guard<std::mutex> lock(event_mutex_);
        dropped_since_last_drain =
            emitted_event_dropped_ - emitted_event_dropped_reported_;
        emitted_event_dropped_reported_ = emitted_event_dropped_;

        if (!destination || capacity == 0)
            return 0;

        std::size_t count = 0;
        while (emitted_event_read_ < emitted_event_write_ && count < capacity)
        {
            destination[count++] =
                emitted_event_ring_[emitted_event_read_ % EMITTED_EVENT_CAPACITY];
            ++emitted_event_read_;
        }
        return count;
    }

    void InputDevice::log_input_event(unsigned input_index, bool pressed)
    {
        record_emitted_event(input_index, pressed);

        const char* name = nullptr;
        switch (input_index)
        {
        case INPUT_GEAR_UP: name = "gearup"; break;
        case INPUT_GEAR_DOWN: name = "geardown"; break;
        case INPUT_NEUTRAL: name = "gear0"; break;
        case INPUT_CRUISE_RESUME: name = "cruise_resume"; break;
        case INPUT_CLUTCH: name = "dclutch"; break;
        case INPUT_GEARBOX_MODE_TOGGLE: name = "transemi"; break;
        case INPUT_GEAR_DRIVE: name = "geardrive"; break;
        default: name = "unknown"; break;
        }

        char message[112];
        std::snprintf(
            message, sizeof(message),
            "EcoDrive: INPUT %s -> %s",
            name, pressed ? "PRESS" : "RELEASE");
        log_message(message);
    }

    void InputDevice::set_clutch_hold(bool hold)
    {
        clutch_hold_.store(hold, std::memory_order_release);
    }

    bool InputDevice::is_clutch_held() const
    {
        return clutch_hold_.load(std::memory_order_acquire);
    }

    scs_result_t InputDevice::handle_event(
        scs_input_event_t* event_info,
        scs_u32_t flags)
    {
        if (!event_info)
            return SCS_RESULT_invalid_parameter;

        std::lock_guard<std::mutex> event_lock(event_mutex_);

        if (shutdown_.load(std::memory_order_acquire) ||
            (active_state_known_.load(std::memory_order_acquire) &&
             !active_.load(std::memory_order_acquire)))
        {
            return SCS_RESULT_not_found;
        }

        const bool first_in_frame =
            (flags & SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame) != 0;

        if (release_pending_)
        {
            // The SCS API can poll repeatedly within a single frame. Keep the
            // button pressed until the first callback of the following frame;
            // otherwise press and release can be consumed in the same frame.
            if (!first_in_frame)
                return SCS_RESULT_not_found;

            event_info->input_index = static_cast<scs_u32_t>(release_input_index_);
            event_info->value_bool.value = 0;
            release_pending_ = false;
            log_input_event(release_input_index_, false);
            const unsigned gear_burst_input_index =
                gear_burst_command_ == Command::gear_down
                    ? INPUT_GEAR_DOWN
                    : INPUT_GEAR_UP;
            if (release_input_index_ == gear_burst_input_index &&
                gear_burst_active_.load(std::memory_order_acquire) &&
                gear_burst_stage_ == GearBurstStage::waiting_for_pulse_release)
            {
                log_message(gear_burst_command_ == Command::gear_down
                    ? "EcoDrive: MULTI DOWNSHIFT BURST geardown -> RELEASE"
                    : "EcoDrive: MULTI UPSHIFT BURST gearup -> RELEASE");
            }

            // Start the inter-pulse gap only after the previous gear-up
            // RELEASE has actually been delivered to SCS.
            if (release_input_index_ == gear_burst_input_index &&
                gear_burst_active_.load(std::memory_order_acquire) &&
                gear_burst_stage_ == GearBurstStage::waiting_for_pulse_release)
            {
                if (gear_burst_steps_remaining_.load(std::memory_order_acquire) > 0)
                {
                    gear_burst_stage_ = GearBurstStage::waiting_for_gap;
                    gear_burst_next_action_ns_ =
                        monotonic_time_ns(*time_source_) +
                        GEAR_BURST_INTER_PULSE_GAP_NS;
                }
                else
                {
                    gear_burst_stage_ = GearBurstStage::pulses_complete;
                    gear_burst_next_action_ns_ = 0;
                    gear_burst_pulses_complete_.store(true, std::memory_order_release);
                }
            }

            if (release_input_index_ == INPUT_CRUISE_RESUME)
                log_message("EcoDrive: INPUT cruiectrlres -> RELEASE");

            return SCS_RESULT_ok;
        }

        const bool desired_clutch = clutch_hold_.load(std::memory_order_acquire);
        if (desired_clutch != clutch_applied_)
        {
            clutch_applied_ = desired_clutch;
            event_info->input_index = static_cast<scs_u32_t>(INPUT_CLUTCH);
            event_info->value_bool.value = desired_clutch ? 1 : 0;
            log_input_event(INPUT_CLUTCH, desired_clutch);

            // Begin clutch settle timing only after SCS receives the PRESS.
            if (desired_clutch &&
                gear_burst_active_.load(std::memory_order_acquire) &&
                gear_burst_stage_ == GearBurstStage::waiting_for_clutch)
            {
                gear_burst_stage_ = GearBurstStage::waiting_for_settle;
                gear_burst_next_action_ns_ =
                    monotonic_time_ns(*time_source_) +
                    GEAR_BURST_CLUTCH_SETTLE_NS;
            }
            return SCS_RESULT_ok;
        }

        // A multi-gear burst owns the event stream until Shifter completes or
        // cancels it. All non-burst commands are blocked during settle/gap
        // waits and after the last pulse until gear telemetry is resolved.
        if (gear_burst_active_.load(std::memory_order_acquire))
        {
            if (gear_burst_stage_ == GearBurstStage::waiting_for_settle ||
                gear_burst_stage_ == GearBurstStage::waiting_for_gap)
            {
                const std::int64_t now_ns = monotonic_time_ns(*time_source_);
                if (gear_burst_next_action_ns_ <= 0 ||
                    now_ns < gear_burst_next_action_ns_)
                {
                    return SCS_RESULT_not_found;
                }

                const unsigned remaining =
                    gear_burst_steps_remaining_.load(std::memory_order_acquire);
                if (remaining == 0)
                {
                    gear_burst_stage_ = GearBurstStage::pulses_complete;
                    gear_burst_pulses_complete_.store(true, std::memory_order_release);
                    return SCS_RESULT_not_found;
                }

                const unsigned burst_input_index =
                    gear_burst_command_ == Command::gear_down
                        ? INPUT_GEAR_DOWN
                        : INPUT_GEAR_UP;
                event_info->input_index = static_cast<scs_u32_t>(burst_input_index);
                event_info->value_bool.value = 1;
                release_input_index_ = burst_input_index;
                release_pending_ = true;
                gear_burst_steps_remaining_.store(remaining - 1, std::memory_order_release);
                gear_burst_emitted_press_count_.fetch_add(1, std::memory_order_acq_rel);
                gear_burst_stage_ = GearBurstStage::waiting_for_pulse_release;
                gear_burst_next_action_ns_ = 0;
                log_input_event(burst_input_index, true);
                char message[144];
                std::snprintf(
                    message, sizeof(message),
                    gear_burst_command_ == Command::gear_down
                        ? "EcoDrive: MULTI DOWNSHIFT BURST geardown -> PRESS (%u remaining)"
                        : "EcoDrive: MULTI UPSHIFT BURST gearup -> PRESS (%u remaining)",
                    remaining - 1);
                log_message(message);
                return SCS_RESULT_ok;
            }

            // waiting_for_clutch, waiting_for_pulse_release and
            // pulses_complete all deliberately block lower-priority events.
            return SCS_RESULT_not_found;
        }

        // Post-neutral cruise recovery can send one priority gear step. The
        // shifter will not schedule another until telemetry confirms this one.
        if (gearbox_mode_toggle_pending_.exchange(false, std::memory_order_acq_rel))
        {
            event_info->input_index = static_cast<scs_u32_t>(INPUT_GEARBOX_MODE_TOGGLE);
            event_info->value_bool.value = 1;
            release_input_index_ = INPUT_GEARBOX_MODE_TOGGLE;
            release_pending_ = true;
            gearbox_mode_toggle_press_count_.fetch_add(1, std::memory_order_acq_rel);
            log_input_event(INPUT_GEARBOX_MODE_TOGGLE, true);
            return SCS_RESULT_ok;
        }

        if (gear_drive_pending_.exchange(false, std::memory_order_acq_rel))
        {
            event_info->input_index = static_cast<scs_u32_t>(INPUT_GEAR_DRIVE);
            event_info->value_bool.value = 1;
            release_input_index_ = INPUT_GEAR_DRIVE;
            release_pending_ = true;
            gear_drive_press_count_.fetch_add(1, std::memory_order_acq_rel);
            log_input_event(INPUT_GEAR_DRIVE, true);
            return SCS_RESULT_ok;
        }

        const int priority_command = priority_gear_command_.exchange(
            static_cast<int>(Command::none), std::memory_order_acq_rel);
        if (priority_command == static_cast<int>(Command::gear_up) ||
            priority_command == static_cast<int>(Command::gear_down))
        {
            const unsigned input_index =
                priority_command == static_cast<int>(Command::gear_up)
                    ? INPUT_GEAR_UP
                    : INPUT_GEAR_DOWN;
            event_info->input_index = static_cast<scs_u32_t>(input_index);
            event_info->value_bool.value = 1;
            release_input_index_ = input_index;
            release_pending_ = true;
            log_input_event(input_index, true);
            return SCS_RESULT_ok;
        }

        if (cruise_resume_pending_.exchange(false, std::memory_order_acq_rel))
        {
            cruise_resume_attempts_left_.store(CRUISE_RESUME_MAX_ATTEMPTS, std::memory_order_release);
            cruise_resume_next_attempt_ns_.store(
                monotonic_time_ns(*time_source_) + CRUISE_RESUME_INITIAL_DELAY_NS,
                std::memory_order_release);
            log_message("EcoDrive: cruise resume queued; protected recovery started.");
        }

        unsigned attempts_left = cruise_resume_attempts_left_.load(std::memory_order_acquire);
        if (attempts_left > 0)
        {
            const std::int64_t current_time_ns = monotonic_time_ns(*time_source_);
            const std::int64_t next_attempt_ns =
                cruise_resume_next_attempt_ns_.load(std::memory_order_acquire);
            if (next_attempt_ns > 0 && current_time_ns < next_attempt_ns)
                return SCS_RESULT_not_found;

            // Cancellation can race with the input callback. Use a CAS
            // loop so a concurrent reset cannot underflow the attempt counter.
            attempts_left = cruise_resume_attempts_left_.load(std::memory_order_acquire);
            while (attempts_left > 0 &&
                   !cruise_resume_attempts_left_.compare_exchange_weak(
                       attempts_left, attempts_left - 1,
                       std::memory_order_acq_rel,
                       std::memory_order_acquire))
            {
            }
            if (attempts_left == 0)
                return SCS_RESULT_not_found;

            --attempts_left;
            cruise_resume_next_attempt_ns_.store(
                current_time_ns + CRUISE_RESUME_RETRY_COOLDOWN_NS,
                std::memory_order_release);
            event_info->input_index = static_cast<scs_u32_t>(INPUT_CRUISE_RESUME);
            event_info->value_bool.value = 1;
            release_input_index_ = INPUT_CRUISE_RESUME;
            release_pending_ = true;
            log_input_event(INPUT_CRUISE_RESUME, true);

            {
                char message[128];
                std::snprintf(message, sizeof(message),
                    "EcoDrive: INPUT cruiectrlres -> PRESS (attempt %u/%u)",
                    CRUISE_RESUME_MAX_ATTEMPTS - attempts_left,
                    CRUISE_RESUME_MAX_ATTEMPTS);
                log_message(message);
            }

            return SCS_RESULT_ok;
        }

        const int command_value = pending_command_.exchange(
            static_cast<int>(Command::none),
            std::memory_order_acq_rel);

        const Command command = static_cast<Command>(command_value);
        unsigned input_index = INPUT_GEAR_UP;

        switch (command)
        {
        case Command::gear_up:
            input_index = INPUT_GEAR_UP;
            break;

        case Command::gear_down:
            input_index = INPUT_GEAR_DOWN;
            break;

        case Command::neutral:
            input_index = INPUT_NEUTRAL;
            break;

        case Command::gearbox_mode_toggle:
        case Command::gear_drive:
            // Handled through their dedicated priority slots above.
            return SCS_RESULT_not_found;

        case Command::cruise_resume:
            event_info->input_index = static_cast<scs_u32_t>(INPUT_CRUISE_RESUME);
            event_info->value_bool.value = 1;
            release_input_index_ = INPUT_CRUISE_RESUME;
            release_pending_ = true;
            log_input_event(INPUT_CRUISE_RESUME, true);
            log_message("EcoDrive: INPUT cruiectrlres -> PRESS (compat)");
            return SCS_RESULT_ok;

        case Command::none:
        default:
            return SCS_RESULT_not_found;
        }

        event_info->input_index = static_cast<scs_u32_t>(input_index);
        event_info->value_bool.value = 1;
        release_input_index_ = input_index;
        release_pending_ = true;
        log_input_event(input_index, true);
        return SCS_RESULT_ok;
    }

    SCSAPI_RESULT InputDevice::input_event_callback(
        scs_input_event_t* const event_info,
        const scs_u32_t flags,
        const scs_context_t context)
    {
        auto* device = static_cast<InputDevice*>(context);
        if (!device)
            return SCS_RESULT_invalid_parameter;

        return device->handle_event(event_info, flags);
    }
}
