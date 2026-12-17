#pragma once

#include "scssdk_input_device.h"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>

namespace ecodrive
{
    class InputDevice
    {
    public:
        enum class Command
        {
            none = 0,
            gear_up,
            gear_down,
            neutral,
            cruise_resume,
            gearbox_mode_toggle,
            gear_drive
        };

        InputDevice();

        scs_result_t register_device(
            scs_input_register_device_t register_device);

        bool request_command(Command command);
        bool request_priority_gear_step(Command command);
        void cancel_gear_command();
        void cancel_gear_drive_command();
        void cancel_pending_commands(
            bool preserve_gearbox_mode_toggle = true,
            bool preserve_gear_drive = true);
        void notify_cruise_active();
        void shutdown();
        bool is_inactive() const;
        // Monotonic marker for every SCS active -> inactive callback. Telemetry
        // checks it so even a brief inactive/active transition cannot revive
        // an old gearbox transaction between frame callbacks.
        std::uint64_t inactivity_generation() const
        {
            return inactivity_generation_.load(std::memory_order_acquire);
        }

        void set_logger(std::function<void(const char*)> logger);
        void set_clutch_hold(bool hold);
        bool is_clutch_held() const;
        std::uint64_t gearbox_mode_toggle_press_count() const
        {
            return gearbox_mode_toggle_press_count_.load(std::memory_order_acquire);
        }
        bool is_gearbox_mode_toggle_pending() const
        {
            return gearbox_mode_toggle_pending_.load(std::memory_order_acquire);
        }
        std::uint64_t gear_drive_press_count() const
        {
            return gear_drive_press_count_.load(std::memory_order_acquire);
        }
        bool is_gear_drive_pending() const
        {
            return gear_drive_pending_.load(std::memory_order_acquire);
        }

        scs_result_t handle_event(
            scs_input_event_t* event_info,
            scs_u32_t flags);

    private:
        void log_message(const char* message) const;
        void log_input_event(unsigned input_index, bool pressed) const;
        void on_active(scs_u8_t active);

        static SCSAPI_VOID input_active_callback(
            const scs_u8_t active,
            const scs_context_t context);

        static SCSAPI_RESULT input_event_callback(
            scs_input_event_t* const event_info,
            const scs_u32_t flags,
            const scs_context_t context);

        static constexpr unsigned INPUT_GEAR_UP = 0;
        static constexpr unsigned INPUT_GEAR_DOWN = 1;
        static constexpr unsigned INPUT_NEUTRAL = 2;
        static constexpr unsigned INPUT_CRUISE_RESUME = 3;
        static constexpr unsigned INPUT_CLUTCH = 4;
        static constexpr unsigned INPUT_GEARBOX_MODE_TOGGLE = 5;
        static constexpr unsigned INPUT_GEAR_DRIVE = 6;
        static constexpr unsigned INPUT_COUNT = 7;

        scs_input_device_input_t inputs_[INPUT_COUNT]{};
        scs_input_device_t device_{};

        std::atomic<int> pending_command_{
            static_cast<int>(Command::none)
        };
        std::atomic<int> priority_gear_command_{
            static_cast<int>(Command::none)
        };

        std::atomic<bool> cruise_resume_pending_{false};
        std::atomic<bool> gearbox_mode_toggle_pending_{false};
        std::atomic<std::uint64_t> gearbox_mode_toggle_press_count_{0};
        std::atomic<bool> gear_drive_pending_{false};
        std::atomic<std::uint64_t> gear_drive_press_count_{0};

        std::atomic<bool> clutch_hold_{false};
        bool clutch_applied_ = false;

        std::atomic<bool> active_state_known_{false};
        std::atomic<bool> active_{false};
        std::atomic<bool> shutdown_{false};
        std::atomic<std::uint64_t> inactivity_generation_{0};

        // Cruise resume is intentionally delayed until the callback after the
        // gear-1 restoration pulse. This prevents the resume action from
        // colliding with the final gear pulse/release seen by ETS2.
        std::atomic<unsigned> cruise_resume_attempts_left_{0};
        std::atomic<std::int64_t> cruise_resume_next_attempt_ns_{0};

        // Button presses are released on the first callback of the next frame.
        bool release_pending_ = false;
        unsigned release_input_index_ = INPUT_GEAR_UP;

        bool registered_ = false;
        mutable std::mutex event_mutex_;
        mutable std::mutex logger_mutex_;
        std::function<void(const char*)> logger_;
    };
}
