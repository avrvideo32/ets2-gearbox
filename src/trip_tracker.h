#pragma once

#include "shift_types.h"
#include <chrono>
#include <functional>
#include <string>

namespace ecodrive
{
    class TripTracker
    {
    public:
        struct Metrics
        {
            float distance_meters = 0.0f;
            float drive_time_seconds = 0.0f;
            float coast_time_seconds = 0.0f;
            unsigned total_shifts = 0;
            unsigned automatic_upshifts = 0;
            unsigned automatic_downshifts = 0;
            unsigned cruise_economy_shifts = 0;
            unsigned neutral_coasts = 0;
            unsigned restore_shifts = 0;
            double rpm_sample_sum = 0.0;
            unsigned long long rpm_sample_count = 0;
            float initial_fuel = -1.0f;
            float current_fuel = -1.0f;
            float fuel_consumed = 0.0f;
            float last_fuel_delta = 0.0f;
            unsigned long long fuel_sample_count = 0;
        };

        TripTracker() = default;

        // map_scale is SCS local.scale; 1.0 is the 1:1 / unavailable fallback.
        void on_rpm_sample(
            float rpm, float speed, int gear, float dt, float map_scale = 1.0f);
        void on_fuel_sample(
            float fuel_amount,
            std::chrono::steady_clock::time_point sample_time =
                std::chrono::steady_clock::now());
        void reset_fuel_baseline();
        void flush_pending_fuel_accounting();
        void on_shift_confirmed(ShiftPurpose purpose, int previous_gear, int current_gear);

        bool check_periodic_report(std::chrono::steady_clock::time_point current_time, unsigned interval_minutes);
        void log_report(const std::string& brand, const std::string& name, const std::string& id, int max_gears, const std::function<void(const char*)>& logger);

        void reset();
        void reset_job();
        bool has_activity() const;
        const Metrics& metrics() const { return metrics_; }
        const Metrics& session_metrics() const { return session_metrics_; }

    private:
        struct FuelAccountingState
        {
            bool initialized = false;
            float baseline = -1.0f;
            std::chrono::steady_clock::time_point last_accounted_time{};
            std::chrono::steady_clock::time_point latest_sample_time{};
        };

        static void update_fuel_accounting(
            Metrics& metrics,
            FuelAccountingState& state,
            float fuel_amount,
            std::chrono::steady_clock::time_point sample_time);
        static void flush_fuel_accounting(
            Metrics& metrics,
            FuelAccountingState& state);

        Metrics metrics_{};
        Metrics session_metrics_{};
        std::chrono::steady_clock::time_point last_periodic_summary_time_{};
        FuelAccountingState job_fuel_state_{};
        FuelAccountingState session_fuel_state_{};
    };
}
