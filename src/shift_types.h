#pragma once
#include <vector>
#include <cmath>
#include <cstdint>

namespace ecodrive
{

// Authoritative lifecycle for cruise-triggered Neutral sailing and recovery.
// Orthogonal facts (driver cancellation, resume intent and input-delivery
// acknowledgement) remain separate because they are not workflow phases.
enum class SailingPhase : std::uint8_t
{
    idle,
    neutral_entry_pending,
    neutral_sailing,
    gear_restore,
    automatic_selection_pending,
    sequential_return_pending,
    cruise_resume_pending,
    post_neutral_recovery,
    brake_automatic_entry_pending,
    brake_automatic,
    brake_automatic_return_pending,
    completed,
    aborted
};

enum class ShiftPurpose
{
    none,
    automatic,
    brake_downshift,
    load_downshift,
    retarder_downshift,
    cruise_economy,
    coast_downshift,
    neutralize,
    restore
};

struct PowertrainContext
{
    // Transmission & Axle Ratios
    float differential_ratio{0.0f};
    std::vector<float> forward_ratios{};

    // Dynamic / calibrated tire radius.
    float wheel_radius{0.51f};
    bool wheel_radius_calibrated{false};

    // 3D Road Gradient
    float grade_percent{0.0f};

    // Cargo & Loading
    float cargo_mass_kg{0.0f};
    bool has_job{false};

    // Engine Brake & Retarder
    bool motor_brake_active{false};
    int retarder_level{0};

    // Navigation Speed Limit
    float speed_limit_mps{0.0f};

    // Engine RPM Limit
    float rpm_limit{2300.0f};

    // Context-specific learned guidance from this exact truck/gearbox card.
    // These are bounded threshold adjustments, never direct shift commands.
    float learned_upshift_rpm_bias{0.0f};
    // Borrowed profile influence is restricted to the cruise economy floor.
    float borrowed_cruise_rpm_floor_nudge{0.0f};
    // Exact-card, purpose/gear-pair quality feedback; bounded to +/-25 RPM.
    float shift_quality_cruise_rpm_nudge{0.0f};
    bool shift_quality_cruise_rpm_qualified{false};
    float learned_load_downshift_rpm_bias{0.0f};
    float learned_upshift_confidence{0.0f};
    float learned_downshift_confidence{0.0f};
    std::uint64_t learned_upshift_samples{0};
    std::uint64_t learned_downshift_samples{0};

    bool has_valid_differential_ratio() const
    {
        return std::isfinite(differential_ratio) &&
               differential_ratio > 0.01f &&
               differential_ratio <= 20.0f;
    }

    float get_ratio(int gear) const
    {
        if (gear < 1 || gear > static_cast<int>(forward_ratios.size()))
            return 0.0f;

        const float ratio = forward_ratios[gear - 1];
        return std::isfinite(ratio) && ratio > 0.001f && ratio <= 30.0f
            ? ratio
            : 0.0f;
    }

    bool has_ratio_for_gear(int gear) const
    {
        return has_valid_differential_ratio() && get_ratio(gear) > 0.0f;
    }

    // Require a contiguous, verified ratio set for every forward gear that
    // Automatic may report during a neutral-sailing handoff. Partial metadata
    // is not sufficient to validate an arbitrary game-selected gear.
    bool has_complete_forward_ratios(int maximum_gear) const
    {
        if (maximum_gear < 1 || maximum_gear > 32 ||
            !has_valid_differential_ratio())
            return false;

        for (int gear = 1; gear <= maximum_gear; ++gear)
        {
            if (!has_ratio_for_gear(gear))
                return false;
        }
        return true;
    }

    // True when at least one usable gear ratio is present. Call
    // has_ratio_for_gear() before using any particular candidate gear.
    bool has_usable_ratio_data() const
    {
        if (!has_valid_differential_ratio())
            return false;

        for (int gear = 1; gear <= static_cast<int>(forward_ratios.size()); ++gear)
        {
            if (has_ratio_for_gear(gear))
                return true;
        }
        return false;
    }

    // FIX: use absolute speed so reverse / negative speed cannot break calculations.
    float calculate_engine_rpm(int gear, float speed_mps) const
    {
        if (!std::isfinite(speed_mps) ||
            !std::isfinite(wheel_radius) ||
            wheel_radius <= 0.1f ||
            !has_ratio_for_gear(gear))
        {
            return 0.0f;
        }

        const float abs_speed = std::fabs(speed_mps);
        if (abs_speed <= 0.05f)
            return 0.0f;

        const float ratio = get_ratio(gear);

        constexpr float TWO_PI = 6.2831853f;
        const float wheel_rpm =
            (abs_speed / wheel_radius) * (60.0f / TWO_PI);
        const float engine_rpm = wheel_rpm * ratio * differential_ratio;

        return std::isfinite(engine_rpm) ? engine_rpm : 0.0f;
    }

    // FIX: use absolute speed for wheel-radius calibration.
    void calibrate_wheel_radius(
        int gear,
        float speed_mps,
        float current_rpm,
        float effective_clutch = 0.0f,
        bool shift_in_progress = false,
        bool gear_stable = true)
    {
        // Only learn from a steady, engaged drivetrain. During a shift or
        // clutch disengagement, engine and wheel speeds are decoupled and the
        // inferred wheel radius can be badly wrong.
        if (!std::isfinite(speed_mps) || !std::isfinite(current_rpm) ||
            !std::isfinite(effective_clutch) || effective_clutch > 0.10f ||
            shift_in_progress || !gear_stable ||
            !std::isfinite(wheel_radius) || !has_ratio_for_gear(gear))
        {
            return;
        }

        const float abs_speed = std::fabs(speed_mps);

        if (abs_speed < 5.0f || current_rpm < 800.0f)
            return;

        const float ratio = get_ratio(gear);

        constexpr float TWO_PI = 6.2831853f;

        const float calculated_r =
            (abs_speed * 60.0f * ratio * differential_ratio) /
            (TWO_PI * current_rpm);

        if (calculated_r >= 0.35f && calculated_r <= 0.70f)
        {
            if (!wheel_radius_calibrated)
            {
                wheel_radius = calculated_r;
                wheel_radius_calibrated = true;
            }
            else
            {
                wheel_radius = wheel_radius * 0.98f + calculated_r * 0.02f;
            }
        }
    }
};

}