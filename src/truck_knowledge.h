#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <istream>
#include <limits>
#include <locale>
#include <ostream>
#include <sstream>
#include <string>
#include <tuple>
#include <utility>
#include <vector>
#include "learning_storage.h"
#include "shift_quality.h"

namespace ecodrive
{

// Durable description of a truck/transmission. SCS-reported values are kept
// as identity/limits; learned values (wheel radius and behaviour) are separate.
struct TruckKnowledgeDescriptor
{
    std::string identity;
    std::string brand;
    std::string name;
    int forward_gears = 0;
    float differential_ratio = 0.0f;
    float rpm_limit = 2300.0f;
    std::vector<float> forward_ratios;
};

enum class TruckKnowledgeMatch
{
    none,
    similar,
    exact
};

struct TruckJobKnowledge
{
    std::uint64_t jobs = 0;
    std::uint64_t observations = 0;
    double average_speed_loss = 0.0;
};

struct TruckGearPerformance
{
    std::uint64_t samples = 0;
    double average_acceleration_mps2 = 0.0;
    double average_rpm = 0.0;
    double average_speed_mps = 0.0;
    double average_throttle = 0.0;
    double average_grade_percent = 0.0;

    // Quality stats are accumulated independently from legacy schema-v2
    // means. Migrated profiles must gather fresh samples before steering.
    std::uint64_t quality_samples = 0;
    double quality_mean_acceleration_mps2 = 0.0;
    double acceleration_variance = 0.0;
};

struct TruckGearShiftAdjustment
{
    float upshift_rpm_bias = 0.0f;
    float load_downshift_rpm_bias = 0.0f;
    float upshift_confidence = 0.0f;
    float downshift_confidence = 0.0f;
    std::uint64_t upshift_samples = 0;
    std::uint64_t downshift_samples = 0;
};

struct TruckShiftQuality
{
    ShiftPurpose purpose = ShiftPurpose::none;
    int from_gear = 0;
    int to_gear = 0;
    std::uint64_t completed = 0;
    std::uint64_t poor = 0;
    std::uint64_t low_rpm = 0;
    std::uint64_t high_rpm = 0;
    std::uint64_t speed_loss = 0;
    std::uint64_t weak_acceleration = 0;
    std::uint64_t quick_reversals = 0;
    double average_score = 0.0;
    double score_m2 = 0.0;
    double average_speed_change_mps = 0.0;
    double average_minimum_rpm = 0.0;
    double average_peak_rpm = 0.0;
    double average_rpm_limit = 0.0;
    double average_grade_percent = 0.0;
    double average_cargo_mass_kg = 0.0;
};

struct TruckKnowledgeCard
{
    TruckKnowledgeDescriptor descriptor;
    float calibrated_wheel_radius = 0.0f;
    std::uint64_t wheel_radius_samples = 0;
    std::uint64_t valid_driving_seconds = 0;
    std::uint64_t accepted_observations = 0;
    bool warmup_complete = false;
    std::uint64_t last_used_unix_seconds = 0;
    // Provenance for a temporary cross-profile prior. Donor data remains in
    // its original card/file; these fields never count as local observations.
    std::string borrowed_source_identity;
    // Stable donor-card identity that also distinguishes two transmissions
    // exposed under the same SCS truck identity.
    std::string borrowed_source_profile_fingerprint;
    float borrowed_similarity_score = 0.0f;
    float borrowed_confidence = 0.0f;
    std::uint64_t borrowed_evidence_timestamp_unix_seconds = 0;
    std::uint64_t borrowed_evidence_age_seconds = 0;
    std::array<TruckJobKnowledge, 6> load_history{};
    // Per-gear empirical behavior, separated by cargo and road-grade bands.
    // Grade bands: 0 downhill (< -1%), 1 approximately level, 2 uphill (> 1%).
    std::array<std::array<std::array<TruckGearPerformance, 3>, 6>, 32>
        gear_performance{};
    // Sparse summaries keyed by original shift purpose and gear pair.
    // These are observational only; no controller decision reads them yet.
    std::vector<TruckShiftQuality> shift_quality;
};

inline bool should_enable_truck_recommendations(
    TruckKnowledgeMatch catalogue_match,
    bool exact_adaptive_profile_has_data,
    bool catalogue_training_complete)
{
    if (!exact_adaptive_profile_has_data)
        return false;
    // A card already in the catalogue represents the new progressive-learning
    // path. Its partial profile must remain gated after a restart. Profiles
    // with no exact card are legacy exact-key snapshots, not borrowed priors.
    return catalogue_match != TruckKnowledgeMatch::exact ||
           catalogue_training_complete;
}

struct TruckKnowledgeSelection
{
    TruckKnowledgeMatch match = TruckKnowledgeMatch::none;
    std::size_t card_index = 0;
    float confidence = 0.0f;
    // Normalized 0..1 geometry distance for a similar prior. Exact matches
    // have a score of zero; no-match selections retain the default.
    float similarity_score = 0.0f;
    std::uint64_t evidence_timestamp_unix_seconds = 0;
    std::uint64_t evidence_age_seconds = 0;
};

// A small, versioned, deterministic catalogue. It deliberately refuses to
// transfer gear-specific knowledge between different transmission geometry.
class TruckKnowledgeCatalog
{
public:
    static constexpr unsigned SCHEMA_VERSION = 5;
    // Five minutes of reliable in-gear driving, plus at least 30 steady-gear samples.
    static constexpr std::uint64_t NEW_TRUCK_TRAINING_SECONDS = 300;
    static constexpr std::uint64_t NEW_TRUCK_MIN_OBSERVATIONS = 30;

    const std::vector<TruckKnowledgeCard>& cards() const { return cards_; }
    std::vector<TruckKnowledgeCard>& cards() { return cards_; }

    static std::string descriptor_fingerprint(
        const TruckKnowledgeDescriptor& value)
    {
        std::ostringstream stream;
        stream.imbue(std::locale::classic());
        stream << std::quoted(value.identity) << '|' << value.forward_gears
               << '|' << std::setprecision(9) << value.differential_ratio
               << '|' << value.rpm_limit << '|'
               << value.forward_ratios.size();
        for (float ratio : value.forward_ratios)
            stream << '|' << ratio;
        return stream.str();
    }

    static bool valid_descriptor(const TruckKnowledgeDescriptor& value)
    {
        if (value.identity.empty() ||
            value.forward_gears < 1 || value.forward_gears > 32 ||
            !std::isfinite(value.differential_ratio) ||
            value.differential_ratio < 0.0f ||
            value.differential_ratio > 20.0f ||
            (value.differential_ratio > 0.0f &&
             value.differential_ratio <= 0.01f) ||
            !std::isfinite(value.rpm_limit) ||
            value.rpm_limit < 500.0f || value.rpm_limit > 20000.0f ||
            value.forward_ratios.size() >
                static_cast<std::size_t>(value.forward_gears))
            return false;

        // SCS may omit ratio attributes. Preserve that incomplete metadata,
        // but only permit exact reuse when the missing-ratio pattern matches.
        for (float ratio : value.forward_ratios)
            if (!std::isfinite(ratio) || ratio < 0.0f || ratio > 30.0f ||
                (ratio > 0.0f && ratio <= 0.001f))
                return false;

        const bool has_differential = value.differential_ratio > 0.01f;
        const bool complete_ratios =
            value.forward_ratios.size() ==
                static_cast<std::size_t>(value.forward_gears) &&
            std::all_of(value.forward_ratios.begin(),
                        value.forward_ratios.end(),
                        [](float ratio) { return ratio > 0.001f; });
        // Do not create a reusable card when neither axle nor gear geometry
        // is known; it would be impossible to distinguish transmissions.
        return has_differential || complete_ratios;
    }

    static TruckKnowledgeMatch compare(
        const TruckKnowledgeDescriptor& known,
        const TruckKnowledgeDescriptor& current)
    {
        if (!valid_descriptor(known) || !valid_descriptor(current) ||
            known.identity != current.identity ||
            known.forward_gears != current.forward_gears)
            return TruckKnowledgeMatch::none;

        const auto relative_difference = [](float a, float b)
        {
            return std::fabs(a - b) / std::max(std::fabs(a), std::fabs(b));
        };

        // A 0.1% tolerance absorbs harmless float serialization differences.
        if (known.forward_ratios.size() != current.forward_ratios.size())
            return TruckKnowledgeMatch::none;

        const bool known_diff_available = known.differential_ratio > 0.01f;
        const bool current_diff_available = current.differential_ratio > 0.01f;
        if (known_diff_available != current_diff_available)
            return TruckKnowledgeMatch::none;
        bool exact = known_diff_available
            ? relative_difference(
                known.differential_ratio, current.differential_ratio) <= 0.001f
            : true;
        for (std::size_t i = 0; i < known.forward_ratios.size(); ++i)
        {
            const float known_ratio = known.forward_ratios[i];
            const float current_ratio = current.forward_ratios[i];
            if (known_ratio == 0.0f || current_ratio == 0.0f)
            {
                if (known_ratio != current_ratio)
                    return TruckKnowledgeMatch::none;
                continue;
            }
            const float difference = relative_difference(
                known_ratio, current_ratio);
            if (difference > 0.03f)
                return TruckKnowledgeMatch::none;
            if (difference > 0.001f)
                exact = false;
        }

        if (relative_difference(known.rpm_limit, current.rpm_limit) > 0.05f)
            return TruckKnowledgeMatch::none;
        const bool complete_ratio_pattern =
            known.forward_ratios.size() ==
                static_cast<std::size_t>(known.forward_gears) &&
            std::none_of(known.forward_ratios.begin(),
                         known.forward_ratios.end(),
                         [](float ratio) { return ratio == 0.0f; });
        if (!exact &&
            (!known_diff_available || !complete_ratio_pattern))
            return TruckKnowledgeMatch::none;
        if (!known_diff_available && !complete_ratio_pattern)
            return TruckKnowledgeMatch::none;
        return exact ? TruckKnowledgeMatch::exact : TruckKnowledgeMatch::similar;
    }

    TruckKnowledgeSelection find(const TruckKnowledgeDescriptor& descriptor) const
    {
        TruckKnowledgeSelection best;
        for (std::size_t i = 0; i < cards_.size(); ++i)
        {
            const TruckKnowledgeMatch match =
                compare(cards_[i].descriptor, descriptor);
            if (match == TruckKnowledgeMatch::exact)
                return {match, i, 1.0f};
            if (match == TruckKnowledgeMatch::similar &&
                best.match == TruckKnowledgeMatch::none)
                best = {match, i, 0.35f};
        }
        return best;
    }

    // Find one deterministic, safe source profile for a new truck card.
    // Exact identity+geometry always wins. Similar cards require complete,
    // position-aligned gearbox geometry; descriptive names are never used.
    TruckKnowledgeSelection find_compatible_prior(
        const TruckKnowledgeDescriptor& descriptor,
        std::uint64_t now_unix_seconds,
        const std::string& required_source_fingerprint = {}) const
    {
        if (!valid_descriptor(descriptor) || now_unix_seconds == 0)
            return {};

        const TruckKnowledgeSelection exact = find(descriptor);
        // Exact identity+gearbox cards always win. A persisted donor
        // fingerprint is the only reason to revisit a similar card after an
        // exact destination card already exists (restart of an active prior).
        if (exact.match == TruckKnowledgeMatch::exact &&
            required_source_fingerprint.empty())
            return exact;

        constexpr std::uint64_t MAX_EVIDENCE_AGE_SECONDS =
            180ULL * 24ULL * 60ULL * 60ULL;
        constexpr double EVIDENCE_HALF_LIFE_SECONDS =
            45.0 * 24.0 * 60.0 * 60.0;
        constexpr double RATIO_SIMILARITY_LIMIT = 0.03;
        constexpr double DIFFERENTIAL_SIMILARITY_LIMIT = 0.03;
        constexpr double RPM_LIMIT_SIMILARITY_LIMIT = 0.05;
        constexpr std::uint64_t MIN_QUALITY_SAMPLES = 30;
        constexpr double QUALITY_SAMPLE_TARGET = 120.0;

        const auto relative_difference = [](float a, float b) -> double
        {
            return static_cast<double>(std::fabs(a - b)) /
                static_cast<double>(std::max(std::fabs(a), std::fabs(b)));
        };
        const auto complete_geometry = [](const TruckKnowledgeDescriptor& value)
        {
            return value.forward_ratios.size() ==
                    static_cast<std::size_t>(value.forward_gears) &&
                std::all_of(
                    value.forward_ratios.begin(), value.forward_ratios.end(),
                    [](float ratio) {
                        return std::isfinite(ratio) && ratio > 0.001f;
                    }) &&
                std::isfinite(value.differential_ratio) &&
                value.differential_ratio > 0.01f;
        };
        const auto quality_sample_count = [](const TruckKnowledgeCard& card)
        {
            std::uint64_t count = 0;
            for (const auto& gear : card.gear_performance)
                for (const auto& load : gear)
                    for (const auto& grade : load)
                    {
                        const std::uint64_t value = grade.quality_samples;
                        count = value >
                            std::numeric_limits<std::uint64_t>::max() - count
                            ? std::numeric_limits<std::uint64_t>::max()
                            : count + value;
                    }
            return count;
        };

        if (!complete_geometry(descriptor))
            return {};

        TruckKnowledgeSelection best;
        std::string best_identity;
        std::vector<float> best_ratios;
        float best_differential = 0.0f;
        float best_rpm_limit = 0.0f;
        std::uint64_t best_last_used = 0;

        for (std::size_t i = 0; i < cards_.size(); ++i)
        {
            const TruckKnowledgeCard& card = cards_[i];
            const TruckKnowledgeDescriptor& known = card.descriptor;
            if (!required_source_fingerprint.empty() &&
                descriptor_fingerprint(known) != required_source_fingerprint)
                continue;
            if (known.identity.empty() ||
                known.identity == descriptor.identity &&
                    compare(known, descriptor) == TruckKnowledgeMatch::exact ||
                known.forward_gears != descriptor.forward_gears ||
                !complete_geometry(known) ||
                !training_complete(i) ||
                card.last_used_unix_seconds == 0 ||
                card.last_used_unix_seconds > now_unix_seconds)
                continue;

            const std::uint64_t age_seconds =
                now_unix_seconds - card.last_used_unix_seconds;
            if (age_seconds > MAX_EVIDENCE_AGE_SECONDS)
                continue;

            const std::uint64_t quality_samples =
                quality_sample_count(card);
            if (quality_samples < MIN_QUALITY_SAMPLES)
                continue;

            const double differential_difference =
                relative_difference(
                    known.differential_ratio,
                    descriptor.differential_ratio);
            const double rpm_limit_difference =
                relative_difference(known.rpm_limit, descriptor.rpm_limit);
            if (differential_difference > DIFFERENTIAL_SIMILARITY_LIMIT ||
                rpm_limit_difference > RPM_LIMIT_SIMILARITY_LIMIT)
                continue;

            double ratio_difference_sum = 0.0;
            bool ratio_compatible = true;
            for (std::size_t gear = 0;
                 gear < descriptor.forward_ratios.size(); ++gear)
            {
                const double difference = relative_difference(
                    known.forward_ratios[gear],
                    descriptor.forward_ratios[gear]);
                if (difference > RATIO_SIMILARITY_LIMIT)
                {
                    ratio_compatible = false;
                    break;
                }
                ratio_difference_sum += difference;
            }
            if (!ratio_compatible)
                continue;

            const double average_ratio_difference =
                ratio_difference_sum /
                static_cast<double>(descriptor.forward_ratios.size());

            // Normalize the three independent dimensions before averaging;
            // this prevents the raw magnitude of RPM/ratio values dominating.
            const float score = static_cast<float>(std::clamp(
                (average_ratio_difference / RATIO_SIMILARITY_LIMIT +
                 differential_difference / DIFFERENTIAL_SIMILARITY_LIMIT +
                 rpm_limit_difference / RPM_LIMIT_SIMILARITY_LIMIT) / 3.0,
                0.0, 1.0));

            const double age_factor = std::pow(
                0.5, static_cast<double>(age_seconds) /
                    EVIDENCE_HALF_LIFE_SECONDS);
            const double sample_factor = std::min(
                1.0, std::sqrt(
                    static_cast<double>(quality_samples) /
                    QUALITY_SAMPLE_TARGET));
            const float confidence = static_cast<float>(
                std::clamp(
                    (1.0 - static_cast<double>(score)) *
                        age_factor * sample_factor,
                    0.0, 1.0));

            // Stable tie-breaks are independent of catalogue insertion order.
            const bool better_score =
                best.match == TruckKnowledgeMatch::none ||
                score < best.similarity_score - 0.000001f;
            const bool tied_score =
                best.match == TruckKnowledgeMatch::similar &&
                std::fabs(score - best.similarity_score) <= 0.000001f;
            const bool better_tie =
                tied_score &&
                (card.last_used_unix_seconds > best_last_used ||
                 (card.last_used_unix_seconds == best_last_used &&
                  (known.identity < best_identity ||
                   (known.identity == best_identity &&
                    (known.forward_ratios < best_ratios ||
                     (known.forward_ratios == best_ratios &&
                      (known.differential_ratio < best_differential ||
                       (known.differential_ratio == best_differential &&
                        known.rpm_limit < best_rpm_limit))))))));

            if (better_score || better_tie)
            {
                best.match = TruckKnowledgeMatch::similar;
                best.card_index = i;
                best.confidence = confidence;
                best.similarity_score = score;
                best.evidence_timestamp_unix_seconds =
                    card.last_used_unix_seconds;
                best.evidence_age_seconds = age_seconds;
                best_identity = known.identity;
                best_ratios = known.forward_ratios;
                best_differential = known.differential_ratio;
                best_rpm_limit = known.rpm_limit;
                best_last_used = card.last_used_unix_seconds;
            }
        }

        return best;
    }

    std::size_t upsert(const TruckKnowledgeDescriptor& descriptor)
    {
        if (!valid_descriptor(descriptor))
            return invalid_index();
        const TruckKnowledgeSelection selected = find(descriptor);
        if (selected.match != TruckKnowledgeMatch::none)
        {
            // Keep the canonical descriptor; a similar transmission must not
            // silently rewrite the identity of the card it borrowed.
            if (selected.match == TruckKnowledgeMatch::exact)
            {
                cards_[selected.card_index].descriptor.brand = descriptor.brand;
                cards_[selected.card_index].descriptor.name = descriptor.name;
                cards_[selected.card_index].descriptor.rpm_limit =
                    descriptor.rpm_limit;
                return selected.card_index;
            }
        }

        TruckKnowledgeCard card;
        card.descriptor = descriptor;
        cards_.push_back(std::move(card));
        return cards_.size() - 1;
    }

    // Clear one card's learned state while preserving its exact truck and
    // transmission identity. Other cards in this catalogue are untouched.
    bool reset_card(std::size_t index)
    {
        if (index >= cards_.size())
            return false;
        TruckKnowledgeCard reset;
        reset.descriptor = cards_[index].descriptor;
        cards_[index] = std::move(reset);
        return true;
    }

    bool record_valid_driving(
        std::size_t index, double seconds, std::uint64_t accepted_observations)
    {
        if (index >= cards_.size() || !std::isfinite(seconds) ||
            seconds < 0.0 || seconds > 3600.0)
            return false;
        TruckKnowledgeCard& card = cards_[index];
        const auto whole_seconds = static_cast<std::uint64_t>(seconds);
        card.valid_driving_seconds = saturating_add(
            card.valid_driving_seconds, whole_seconds);
        card.accepted_observations = saturating_add(
            card.accepted_observations, accepted_observations);
        return true;
    }

    bool record_wheel_radius(
        std::size_t index, float radius, std::uint64_t samples = 1)
    {
        if (index >= cards_.size() || !std::isfinite(radius) ||
            radius < 0.35f || radius > 0.70f || samples == 0)
            return false;

        TruckKnowledgeCard& card = cards_[index];
        // Weighted incremental mean, capped to prevent integer overflow and
        // to keep ancient samples from making calibration impossible.
        constexpr std::uint64_t MAX_RADIUS_SAMPLES = 1000000;
        if (card.wheel_radius_samples >= MAX_RADIUS_SAMPLES)
        {
            card.calibrated_wheel_radius =
                card.calibrated_wheel_radius * 0.98f + radius * 0.02f;
            return true;
        }
        const std::uint64_t accepted = std::min(
            samples, MAX_RADIUS_SAMPLES - card.wheel_radius_samples);
        const double total =
            static_cast<double>(card.wheel_radius_samples) +
            static_cast<double>(accepted);
        const double previous_total =
            static_cast<double>(card.calibrated_wheel_radius) *
            static_cast<double>(card.wheel_radius_samples);
        const double incoming_total =
            static_cast<double>(radius) * static_cast<double>(accepted);
        card.calibrated_wheel_radius = card.wheel_radius_samples == 0
            ? radius
            : static_cast<float>((previous_total + incoming_total) / total);
        card.wheel_radius_samples += accepted;
        return true;
    }

    bool training_complete(std::size_t index) const
    {
        if (index >= cards_.size())
            return false;
        const TruckKnowledgeCard& card = cards_[index];
        return card.warmup_complete ||
               (card.valid_driving_seconds >= NEW_TRUCK_TRAINING_SECONDS &&
                card.accepted_observations >= NEW_TRUCK_MIN_OBSERVATIONS);
    }

    static std::size_t load_band(float cargo_mass_kg)
    {
        if (!std::isfinite(cargo_mass_kg) || cargo_mass_kg < 0.0f)
            return 0;
        if (cargo_mass_kg < 5000.0f) return 0;
        if (cargo_mass_kg < 15000.0f) return 1;
        if (cargo_mass_kg < 25000.0f) return 2;
        if (cargo_mass_kg < 35000.0f) return 3;
        if (cargo_mass_kg < 45000.0f) return 4;
        return 5;
    }

    const TruckJobKnowledge* job_history(
        std::size_t index, float cargo_mass_kg) const
    {
        if (index >= cards_.size())
            return nullptr;
        return &cards_[index].load_history[load_band(cargo_mass_kg)];
    }

    bool begin_job(std::size_t index, float cargo_mass_kg)
    {
        if (index >= cards_.size() || !std::isfinite(cargo_mass_kg) ||
            cargo_mass_kg < 0.0f)
            return false;
        TruckJobKnowledge& job =
            cards_[index].load_history[load_band(cargo_mass_kg)];
        job.jobs = saturating_add(job.jobs, 1);
        return true;
    }

    bool record_job(
        std::size_t index, float cargo_mass_kg,
        float speed_loss, std::uint64_t observations)
    {
        if (index >= cards_.size() || !std::isfinite(cargo_mass_kg) ||
            cargo_mass_kg < 0.0f || cargo_mass_kg > 1000000.0f ||
            !std::isfinite(speed_loss) || speed_loss < 0.0f ||
            speed_loss > 200.0f || observations == 0)
            return false;
        TruckJobKnowledge& job =
            cards_[index].load_history[load_band(cargo_mass_kg)];
        const std::uint64_t old_count = job.observations;
        const std::uint64_t new_count = saturating_add(old_count, observations);
        const std::uint64_t accepted = new_count - old_count;
        if (accepted == 0)
            return true;
        job.average_speed_loss = old_count == 0
            ? speed_loss
            : ((job.average_speed_loss * static_cast<double>(old_count) +
              static_cast<double>(speed_loss) * static_cast<double>(accepted)) /
             static_cast<double>(new_count));
        job.observations = new_count;
        return true;
    }

    bool record_gear_observation(
        std::size_t index, int gear, float cargo_mass_kg,
        float acceleration_mps2, float rpm, float speed_mps,
        float throttle, float grade_percent)
    {
        if (index >= cards_.size() || gear < 1 ||
            gear > cards_[index].descriptor.forward_gears ||
            !std::isfinite(cargo_mass_kg) || cargo_mass_kg < 0.0f ||
            cargo_mass_kg > 1000000.0f ||
            !std::isfinite(acceleration_mps2) ||
            std::fabs(acceleration_mps2) > 8.0f ||
            !std::isfinite(rpm) || rpm < 500.0f ||
            rpm > cards_[index].descriptor.rpm_limit + 100.0f ||
            !std::isfinite(speed_mps) || speed_mps < 5.0f || speed_mps > 200.0f ||
            !std::isfinite(throttle) || throttle < 0.10f || throttle > 1.0f ||
            !std::isfinite(grade_percent) || std::fabs(grade_percent) > 25.0f)
            return false;

        const std::size_t load = load_band(cargo_mass_kg);
        const std::size_t grade = grade_percent < -1.0f ? 0u
            : (grade_percent > 1.0f ? 2u : 1u);
        TruckGearPerformance& performance =
            cards_[index].gear_performance[static_cast<std::size_t>(gear - 1)][load][grade];

        // Reject isolated acceleration spikes after a small fresh baseline has
        // formed. Schema-v2 profiles have no quality history, so they gather
        // their own baseline instead of treating old means as verified variance.
        if (performance.quality_samples >= 8)
        {
            const double deviation = std::sqrt(std::max(
                0.0, performance.acceleration_variance));
            const double outlier_limit = std::max(0.75, deviation * 4.0);
            if (std::fabs(
                    acceleration_mps2 -
                    performance.quality_mean_acceleration_mps2) > outlier_limit)
                return false;
        }

        if (performance.samples >= 1000000)
        {
            performance.average_acceleration_mps2 =
                performance.average_acceleration_mps2 * 0.98f + acceleration_mps2 * 0.02f;
            performance.average_rpm = performance.average_rpm * 0.98f + rpm * 0.02f;
            performance.average_speed_mps = performance.average_speed_mps * 0.98f + speed_mps * 0.02f;
            performance.average_throttle = performance.average_throttle * 0.98f + throttle * 0.02f;
            performance.average_grade_percent = performance.average_grade_percent * 0.98f + grade_percent * 0.02f;
        }
        else
        {
            const double next_count = static_cast<double>(performance.samples + 1);
            const auto update = [next_count](double& average, float sample)
            {
                average += (static_cast<double>(sample) - average) / next_count;
            };
            update(performance.average_acceleration_mps2, acceleration_mps2);
            update(performance.average_rpm, rpm);
            update(performance.average_speed_mps, speed_mps);
            update(performance.average_throttle, throttle);
            update(performance.average_grade_percent, grade_percent);
            ++performance.samples;
        }

        // Welford variance over fresh quality samples (separate from migrated
        // legacy means). Keep this bounded with a slow EWMA after one million.
        if (performance.quality_samples < 1000000)
        {
            const std::uint64_t old_count = performance.quality_samples;
            const double delta =
                static_cast<double>(acceleration_mps2) - performance.quality_mean_acceleration_mps2;
            const std::uint64_t new_count = old_count + 1;
            performance.quality_mean_acceleration_mps2 +=
                delta / static_cast<double>(new_count);
            if (old_count > 0)
            {
                performance.acceleration_variance =
                    (static_cast<double>(old_count - 1) * performance.acceleration_variance +
                     delta * (static_cast<double>(acceleration_mps2) - performance.quality_mean_acceleration_mps2)) /
                    static_cast<double>(old_count);
            }
            else
                performance.acceleration_variance = 0.0f;
            performance.quality_samples = new_count;
        }
        else
        {
            const double delta =
                static_cast<double>(acceleration_mps2) - performance.quality_mean_acceleration_mps2;
            performance.quality_mean_acceleration_mps2 += delta * 0.001;
            performance.acceleration_variance =
                performance.acceleration_variance * 0.999 +
                delta * (static_cast<double>(acceleration_mps2) - performance.quality_mean_acceleration_mps2) * 0.001;
        }
        return true;
    }

    bool record_shift_quality(
        std::size_t index,
        const ShiftQualityEvaluator::CompletedScore& observation)
    {
        if (index >= cards_.size() ||
            !ShiftQualityEvaluator::supports(observation.purpose) ||
            observation.from_gear < 1 ||
            observation.from_gear > cards_[index].descriptor.forward_gears ||
            observation.to_gear < 1 ||
            observation.to_gear > cards_[index].descriptor.forward_gears ||
            observation.from_gear == observation.to_gear ||
            !std::isfinite(observation.score) ||
            observation.score < 0.0f || observation.score > 100.0f ||
            !std::isfinite(observation.minimum_rpm) ||
            observation.minimum_rpm < 0.0f ||
            observation.minimum_rpm > 20000.0f ||
            !std::isfinite(observation.peak_rpm) ||
            observation.peak_rpm < observation.minimum_rpm ||
            observation.peak_rpm > 20000.0f ||
            !std::isfinite(observation.rpm_limit) ||
            observation.rpm_limit < 500.0f ||
            observation.rpm_limit > 20000.0f ||
            observation.peak_rpm > observation.rpm_limit + 1.0f ||
            !std::isfinite(observation.net_speed_change_mps) ||
            std::fabs(observation.net_speed_change_mps) > 200.0f ||
            !std::isfinite(observation.grade_percent) ||
            std::fabs(observation.grade_percent) > 25.0f ||
            !std::isfinite(observation.cargo_mass_kg) ||
            observation.cargo_mass_kg < 0.0f ||
            observation.cargo_mass_kg > 1000000.0f)
            return false;

        TruckKnowledgeCard& card = cards_[index];
        auto found = std::find_if(
            card.shift_quality.begin(), card.shift_quality.end(),
            [&observation](const TruckShiftQuality& candidate)
            {
                return candidate.purpose == observation.purpose &&
                       candidate.from_gear == observation.from_gear &&
                       candidate.to_gear == observation.to_gear;
            });

        if (found == card.shift_quality.end())
        {
            // At most six supported purposes for each ordered pair of the
            // 32 forward gears. This also bounds the sparse persisted table.
            constexpr std::size_t MAX_QUALITY_BUCKETS = 6u * 32u * 31u;
            if (card.shift_quality.size() >= MAX_QUALITY_BUCKETS)
                return false;
            TruckShiftQuality entry;
            entry.purpose = observation.purpose;
            entry.from_gear = observation.from_gear;
            entry.to_gear = observation.to_gear;
            card.shift_quality.push_back(entry);
            found = card.shift_quality.end() - 1;
        }

        constexpr std::uint64_t MAX_QUALITY_SAMPLES = 1000000;
        if (found->completed >= MAX_QUALITY_SAMPLES)
            return false;

        const std::uint64_t next_count = found->completed + 1;
        const double score_delta =
            static_cast<double>(observation.score) - found->average_score;
        found->average_score +=
            score_delta / static_cast<double>(next_count);
        found->score_m2 +=
            score_delta *
            (static_cast<double>(observation.score) - found->average_score);

        const auto update_mean = [next_count](double& average, float sample)
        {
            average +=
                (static_cast<double>(sample) - average) /
                static_cast<double>(next_count);
        };
        update_mean(found->average_speed_change_mps, observation.net_speed_change_mps);
        update_mean(found->average_minimum_rpm, observation.minimum_rpm);
        update_mean(found->average_peak_rpm, observation.peak_rpm);
        update_mean(found->average_rpm_limit, observation.rpm_limit);
        update_mean(found->average_grade_percent, observation.grade_percent);
        update_mean(found->average_cargo_mass_kg, observation.cargo_mass_kg);

        found->completed = next_count;
        if (observation.score < 60.0f) ++found->poor;
        if (observation.low_rpm) ++found->low_rpm;
        if (observation.high_rpm) ++found->high_rpm;
        if (observation.speed_loss) ++found->speed_loss;
        if (observation.weak_acceleration) ++found->weak_acceleration;
        if (observation.quick_reversal) ++found->quick_reversals;
        return true;
    }

    // Turn repeated, completed cruise-economy shift outcomes into a small
    // exact-card RPM-floor recommendation. Other shift purposes never affect
    // this recommendation. Grade and cargo must remain close to the evidence
    // that produced it; sparse or mixed evidence returns zero.
    float cruise_quality_rpm_nudge(
        std::size_t index, int from_gear, int to_gear,
        float grade_percent, float cargo_mass_kg,
        bool* qualified = nullptr) const
    {
        if (qualified) *qualified = false;
        if (index >= cards_.size() || from_gear < 1 || to_gear != from_gear + 1 ||
            !std::isfinite(grade_percent) || std::fabs(grade_percent) > 25.0f ||
            !std::isfinite(cargo_mass_kg) || cargo_mass_kg < 0.0f ||
            cargo_mass_kg > 1000000.0f)
            return 0.0f;
        const auto& summaries = cards_[index].shift_quality;
        const auto found = std::find_if(
            summaries.begin(), summaries.end(),
            [from_gear, to_gear](const TruckShiftQuality& value)
            {
                return value.purpose == ShiftPurpose::cruise_economy &&
                       value.from_gear == from_gear && value.to_gear == to_gear;
            });
        constexpr std::uint64_t MIN_QUALITY_SAMPLES = 8;
        if (found == summaries.end() || found->completed < MIN_QUALITY_SAMPLES ||
            !std::isfinite(found->average_score) ||
            !std::isfinite(found->average_grade_percent) ||
            !std::isfinite(found->average_cargo_mass_kg) ||
            std::fabs(found->average_grade_percent - grade_percent) > 2.0f)
            return 0.0f;
        const double cargo_tolerance = std::max(5000.0, cargo_mass_kg * 0.35);
        if (std::fabs(found->average_cargo_mass_kg - cargo_mass_kg) > cargo_tolerance)
            return 0.0f;
        // This exact-card gear pair owns the context once sample count and
        // grade/load matching pass. Even unstable score spread must suppress
        // the parallel adaptive learner and leave the recommendation neutral.
        if (qualified) *qualified = true;
        const double count = static_cast<double>(found->completed);
        if (!std::isfinite(found->score_m2) || found->score_m2 < 0.0)
            return 0.0f;
        const double score_variance =
            found->score_m2 / std::max(1.0, count - 1.0);
        // A wide score spread usually means the truck was tested in mixed
        // conditions or the outcome is unstable. Do not tune from that blend.
        if (!std::isfinite(score_variance) || score_variance > 400.0)
            return 0.0f;
        const double poor_rate = static_cast<double>(found->poor) / count;
        const double speed_loss_rate = static_cast<double>(found->speed_loss) / count;
        const double weak_acceleration_rate =
            static_cast<double>(found->weak_acceleration) / count;
        if (found->average_score < 65.0 || poor_rate >= 0.35 ||
            speed_loss_rate >= 0.40 || weak_acceleration_rate >= 0.40)
        {
            // Escalate only as more completed evidence accumulates. If later
            // outcomes improve the cumulative summary, the recommendation
            // naturally steps back down (rollback) rather than latching.
            if (found->completed >= 32) return 25.0f;
            if (found->completed >= 16) return 15.0f;
            return 10.0f;
        }
        if (found->average_score >= 90.0 && poor_rate <= 0.10 &&
            speed_loss_rate <= 0.10 && weak_acceleration_rate <= 0.10 &&
            found->quick_reversals == 0)
        {
            if (found->completed >= 32) return -15.0f;
            if (found->completed >= 16) return -10.0f;
            return -5.0f;
        }
        return 0.0f;
    }

    // Compare adjacent gears only within the active truck card, cargo band,
    // grade band, throttle range and expected RPM range. The returned biases
    // are deliberately small: live safety and anti-hunting gates stay in charge.
    TruckGearShiftAdjustment estimate_shift_adjustment(
        std::size_t index,
        int current_gear,
        float cargo_mass_kg,
        float grade_percent,
        float throttle,
        float current_rpm,
        float lower_gear_landing_rpm,
        float higher_gear_landing_rpm,
        float observed_acceleration_mps2,
        float speed_delta_mps) const
    {
        TruckGearShiftAdjustment result;
        if (index >= cards_.size() ||
            current_gear < 1 ||
            current_gear > cards_[index].descriptor.forward_gears ||
            !std::isfinite(cargo_mass_kg) || cargo_mass_kg < 0.0f ||
            !std::isfinite(grade_percent) || std::fabs(grade_percent) > 25.0f ||
            !std::isfinite(throttle) || throttle < 0.0f || throttle > 1.0f ||
            !std::isfinite(current_rpm) || current_rpm < 500.0f ||
            !std::isfinite(observed_acceleration_mps2) ||
            !std::isfinite(speed_delta_mps))
            return result;

        const std::size_t load = load_band(cargo_mass_kg);
        const std::size_t grade = grade_percent < -1.0f ? 0u
            : (grade_percent > 1.0f ? 2u : 1u);
        const auto& card = cards_[index];
        const TruckGearPerformance& current =
            card.gear_performance[static_cast<std::size_t>(current_gear - 1)][load][grade];

        const auto confidence = [](const TruckGearPerformance& performance)
        {
            constexpr std::uint64_t MIN_QUALITY_SAMPLES = 15;
            constexpr double QUALITY_SAMPLE_TARGET = 30.0;
            constexpr double ACCELERATION_STABILITY_SCALE = 0.75;
            if (performance.samples < MIN_QUALITY_SAMPLES ||
                performance.quality_samples < MIN_QUALITY_SAMPLES ||
                !std::isfinite(performance.acceleration_variance) ||
                performance.acceleration_variance < 0.0f)
                return 0.0;
            const double sample_factor = std::min(1.0, static_cast<double>(performance.quality_samples) / QUALITY_SAMPLE_TARGET);
            const double deviation = std::sqrt(std::max(0.0, performance.acceleration_variance));
            return std::clamp(sample_factor / (1.0 + deviation / ACCELERATION_STABILITY_SCALE), 0.0, 1.0);
        };
        const auto matches_context = [throttle, grade_percent](
            const TruckGearPerformance& performance,
            float reference_rpm)
        {
            constexpr float THROTTLE_TOLERANCE = 0.20f;
            constexpr float GRADE_TOLERANCE_PERCENT = 2.5f;
            constexpr float RPM_TOLERANCE = 350.0f;
            return std::isfinite(reference_rpm) &&
                reference_rpm >= 500.0f &&
                std::fabs(performance.average_throttle - throttle) <=
                    THROTTLE_TOLERANCE &&
                std::fabs(performance.average_grade_percent - grade_percent) <=
                    GRADE_TOLERANCE_PERCENT &&
                std::fabs(performance.average_rpm - reference_rpm) <=
                    RPM_TOLERANCE;
        };

        // Upshift evidence: the next ratio has repeatedly delivered comparable
        // acceleration at the RPM it would actually land at now.
        if (current_gear < card.descriptor.forward_gears &&
            higher_gear_landing_rpm > 0.0f)
        {
            const TruckGearPerformance& higher =
                card.gear_performance[static_cast<std::size_t>(current_gear)][load][grade];
            const double joint_confidence =
                std::min(confidence(current), confidence(higher));
            if (joint_confidence >= 0.35f &&
                matches_context(current, current_rpm) &&
                matches_context(higher, higher_gear_landing_rpm))
            {
                const double acceleration_advantage =
                    higher.quality_mean_acceleration_mps2 -
                    current.quality_mean_acceleration_mps2;
                result.upshift_rpm_bias = static_cast<float>(std::clamp(
                    -acceleration_advantage * 120.0, -75.0, 75.0));
                result.upshift_confidence = static_cast<float>(joint_confidence);
                result.upshift_samples =
                    std::min(current.quality_samples, higher.quality_samples);
            }
        }

        // Downshift evidence is used only when the current gear is struggling:
        // high demand, falling speed, and worse-than-usual observed acceleration.
        if (current_gear > 1 &&
            throttle >= 0.55f &&
            speed_delta_mps < -0.005f &&
            lower_gear_landing_rpm > 0.0f)
        {
            const TruckGearPerformance& lower =
                card.gear_performance[static_cast<std::size_t>(current_gear - 2)][load][grade];
            const double joint_confidence =
                std::min(confidence(current), confidence(lower));
            const bool current_gear_underperforming =
                observed_acceleration_mps2 <
                current.quality_mean_acceleration_mps2 - 0.20f;
            if (joint_confidence >= 0.35f &&
                current_gear_underperforming &&
                matches_context(current, current_rpm) &&
                matches_context(lower, lower_gear_landing_rpm))
            {
                const double lower_gear_advantage =
                    lower.quality_mean_acceleration_mps2 -
                    current.quality_mean_acceleration_mps2;
                if (lower_gear_advantage > 0.10f)
                {
                    result.load_downshift_rpm_bias = static_cast<float>(std::clamp(
                        lower_gear_advantage * 100.0 +
                            (current.quality_mean_acceleration_mps2 -
                             static_cast<double>(observed_acceleration_mps2)) * 50.0,
                        0.0, 100.0));
                    result.downshift_confidence = static_cast<float>(joint_confidence);
                    result.downshift_samples =
                        std::min(current.quality_samples, lower.quality_samples);
                }
            }
        }
        return result;
    }

    std::uint64_t total_gear_observations(std::size_t index) const
    {
        if (index >= cards_.size())
            return 0;
        std::uint64_t total = 0;
        for (const auto& gear : cards_[index].gear_performance)
            for (const auto& load : gear)
                for (const auto& grade : load)
                    total = saturating_add(total, grade.samples);
        return total;
    }

    // Render an explicit, read-only snapshot of one truck card. This is
    // intended for operator diagnostics and deliberately has no controller
    // consumers. It reports aggregates only; raw frame telemetry is not kept.
    bool write_card_diagnostics(std::size_t index, std::ostream& stream) const
    {
        if (index >= cards_.size())
            return false;

        const TruckKnowledgeCard& card = cards_[index];
        const TruckKnowledgeDescriptor& descriptor = card.descriptor;
        stream.imbue(std::locale::classic());
        stream << std::fixed << std::setprecision(2);
        stream << "Truck knowledge report | schema v" << SCHEMA_VERSION << '\n';
        stream << "Identity: " << std::quoted(descriptor.identity)
               << " | brand: " << std::quoted(descriptor.brand)
               << " | model: " << std::quoted(descriptor.name) << '\n';
        stream << "Transmission: " << descriptor.forward_gears
               << " forward gears | differential "
               << descriptor.differential_ratio << " | RPM limit "
               << descriptor.rpm_limit << " | ratios";
        for (std::size_t gear = 0; gear <
             static_cast<std::size_t>(descriptor.forward_gears); ++gear)
        {
            stream << ' ' << (gear + 1) << '=';
            if (gear < descriptor.forward_ratios.size() &&
                std::isfinite(descriptor.forward_ratios[gear]) &&
                descriptor.forward_ratios[gear] > 0.001f)
                stream << descriptor.forward_ratios[gear];
            else
                stream << "unknown";
        }
        stream << '\n';

        stream << "Learning: " << card.valid_driving_seconds
               << '/' << NEW_TRUCK_TRAINING_SECONDS << " valid driving seconds | "
               << card.accepted_observations << '/'
               << NEW_TRUCK_MIN_OBSERVATIONS << " accepted observations | warm-up "
               << (training_complete(index) ? "complete" : "in progress") << '\n';
        stream << "Wheel calibration: ";
        if (card.wheel_radius_samples > 0)
            stream << card.calibrated_wheel_radius << " m from "
                   << card.wheel_radius_samples << " samples\n";
        else
            stream << "not calibrated\n";

        if (!card.borrowed_source_identity.empty())
        {
            stream << "Borrowed-prior provenance: "
                   << std::quoted(card.borrowed_source_identity)
                   << " | confidence " << card.borrowed_confidence
                   << " | similarity " << card.borrowed_similarity_score
                   << " | evidence age " << card.borrowed_evidence_age_seconds
                   << " seconds\n";
        }

        stream << "Cargo/job history (band: jobs, observations, average speed loss m/s):\n";
        for (std::size_t band = 0; band < card.load_history.size(); ++band)
        {
            const TruckJobKnowledge& job = card.load_history[band];
            if (job.jobs == 0 && job.observations == 0)
                continue;
            stream << "  load " << band << ": " << job.jobs << ", "
                   << job.observations << ", " << job.average_speed_loss << '\n';
        }

        stream << "Per-gear observations (gear: samples, avg RPM, avg acceleration m/s^2, quality samples):\n";
        for (std::size_t gear = 0; gear <
             static_cast<std::size_t>(descriptor.forward_gears); ++gear)
        {
            std::uint64_t samples = 0;
            std::uint64_t quality_samples = 0;
            long double rpm_sum = 0.0L;
            long double acceleration_sum = 0.0L;
            long double quality_acceleration_sum = 0.0L;
            for (const auto& load : card.gear_performance[gear])
            {
                for (const TruckGearPerformance& performance : load)
                {
                    samples = saturating_add(samples, performance.samples);
                    quality_samples = saturating_add(
                        quality_samples, performance.quality_samples);
                    rpm_sum += static_cast<long double>(
                        performance.average_rpm) * performance.samples;
                    acceleration_sum += static_cast<long double>(
                        performance.average_acceleration_mps2) *
                        performance.samples;
                    quality_acceleration_sum += static_cast<long double>(
                        performance.quality_mean_acceleration_mps2) *
                        performance.quality_samples;
                }
            }
            if (samples == 0 && quality_samples == 0)
                continue;
            stream << "  gear " << (gear + 1) << ": " << samples << ", ";
            if (samples > 0)
                stream << static_cast<double>(rpm_sum / samples) << ", "
                       << static_cast<double>(acceleration_sum / samples);
            else
                stream << "n/a, n/a";
            stream << ", " << quality_samples;
            if (quality_samples > 0)
                stream << " (avg acceleration "
                       << static_cast<double>(
                              quality_acceleration_sum / quality_samples)
                       << ')';
            stream << '\n';
        }

        std::uint64_t completed = 0;
        std::uint64_t poor = 0;
        std::uint64_t low_rpm = 0;
        std::uint64_t high_rpm = 0;
        std::uint64_t speed_loss = 0;
        std::uint64_t weak_acceleration = 0;
        std::uint64_t quick_reversals = 0;
        long double score_sum = 0.0L;
        for (const TruckShiftQuality& quality : card.shift_quality)
        {
            completed = saturating_add(completed, quality.completed);
            poor = saturating_add(poor, quality.poor);
            low_rpm = saturating_add(low_rpm, quality.low_rpm);
            high_rpm = saturating_add(high_rpm, quality.high_rpm);
            speed_loss = saturating_add(speed_loss, quality.speed_loss);
            weak_acceleration = saturating_add(
                weak_acceleration, quality.weak_acceleration);
            quick_reversals = saturating_add(
                quick_reversals, quality.quick_reversals);
            score_sum += static_cast<long double>(quality.average_score) *
                         quality.completed;
        }

        stream << "Shift quality: " << completed << " completed across "
               << card.shift_quality.size() << " purpose/gear buckets"
               << " | poor " << poor << " | avg score ";
        if (completed > 0)
            stream << static_cast<double>(score_sum / completed);
        else
            stream << "n/a";
        stream << " | low RPM " << low_rpm << " | high RPM " << high_rpm
               << " | speed loss " << speed_loss
               << " | weak acceleration " << weak_acceleration
               << " | quick reversals " << quick_reversals << '\n';

        const auto purpose_name = [](ShiftPurpose purpose) -> const char*
        {
            switch (purpose)
            {
            case ShiftPurpose::automatic: return "automatic";
            case ShiftPurpose::brake_downshift: return "brake";
            case ShiftPurpose::load_downshift: return "load";
            case ShiftPurpose::retarder_downshift: return "retarder";
            case ShiftPurpose::cruise_economy: return "cruise";
            case ShiftPurpose::coast_downshift: return "coast";
            default: return "unsupported";
            }
        };
        constexpr std::size_t MAX_REPORTED_QUALITY_BUCKETS = 32;
        const std::size_t reported = std::min(
            card.shift_quality.size(), MAX_REPORTED_QUALITY_BUCKETS);
        stream << "Shift-quality detail (purpose, gear pair, completed, poor, avg score, avg speed change m/s):\n";
        for (std::size_t i = 0; i < reported; ++i)
        {
            const TruckShiftQuality& quality = card.shift_quality[i];
            stream << "  " << purpose_name(quality.purpose) << ' '
                   << quality.from_gear << "->" << quality.to_gear
                   << ": " << quality.completed << ", " << quality.poor
                   << ", " << quality.average_score << ", "
                   << quality.average_speed_change_mps << '\n';
        }
        if (card.shift_quality.size() > reported)
            stream << "  ... " << (card.shift_quality.size() - reported)
                   << " additional buckets omitted from this report\n";

        return stream.good();
    }

    const PersistenceLoadReport& last_load_report() const
    {
        return last_load_report_;
    }

    bool save_to_stream(std::ostream& stream) const
    {
        stream << "ECODRIVE_TRUCK_KNOWLEDGE " << SCHEMA_VERSION << '\n';
        stream << std::setprecision(17);
        for (const TruckKnowledgeCard& card : cards_)
        {
            const auto& d = card.descriptor;
            stream << "CARD " << std::quoted(d.identity) << ' '
                   << std::quoted(d.brand) << ' ' << std::quoted(d.name) << ' '
                   << d.forward_gears << ' ' << d.differential_ratio << ' '
                   << d.rpm_limit << ' ' << card.calibrated_wheel_radius << ' '
                   << card.wheel_radius_samples << ' '
                   << card.valid_driving_seconds << ' '
                   << card.accepted_observations << ' '
                   << (card.warmup_complete ? 1 : 0) << ' '
                   << card.last_used_unix_seconds << ' '
                   << d.forward_ratios.size();
            for (float ratio : d.forward_ratios)
                stream << ' ' << ratio;
            stream << '\n';
            if (!card.borrowed_source_identity.empty() &&
                !card.borrowed_source_profile_fingerprint.empty())
            {
                stream << "PRIOR " << (&card - cards_.data()) << ' '
                       << std::quoted(card.borrowed_source_identity) << ' '
                       << std::quoted(card.borrowed_source_profile_fingerprint) << ' '
                       << card.borrowed_similarity_score << ' '
                       << card.borrowed_confidence << ' '
                       << card.borrowed_evidence_timestamp_unix_seconds << ' '
                       << card.borrowed_evidence_age_seconds << '\n';
            }
            for (std::size_t band = 0; band < card.load_history.size(); ++band)
            {
                const auto& job = card.load_history[band];
                if (job.jobs == 0 && job.observations == 0)
                    continue;
                stream << "JOB " << (&card - cards_.data()) << ' ' << band << ' '
                       << job.jobs << ' ' << job.observations << ' '
                       << job.average_speed_loss << '\n';
            }
            for (std::size_t gear = 0; gear < card.gear_performance.size(); ++gear)
            {
                for (std::size_t load = 0; load < card.gear_performance[gear].size(); ++load)
                {
                    for (std::size_t grade = 0; grade < card.gear_performance[gear][load].size(); ++grade)
                    {
                        const auto& performance = card.gear_performance[gear][load][grade];
                        if (performance.samples == 0)
                            continue;
                        stream << "GEAR " << (&card - cards_.data()) << ' '
                               << gear + 1 << ' ' << load << ' ' << grade << ' '
                               << performance.samples << ' '
                               << performance.average_acceleration_mps2 << ' '
                               << performance.average_rpm << ' '
                               << performance.average_speed_mps << ' '
                               << performance.average_throttle << ' '
                               << performance.average_grade_percent << ' '
                               << performance.quality_samples << ' '
                               << performance.quality_mean_acceleration_mps2 << ' '
                               << performance.acceleration_variance << '\n';
                    }
                }
            }
            for (const TruckShiftQuality& quality : card.shift_quality)
            {
                stream << "QUALITY " << (&card - cards_.data()) << ' '
                       << static_cast<int>(quality.purpose) << ' '
                       << quality.from_gear << ' ' << quality.to_gear << ' '
                       << quality.completed << ' ' << quality.poor << ' '
                       << quality.low_rpm << ' ' << quality.high_rpm << ' '
                       << quality.speed_loss << ' '
                       << quality.weak_acceleration << ' '
                       << quality.quick_reversals << ' '
                       << quality.average_score << ' ' << quality.score_m2 << ' '
                       << quality.average_speed_change_mps << ' '
                       << quality.average_minimum_rpm << ' '
                       << quality.average_peak_rpm << ' '
                       << quality.average_rpm_limit << ' '
                       << quality.average_grade_percent << ' '
                       << quality.average_cargo_mass_kg << '\n';
            }
        }
        return stream.good();
    }

    // Export one card using the normal catalogue schema and parser. This
    // snapshot is a standalone archive, not a replacement for the live
    // multi-truck catalogue file.
    bool save_card_to_stream(std::size_t index, std::ostream& stream) const
    {
        if (index >= cards_.size())
            return false;
        TruckKnowledgeCatalog selected_card;
        selected_card.cards_.push_back(cards_[index]);
        return selected_card.save_to_stream(stream);
    }

    bool load_from_stream(std::istream& stream)
    {
        last_load_report_ = {};

        std::string header;
        if (!std::getline(stream, header) ||
            (header != "ECODRIVE_TRUCK_KNOWLEDGE 1" &&
             header != "ECODRIVE_TRUCK_KNOWLEDGE 2" &&
             header != "ECODRIVE_TRUCK_KNOWLEDGE 3" &&
             header != "ECODRIVE_TRUCK_KNOWLEDGE 4" &&
             header != "ECODRIVE_TRUCK_KNOWLEDGE 5"))
            return false;
        last_load_report_.header_valid = true;
        const bool has_gear_performance =
            header == "ECODRIVE_TRUCK_KNOWLEDGE 2" ||
            header == "ECODRIVE_TRUCK_KNOWLEDGE 3" ||
            header == "ECODRIVE_TRUCK_KNOWLEDGE 4" ||
            header == "ECODRIVE_TRUCK_KNOWLEDGE 5";
        const bool has_quality_statistics =
            header == "ECODRIVE_TRUCK_KNOWLEDGE 3" ||
            header == "ECODRIVE_TRUCK_KNOWLEDGE 4" ||
            header == "ECODRIVE_TRUCK_KNOWLEDGE 5";
        const bool has_borrowed_prior_metadata =
            header == "ECODRIVE_TRUCK_KNOWLEDGE 4" ||
            header == "ECODRIVE_TRUCK_KNOWLEDGE 5";
        const bool has_shift_quality =
            header == "ECODRIVE_TRUCK_KNOWLEDGE 5";

        constexpr std::size_t INVALID_CARD_INDEX =
            std::numeric_limits<std::size_t>::max();
        std::vector<TruckKnowledgeCard> loaded;
        // File references use the original CARD-row ordinal. Keep a mapping
        // even for rejected cards so a later valid card's JOB/GEAR rows cannot
        // accidentally attach to the wrong compacted in-memory index.
        std::vector<std::size_t> source_to_loaded;
        std::string line;
        while (std::getline(stream, line))
        {
            if (line.find_first_not_of(" \t\r\n") == std::string::npos)
                continue;

            ++last_load_report_.rows_seen;
            std::istringstream row(line);
            std::string type;
            if (!(row >> type))
            {
                ++last_load_report_.rejected_records;
                continue;
            }

            if (type == "CARD")
            {
                TruckKnowledgeCard card;
                auto& d = card.descriptor;
                std::string trailing;
                std::size_t ratio_count = 0;
                int warmup_complete = 0;
                bool valid =
                    static_cast<bool>(
                        row >> std::quoted(d.identity) >> std::quoted(d.brand) >>
                        std::quoted(d.name) >> d.forward_gears >>
                        d.differential_ratio >> d.rpm_limit >>
                        card.calibrated_wheel_radius >> card.wheel_radius_samples >>
                        card.valid_driving_seconds >> card.accepted_observations >>
                        warmup_complete >> card.last_used_unix_seconds >>
                        ratio_count);

                if (valid)
                {
                    valid =
                        warmup_complete >= 0 && warmup_complete <= 1 &&
                        ratio_count <= 32 &&
                        ratio_count <= static_cast<std::size_t>(
                            std::max(0, d.forward_gears)) &&
                        !d.identity.empty() &&
                        d.forward_gears >= 1 && d.forward_gears <= 32 &&
                        std::isfinite(d.differential_ratio) &&
                        d.differential_ratio >= 0.0f &&
                        d.differential_ratio <= 20.0f &&
                        (d.differential_ratio == 0.0f ||
                         d.differential_ratio > 0.01f) &&
                        std::isfinite(d.rpm_limit) &&
                        d.rpm_limit >= 500.0f && d.rpm_limit <= 20000.0f &&
                        (card.wheel_radius_samples == 0
                            ? card.calibrated_wheel_radius == 0.0f
                            : std::isfinite(card.calibrated_wheel_radius) &&
                              card.calibrated_wheel_radius >= 0.35f &&
                              card.calibrated_wheel_radius <= 0.70f);
                }

                card.warmup_complete = warmup_complete != 0;
                // In schema v1 this counter represented adaptive shift outcomes.
                // Schema v2 uses it for steady-gear samples, so do not treat old
                // cruise-shift counts as evidence for the new warm-up requirement.
                if (!has_gear_performance)
                    card.accepted_observations = 0;

                for (std::size_t i = 0; valid && i < ratio_count; ++i)
                {
                    float ratio = 0.0f;
                    if (!(row >> ratio) || !std::isfinite(ratio) ||
                        ratio < 0.0f || ratio > 30.0f ||
                        (ratio > 0.0f && ratio <= 0.001f))
                    {
                        valid = false;
                        break;
                    }
                    d.forward_ratios.push_back(ratio);
                }

                if (valid && (row >> trailing))
                    valid = false;
                if (valid && !valid_descriptor(d))
                    valid = false;

                if (valid && std::any_of(
                    loaded.begin(), loaded.end(),
                    [&d](const TruckKnowledgeCard& existing)
                    {
                        return existing.descriptor.identity == d.identity &&
                               compare(existing.descriptor, d) ==
                                   TruckKnowledgeMatch::exact;
                    }))
                    valid = false;

                if (!valid)
                {
                    source_to_loaded.push_back(INVALID_CARD_INDEX);
                    ++last_load_report_.rejected_records;
                    continue;
                }

                source_to_loaded.push_back(loaded.size());
                loaded.push_back(std::move(card));
                ++last_load_report_.retained_records;
            }
            else if (type == "JOB")
            {
                std::size_t source_card_index = 0;
                if (!(row >> source_card_index))
                {
                    ++last_load_report_.rejected_records;
                    continue;
                }
                if (source_card_index >= source_to_loaded.size() ||
                    source_to_loaded[source_card_index] == INVALID_CARD_INDEX)
                {
                    ++last_load_report_.rejected_records;
                    ++last_load_report_.skipped_dependent_records;
                    continue;
                }

                std::string trailing;
                std::size_t band = 0;
                TruckJobKnowledge job;
                const bool valid =
                    static_cast<bool>(
                        row >> band >> job.jobs >> job.observations >>
                        job.average_speed_loss) &&
                    band < 6 &&
                    (job.jobs != 0 || job.observations != 0) &&
                    !(job.observations == 0 &&
                      job.average_speed_loss != 0.0f) &&
                    std::isfinite(job.average_speed_loss) &&
                    job.average_speed_loss >= 0.0f &&
                    job.average_speed_loss <= 200.0f &&
                    !(row >> trailing);
                if (!valid)
                {
                    ++last_load_report_.rejected_records;
                    continue;
                }

                TruckKnowledgeCard& card =
                    loaded[source_to_loaded[source_card_index]];
                if (card.load_history[band].jobs != 0 ||
                    card.load_history[band].observations != 0)
                {
                    ++last_load_report_.rejected_records;
                    continue;
                }

                card.load_history[band] = job;
                ++last_load_report_.retained_records;
            }
            else if (type == "PRIOR" && has_borrowed_prior_metadata)
            {
                std::size_t source_card_index = 0;
                if (!(row >> source_card_index))
                {
                    ++last_load_report_.rejected_records;
                    continue;
                }
                if (source_card_index >= source_to_loaded.size() ||
                    source_to_loaded[source_card_index] == INVALID_CARD_INDEX)
                {
                    ++last_load_report_.rejected_records;
                    ++last_load_report_.skipped_dependent_records;
                    continue;
                }

                std::string source_identity;
                std::string source_profile_fingerprint;
                std::string trailing;
                float similarity_score = 0.0f;
                float confidence = 0.0f;
                std::uint64_t evidence_timestamp = 0;
                std::uint64_t evidence_age = 0;
                const bool valid =
                    static_cast<bool>(
                        row >> std::quoted(source_identity) >>
                        std::quoted(source_profile_fingerprint) >>
                        similarity_score >> confidence >> evidence_timestamp >>
                        evidence_age) &&
                    !source_identity.empty() &&
                    !source_profile_fingerprint.empty() &&
                    source_profile_fingerprint.size() <= 4096 &&
                    std::isfinite(similarity_score) &&
                    similarity_score >= 0.0f && similarity_score <= 1.0f &&
                    std::isfinite(confidence) &&
                    confidence > 0.0f && confidence <= 1.0f &&
                    evidence_timestamp > 0 &&
                    !(row >> trailing);

                if (!valid)
                {
                    ++last_load_report_.rejected_records;
                    continue;
                }

                TruckKnowledgeCard& card =
                    loaded[source_to_loaded[source_card_index]];
                if (!card.borrowed_source_identity.empty())
                {
                    ++last_load_report_.rejected_records;
                    continue;
                }

                card.borrowed_source_identity = std::move(source_identity);
                card.borrowed_source_profile_fingerprint =
                    std::move(source_profile_fingerprint);
                card.borrowed_similarity_score = similarity_score;
                card.borrowed_confidence = confidence;
                card.borrowed_evidence_timestamp_unix_seconds =
                    evidence_timestamp;
                card.borrowed_evidence_age_seconds = evidence_age;
                ++last_load_report_.retained_records;
            }
            else if (type == "GEAR" && has_gear_performance)
            {
                std::size_t source_card_index = 0;
                if (!(row >> source_card_index))
                {
                    ++last_load_report_.rejected_records;
                    continue;
                }
                if (source_card_index >= source_to_loaded.size() ||
                    source_to_loaded[source_card_index] == INVALID_CARD_INDEX)
                {
                    ++last_load_report_.rejected_records;
                    ++last_load_report_.skipped_dependent_records;
                    continue;
                }

                std::string trailing;
                std::size_t gear = 0;
                std::size_t load = 0;
                std::size_t grade = 0;
                TruckGearPerformance performance;
                const std::size_t loaded_card_index =
                    source_to_loaded[source_card_index];
                const bool valid =
                    static_cast<bool>(
                        row >> gear >> load >> grade >> performance.samples >>
                        performance.average_acceleration_mps2 >>
                        performance.average_rpm >> performance.average_speed_mps >>
                        performance.average_throttle >>
                        performance.average_grade_percent) &&
                    (!has_quality_statistics ||
                     static_cast<bool>(
                         row >> performance.quality_samples >>
                         performance.quality_mean_acceleration_mps2 >>
                         performance.acceleration_variance)) &&
                    gear >= 1 &&
                    gear <= static_cast<std::size_t>(
                        loaded[loaded_card_index].descriptor.forward_gears) &&
                    load < 6 && grade < 3 &&
                    performance.samples > 0 &&
                    performance.samples <= 1000000 &&
                    std::isfinite(performance.average_acceleration_mps2) &&
                    std::fabs(performance.average_acceleration_mps2) <= 30.0f &&
                    std::isfinite(performance.average_rpm) &&
                    performance.average_rpm >= 0.0f &&
                    performance.average_rpm <= 20000.0f &&
                    std::isfinite(performance.average_speed_mps) &&
                    performance.average_speed_mps >= 0.0f &&
                    performance.average_speed_mps <= 200.0f &&
                    std::isfinite(performance.average_throttle) &&
                    performance.average_throttle >= 0.0f &&
                    performance.average_throttle <= 1.0f &&
                    std::isfinite(performance.average_grade_percent) &&
                    performance.average_grade_percent >= -100.0f &&
                    performance.average_grade_percent <= 100.0f &&
                    performance.quality_samples <= performance.samples &&
                    std::isfinite(performance.quality_mean_acceleration_mps2) &&
                    std::fabs(performance.quality_mean_acceleration_mps2) <= 8.0f &&
                    std::isfinite(performance.acceleration_variance) &&
                    performance.acceleration_variance >= 0.0f &&
                    performance.acceleration_variance <= 64.0f &&
                    (performance.quality_samples != 0 ||
                     (performance.quality_mean_acceleration_mps2 == 0.0f &&
                      performance.acceleration_variance == 0.0f)) &&
                    !(row >> trailing);
                if (!valid)
                {
                    ++last_load_report_.rejected_records;
                    continue;
                }

                auto& existing =
                    loaded[loaded_card_index]
                        .gear_performance[gear - 1][load][grade];
                if (existing.samples != 0)
                {
                    ++last_load_report_.rejected_records;
                    continue;
                }

                existing = performance;
                ++last_load_report_.retained_records;
            }
            else if (type == "QUALITY" && has_shift_quality)
            {
                std::size_t source_card_index = 0;
                if (!(row >> source_card_index))
                {
                    ++last_load_report_.rejected_records;
                    continue;
                }
                if (source_card_index >= source_to_loaded.size() ||
                    source_to_loaded[source_card_index] == INVALID_CARD_INDEX)
                {
                    ++last_load_report_.rejected_records;
                    ++last_load_report_.skipped_dependent_records;
                    continue;
                }

                int purpose_value = 0;
                TruckShiftQuality quality;
                std::string trailing;
                const bool valid =
                    static_cast<bool>(
                        row >> purpose_value >> quality.from_gear >>
                        quality.to_gear >> quality.completed >> quality.poor >>
                        quality.low_rpm >> quality.high_rpm >>
                        quality.speed_loss >> quality.weak_acceleration >>
                        quality.quick_reversals >> quality.average_score >>
                        quality.score_m2 >> quality.average_speed_change_mps >>
                        quality.average_minimum_rpm >> quality.average_peak_rpm >>
                        quality.average_rpm_limit >> quality.average_grade_percent >>
                        quality.average_cargo_mass_kg) &&
                    purpose_value >= static_cast<int>(ShiftPurpose::automatic) &&
                    purpose_value <= static_cast<int>(ShiftPurpose::coast_downshift) &&
                    ShiftQualityEvaluator::supports(
                        static_cast<ShiftPurpose>(purpose_value)) &&
                    quality.from_gear >= 1 &&
                    quality.from_gear <= loaded[source_to_loaded[source_card_index]]
                        .descriptor.forward_gears &&
                    quality.to_gear >= 1 &&
                    quality.to_gear <= loaded[source_to_loaded[source_card_index]]
                        .descriptor.forward_gears &&
                    quality.from_gear != quality.to_gear &&
                    quality.completed > 0 && quality.completed <= 1000000 &&
                    quality.poor <= quality.completed &&
                    quality.low_rpm <= quality.completed &&
                    quality.high_rpm <= quality.completed &&
                    quality.speed_loss <= quality.completed &&
                    quality.weak_acceleration <= quality.completed &&
                    quality.quick_reversals <= quality.completed &&
                    std::isfinite(quality.average_score) &&
                    quality.average_score >= 0.0 && quality.average_score <= 100.0 &&
                    std::isfinite(quality.score_m2) &&
                    quality.score_m2 >= 0.0 &&
                    quality.score_m2 <=
                        static_cast<double>(quality.completed) * 2500.0 + 1.0 &&
                    std::isfinite(quality.average_speed_change_mps) &&
                    std::fabs(quality.average_speed_change_mps) <= 200.0 &&
                    std::isfinite(quality.average_minimum_rpm) &&
                    quality.average_minimum_rpm >= 0.0 &&
                    quality.average_minimum_rpm <= 20000.0 &&
                    std::isfinite(quality.average_peak_rpm) &&
                    quality.average_peak_rpm >= quality.average_minimum_rpm &&
                    quality.average_peak_rpm <= 20000.0 &&
                    std::isfinite(quality.average_rpm_limit) &&
                    quality.average_rpm_limit >= 500.0 &&
                    quality.average_rpm_limit <= 20000.0 &&
                    quality.average_peak_rpm <= quality.average_rpm_limit + 1.0 &&
                    std::isfinite(quality.average_grade_percent) &&
                    std::fabs(quality.average_grade_percent) <= 25.0 &&
                    std::isfinite(quality.average_cargo_mass_kg) &&
                    quality.average_cargo_mass_kg >= 0.0 &&
                    quality.average_cargo_mass_kg <= 1000000.0 &&
                    !(row >> trailing);

                if (!valid)
                {
                    ++last_load_report_.rejected_records;
                    continue;
                }

                quality.purpose = static_cast<ShiftPurpose>(purpose_value);
                TruckKnowledgeCard& card =
                    loaded[source_to_loaded[source_card_index]];
                const bool duplicate = std::any_of(
                    card.shift_quality.begin(), card.shift_quality.end(),
                    [&quality](const TruckShiftQuality& existing)
                    {
                        return existing.purpose == quality.purpose &&
                               existing.from_gear == quality.from_gear &&
                               existing.to_gear == quality.to_gear;
                    });
                if (duplicate)
                {
                    ++last_load_report_.rejected_records;
                    continue;
                }

                card.shift_quality.push_back(quality);
                ++last_load_report_.retained_records;
            }
            else
            {
                // Unknown row types (and GEAR rows in schema v1) are
                // independent records: skip them without losing valid cards.
                ++last_load_report_.rejected_records;
            }
        }

        if (stream.bad())
        {
            last_load_report_.stream_error = true;
            return false;
        }

        // A header-only file is a valid empty snapshot. A file containing
        // records but no valid record is not: preserve the caller's catalogue
        // rather than replacing it with an empty state after broad corruption.
        if (last_load_report_.rows_seen > 0 &&
            last_load_report_.retained_records == 0)
            return false;

        cards_ = std::move(loaded);
        return true;
    }

    static constexpr std::size_t invalid_index()
    {
        return std::numeric_limits<std::size_t>::max();
    }

private:
    PersistenceLoadReport last_load_report_{};

    static std::uint64_t saturating_add(
        std::uint64_t left, std::uint64_t right)
    {
        return right > std::numeric_limits<std::uint64_t>::max() - left
            ? std::numeric_limits<std::uint64_t>::max()
            : left + right;
    }

    std::vector<TruckKnowledgeCard> cards_;
};

} // namespace ecodrive
