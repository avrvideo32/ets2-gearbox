#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <istream>
#include <limits>
#include <ostream>
#include <sstream>
#include <string>
#include <utility>
#include <vector>
#include "learning_storage.h"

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
    float average_speed_loss = 0.0f;
};

struct TruckGearPerformance
{
    std::uint64_t samples = 0;
    float average_acceleration_mps2 = 0.0f;
    float average_rpm = 0.0f;
    float average_speed_mps = 0.0f;
    float average_throttle = 0.0f;
    float average_grade_percent = 0.0f;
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
    std::array<TruckJobKnowledge, 6> load_history{};
    // Per-gear empirical behavior, separated by cargo and road-grade bands.
    // Grade bands: 0 downhill (< -1%), 1 approximately level, 2 uphill (> 1%).
    std::array<std::array<std::array<TruckGearPerformance, 3>, 6>, 32>
        gear_performance{};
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
};

// A small, versioned, deterministic catalogue. It deliberately refuses to
// transfer gear-specific knowledge between different transmission geometry.
class TruckKnowledgeCatalog
{
public:
    static constexpr unsigned SCHEMA_VERSION = 2;
    // Five minutes of reliable in-gear driving, plus at least 30 steady-gear samples.
    static constexpr std::uint64_t NEW_TRUCK_TRAINING_SECONDS = 300;
    static constexpr std::uint64_t NEW_TRUCK_MIN_OBSERVATIONS = 30;

    const std::vector<TruckKnowledgeCard>& cards() const { return cards_; }
    std::vector<TruckKnowledgeCard>& cards() { return cards_; }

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
        card.calibrated_wheel_radius = card.wheel_radius_samples == 0
            ? radius
            : static_cast<float>(
                (card.calibrated_wheel_radius * card.wheel_radius_samples +
                 radius * accepted) / total);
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
            : static_cast<float>(
                (static_cast<double>(job.average_speed_loss) * old_count +
                 static_cast<double>(speed_loss) * accepted) / new_count);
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
            std::fabs(acceleration_mps2) > 30.0f ||
            !std::isfinite(rpm) || rpm < 0.0f || rpm > 20000.0f ||
            !std::isfinite(speed_mps) || speed_mps < 0.0f || speed_mps > 200.0f ||
            !std::isfinite(throttle) || throttle < 0.0f || throttle > 1.0f ||
            !std::isfinite(grade_percent) || grade_percent < -100.0f ||
            grade_percent > 100.0f)
            return false;

        const std::size_t load = load_band(cargo_mass_kg);
        const std::size_t grade = grade_percent < -1.0f ? 0u
            : (grade_percent > 1.0f ? 2u : 1u);
        TruckGearPerformance& performance =
            cards_[index].gear_performance[static_cast<std::size_t>(gear - 1)][load][grade];
        if (performance.samples >= 1000000)
        {
            performance.average_acceleration_mps2 =
                performance.average_acceleration_mps2 * 0.98f + acceleration_mps2 * 0.02f;
            performance.average_rpm = performance.average_rpm * 0.98f + rpm * 0.02f;
            performance.average_speed_mps = performance.average_speed_mps * 0.98f + speed_mps * 0.02f;
            performance.average_throttle = performance.average_throttle * 0.98f + throttle * 0.02f;
            performance.average_grade_percent = performance.average_grade_percent * 0.98f + grade_percent * 0.02f;
            return true;
        }

        const float next_count = static_cast<float>(performance.samples + 1);
        const auto update = [next_count](float& average, float sample)
        {
            average += (sample - average) / next_count;
        };
        update(performance.average_acceleration_mps2, acceleration_mps2);
        update(performance.average_rpm, rpm);
        update(performance.average_speed_mps, speed_mps);
        update(performance.average_throttle, throttle);
        update(performance.average_grade_percent, grade_percent);
        ++performance.samples;
        return true;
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

    const PersistenceLoadReport& last_load_report() const
    {
        return last_load_report_;
    }

    bool save_to_stream(std::ostream& stream) const
    {
        stream << "ECODRIVE_TRUCK_KNOWLEDGE " << SCHEMA_VERSION << '\n';
        stream << std::setprecision(9);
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
                               << performance.average_grade_percent << '\n';
                    }
                }
            }
        }
        return stream.good();
    }

    bool load_from_stream(std::istream& stream)
    {
        last_load_report_ = {};

        std::string header;
        if (!std::getline(stream, header) ||
            (header != "ECODRIVE_TRUCK_KNOWLEDGE 1" &&
             header != "ECODRIVE_TRUCK_KNOWLEDGE 2"))
            return false;
        last_load_report_.header_valid = true;
        const bool has_gear_performance =
            header == "ECODRIVE_TRUCK_KNOWLEDGE 2";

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
