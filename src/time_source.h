#pragma once

#include <chrono>
#include <cstdint>
#include <memory>

namespace ecodrive
{

// A shared clock boundary for simulation-time replay and deterministic tests.
// Production uses the real steady/system clocks; replay supplies a manually
// advanced implementation so frame timing, retries and learning decay do not
// depend on how quickly the replay process runs.
class TimeSource
{
public:
    virtual ~TimeSource() = default;

    virtual std::chrono::steady_clock::time_point monotonic_now() const = 0;
    virtual std::chrono::system_clock::time_point wall_now() const = 0;
};

class SystemTimeSource final : public TimeSource
{
public:
    std::chrono::steady_clock::time_point monotonic_now() const override
    {
        return std::chrono::steady_clock::now();
    }

    std::chrono::system_clock::time_point wall_now() const override
    {
        return std::chrono::system_clock::now();
    }
};

inline std::shared_ptr<const TimeSource> default_time_source()
{
    static const std::shared_ptr<const TimeSource> source =
        std::make_shared<SystemTimeSource>();
    return source;
}

inline std::int64_t monotonic_time_ns(const TimeSource& source)
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        source.monotonic_now().time_since_epoch()).count();
}

} // namespace ecodrive
