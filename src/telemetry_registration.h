#pragma once

#include "scssdk_telemetry.h"

#include <cstddef>
#include <cstdio>
#include <functional>
#include <vector>

namespace ecodrive
{

struct TelemetryChannelRegistration
{
    const char* name;
    scs_value_type_t type;
    scs_u32_t flags;
    bool required;
};

struct TelemetryEventRegistration
{
    scs_event_t event;
    const char* name;
    bool required;
    scs_telemetry_event_callback_t callback;
};

struct TelemetryRegistrationState
{
    std::vector<TelemetryChannelRegistration> channels;
    std::vector<TelemetryEventRegistration> events;

    bool empty() const
    {
        return channels.empty() && events.empty();
    }

    void unregister_all(
        scs_telemetry_unregister_from_channel_t unregister_channel,
        scs_telemetry_unregister_from_event_t unregister_event,
        const std::function<void(const char*)>& logger)
    {
        if (unregister_event)
        {
            for (auto it = events.rbegin(); it != events.rend(); ++it)
            {
                const scs_result_t result = unregister_event(it->event);
                if (result != SCS_RESULT_ok && logger)
                {
                    char message[220];
                    std::snprintf(
                        message, sizeof(message),
                        "EcoDrive: failed to unregister telemetry event %s (result %d).",
                        it->name, static_cast<int>(result));
                    logger(message);
                }
            }
        }


        if (unregister_channel)
        {
            for (auto it = channels.rbegin(); it != channels.rend(); ++it)
            {
                const scs_result_t result = unregister_channel(
                    it->name, SCS_U32_NIL, it->type);
                if (result != SCS_RESULT_ok && logger)
                {
                    char message[220];
                    std::snprintf(
                        message, sizeof(message),
                        "EcoDrive: failed to unregister telemetry channel %s (result %d).",
                        it->name, static_cast<int>(result));
                    logger(message);
                }
            }
        }

        channels.clear();
        events.clear();
    }
};

inline scs_result_t register_telemetry_callbacks(
    scs_telemetry_register_for_channel_t register_channel,
    scs_telemetry_unregister_from_channel_t unregister_channel,
    scs_telemetry_register_for_event_t register_event,
    scs_telemetry_unregister_from_event_t unregister_event,
    const TelemetryChannelRegistration* channels,
    std::size_t channel_count,
    const TelemetryEventRegistration* events,
    std::size_t event_count,
    scs_telemetry_channel_callback_t channel_callback,
    scs_context_t context,
    TelemetryRegistrationState& state,
    const std::function<void(const char*)>& logger)
{
    if (!register_channel || !unregister_channel ||
        !register_event || !unregister_event ||
        (!channels && channel_count != 0) ||
        (!events && event_count != 0) ||
        !channel_callback)
    {
        return SCS_RESULT_invalid_parameter;
    }

    if (!state.empty())
        return SCS_RESULT_already_registered;

    // Reserve all bookkeeping before making the first SDK call. That way an
    // allocation failure cannot leave a registered callback untracked.
    try
    {
        state.channels.reserve(channel_count);
        state.events.reserve(event_count);
    }
    catch (...)
    {
        return SCS_RESULT_generic_error;
    }

    const auto report_failure =
        [&logger](const char* kind, const char* name, scs_result_t result, bool required)
    {
        if (!logger)
            return;
        char message[240];
        std::snprintf(
            message, sizeof(message),
            "EcoDrive: %s %s registration failed: %s (result %d).",
            required ? "ERROR required telemetry" : "WARNING optional telemetry",
            kind, name, static_cast<int>(result));
        logger(message);
    };

    for (std::size_t i = 0; i < channel_count; ++i)
    {
        const auto& channel = channels[i];
        const scs_result_t result = register_channel(
            channel.name, SCS_U32_NIL, channel.type, channel.flags,
            channel_callback, context);

        if (result == SCS_RESULT_ok)
        {
            state.channels.push_back(channel);
            continue;
        }

        report_failure("channel", channel.name, result, channel.required);
        if (channel.required)
        {
            state.unregister_all(unregister_channel, unregister_event, logger);
            return result;
        }
    }

    for (std::size_t i = 0; i < event_count; ++i)
    {
        const auto& event = events[i];
        if (!event.callback)
        {
            report_failure("event", event.name, SCS_RESULT_invalid_parameter, event.required);
            if (event.required)
            {
                state.unregister_all(unregister_channel, unregister_event, logger);
                return SCS_RESULT_invalid_parameter;
            }
            continue;
        }

        const scs_result_t result = register_event(
            event.event, event.callback, context);

        if (result == SCS_RESULT_ok)
        {
            state.events.push_back(event);
            continue;
        }

        report_failure("event", event.name, result, event.required);
        if (event.required)
        {
            state.unregister_all(unregister_channel, unregister_event, logger);
            return result;
        }
    }

    return SCS_RESULT_ok;
}

} // namespace ecodrive
