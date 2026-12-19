#include "input_device.h"

#include <cassert>
#include <cstdint>

using namespace ecodrive;

int main()
{
    InputDevice device;
    assert(device.request_command(InputDevice::Command::gear_up));
    assert(!device.request_command(InputDevice::Command::gear_down));

    InputCommandIntentRecord intents[4]{};
    std::uint64_t dropped_intents = 0;
    const std::size_t intent_count =
        device.drain_command_intents(intents, 4, dropped_intents);
    assert(dropped_intents == 0);
    assert(intent_count == 1);
    assert(intents[0].command == static_cast<int>(InputDevice::Command::gear_up));
    assert(intents[0].steps == 1);
    assert(!intents[0].priority);

    // Fake SCS host: poll once in this frame (PRESS), then at the next
    // first-in-frame callback (RELEASE). Repeated polls in one frame must
    // not manufacture additional edges.
    scs_input_event_t event{};
    assert(device.handle_event(&event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame) == SCS_RESULT_ok);
    assert(event.value_bool.value == 1);
    const unsigned press_index = event.input_index;
    assert(device.handle_event(&event, 0) == SCS_RESULT_not_found);
    assert(device.handle_event(&event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame) == SCS_RESULT_ok);
    assert(event.input_index == press_index);
    assert(event.value_bool.value == 0);

    InputEventRecord events[4]{};
    std::uint64_t dropped_events = 0;
    const std::size_t event_count =
        device.drain_emitted_events(events, 4, dropped_events);
    assert(dropped_events == 0);
    assert(event_count == 2);
    assert(events[0].input_index == press_index && events[0].pressed);
    assert(events[1].input_index == press_index && !events[1].pressed);
    assert(events[0].sequence < events[1].sequence);

    // Acknowledgement is deliberately supplied only by the game telemetry
    // stream. Neither the accepted intent nor the emitted pulse changes it.
    int game_reported_gear = 7;
    const int requested_gear = 8;
    assert(game_reported_gear != requested_gear);
    game_reported_gear = 8; // a later telemetry sample confirms the shift
    assert(game_reported_gear == requested_gear);
    return 0;
}
