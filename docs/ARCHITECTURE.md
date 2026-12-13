# Architecture and developer notes

## Scope

EcoDrive is a native C++17 Windows DLL loaded by the SCS plugin system. It exports the SCS Input API and Telemetry API entry points. The input API supplies a semantic input device; the telemetry API supplies vehicle and job data used by the gearbox controller.

The checked-in build is Windows/MSVC-oriented. The source includes Windows APIs for DLL-path discovery and file timestamps, and the MSVC build uses the `.def` export file.

## Runtime flow

1. **Plugin entry points — `plugin.cpp`**
   - `scs_input_init` validates Input API 1.00 and registers the semantic input device.
   - `scs_telemetry_init` accepts Telemetry API 1.00 or 1.01 and initializes telemetry collection.
   - Shutdown entry points forward to the telemetry subsystem and emit SCS log messages.

2. **Telemetry collection — `telemetry.cpp`**
   - The plugin subscribes to RPM, speed, throttle, brake, gear, clutch, cruise, fuel, acceleration, truck/job configuration, and selected navigation/braking channels.
   - Frequently sampled scalar channels are stored in atomics. The richer powertrain context is protected by a mutex.
   - The frame-end callback is the main update loop. It computes speed change, detects engine state and driver intent, updates the controllers, confirms shifts, and produces periodic reports.

3. **Decision/state logic**
   - `Shifter` evaluates RPM, throttle, speed trend, brake state, cargo and grade biases, cruise state, and gear limits.
   - `CoastingController` decides when neutral coasting may begin and manages restoration.
   - `AdaptiveLearner` records cruise-economy shift outcomes and adjusts the RPM floor.
   - `TripTracker` accumulates distance, drive/coast time, fuel, RPM, and shift counts.

4. **Input delivery — `input_device.cpp`**
   - Controllers enqueue semantic commands rather than directly changing the game state.
   - The SCS input callback emits a button press and a release on the next callback.
   - Gear bursts are delivered as repeated press/release pairs. Cruise resume has a delayed retry sequence to avoid colliding with the final restoration gear pulse.

## Source map

| File | Responsibility |
| --- | --- |
| `plugin.cpp` | SCS plugin lifecycle and exported entry points. |
| `telemetry.h/.cpp` | Channel subscriptions, telemetry snapshots, frame-end orchestration, configuration events, and logs. |
| `input_device.h/.cpp` | Semantic inputs, command queue, burst queue, clutch state, and press/release events. |
| `shifter.h/.cpp` | RPM/load/cruise shift decisions and confirmation/timeout handling. |
| `coasting_controller.h/.cpp` | Neutral entry, speed-matched gear selection, restoration, and manual override handling. |
| `adaptive_learner.h/.cpp` | Gear-pair/load/speed-trend observation buckets and cruise RPM-floor adjustment. |
| `trip_tracker.h/.cpp` | Runtime efficiency metrics and periodic report formatting. |
| `config.h/.cpp` | Defaults, parser, value clamping, and live reload. |
| `shift_types.h` | `ShiftPurpose` and `PowertrainContext`. |

## Powertrain model

`PowertrainContext` contains the truck's forward ratios, differential ratio, wheel radius, RPM limit, detected load, grade estimate, retarder/motor-brake state, speed limit, and average fuel consumption.

When ratios and differential ratio are available, estimated engine RPM is calculated from road speed, wheel radius, gearbox ratio, and differential ratio. Wheel radius is initially estimated and then slowly calibrated from speed/RPM/ratio samples. If exact ratios are unavailable, coasting restoration falls back to a coarse speed-to-gear estimate.

The grade estimate is currently filtered from the Z component of `truck.local.acceleration.linear`. This is a useful input to investigate, but its relationship to road pitch should be validated in-game before treating it as a dependable gradient sensor.

## State and timing considerations

- Channel values such as RPM, speed, throttle, brake, clutch, gear, cruise and fuel are atomic.
- `PowertrainContext` and truck/job configuration are protected by `state_mutex_` when being updated or copied.
- Input requests use atomics for command and burst queues. Some input-callback bookkeeping counters are ordinary fields; confirm the SCS callback threading guarantees or protect all state that can be accessed by both telemetry and input callback threads.
- Several debounce, cooldown and grace periods are expressed in update counts. Their real-world duration changes with the callback rate. Prefer elapsed-time durations derived from a monotonic clock for behavior that should remain stable across frame rates.
- The telemetry frame-end callback currently calls `AdaptiveLearner::on_speed_update` directly, while `Shifter::on_speed_sample` also calls it. This means a pending observation can advance twice per frame. Keep the observation update in one place.

## Current review findings

The following are implementation findings, not claims about intended behavior.

### High-priority correctness work

1. **Duplicate adaptive observation updates.** Consolidate `on_speed_update` to one call per telemetry sample/frame.
2. **Cruise failed-gear blocking is incomplete.** The shifter records a rejected cruise upshift and starts a block counter, but the economy-shift eligibility check does not consult the recorded blocked gear. The per-gear upshift-block array is read but is not populated by the current code path.
3. **Several configuration switches are inactive.** `downshift_rpm`, `multi_upshift_enabled`, `multi_upshift_max_gear`, `brake_downshift_enabled`, and `retarder_downshift_enabled` are not consumed by the active shifter logic. `speed_limit_awareness_enabled` is also not checked, although speed-limit holding is applied unconditionally when data is available. See the [configuration reference](CONFIGURATION.md).
4. **Audit input callback threading.** `InputDevice::request_command` reads `cruise_resume_attempts_left_`, while the input event handler updates it. If these methods can run concurrently, this is a data race. The same audit should cover all non-atomic input callback state.

### Other issues and cleanup

- `TripTracker` reports cumulative plugin-session metrics. It is not reset at job boundaries or after each periodic report, so the name "trip" can be misleading.
- `on_speed_sample` in `CoastingController` is currently a no-op; `low_speed_updates_` is not used.
- Some shifter constants and state fields are not currently connected to an active decision path. Remove dead state or complete the intended feature so it is easier to reason about the gearbox.
- The configuration parser silently ignores malformed values and unknown keys. Add line-numbered warnings and tests for parsing/clamping.
- File logging is opened during telemetry initialization. Re-enabling logging after starting with both logging modes disabled does not currently reopen the file.
- The input layer writes diagnostic messages with `std::printf`; route diagnostics through the SCS logger or a controlled debug logger.
- The repository currently has no automated unit tests. The CI workflow compiles Debug and Release but does not execute tests.

## Suggested development order

1. Fix correctness and state-ownership issues before adding more shift strategies.
2. Add a deterministic test seam: feed synthetic telemetry samples into the controllers and assert requested gear, shift purpose, neutral/coasting state, and timeout behavior.
3. Convert update-count timers to elapsed-time timers (or document and calibrate them explicitly).
4. Decide which declared settings are supported now. Either implement them end-to-end or remove them until they are functional.
5. Separate session, job, and trip metrics; define exactly when each counter resets.
6. Only then add persistent per-truck learning, more braking strategies, or a live status interface.

## Build and CI

The CMake project uses C++17 and builds the `ecodrive` shared library. The Windows GitHub Actions workflow builds Debug and Release with the x64 Visual Studio generator and uploads the Release DLL. There is currently no CTest target or unit-test project.

See the root [README](../README.md) for build and installation instructions.
