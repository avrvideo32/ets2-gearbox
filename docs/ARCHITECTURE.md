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
   - Gear bursts are delivered as repeated press/release pairs, with at most one press per game frame. The callback uses `SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame` to defer the next pulse until the next frame. This is necessarily a sequence through intermediate gears: the semantic SCS input API exposes `gearup`/`geardown` actions, not a direct gear-number setter. Cruise resume has a delayed retry sequence to avoid colliding with the final restoration gear pulse.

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
| `tests/unit_tests.cpp` | Component-level tests for parsing, calculations, state machines, input scheduling, and trip metrics. |

## Powertrain model

`PowertrainContext` contains the truck's forward ratios, differential ratio, wheel radius, RPM limit, detected load, grade estimate, retarder/motor-brake state, speed limit, and average fuel consumption.

When ratios and differential ratio are available, estimated engine RPM is calculated from road speed, wheel radius, gearbox ratio, and differential ratio. Wheel radius is initially estimated and then slowly calibrated from speed/RPM/ratio samples. If exact ratios are unavailable, coasting restoration falls back to a coarse speed-to-gear estimate.

The grade estimate is currently filtered from the Z component of `truck.local.acceleration.linear`. This is a useful input to investigate, but its relationship to road pitch should be validated in-game before treating it as a dependable gradient sensor.

## State and timing considerations

- Channel values such as RPM, speed, throttle, brake, clutch, gear, cruise and fuel are atomic.
- `PowertrainContext` and truck/job configuration are protected by `state_mutex_` when being updated or copied.
- Input requests use atomics for command, burst, frame-gate, and shared cruise-resume attempt state. Release bookkeeping and retry timers are owned by the SCS input callback.
- Several debounce, cooldown and grace periods are expressed in update counts. Their real-world duration changes with the callback rate. Prefer elapsed-time durations derived from a monotonic clock for behavior that should remain stable across frame rates.
- Adaptive learning advances once per telemetry sample in `Shifter::on_speed_sample`.
- Burst progress between the starting and requested gear is treated as part of the active shift, not a manual override.
- Shift confirmation is ticked every telemetry frame so commands ignored by the game eventually time out. The timeout is longer than the maximum supported gear burst.

## Current review findings

The following are implementation findings, not claims about intended behavior.

### High-priority correctness work

1. **Validate multi-gear pacing in-game.** The implementation now paces pulses by the SDK's first-in-frame flag and recognizes intermediate gear changes. Confirm behavior in ETS2/ATS with different frame rates, transmissions, and gear counts.
2. **Validate downshift landing RPM.** Exact ratio data is used when available; the no-ratio fallback is deliberately limited to one gear. Check representative trucks and engine RPM limits before tuning defaults.
3. **Confirm brake/retarder signal semantics.** Brake, retarder and motor-brake telemetry may vary across game versions and vehicle configurations. Verify that each signal reflects the expected driver control in-game.

### Other issues and cleanup

- `TripTracker` reports cumulative plugin-session metrics. It is not reset at job boundaries or after each periodic report, so the name "trip" can be misleading.
- `on_speed_sample` in `CoastingController` is currently a no-op; `low_speed_updates_` is not used.
- Some shifter constants and state fields are not currently connected to an active decision path. Remove dead state or complete the intended feature so it is easier to reason about the gearbox.
- The configuration parser intentionally preserves defaults when a value is malformed and ignores unknown keys. It now has stream-based tests for parsing, precedence, malformed values, and clamping; line-numbered diagnostics remain a possible improvement.
- File logging is opened during telemetry initialization. Re-enabling logging after starting with both logging modes disabled does not currently reopen the file.
- The input layer still writes cruise-resume diagnostics with `std::printf`; route diagnostics through the SCS logger or a controlled debug logger.
- Component tests cannot validate actual SCS telemetry delivery or ETS2/ATS transmission behavior; keep a repeatable in-game test checklist alongside the automated suite.

## Suggested development order

1. Expand tests with telemetry traces captured from actual trucks and transmission types; keep game-dependent tests separate from component tests.
2. Convert update-count timers to elapsed-time timers (or document and calibrate them explicitly).
3. Separate session, job, and trip metrics; define exactly when each counter resets.
4. Persist adaptive learning per truck, with versioning and reset controls.
5. Validate grade estimation and safe landing-RPM calculations across representative trucks and transmissions.

## Build and CI

The CMake project uses C++17 and builds the `ecodrive` shared library. With `BUILD_TESTING=ON`, it also builds `ecodrive_unit_tests` and registers it with CTest. The Windows GitHub Actions workflow builds Debug and Release, runs CTest in both configurations, and uploads the Release DLL. GitHub Releases are published only from explicit `v*` version tags, so merging a pull request cannot overwrite an existing release tag.

See the root [README](../README.md) for build and installation instructions.
