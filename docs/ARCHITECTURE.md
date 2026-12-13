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
   - The plugin subscribes to RPM, speed, effective and physical throttle, brake, gear, clutch, cruise, fuel, world placement/pitch, truck/job configuration, and selected navigation/braking channels.
   - Frequently sampled scalar channels are stored in atomics. The richer powertrain context is protected by a mutex.
   - The frame-end callback is the main update loop. It computes speed change, detects engine state and driver intent, updates the controllers, confirms shifts, and produces periodic reports.

### Telemetry safety and graceful degradation

The controller requires fresh (within the two-second telemetry freshness window) per-frame samples for engine RPM, road speed, effective engine throttle, service-brake input, selected gear, and effective clutch. If any of these values is absent or stale, queued control input is cancelled and automatic shifting pauses. The clutch channel is explicitly subscribed with `SCS_TELEMETRY_CHANNEL_FLAG_each_frame`: an old released-clutch sample must not authorize a shift if the clutch state is no longer being reported.

The separate physical-pedal throttle channel (`truck.input.throttle`) is optional. When it is fresh, it is used to distinguish the driver's foot from cruise-control torque demand. If it is unavailable or stale, ordinary shifting can continue using effective throttle as a conservative fallback. Cruise neutral sailing is disabled in that condition because EcoDrive cannot prove that the physical pedal is released. Once physical-throttle samples return, the normal cruise-sailing decision becomes available again. Cruise, fuel, navigation/placement, motor-brake, retarder and speed-limit channels are optional; their dependent features degrade without disabling core shifting.

3. **Decision/state logic**
   - `Shifter` evaluates RPM, throttle, speed trend, brake state, cargo and grade biases, cruise state, and gear limits.
   - `CoastingController` schedules cruise-triggered neutral sailing while the saved cruise set speed is above the rolling truck speed; it re-engages a speed-matched gear near the target and retains in-gear downshifts for non-cruise coasting.
   - `AdaptiveLearner` records cruise-economy shift outcomes, adjusts the RPM floor, and persists learned buckets by truck and transmission configuration.
   - `TripTracker` maintains separate job and plugin-session totals for distance, drive/coast time, fuel, RPM, and shift counts.

4. **Input delivery — `input_device.cpp`**
   - Controllers enqueue semantic commands rather than directly changing the game state.
   - The SCS input callback emits a button press and holds it until the first callback of the following game frame emits the release. Further polling in the same frame returns `SCS_RESULT_not_found`.
   - Multi-gear requests are not queued as blind input bursts. The shifter emits one `gearup` or `geardown` press, waits for `truck.engine.gear` to confirm that change, then queues the next step toward the selected destination. A missing acknowledgement times out the current step and cancels any unconsumed gear command. A separate single-step priority slot preserves safe post-neutral cruise recovery while cruise-resume retries are pending. Once telemetry reports a nonzero selected cruise speed, pending resume requests and remaining retries are cancelled; any already-delivered cruise button press is still released on the next input frame.

## Source map

| File | Responsibility |
| --- | --- |
| `plugin.cpp` | SCS plugin lifecycle and exported entry points. |
| `telemetry.h/.cpp` | Channel subscriptions, telemetry snapshots, frame-end orchestration, configuration events, and logs. |
| `input_device.h/.cpp` | Semantic inputs, normal and recovery-priority single-step command queues, clutch state, cancellation, and press/release events. |
| `shifter.h/.cpp` | RPM/load/cruise shift decisions and telemetry-acknowledged multi-step sequencing, confirmation, and timeout handling. |
| `coasting_controller.h/.cpp` | In-gear coasting eligibility, RPM-safe one-step downshifts, neutral recovery, and manual override handling. |
| `adaptive_learner.h/.cpp` | Gear-pair/load/speed-trend observation buckets, cruise RPM-floor adjustment, and versioned persistence. |
| `trip_tracker.h/.cpp` | Runtime efficiency metrics and periodic report formatting. |
| `config.h/.cpp` | Defaults, parser, value clamping, and live reload. |
| `shift_types.h` | `ShiftPurpose` and `PowertrainContext`. |
| `tests/unit_tests.cpp` | Component-level tests for parsing, calculations, state machines, input scheduling, and trip metrics. |

## Powertrain model

`PowertrainContext` contains the truck's forward ratios, differential ratio, wheel radius, RPM limit, detected load, grade estimate, retarder/motor-brake state, and speed limit.

When ratios and differential ratio are available, estimated engine RPM is calculated from road speed, wheel radius, gearbox ratio, and differential ratio. Wheel radius is initially estimated and then slowly calibrated from speed/RPM/ratio samples. Moving neutral recovery selects a ratio-backed gear near 1250 RPM (capped at 1700 RPM) and rejects candidates above the detected engine limit minus a 150 RPM margin. If speed telemetry is invalid, ratios are unavailable, or no ratio-backed gear is safe, recovery is deferred rather than guessing. At or below 2.5 m/s, it uses the configured takeoff gear. After cruise is re-engaged, the next ratio-backed gear is checked at both current road speed and the cruise target speed, with the same engine RPM ceiling and safety margin; if no candidate fits both, EcoDrive holds the current gear rather than issuing a speculative upshift.

Neutral recovery holds the clutch while it advances through one gear at a time. Each step waits for the engine-gear telemetry to confirm the previous step; the clutch is released only after the selected safe target gear is confirmed. A timeout or external gear change aborts recovery and releases the clutch.

Cruise sailing starts only while cruise is engaged, both physical and effective throttle are released, and road speed is clearly above the saved cruise set speed. EcoDrive records the cruise target plus the measured entry gear/RPM/speed before requesting neutral. Since selecting neutral may cancel cruise in SCS, the saved set speed remains authoritative during the sail. Re-engagement begins at 1.0 m/s above the saved target or earlier at the overspeed safety limit. With transmission ratios available, the controller selects a speed-matched gear near 1250 RPM (subject to the 1700 RPM and engine-limit margins); without ratios, it only reuses the measured entry gear if its landing RPM can be estimated safely. The clutch remains held while gear-up pulses are acknowledged one at a time. Cruise is resumed only after safe gear confirmation and only when the cruise session is still requested. If telemetry shows the player cancelled cruise while sailing, forced restoration does not re-enable it even when the truck remains near the saved set speed. Explicitly authorized safety exits may still resume cruise; the retry loop stops as soon as telemetry reports cruise active. The SDK does not expose a distinct player cruise-cancel event. Therefore, a cancellation that occurs after neutral has already disabled cruise cannot be distinguished from that automatic neutral side effect; in that case, the saved cruise set speed remains authoritative for automatic recovery.

The optional grade estimate is derived from the Euler pitch in `truck.world.placement`, converted from SCS turn units to radians and then to slope percentage with `tan(pitch) * 100`. EcoDrive rejects non-finite or implausible pitch samples, clamps the estimate to +/-25%, and applies a 90/10 low-pass filter. The old local-acceleration proxy is not used. Grade-based shift bias remains disabled by default (`grade_detection_enabled=false`) until flat-road acceleration/braking and steady uphill/downhill runs have been compared in-game across representative trucks; vehicle pitch can still reflect suspension movement and other vehicle-attitude changes.

## Persistent truck knowledge and progressive learning

EcoDrive currently stores adaptive shift buckets in a separate file for each exact truck/transmission key. The key includes truck identity, forward-gear count, differential ratio, and the reported forward ratios. These files are loaded when a valid truck configuration callback arrives and saved approximately once per minute, on a truck/configuration switch, and at shutdown. This is an exact-match cache, not yet a searchable truck catalogue: it does not retain a structured copy of the truck configuration, it cannot select a similar profile, and calibrated wheel radius currently remains runtime-only.

The planned truck knowledge base should be a versioned local catalogue (the user-facing concept is a "truck card") with two related record types:

- **Truck/transmission card:** stable identity (SCS truck ID, falling back to brand/model), forward-gear count, exact reported gear ratios, differential ratio, RPM limit, calibrated wheel radius plus sample/confidence count, profile schema version, last-used time, valid driving time, and adaptive shift statistics. SCS-reported ratios and limits remain authoritative; observed values must never overwrite them.
- **Job/load history:** associated with a truck/transmission card and a coarse cargo-mass band. Keep load-sensitive outcomes separate from the base gearbox calibration. At a new job, prefer the exact truck card and cargo band; if absent, use a conservative nearby load band as a low-confidence starting point. Do not mix unrelated cargo histories into the base gearbox profile.

### Training and promotion policy

A genuinely new truck/transmission configuration should enter a provisional learning stage of about three minutes of **valid moving/engaged driving**, not three minutes of wall-clock time. Exclude menus/pauses, standstill, neutral sailing, stale telemetry, braking, gear-change transitions, invalid RPM/speed, and other samples that cannot describe steady powertrain behaviour. Continue collecting observations during this period, but keep the controller on conservative defaults until the minimum training duration and minimum sample counts are met. Time alone must not promote a profile if the observations are poor or too sparse.

An exact existing card should load immediately and should not repeat the full warm-up. A similar card may provide a prior, but it must be marked lower confidence and should receive a short verification period before its learned recommendations are trusted. Similarity must be based on stable identity and validated transmission geometry (gear count, ratio pattern and differential ratio); do not borrow a profile merely because two trucks have the same number of gears. Use exact gear-ratio matches first. If ratios differ materially, only reuse generic engine/truck priors, not gear-specific shift outcomes.

After promotion, update the card incrementally from accepted observations and atomically save the catalogue about once per minute, plus on job start/end, truck/configuration change, and shutdown. Retain the last valid file if serialization or replacement fails. Track sample counts and confidence so one unusual trip cannot rapidly overwrite years of accumulated knowledge. A profile should be easy to inspect, reset, export and back up.

### Job-start lookup

A job callback should trigger a lookup against the current truck card and the cargo-mass band, not reset gearbox knowledge. Job-specific data may bias takeoff/load decisions only when there are enough samples for that load band. The base transmission calibration remains shared across jobs. A new job with no matching history starts with conservative load defaults while adding observations to its own band.

## State and timing considerations

- Channel values such as RPM, speed, throttle, brake, clutch, gear, cruise and fuel are atomic.
- `PowertrainContext` and truck/job configuration are protected by `state_mutex_` when being updated or copied.
- Input requests use atomics for the normal command slot, the single-step recovery-priority slot, frame gates and cruise-resume attempt state. Input event and cancellation paths are serialized; logger access is separately synchronized. Cruise-resume retry delays use a monotonic clock. Gear changes are queued one at a time and the next step waits for engine-gear telemetry acknowledgement.
- Control timers retain their `_updates` config names for backwards compatibility, but thresholds are scaled as 60 Hz-equivalent units using monotonic elapsed frame time. Long frame pauses are capped at 250 ms per update so timers do not all expire immediately when the game resumes.
- RPM, speed, effective throttle, brake, gear and clutch use the SCS `each_frame` channel flag. Physical-pedal throttle is optional, but also requests `each_frame` when registered. The runtime pauses automatic control and cancels queued commands if any required channel has not refreshed for two seconds.
- Adaptive learning advances by elapsed time and is saved periodically, when the detected truck/transmission changes, and during shutdown.
- Burst progress between the starting and requested gear is treated as part of the active shift, not a manual override.
- Shift confirmation is ticked every telemetry frame. Ordinary gear commands and neutral restoration steps have 120-update (2-second) acknowledgement windows. Because multi-step shifts now send one pulse and wait for its gear acknowledgement before queuing the next, extending the per-step window cannot create a burst overshoot. A timeout cancels the outstanding command, and any later gear change is treated as external rather than continuing the expired sequence.

## Current validation priorities

The component suite covers calculations and state transitions, but some behavior can only be confirmed inside ETS2/ATS.

1. Validate telemetry freshness handling and the new timer scaling at different frame rates.
2. Confirm job statistics reset on a new delivery while session totals continue to accumulate.
3. Confirm saved learning is reloaded for the same truck/transmission and stays separate when transmission ratios change.
4. Continue checking grade estimation, safe landing-RPM calculations, brake signals and retarder signals across representative trucks and transmissions.

## Build and CI

The CMake project uses C++17 and builds the `ecodrive` shared library. With `BUILD_TESTING=ON`, it also builds `ecodrive_unit_tests` and registers it with CTest. The Windows GitHub Actions workflow builds Debug and Release, runs CTest in both configurations, and uploads the Release DLL. GitHub Releases are published only from explicit `v*` version tags, so merging a pull request cannot overwrite an existing release tag.

See the root [README](../README.md) for build and installation instructions.
