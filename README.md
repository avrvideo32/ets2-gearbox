# EcoDrive

[![Build](https://github.com/avrvideo32/ets2-gearbox/actions/workflows/build.yml/badge.svg?branch=main)](https://github.com/avrvideo32/ets2-gearbox/actions/workflows/build.yml)

EcoDrive is a Windows plugin for the SCS telemetry and input APIs used by **Euro Truck Simulator 2** and **American Truck Simulator**. It provides an economy-oriented automatic gearbox with controlled in-gear coasting downshifts and cruise-control shifting, basic load/grade awareness, adaptive shift observations, and driving-efficiency summaries.

> **Work in progress:** shifting behavior depends on game telemetry and truck transmission data. The features below compile in CI, but must still be validated in-game across different trucks and transmissions.

## Current capabilities

- **Automatic upshifting** using engine RPM, throttle, gear limits, and a shift cooldown.
- **Automatic low-RPM downshifts** after sustained power demand at or below the configured `downshift_rpm` threshold.
- **Load and hill-climb downshifts** when the truck is under sustained throttle at low RPM and losing speed.
- **Brake downshifts** after a stable brake input, using the current road speed to select a lower gear without exceeding the engine RPM safety ceiling.
- **Retarder/engine-brake downshifts** when the retarder or motor brake is active, with a higher target landing RPM for engine braking.
- **Cruise-economy upshifts** that try to keep engine speed in an economy band while maintaining speed. When next-gear ratio data are available, predicted landing RPM must meet the adaptive floor. Upshifts normally wait until road speed is within 0.5 m/s of the cruise target, with one guarded early upshift permitted during strong positive acceleration when the next gear's predicted landing RPM meets the adaptive floor (with no additional 75 RPM reserve). Failed gears are temporarily blocked until the cruise target changes or the retry timer expires.
- **Multi-gear upshifts** during strong acceleration use a ratio-backed clutch-held burst of two or three gear-up pulses, each with its own SCS press/release cycle. The 25 ms clutch-settle and inter-pulse delays start only after the corresponding events have actually been emitted. EcoDrive keeps burst ownership until final gear readback; if telemetry stops at an intermediate gear, it waits for all pulses and releases to drain, then finishes with acknowledged adjacent shifts from the last confirmed gear. **Multi-gear downshifts** remain sequential: each next downshift waits for telemetry and is rechecked against live landing-RPM safety. Downshifts are never burst.
- **Adaptive shift learning and quality feedback** that use confirmed cruise-economy upshift outcomes. A separate per-truck/transmission shift-quality evaluator scores supported shifts across purposes and persists only aggregate evidence. Repeated, stable exact-card cruise-economy results can adjust the matching upshift's RPM floor in small 8/16/32-sample stages; mixed evidence is ignored and later results can roll an adjustment back. It never directly commands a gear, and all ratio/RPM, anti-hunting and protective shift gates remain in force.
- **Per-gear truck learning** that samples the SCS local-acceleration channel during steady powered driving (about once per second), recording average forward acceleration, RPM, speed, throttle, and grade by gear, cargo band, and downhill/level/uphill band. After a new truck's 300-second / 30-observation warm-up, sufficiently confident exact-card evidence can apply bounded upshift and sustained-load downshift threshold biases; the SCS-reported gearbox ratios remain authoritative and learning cannot issue shifts directly.
- **Active truck profile administration** through explicit monotonic config counters. Export the active adaptive profile and a one-card catalogue archive with `truck_knowledge_export_request`; reset only the active truck/transmission's learned data with `truck_knowledge_reset_request`. Export first when keeping a backup. The full multi-truck catalogue and legacy adaptive files are never replaced or deleted by these actions.
- **Compatible truck priors** that can provide a temporary, read-only hint when an exact truck/transmission profile is unavailable. The matcher requires complete aligned ratios, matching gear count, compatible differential ratio and RPM limit, and recent trained evidence. It selects one deterministic best donor and records provenance separately on the destination card. During the destination's 300-second / 30-observation warm-up, compatible shift outcomes may nudge the existing cruise-economy RPM floor by at most 25 RPM, with cargo/grade/throttle/cruise-context, confidence, age, destination-RPM and ratio-conversion checks. The donor's counts, observations and wheel-radius calibration are never copied. The hint fades to zero as local learning completes and never issues a gear command or changes ordinary sequential upshift thresholds.
- **Cruise sailing** starts on the first eligible frame when cruise is active, speed is at least 8 m/s and 0.25–2.0 m/s above the saved set speed, physical and effective throttle are both at or below 2%, service brake is released, and no shift/coasting transition is active. The ordinary in-gear coast debounce does not delay this entry. Each cruise set-speed decrease starts a three-second holdoff, restarted by further decreases. EcoDrive requests Neutral and temporarily uses Automatic for game-side gear selection. Once sailing, crossing the saved set speed or overspeeding does not itself select a gear. Recovery is requested by physical pedal input above 2%, effective cruise torque demand above 5%, an observed cruise cancellation after cruise was active during sailing, or the low-speed safety threshold at 2.5 m/s. Brake, retarder and motor-brake activity alone do not end an active sail (although service brake blocks entry). Physical-pedal and cruise-torque-demand recovery re-enable the saved cruise set speed after a safe gear is confirmed; explicit cancellation and low-speed safety recovery do not request cruise resume. The original gearbox mode is restored only if EcoDrive changed it, and a three-second holdoff prevents immediate re-entry.
- **In-gear coasting** outside cruise control after the throttle has been released for a configurable delay. It requests up to two RPM-safe downshifts as a single telemetry-acknowledged sequence, one adjacent gear at a time, while remaining in a forward gear. Driver input, cruise activation and braking cancel any remaining step; if the next lower gear becomes RPM-unsafe at the latest speed, the sequence stops.
- **Powertrain awareness** using detected forward-gear count, gearbox ratios, differential ratio, a calibrated wheel-radius estimate, cargo mass, and a world-pitch grade estimate, enabled by default for new configurations; existing configuration files that explicitly set `grade_detection_enabled=false` remain opted out. Validate its sign and stability across trucks and suspension conditions before relying on grade-based shifts.
- **Job and session efficiency summaries** containing distance, drive/coast time, shift counts, average RPM, and estimated fuel consumption. Job totals reset when a new job configuration arrives; session totals remain cumulative until the plugin unloads.

Multi-gear upshifts require a complete, verified path of gearbox ratios, at least 45% throttle, positive speed trend, and a feasible ratio-derived RPM window. The planner initially caps a burst at three steps (the input-layer hard limit is four) and respects both the detected forward-gear count and `multi_upshift_max_gear` (maximum destination gear, default 16). It validates the destination landing between 950 RPM and the engine RPM limit minus a 300 RPM safety margin. Learned ratios are not used; if no safe destination exists, EcoDrive performs an ordinary adjacent upshift. After a burst, delayed telemetry gets a grace period; any remaining steps are completed one at a time from the last confirmed gear. Multi-gear downshifts, including in-gear coasting, remain telemetry-acknowledged one gear at a time with a live RPM-safety recheck. ETS2 also provides an optional Smart Sequential Shifting setting that can change multiple gears from one sequential input based on torque or speed; validate it separately with EcoDrive before relying on it.

## Installation

1. Build or obtain `ecodrive.dll`.
2. Create the `plugins` directory if it does not already exist.
3. Copy the DLL into the relevant game's plugin directory:

   **Euro Truck Simulator 2**
   ```text
   <ETS2 install folder>\bin\win_x64\plugins\ecodrive.dll
   ```

   **American Truck Simulator**
   ```text
   <ATS install folder>\bin\win_x64\plugins\ecodrive.dll
   ```

4. Start the game. Accept the SCS SDK activation prompt if the game displays one.

Keep the DLL name as `ecodrive.dll`. The plugin creates `ecodrive.cfg` beside the DLL on first initialization. When logging is enabled, `ecodrive.log` is written to the same directory. The active log is capped at 8 MiB; the previous file is retained as `ecodrive.log.previous`. Informational messages are flushed in small batches, warnings immediately, and the log is flushed again on shutdown.

The plugin registers its own semantic input device and sends gear, neutral, clutch, and cruise-resume input events through the SCS Input API. No separate keyboard macro or external telemetry reader is required. At startup, the log records the SCS game ID and game-data version; ATS also gets a reminder that automatic shifting assumes the game starts in Sequential mode. When a shift times out, the diagnostic names the expected semantic input and asks you to check for its preceding INPUT press record. That record confirms the input callback emitted the action, not that the game acknowledged a gear change. If ATS continues to time out despite being in Sequential mode, check the active ATS profile's controls.sii for the semantic gearup and geardown mixes. When SCS marks the device inactive, EcoDrive discards every command that has not yet been emitted and abandons the transient gearbox handoff; it still releases any press that had already reached SCS. A short inactive/active transition is detected on the next telemetry frame, so the old handoff cannot resume from a stale queue.

### Keyboard shortcuts and input controls

**You do not need to assign special keyboard shortcuts for EcoDrive's automatic gearbox actions.** EcoDrive registers an SCS *semantic* input device. Its inputs map directly to the game's matching actions; the SCS SDK does not expose a binding screen for semantic-device inputs. These are virtual actions generated by the plugin, not keys that the player must bind:

| SCS action name | What EcoDrive uses it for |
| --- | --- |
| `gearup` | Request one gear up. |
| `geardown` | Request one gear down. |
| `gear0` | Select Neutral for cruise sailing. |
| `transemi` | Toggle between Sequential and Automatic for the neutral-sailing handoff. |
| `geardrive` | Select Drive while ETS2 is handling gear selection in Automatic. |
| `dclutch` | Hold/release the clutch during plugin-managed recovery. |
| `cruiectrlres` | Request cruise resume when the recovery policy allows it, after safe gear selection. |

Keep your normal **accelerator/throttle** control assigned in ETS2, whether it is a keyboard key, controller trigger, or pedal. When cruise sailing has put the truck in Neutral, pressing the accelerator is the driver's request to re-engage: EcoDrive exits Neutral and starts the safe gear-restoration path. It selects a gear appropriate for current road speed and transmission ratios; it does not simply force the previously remembered gear, and it does not generate throttle input on the driver's behalf. Your normal brake and cruise-control bindings should also remain available for ordinary driving and safety intervention.

Gear-up/down and transmission-mode keys are optional for manual driving or manual override. They are not prerequisites for EcoDrive's automatic actions. The accelerator control is the important player input for requesting gear restoration from neutral.

## Configuration

Edit `ecodrive.cfg` beside the DLL. The plugin checks for file changes periodically and reloads settings while the game is running.

The generated configuration is the authoritative list of defaults. For descriptions, clamping ranges, and feature conditions, see **[docs/CONFIGURATION.md](docs/CONFIGURATION.md)**. If ETS2's actual gearbox mode may have diverged after an interrupted Automatic handoff, use the documented `gearbox_mode_resync_request` procedure only after stopping and manually confirming Sequential plus a forward gear; it is an acknowledgement, not a mode-toggle command.

For optional diagnostic capture, set `telemetry_trace_enabled=true`. EcoDrive writes `ecodrive-trace.jsonl` beside the DLL, with the build identifier, truck/transmission data, telemetry freshness/availability, controller state, configuration snapshot, and semantic input events actually emitted to SCS. The default is off. `telemetry_trace_max_file_mb` controls the 1–64 MB cap (default 16 MB); each new capture rotates the previous file to `ecodrive-trace.jsonl.previous`. Frames are queued to a bounded background writer and flushed every 60 frames. If the file limit or the bounded queue is reached, recording stops and logs a warning rather than silently dropping trace frames. Disable and re-enable tracing to start a new capture.

New truck profiles spend at least 300 seconds (five minutes) of reliable in-gear driving and collect at least 30 accepted steady-gear observations before local recommendations are enabled. Per-gear performance observations remain separate by cargo and road-grade band. A similar donor may only provide the capped cruise-floor hint described above during this warm-up; it does not satisfy the recipient's local time/sample gate.

The default logging level is `shifts`. Set `logging_level` to:

- `off` — disable shift and telemetry logging.
- `shifts` — log shift decisions and summaries.
- `verbose` — also log periodic telemetry snapshots.

## Build from source

### Requirements

- Windows x64.
- CMake 3.20 or newer.
- Visual Studio with the MSVC C++ toolchain (the repository's CI uses the Visual Studio x64 generator).
- C++17 support.

The SCS SDK headers used by the plugin are included under `sdk/`.

### Commands

Run these commands from the repository root in a Visual Studio Developer Command Prompt or another shell where CMake can find MSVC:

```powershell
cmake -S . -B build -A x64
cmake --build build --config Release
```

For a Debug build:

```powershell
cmake --build build --config Debug
```

With the Visual Studio generator, the Release DLL is normally produced at `build\Release\ecodrive.dll`.

The GitHub Actions workflow configures an x64 build, compiles Debug and Release, runs the unit tests with CTest in both configurations, and uploads the Release DLL as the `ets2-gearbox-release` workflow artifact. Version-tag pushes also publish the DLL as a GitHub Release.

## Unit tests

The project uses CTest with a small dependency-free C++ test runner. Tests can be run locally on Windows with:

```powershell
cmake -S . -B build -A x64 -DBUILD_TESTING=ON
cmake --build build --config Debug
ctest --test-dir build -C Debug --output-on-failure
```

The test suite covers configuration parsing and clamping, powertrain RPM calculations, wheel-radius calibration, adaptive-learning observations and persistence, job/session statistics, trip/fuel metrics, coasting safety gates, recovery gear selection, SCS input press/release scheduling, automatic shift decisions, burst progression, manual overrides, and elapsed-time shift/debounce behavior.

These are component-level tests. They do not replace in-game validation of telemetry channel semantics, actual transmission behavior, or the SCS plugin lifecycle.

## Project layout

| Path | Purpose |
| --- | --- |
| `src/plugin.cpp` | SCS Input and Telemetry entry points and plugin initialization. |
| `src/telemetry.*` | Telemetry channel registration, data collection, frame-end update loop, and logging. |
| `src/input_device.*` | Virtual semantic input device and queued press/release events. |
| `src/shifter.*` | Automatic gear selection, shift confirmation, and shift-state tracking. |
| `src/coasting_controller.*` | In-gear coasting eligibility, RPM-safe sequential downshifts, neutral recovery, and gear restoration. |
| `src/adaptive_learner.*` | Runtime observations and cruise-economy RPM-floor adjustment. |
| `src/trip_tracker.*` | Distance, time, fuel, and shift statistics. |
| `src/config.*` | Configuration defaults, parsing, clamping, and live reload. |
| `src/shift_types.h` | Shared shift-purpose and powertrain-context types. |
| `sdk/` | SCS SDK headers used by the plugin. |
| `.github/workflows/build.yml` | Windows Debug/Release CI build. |

For the callback flow and design notes, read **[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)**.

## Known limitations

- The adaptive learner is heuristic; observations are persisted per truck/transmission configuration in `ecodrive-learning-*.dat` files beside the DLL.
- Session efficiency totals are cumulative for the current plugin session and reset when the game/plugin session ends.
- Settings whose names end in `_updates` are retained for config compatibility, but timer thresholds are interpreted as 60 Hz-equivalent updates and scaled using measured elapsed time.
- Automatic shifting pauses if required RPM, speed, effective throttle, brake, clutch, or gear telemetry has not updated for two seconds. Control-critical values, including clutch state, request per-frame delivery so stale samples cannot authorize a shift. Physical-pedal telemetry is optional; when it is unavailable, normal shifting falls back to effective throttle and cruise sailing is disabled.
- The unit tests simulate SCS input callback flags, but do not load ETS2/ATS or validate real game telemetry. In-game testing is still needed for behavior that depends on SCS callback timing and vehicle-specific transmission data.

## Contributing

Changes to shift logic should include reproducible telemetry scenarios or tests where practical. In particular, test manual overrides, engine start/stop, reverse and standstill behavior, cruise-control recovery, missing transmission ratios, and trucks with different forward-gear counts.

Before adding a new setting, make sure it is read by the runtime logic, documented with its units and valid range, and covered by a test or a clear manual test procedure.
