# EcoDrive

[![Build](https://github.com/avrvideo32/ets2-gearbox/actions/workflows/build.yml/badge.svg?branch=main)](https://github.com/avrvideo32/ets2-gearbox/actions/workflows/build.yml)

EcoDrive is a Windows plugin for the SCS telemetry and input APIs used by **Euro Truck Simulator 2** and **American Truck Simulator**. It provides an economy-oriented automatic gearbox with neutral coasting, cruise-control shifting and recovery, basic load/grade awareness, adaptive shift observations, and driving-efficiency summaries.

> **Work in progress:** this documentation describes the implementation currently present in the repository. Some configuration options are placeholders or only partially implemented; see the [configuration reference](docs/CONFIGURATION.md) before relying on a setting.

## Current capabilities

- **Automatic upshifting** using engine RPM, throttle, gear limits, and a shift cooldown.
- **Load and hill-climb downshifts** when the truck is under sustained throttle at low RPM and losing speed.
- **Cruise-economy upshifts** that try to keep engine speed in an economy band while maintaining speed.
- **Adaptive shift observations** that record the speed and RPM outcome of cruise-economy upshifts. Learning data is currently kept in memory for the lifetime of the plugin; it is not saved between game launches.
- **Neutral coasting** after the throttle has been released for a configurable number of telemetry updates. Coasting is suppressed while braking, during the post-shift grace period, and on sufficiently steep uphill grades.
- **Coasting recovery** that selects a re-engagement gear using transmission ratios when available, with a speed-based fallback. Cruise recovery stages through the takeoff gear and then requests cruise resume.
- **Powertrain awareness** using detected forward-gear count, gearbox ratios, differential ratio, a calibrated wheel-radius estimate, cargo mass, and a filtered grade estimate.
- **Efficiency summaries** containing distance, drive/coast time, shift counts, average RPM, and estimated fuel consumption.

The current implementation does **not** yet provide a complete conventional RPM downshift map, working multi-upshift configuration, brake-triggered downshifts, or retarder-based downshifts. Some related settings and telemetry values exist but are not yet connected to control decisions.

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

Keep the DLL name as `ecodrive.dll`. The plugin creates `ecodrive.cfg` beside the DLL on first initialization. When logging is enabled, `ecodrive.log` is written to the same directory.

The plugin registers its own semantic input device and sends gear, neutral, clutch, and cruise-resume input events through the SCS Input API. No separate keyboard macro or external telemetry reader is required.

## Configuration

Edit `ecodrive.cfg` beside the DLL. The plugin checks for file changes periodically and reloads settings while the game is running.

The generated configuration is the authoritative list of defaults. For descriptions, clamping ranges, and options that are not currently wired into the shifter, see **[docs/CONFIGURATION.md](docs/CONFIGURATION.md)**.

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

The GitHub Actions workflow configures an x64 build, compiles Debug and Release, and uploads the Release DLL as the `ets2-gearbox-release` workflow artifact. It currently verifies compilation only; it does not run automated unit or integration tests.

## Project layout

| Path | Purpose |
| --- | --- |
| `src/plugin.cpp` | SCS Input and Telemetry entry points and plugin initialization. |
| `src/telemetry.*` | Telemetry channel registration, data collection, frame-end update loop, and logging. |
| `src/input_device.*` | Virtual semantic input device and queued press/release events. |
| `src/shifter.*` | Automatic gear selection, shift confirmation, and shift-state tracking. |
| `src/coasting_controller.*` | Neutral-coasting conditions and gear restoration. |
| `src/adaptive_learner.*` | Runtime observations and cruise-economy RPM-floor adjustment. |
| `src/trip_tracker.*` | Distance, time, fuel, and shift statistics. |
| `src/config.*` | Configuration defaults, parsing, clamping, and live reload. |
| `src/shift_types.h` | Shared shift-purpose and powertrain-context types. |
| `sdk/` | SCS SDK headers used by the plugin. |
| `.github/workflows/build.yml` | Windows Debug/Release CI build. |

For the callback flow and design notes, read **[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)**.

## Known limitations

- The adaptive learner is heuristic and in-memory; it does not persist per-truck learning.
- The periodic efficiency report is cumulative for the plugin session. It is not reset automatically at job completion.
- Several advertised configuration switches are not connected to active shifting logic yet. The configuration reference identifies them.
- Timing thresholds expressed in telemetry updates vary in real time with the game's update rate.
- There is no automated test suite at present. In-game testing is still needed for behavior that depends on SCS callbacks and vehicle-specific transmission data.

## Contributing

Changes to shift logic should include reproducible telemetry scenarios or tests where practical. In particular, test manual overrides, engine start/stop, reverse and standstill behavior, cruise-control recovery, missing transmission ratios, and trucks with different forward-gear counts.

Before adding a new setting, make sure it is read by the runtime logic, documented with its units and valid range, and covered by a test or a clear manual test procedure.
