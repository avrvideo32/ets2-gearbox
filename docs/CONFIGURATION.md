# Configuration reference

EcoDrive reads `ecodrive.cfg` from the directory containing `ecodrive.dll`. If the file does not exist, the plugin creates it with the defaults below. Changes are checked periodically and loaded without restarting the game.

Values are clamped when the file is loaded. Unknown keys and malformed values are ignored, with line-numbered warnings written to the SCS log. File changes are applied live; enabling logging after starting with logging disabled also opens the file logger.

## Logging

| Key | Default | Accepted values / range | Current behavior |
| --- | --- | --- | --- |
| `logging_level` | `shifts` | `off`, `shifts`, `verbose` | `off` disables both logging modes; `shifts` enables shift logs; `verbose` enables shift logs and periodic telemetry snapshots. |
| `telemetry_logging` | `false` | Boolean | Enables telemetry snapshots when no valid `logging_level` has already been parsed. |
| `shift_logging` | `true` | Boolean | Enables shift and decision logging when no valid `logging_level` has already been parsed. |
| `trip_summary_interval_minutes` | `5` | 0–120 | Periodic efficiency-report interval. Set to `0` to disable periodic reports. |

A valid `logging_level` takes precedence over `telemetry_logging` and `shift_logging`, regardless of their position in the file. The generated file contains `logging_level=shifts`, so change that key when switching between the three standard modes.

## Gearbox and RPM

| Key | Default | Clamped range | Current behavior |
| --- | ---: | ---: | --- |
| `upshift_rpm` | 1200 | 800–2500 RPM | Base threshold for normal upshifts. The runtime applies grade/load bias and then clamps the effective normal upshift threshold to 950–1550 RPM. |
| `downshift_rpm` | 900 | 500–2000 RPM | General low-RPM downshift threshold. The truck must be under sustained power demand with stable or falling speed. This value also contributes to the target RPM for brake and retarder downshifts. |
| `min_upshift_throttle` | 0.10 | 0.01–1.00 | Minimum effective throttle for a normal automatic upshift. |
| `automatic_shift_cooldown_ms` | 250 | 50–5000 ms | Minimum time between normal automatic upshifts. |
| `max_forward_gear` | 16 | 1–32 | User-configured upper gear limit, further limited by the forward-gear count reported by the truck configuration. |
| `takeoff_gear` | 1 | 1–8, then limited by available gears | Base takeoff gear. Cargo-mass logic can select a lower takeoff gear for heavy loads. |

## Multi-upshift

| Key | Default | Clamped range | Current behavior |
| --- | ---: | ---: | --- |
| `multi_upshift_enabled` | `true` | Boolean | Enables multi-gear upshifts during strong acceleration. |
| `multi_upshift_max_gear` | 5 | 1–32 | Highest gear that may be selected as the destination of a multi-gear upshift. Set to `1` to effectively disable multi-gear upshifts. |

Multi-upshifts require valid gearbox and differential ratios so EcoDrive can calculate the landing RPM. They are considered only at 75% throttle or higher while speed is increasing. The destination is limited by both the truck's detected forward-gear count and `multi_upshift_max_gear`. Without usable ratio data, EcoDrive falls back to one-gear-at-a-time shifting. Each input pulse is paced across a separate game frame; intermediate gear changes are tracked until the requested destination is reached.

## Neutral coasting and restoration

| Key | Default | Clamped range | Current behavior |
| --- | ---: | ---: | --- |
| `neutral_coasting_enabled` | `true` | Boolean | Enables automatic neutral coasting. |
| `coast_zero_throttle_delay_updates` | 60 | 5–300 nominal updates | Required zero-throttle delay before coasting. For timing consistency, the value is interpreted as 60 Hz-equivalent updates and scaled using elapsed time. |
| `restore_throttle` | 0.10 | 0.01–1.00 | Driver-throttle threshold used to request restoration from neutral. |
| `restore_wait_updates` | 2 | 1–100 nominal updates | Delay before the restoration gear-up burst starts. The value is interpreted as 60 Hz-equivalent updates and scaled using elapsed time. |

Coasting is also gated by speed, brake activity, manual driver input, the post-shift grace period, and the estimated uphill grade. The controller restores a gear when the driver requests power, cruise recovery requires it, or speed falls to the low-speed safety threshold.

When exact gearbox and differential ratios are available, restoration estimates engine RPM at the current speed and chooses a suitable gear. Without usable ratios, it falls back to a speed-based estimate.

## Hill climbing and load

| Key | Default | Clamped range | Current behavior |
| --- | ---: | ---: | --- |
| `hillclimb_downshift_enabled` | `true` | Boolean | Enables the hill-climb downshift condition. |
| `hillclimb_throttle_threshold` | 0.65 | 0.10–1.00 | Minimum driver/effective throttle used by the hill-climb condition. |
| `hillclimb_rpm_threshold` | 1100 | 600–2200 RPM | RPM ceiling for the hill-climb downshift condition, adjusted by grade and cargo. |
| `load_downshift_rpm` | 900 | 500–2000 RPM | RPM ceiling for the sustained-load downshift condition, adjusted by grade and cargo. |
| `load_adaptive_shifting_enabled` | `true` | Boolean | Enables cargo-mass adjustments to shift thresholds and takeoff gear. |

Cargo adaptation currently uses simple mass bands rather than a continuous engine/load model. A load above 25,000 kg adds an RPM bias and favors first gear for takeoff; light loads below 5,000 kg can lower the shift RPM bias. The takeoff logic also lowers the configured starting gear for heavier cargo.

## Cruise economy and adaptive learning

| Key | Default | Clamped range | Current behavior |
| --- | ---: | ---: | --- |
| `cruise_economy_enabled` | `true` | Boolean | Enables economy upshifts while cruise control is active. |
| `cruise_economy_min_rpm` | 1050 | 600–2200 RPM | Base cruise-economy RPM floor. The adaptive learner further constrains its result to 950–1200 RPM. |
| `adaptive_learning_enabled` | `true` | Boolean | Enables recording outcomes for cruise-economy upshifts and adjusting the RPM floor using those observations. |

The learner groups observations by source/target gear, throttle band, and speed trend. It uses observed speed loss and the success ratio to adjust the next cruise-economy RPM floor. The table is saved in a versioned file beside the DLL, with a separate file for each truck and transmission-ratio configuration. It is loaded when that truck configuration is detected and saved periodically and during plugin shutdown. You can reset a truck's learning by deleting its corresponding `ecodrive-learning-*.dat` file (the filenames are hashed, so remove all such files to reset all learning).

## Braking, grade and speed limit

| Key | Default | Clamped range | Current behavior |
| --- | --- | --- | --- |
| `brake_downshift_enabled` | `true` | Boolean | Enables automatic downshifts while the driver is braking, above the minimum speed threshold. |
| `brake_downshift_threshold` | 0.15 | 0.05–1.00 | Normalized brake-input threshold. Braking must remain active for several telemetry updates, and throttle must be nearly released, before a downshift is requested. |
| `grade_detection_enabled` | `true` | Boolean | Enables the filtered grade estimate and its shift-threshold bias. The current estimate is derived from the Z component of the local linear-acceleration telemetry channel and should be validated against varied road/truck conditions. |
| `retarder_downshift_enabled` | `true` | Boolean | Enables downshifts when either the retarder or motor brake is active, subject to speed and safe landing-RPM checks. |
| `speed_limit_awareness_enabled` | `true` | Boolean | Enables the speed-limit hold that suppresses upshifts near the detected navigation speed limit. When disabled, the gearbox ignores that hold condition. |

Brake and retarder downshifts use exact gearbox ratios when available to choose a lower gear that reaches a useful RPM without exceeding the engine's configured RPM limit. If ratios are unavailable, EcoDrive uses a conservative one-gear estimate. Both strategies use cooldowns to avoid repeated rapid shifting. Retarder downshifts require the throttle to be nearly released.

## Configuration notes

- Boolean values accept `true/false`, `1/0`, `yes/no`, and `on/off` (case-insensitive).
- RPM values are revolutions per minute; throttle and brake values are normalized from 0 to 1.
- Speeds used internally are metres per second; cargo mass is kilograms; grade is a percentage.
- Timer settings ending in `_updates` are retained for backward compatibility. Their thresholds are treated as nominal 60 Hz updates and scaled using a monotonic elapsed-time measurement, so their duration is broadly consistent across frame rates. Large pauses are capped so timers do not all expire when the game resumes.
- Required RPM, speed, throttle, brake and gear telemetry is requested every frame. Automatic control pauses and cancels queued commands if any required channel is missing or stale for more than two seconds.
