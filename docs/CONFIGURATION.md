# Configuration reference

EcoDrive reads `ecodrive.cfg` from the directory containing the loaded EcoDrive plugin module (normally installed as `ecodrive.dll`). Module-relative path discovery does not depend on the DLL's exact filename. If the file does not exist, the plugin creates it with the defaults below. Changes are checked periodically and loaded without restarting the game.

Values are clamped when the file is loaded. Unknown keys and malformed values are ignored, with line-numbered warnings written to the SCS log. File changes are applied live; enabling logging after starting with logging disabled also opens the file logger.

## Logging

| Key | Default | Accepted values / range | Current behavior |
| --- | --- | --- | --- |
| `logging_level` | `shifts` | `off`, `shifts`, `verbose` | `off` disables both logging modes; `shifts` enables shift logs; `verbose` enables shift logs and periodic telemetry snapshots (one snapshot every 300 telemetry frames, approximately every 5 seconds at 60 FPS). Shift, safety, and state-transition messages remain event-driven and are not delayed by this interval. |
| `telemetry_logging` | `false` | Boolean | Enables telemetry snapshots when no valid `logging_level` has already been parsed. |
| `shift_logging` | `true` | Boolean | Enables shift and decision logging when no valid `logging_level` has already been parsed. |
| `trip_summary_interval_minutes` | `5` | 0–120 | Periodic efficiency-report interval. Set to `0` to disable periodic reports. |
| `telemetry_trace_enabled` | `false` | Boolean | Writes a JSONL diagnostic capture beside the DLL. It records frame telemetry, availability/freshness, truck/transmission context, controller/input state, configuration, and actual SCS input events. It is independent of `logging_level` and is disabled by default. |
| `telemetry_trace_max_file_mb` | `16` | 1–64 MB | Maximum size of one trace file. When the next complete JSONL record would exceed the limit, capture stops. The next capture rotates the previous file to `ecodrive-trace.jsonl.previous`. |
| `truck_knowledge_report_request` | `0` | Unsigned 32-bit counter | Increase and save to print a read-only summary of the active truck's identity/transmission, exact or borrowed learning provenance, warm-up, wheel calibration, cargo history, per-gear observations and shift-quality aggregates. Aggregates only; no raw telemetry is recorded. |
| `truck_knowledge_export_request` | `0` | Unsigned 32-bit counter | Increase and save to export the active adaptive profile and a one-card truck catalogue snapshot into a new `ecodrive-exports/request-<counter>-<profile>/` folder. Export before resetting. The one-card catalogue file is an archive, not a replacement for the live multi-truck `ecodrive-trucks.dat`. A pre-existing export folder is never overwritten. |
| `truck_knowledge_reset_request` | `0` | Unsigned 32-bit counter | Increase and save to clear learned data for the active truck/transmission only. Keeps its identity and ratios, other catalogue cards and legacy files. Clears active-card warm-up, wheel calibration, cargo history, per-gear observations, borrowed-prior provenance, shift-quality outcomes and its adaptive profile. This is destructive; increase the export counter first to keep an archive. |

A valid `logging_level` takes precedence over `telemetry_logging` and `shift_logging`, regardless of their position in the file. The generated file contains `logging_level=shifts`, so change that key when switching between the three standard modes.

The regular text log is capped at 8 MiB. Before a new line would exceed the cap, `ecodrive.log` is rotated to `ecodrive.log.previous`; only the active log and one previous backup are retained. Informational lines are flushed in batches of 16, while warnings/errors and shutdown are flushed immediately. If rotation fails, the existing active log and previous backup are preserved and the new entry is rejected rather than deleting either file.

Trace capture is independent of the regular text logger. Its frames are queued to a bounded background writer; the input callback itself only appends actual emitted press/release events to a fixed-size ring. The writer flushes every 60 frames. If its pending queue fills, tracing stops rather than silently omitting frames. Disable and re-enable `telemetry_trace_enabled` to start another capture. A trace is a diagnostic record of what the game reported and which inputs EcoDrive emitted; it does not itself replay controller decisions.


## Gearbox and RPM

| Key | Default | Clamped range | Current behavior |
| --- | ---: | ---: | --- |
| `upshift_rpm` | 1200 | 800–2500 RPM | Base threshold for normal upshifts. Cargo and truck-specific learned biases may adjust it, but the effective normal upshift threshold is capped at 1300 RPM (minimum 950 RPM). Existing configs set above 1300 are safely capped by the controller. |
| `downshift_rpm` | 900 | 500–2000 RPM | General low-RPM downshift threshold. The truck must be under sustained power demand with stable or falling speed. This value also contributes to the target RPM for brake and retarder downshifts. |
| `min_upshift_throttle` | 0.10 | 0.01–1.00 | Minimum effective throttle for a normal automatic upshift. |
| `high_throttle_upshift_enabled` | `false` | Boolean | Opt-in higher-RPM ordinary upshift policy; disabled preserves the existing economy band. It does not alter cruise-economy shifting. |
| `high_throttle_upshift_throttle` | `0.70` | 0.10–1.00 | Effective-throttle threshold required before the high-throttle policy applies. |
| `high_throttle_upshift_rpm` | 1550 | 1200–2000 RPM | Higher-RPM trigger used only when the opt-in policy is enabled and its throttle threshold is met. |
| `automatic_shift_cooldown_ms` | 250 | 50–5000 ms | Minimum time between normal automatic upshifts. |
| `max_forward_gear` | 16 | 1–32 | User-configured upper gear limit, further limited by the forward-gear count reported by the truck configuration. |
| `takeoff_gear` | 1 | 1–8, then limited by available gears | Base takeoff gear. Cargo-mass logic can select a lower takeoff gear for heavy loads. |

The effective normal upshift threshold includes cargo and truck-specific learned bias, then is clamped to 950–1,300 RPM. Strong throttle does not add a separate RPM allowance unless `high_throttle_upshift_enabled` is explicitly enabled; that separate policy requires the configured throttle threshold and uses its bounded RPM trigger. The separate 1,550 RPM uphill hold limit applies only to uphill protection, not the normal upshift trigger. Cruise acceleration below the set speed uses a separate rule: with strong throttle demand and rising road speed, it may upshift once the next gear's ratio-backed landing RPM is at or above the adaptive cruise floor. It does not wait for the higher normal upshift threshold or require an extra landing-RPM reserve above that floor. The adaptive floor, including truck-specific learned bias, is bounded to 950–1,200 RPM while adaptive learning is enabled. Speed-loss, failed-gear, load, uphill, braking, speed-limit and cooldown protections remain in force.

## Multi-upshift

| Key | Default | Clamped range | Current behavior |
| --- | ---: | ---: | --- |
| `multi_upshift_enabled` | `true` | Boolean | Enables multi-gear upshifts during strong acceleration. |
| `multi_upshift_max_gear` | 16 | 1–32 | Highest gear that may be selected as the destination of a multi-gear upshift. Set to `1` to effectively disable multi-gear upshifts. |
| `skip_upshift_rpm` | 0 | 0–2200 RPM | Additional minimum source-RPM trigger for skip shifts. `0` keeps the existing ratio-derived trigger; a positive value can delay skip shifts without changing ordinary adjacent upshifts. |
| `skip_upshift_max_cargo_kg` | 50000 | 0–100000 kg | Maximum known cargo mass for skip shifts. Above this limit the planner falls back to one adjacent gear; it does not block ordinary upshifts or protective downshifts. |

Multi-upshifts require a complete verified ratio path, at least 45% throttle, positive speed trend, and cargo mass no greater than `skip_upshift_max_cargo_kg` when cargo mass is known. A positive `skip_upshift_rpm` adds a source-RPM floor to the ratio-derived trigger; zero preserves the existing trigger. The destination is limited by both the truck's detected forward-gear count and `multi_upshift_max_gear`; the planner initially sends at most three steps although the input-layer hard limit is four. The candidate-specific trigger is calculated from the current and destination ratios so predicted landing RPM is at least 950 and no higher than the engine RPM limit minus a 300 RPM safety margin. A 25 ms clutch-settle interval starts after the clutch PRESS reaches SCS; each gear-up PRESS is released on the next game frame, and the next 25 ms inter-pulse gap starts only after that RELEASE reaches SCS. The burst owns the input stream until completion/cancellation. If the final destination is not confirmed after the full pulse sequence drains and a 45-update telemetry grace period expires, EcoDrive finishes with acknowledged adjacent shifts from the last confirmed gear. Missing/partial ratio data or an infeasible RPM window falls back to an ordinary adjacent upshift; downshifts remain telemetry-acknowledged one gear at a time.

## Cruise sailing, in-gear coasting, and neutral recovery

| Key | Default | Clamped range | Current behavior |
| --- | ---: | --- | --- |
| `cruise_sailing_enabled` | `true` | Boolean | Enables Neutral sailing during active cruise when speed is at least 8 m/s and 0.25–2.0 m/s above the saved set speed. Physical and effective throttle must be released and service brake inactive. Automatic retarder and motor-brake activity do not block entry. |
| `cruise_sailing_max_overspeed_mps` | 0 | 0–20 m/s | Optional overspeed safety exit while sailing. `0` disables it; a positive value requires speed to remain at least this far above the remembered cruise target for the configured debounce. |
| `cruise_sailing_speed_limit_margin_mps` | 0 | 0–20 m/s | Optional speed-limit safety exit. `0` disables it. With `speed_limit_awareness_enabled=true`, a fresh positive road speed limit and a sustained rising-speed trend must show the truck above the posted limit by at least this margin; the shared Neutral-sailing debounce applies. |
| `cruise_sailing_exit_on_brake` | `false` | Boolean | When enabled, sustained service-brake input requests safe gear re-engagement; brief taps are ignored by the debounce. |
| `cruise_sailing_exit_on_retarder` | `false` | Boolean | When enabled, fresh retarder or motor-brake activity sustained for the debounce requests safe gear re-engagement. Missing or stale optional telemetry is ignored. |
| `cruise_sailing_exit_debounce_updates` | 18 | 1–300 nominal updates | Required duration for each opt-in safety exit, measured in 60 Hz-equivalent updates. The default 18 is about 0.3 seconds; elapsed time scales the counter across frame rates. |
| `cruise_sailing_resume_cruise_after_demand` | `true` | Boolean | After a physical-accelerator or cruise-torque-demand exit has restored a safe gear, resume the remembered cruise set speed. Set `false` to leave cruise disabled and return to full manual control. Explicit cruise cancellation and safety-only recovery never resume cruise, regardless of this setting. |
| `in_gear_coasting_enabled` | `true` | Boolean | Enables controlled in-gear coast downshifts outside cruise control. Existing configs using the legacy `neutral_coasting_enabled` key remain supported as an alias when the new key is absent. |
| `coast_downshift_gears` | 2 | 1–3 | Maximum number of gears to lower during a coasting transition. The controller may choose fewer steps when the predicted landing RPM would be too high. |
| `coast_zero_throttle_delay_updates` | 60 | 5–300 nominal updates | Required zero-throttle delay before the coasting transition. For timing consistency, the value is interpreted as 60 Hz-equivalent updates and scaled using elapsed time. |
| `restore_throttle` | 0.10 | 0.01–1.00 | Direct driver-throttle threshold for recovery from Neutral outside managed cruise sailing. Sustained drive intent can also request restoration at the separate 5% throttle-activity threshold after three update-equivalents. Cruise-sailing Neutral uses an immediate greater-than-2% physical-pedal exit threshold. |
| `restore_wait_updates` | 2 | 1–100 nominal updates | Delay between sequential coasting downshifts and between gear restoration steps. The value is interpreted as 60 Hz-equivalent updates and scaled using elapsed time. |

Cruise sailing is separate from in-gear coasting. When cruise is active, the truck is moving at least 8 m/s, and speed is within the controller's entry-overspeed window above the saved set speed, EcoDrive requests Neutral on the first eligible frame. Both physical-pedal and effective throttle must be released (at or below the 2% release threshold), there must be no service-brake input, and no shift/coasting transition may be in progress. Automatic retarder and motor-brake activity do not block entry. The configured zero-throttle debounce applies to ordinary in-gear coasting, not cruise sailing. EcoDrive remembers the cruise target and the gear/RPM/speed immediately before sailing.

## Gearbox-mode resynchronization

`gearbox_mode_resync_request` is an unsigned, monotonically increasing operator-acknowledgement counter (default `0`). It is not a hotkey, a desired-mode setting, or a request for EcoDrive to press `transemi`. After manually confirming that ETS2 is in Sequential mode and showing a valid forward gear, increase the value by one and save `ecodrive.cfg`; live reload picks it up. The value already present when the plugin first starts is treated as the counter baseline and is not replayed. Keep the counter increasing; do not reset it to zero.

EcoDrive accepts a new counter value only while the semantic input device is active, required telemetry is fresh, speed is at or below `0.10 m/s`, and telemetry reports a valid forward gear. It then cancels commands that have not reached SCS, clears the stale handoff/shifter state, and resumes control on a later frame. It sends no gearbox-mode or gear-selection input as part of resynchronization. An already emitted button press still receives its normal release. If a request arrives while moving, in Neutral/Reverse, or with the input device inactive, that counter value is consumed and the lockout remains; increase it again after reaching the safe conditions. An input-device interruption during an unfinished managed Neutral/gearbox recovery—including cruise-resume and post-neutral recovery phases—also locks out automatic shifting through reactivation until the driver completes this procedure. The SDK cannot detect an unrelated manual mode change, so use the same procedure whenever the in-game mode may no longer match EcoDrive's Sequential assumption.

**Driver/power demand or a safety exit ends cruise-sailing Neutral.** A physical accelerator input above the 2% release threshold, manual drive intent, or effective cruise-control torque demand above 5% requests safe gear re-engagement. Cruise cancellation also ends sailing when cruise was observed active during the sailing interval and subsequently becomes inactive. At defaults, crossing the saved cruise target, overspeed, service-brake input, retarder activity and motor-brake activity alone do not request gear recovery. The opt-in overspeed, service-brake and retarder/motor-brake exits request recovery only after their condition remains active for the configured debounce. Brake/retarder/motor-brake triggers require fresh channel samples; a short tap or stale sample does not count. The speed-limit exit additionally requires speed-limit awareness to be enabled, a fresh positive road speed limit, speed above the limit plus the configured margin, and a sustained positive speed trend. A stable or slowing truck does not leave Neutral solely because it is above the limit. The speed-limit margin defaults to zero, so this exit is disabled until configured. Low-speed safety recovery begins at or below 2.5 m/s. The accelerator remains the player's own input—EcoDrive does not synthesize or hold throttle. Outside cruise sailing, the separate `restore_throttle` and sustained 5% drive-intent thresholds apply.

Moving re-engagement selects a ratio-backed gear near 1250 RPM, capped at 1700 RPM and at least 150 RPM below the configured engine limit. If live ratios are unavailable during an active handoff, EcoDrive may use only the verified ratio snapshot captured before Neutral entry; without either source, recovery is deferred rather than guessed. It holds the clutch while stepping through gears one at a time and waits for telemetry confirmation before each next step. After a safe gear is confirmed, a physical-pedal exit or cruise-torque-demand exit requests restoration of the saved cruise set speed when `cruise_sailing_resume_cruise_after_demand=true` (the default). Set it to `false` to leave cruise disabled and return to full manual control. Explicit cruise cancellation always suppresses resume, and low-speed or opt-in safety recovery does not itself request cruise resume. Resume retries stop when telemetry confirms cruise is active. The SCS SDK exposes only the cruise set-speed channel (zero when inactive), not a separate player cruise-cancel event. If selecting Neutral disables cruise immediately, the game-induced disable and a player cancellation at the same moment are indistinguishable; EcoDrive treats that initial disable as the expected Neutral side effect and retains the saved set speed for automatic recovery.

In-gear coasting remains available outside cruise control. It requests up to the configured number of RPM-safe downshifts, one at a time, while remaining in a forward gear. It is suppressed during driver throttle, braking, the post-shift grace period, and sufficiently steep uphill grades. If no safe lower gear is available, no in-gear coasting shift is attempted.

The separate neutral-recovery helper remains for a neutral state entered outside the normal coasting strategy. While moving above 2.5 m/s, recovery requires exact gearbox and differential ratios and selects a gear near 1250 RPM (capped at 1700 RPM) whose calculated landing RPM is at least 150 RPM below the configured engine RPM limit. If speed telemetry is invalid, ratios are unavailable, or no ratio-backed gear is safe, recovery is deferred rather than using a speed-only guess. At or below 2.5 m/s, the configured takeoff gear is used. During cruise recovery, this upshift-safety gate does not suppress protective brake, low-RPM, or sustained-load downshifts; it continues to block unrelated upshifts until a safe recovery gear can be selected.

Recovery holds the clutch while selecting the safe gear and advances one gear at a time, waiting for each gear telemetry acknowledgement before sending the next shift. The clutch is released only after the target is confirmed; a timeout or external gear change aborts the sequence and releases the clutch.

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
| `cruise_economy_min_rpm` | 1000 | 950–1200 RPM | Base cruise-economy RPM floor. Values outside this working band are clamped and reported in the SCS log. The adaptive learner adjusts it in both directions within the same band, lowering it after consistently successful shifts and raising it after repeated failures. |
| `adaptive_learning_enabled` | `true` | Boolean | Enables local adaptive shift learning and qualified exact-card shift-quality feedback for cruise-economy RPM-floor decisions. Disabling it prevents both learned systems from changing the floor. |

The truck catalogue also stores completed shift-quality summaries by purpose and gear pair. For a warmed-up exact truck/transmission card, only the matching adjacent cruise-economy upshift can use this evidence: at least eight completed samples, grade within 2 percentage points, cargo within max(5,000 kg, 35% of current cargo), and score standard deviation at most 20 points. The RPM-floor recommendation grows in stages at 8/16/32 samples: poor outcomes add 10/15/25 RPM; consistently clean outcomes subtract 5/10/15 RPM. Mixed/unstable outcomes produce no quality nudge. A matched summary owns the pair even when neutral, preventing the same shift evidence from being interpreted again by the adaptive shift-bucket learner. The live speed/throttle baseline and separate per-gear truck-performance bias remain. No quality result directly requests a gear.

When `grade_detection_enabled=false`, quality matching uses the neutral 0% grade band; disabling pitch-based grade does not disable quality learning. A stale grade while grade detection is enabled does prevent the quality recommendation from being used. The result is applied only during cruise economy and remains subject to the 950–1,200 RPM floor, verified next-gear ratio/landing RPM, anti-hunting and protective downshift gates. Recommendation-change diagnostics are emitted only when `shift_logging=true`. The current telemetry cannot identify a manual input that exactly coincides with a requested gear acknowledgement, so broader shift-purpose feedback remains disabled pending real-game validation.

The local learner groups confirmed one-step cruise-economy shift outcomes by source/target gear, throttle band, and speed trend. It uses observed speed loss, RPM response, confidence and acknowledgement quality to adjust the next cruise-economy RPM floor. Its adaptive file is keyed by truck identity and transmission configuration; it is loaded for that exact profile and saved periodically, on configuration changes and at shutdown. The truck catalogue is stored separately in `ecodrive-trucks.dat` (schema v5), which also persists passive shift-quality summaries by purpose and gear pair.

When no exact truck/transmission catalogue card exists, EcoDrive may select one compatible donor from the catalogue. Similar matching requires complete ratios in the same gear positions, equal forward-gear count, both differential values present and within 3%, aligned ratio differences within 3%, and RPM-limit difference within 5%. The candidate with the lowest equally weighted normalized geometry score wins; confidence also decreases with evidence age and limited sample count. A donor must have completed its own warm-up, at least 30 quality samples, and evidence no older than 180 days. Brand/model names and wheel radius are not compatibility factors.

The donor's adaptive file is loaded into a separate read-only learner. During the destination's 300-second / 30-observation local warm-up, matching gear-pair and operating-context evidence can nudge only the cruise-economy RPM floor by up to 25 RPM in either direction. The nudge is additionally scaled for source/destination overall-ratio difference and fades linearly as local warm-up progresses. It is disabled for stale/unsafe RPM evidence, incomplete ratios, low confidence, context mismatch, active braking/retarder/motor-brake, clutch engagement, non-cruise operation or after local warm-up completes. It never directly commands a gear, changes normal Sequential upshift thresholds, copies donor counters/observations/cargo jobs/wheel-radius calibration, or marks the recipient trained. The source and destination adaptive files remain separate. The destination card's `PRIOR` metadata records provenance only.

Deleting the active truck's `ecodrive-learning-*.dat` file resets that truck/transmission's local adaptive buckets. Removing its catalogue card or clearing prior provenance is a separate operation; do not delete the whole catalogue just to reset one adaptive file. The filenames are hashed, so removing all `ecodrive-learning-*.dat` files resets all local adaptive shift profiles.

## Braking, grade and speed limit

| Key | Default | Clamped range | Current behavior |
| --- | --- | --- | --- |
| `brake_downshift_enabled` | `true` | Boolean | Enables automatic downshifts while the driver is braking, above the minimum speed threshold. |
| `brake_downshift_threshold` | 0.15 | 0.05–1.00 | Normalized brake-input threshold. Braking must remain active for several telemetry updates, and throttle must be nearly released, before a downshift is requested. |
| `grade_detection_enabled` | `true` | Boolean | Enables fresh world-pitch-derived grade in shift thresholds, coasting decisions and grade-aware learning. The estimate uses `tan(pitch) * 100`, is clamped to +/-25%, and uses an elapsed-time exponential moving average with a 0.1582-second time constant (approximately 90/10 at 60 Hz). When disabled or stale, all control and learning contexts receive 0% grade (the neutral/level band); the raw pitch estimate remains visible in telemetry diagnostics as `PitchGrade ... (unvalidated)`. Existing configuration files that explicitly set `false` remain opted out. |
| `retarder_downshift_enabled` | `true` | Boolean | Enables downshifts when either the retarder or motor brake is active, subject to speed and safe landing-RPM checks. |
| `speed_limit_awareness_enabled` | `true` | Boolean | Enables the speed-limit hold that suppresses upshifts near the detected navigation speed limit. When disabled, the gearbox ignores that hold condition. |

Brake and retarder downshifts use exact gearbox ratios to choose a lower gear that reaches a useful RPM without exceeding the engine's configured RPM limit. If the required candidate ratio is unavailable, the safety-critical automatic downshift is deferred rather than relying on a fixed assumed ratio multiplier. Both strategies use cooldowns to avoid repeated rapid shifting. Retarder downshifts require the throttle to be nearly released.

## Configuration notes

- Boolean values accept `true/false`, `1/0`, `yes/no`, and `on/off` (case-insensitive).
- RPM values are revolutions per minute; throttle and brake values are normalized from 0 to 1.
- Speeds used internally are metres per second; cargo mass is kilograms; grade is a percentage.
- Timer settings ending in `_updates` are retained for backward compatibility. Their thresholds are treated as nominal 60 Hz updates and scaled using a monotonic elapsed-time measurement, so their duration is broadly consistent across frame rates. Large pauses are capped so timers do not all expire when the game resumes.
- Required engine RPM, road speed, effective throttle, brake, gear and clutch telemetry is requested every frame. Physical-pedal throttle is optional but, when registered, is also requested every frame. Automatic control pauses and cancels queued commands if any required channel is missing or stale for more than two seconds.
