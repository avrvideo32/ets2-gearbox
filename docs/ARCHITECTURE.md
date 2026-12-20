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
   - The plugin subscribes to RPM, speed, effective and physical throttle, brake, gear, clutch, cruise, fuel, local linear acceleration, world placement/pitch, truck/job configuration, and selected navigation/braking channels. Local acceleration is optional and does not gate core shifting.
   - Frequently sampled scalar channels are stored in atomics. The richer powertrain context is protected by a mutex.
   - The frame-end callback is the main sampling and lifecycle boundary. It validates telemetry freshness and truck metadata, computes speed/driver state, constructs a `TelemetryFrameInput`, and delegates the ordered controller/acknowledgement path to `TelemetryFrameProcessor`. Persistence, periodic diagnostics, learning aggregation, and trace capture remain coordinated by Telemetry.

### Shift arbitration

The frame-end callback validates SCS channel samples and builds one
`TelemetryFrameInput` snapshot. The snapshot contains the current gear, RPM,
road speed and trend, throttle/brake/clutch inputs, cruise target, gear limits,
elapsed updates, and the selected launch gear. The validated powertrain
context and logger are passed separately.

`TelemetryFrameProcessor` runs the production control sequence against the
same stateful `InputDevice`, `Shifter`, `CoastingController`,
`AdaptiveLearner`, and `TripTracker` instances owned by Telemetry. It
preserves the live ordering for cruise-target changes, brake/speed samples,
coasting eligibility, gear-acknowledgement processing, gearbox-mode handoff,
and shift arbitration. It has no SCS telemetry callback or channel dependency;
all frame values arrive explicitly.

The arbitration priority remains intentional:

1. Maintain active neutral restoration and other protected recovery work.
2. Continue an existing in-gear coasting sequence unless driver input,
   braking, or cruise activation cancels it.
3. Start cruise sailing only when physical-pedal telemetry is fresh and all
   cruise-sailing safety gates pass.
4. Otherwise let the ordinary shifter make the next gear decision.

The controllers retain their specialist calculations and state, but they do
not independently compete to issue gear commands in the same frame. All
commands still pass through InputDevice, and gear changes still require
telemetry acknowledgement. The Automatic-mode handoff remains owned by
CoastingController; this extraction adds no mode toggles and changes no
recovery policy.

The processor is a small production-code boundary rather than a test-only
controller: replay can call the same per-frame decision/acknowledgement path
after a trace reader and deterministic input sink are implemented. The SCS
callback remains responsible for SDK sampling, freshness gates, configuration
reload, persistence, diagnostics, and trace recording.

### Telemetry safety and graceful degradation

The controller requires fresh (within the two-second telemetry freshness window) per-frame samples for engine RPM, road speed, effective engine throttle, service-brake input, selected gear, and effective clutch. If any of these values is absent or stale, queued control input is cancelled and automatic shifting pauses. The clutch channel is explicitly subscribed with `SCS_TELEMETRY_CHANNEL_FLAG_each_frame`: an old released-clutch sample must not authorize a shift if the clutch state is no longer being reported.

The separate physical-pedal throttle channel (`truck.input.throttle`) is optional. When it is fresh, it is used to distinguish the driver's foot from cruise-control torque demand. If it is unavailable or stale, ordinary shifting can continue using effective throttle as a conservative fallback. Cruise neutral sailing is disabled in that condition because EcoDrive cannot prove that the physical pedal is released. Once physical-throttle samples return, the normal cruise-sailing decision becomes available again. Cruise, fuel, navigation/placement, motor-brake, retarder and speed-limit channels are optional; their dependent features degrade without disabling core shifting.

3. **Decision/state logic**
   - `Shifter` evaluates RPM, throttle, speed trend, brake state, cargo and grade biases, cruise state, and gear limits.
   - `CoastingController` starts cruise-triggered Neutral sailing on the first eligible released-pedal frame at least 0.25 m/s above the saved set speed. It stays in Neutral/Automatic through that target; the saved target alone does not request Drive. Physical pedal, effective cruise-control torque demand and cruise cancellation request restoration. Optional downhill overspeed, service-brake and retarder/motor-brake exits require explicit configuration and a sustained, debounced condition; their defaults are disabled, and optional channel triggers require fresh samples. The separate speed-limit exit requires speed-limit awareness, a fresh positive posted limit, a positive speed trend, and a configured margin above the limit; its margin defaults to zero. All exits use the existing ratio/RPM-verified recovery path; safety exits do not synthesize accelerator input or resume cruise. In-gear coasting supplies a final RPM-safe target to the acknowledged multi-step shifter.
   - `AdaptiveLearner` records cruise-economy shift outcomes, adjusts the RPM floor, and persists learned buckets by truck and transmission configuration.
   - `TruckKnowledgeCatalog` also records steady powered-driving observations about once per second. It stores average forward acceleration, RPM, speed, effective throttle, and grade by gear, cargo band, and downhill/level/uphill band. The SCS local vector uses Z-backwards, so forward acceleration is `-Z`. These empirical profiles are persisted with schema v2 (schema v1 cards migrate on load) but do not yet influence gear selection.
   - New truck warm-up requires five minutes of reliable in-gear driving and at least 30 steady-gear observations. Samples are ignored while braking, clutching, using the retarder/motor brake, shifting, sailing, or when acceleration telemetry is stale.
   - `TripTracker` maintains separate job and plugin-session totals for distance, drive/coast time, fuel, RPM, and shift counts.

4. **Input delivery — `input_device.cpp`**
   - Controllers enqueue semantic commands rather than directly changing the game state. The registered device is `SCS_INPUT_DEVICE_TYPE_semantical`, so its input names map directly to SCS game mixes and are not user-configurable keyboard bindings. EcoDrive emits `gearup`, `geardown`, `gear0`, `transemi`, `geardrive`, `dclutch`, and `cruiectrlres`; users do not need to assign physical keys to these virtual actions.
   - The player's ordinary accelerator remains a physical game input. In cruise-sailing Neutral, physical throttle above the 2% release threshold immediately requests re-engagement. For Neutral entered outside cruise sailing, `restore_throttle` (10% by default) is a direct pedal trigger; sustained throttle can also qualify at the separate 5% drive-intent threshold after three update-equivalents. In either case, CoastingController chooses/requests a road-speed-safe gear; EcoDrive never creates throttle input itself.
   - The SCS input callback emits a button press and holds it until the first callback of the following game frame emits the release. Further polling in the same frame returns `SCS_RESULT_not_found`.
   - If the semantic input device becomes inactive, all not-yet-emitted commands are discarded, including mode-toggle, Drive, gear and cruise-resume requests. A press already delivered to SCS retains only its matching release; no following queued command is preserved. The input device increments an inactivity generation, which Telemetry checks on the next frame so even a brief deactivate/reactivate cycle clears the shifter and coasting/recovery handoff. This does not send an inverse mode toggle or claim to know the game's actual mode; the old handoff is abandoned and control resumes only from fresh telemetry and the documented startup assumption. Persistent learning/catalogue data is unaffected.
   - A telemetry-only pause is different: while the input device remains active, a temporary missing/stale telemetry interval may preserve an in-flight handoff. Input-device inactivity always abandons it.
   - Multi-gear upshifts use a bounded, ratio-validated burst of two or three `gearup` presses under virtual-clutch hold. `InputDevice` atomically claims the clutch and burst while holding the event mutex, waits 25 ms after the clutch PRESS is emitted, then emits each gear-up PRESS with its normal next-frame RELEASE. A 25 ms inter-pulse delay starts only after each RELEASE is emitted. While active, the burst owns the event stream and blocks other commands, including after the last pulse until Shifter completes or cancels the transaction. Intermediate gear readbacks count as progress only up to the number of pulses actually emitted. After every pulse/release has drained, Shifter allows 45 update-equivalents for delayed final telemetry; if the target is still missing, it releases only its own clutch and completes the remaining adjacent shifts through telemetry acknowledgements. Multi-gear downshifts are not burst: they still wait for each intermediate gear readback, and in-gear coasting rechecks live landing RPM before each remaining downshift. A separate single-step priority slot preserves safe post-neutral cruise recovery while cruise-resume retries are pending. Once telemetry reports a nonzero selected cruise speed, pending resume requests and remaining retries are cancelled; any already-delivered cruise button press is still released on the next input frame.

### Logging and persistence boundaries

`Telemetry` remains responsible for deciding *what* domain data to save and
when. It serializes `AdaptiveLearner` profiles and `TruckKnowledgeCatalog`
cards through their existing versioned stream APIs, but it no longer opens
files, rotates logs, discovers its own DLL path, or owns a map of pending
serialized writes. The two data families keep separate filenames and keys;
their schemas and migration readers are deliberately unchanged. Truck-catalogue
schema v5 also stores passive post-shift quality summaries, keyed by shift
purpose and acknowledged source/destination gear; schema v1–v4 remain readable.
Those summaries are observational only and are not currently consumed by
shifting decisions.

`PersistenceStore` owns the physical I/O boundary. It resolves the directory
of the module containing EcoDrive (so a renamed DLL still writes beside
itself), exposes the existing adaptive-profile and truck-catalogue path
conventions, reads complete binary snapshots, and replaces saved snapshots
through a sibling temporary file followed by a write-through atomic rename.
Each temporary file has a process-local unique suffix so concurrent saves do
not contend for one shared `.tmp` name. Failed replacement removes only the
temporary file; the previous valid destination is left intact.

Deferred snapshots are kept by destination path, latest value wins, and retry
order is stable by path. Before a managed profile/catalogue destination is
replaced, the complete pending set is written to the sibling
`ecodrive-pending-saves.dat` write-ahead journal using its own atomic
replacement. The journal has a versioned binary envelope and bounded entry,
path, snapshot, and total sizes. Startup restores only structurally valid
entries whose paths are in the plugin data directory and name an EcoDrive
learning profile or truck catalogue; corrupt, duplicate, oversized and
out-of-scope entries are rejected. A journal entry remains until its matching
destination snapshot is committed and the updated journal is atomically saved.
A crash after the destination write but before journal cleanup can therefore
replay the same complete snapshot, not an older one. Adaptive-profile and
truck-catalogue serializers, filenames, and versioned data schemas remain
separate. Telemetry still forces a final retry during shutdown and warns if
any snapshots remain queued.

`FileLogger` owns `ecodrive.log` independently of the SCS logging callback.
The active file is capped at 8 MiB and the previous generation is retained as
`ecodrive.log.previous`. Informational messages flush in batches of 16;
warnings and errors flush immediately, and shutdown always flushes/closes the
stream. Rotation uses a same-directory replacement and does not delete the
existing active log or backup if the rename fails. The file logger is
synchronous and mutex-protected; no background thread or blocking disk work
was added to the telemetry trace writer.

`FilePathUtils` converts between UTF-8 service paths and native Windows
wide-character paths. It uses address-based module discovery rather than a
fixed DLL name and adds the Windows extended-length prefix for long absolute
paths. The trace recorder uses the same native conversion for trace-file
rotation so trace captures continue to work from non-ASCII and long plugin
directories.

## Source map

| File | Responsibility |
| --- | --- |
| `plugin.cpp` | SCS plugin lifecycle and exported entry points. |
| `telemetry.h/.cpp` | Channel subscriptions, telemetry snapshots and freshness gates, configuration events, lifecycle coordination, persistence, and trace capture. |
| `frame_processor.h/.cpp` | SCS-independent per-frame controller sequencing, shift arbitration, and gear/input acknowledgement processing over an explicit telemetry snapshot. |
| `trace_reader.h/.cpp` | Strict schema/build-aware JSONL parsing and mapping recorded game telemetry/configuration into production frame-processor inputs. |
| `file_logger.h/.cpp` | Bounded `ecodrive.log` output, severity-aware flush policy, one-file rotation, and lifecycle flushing. |
| `persistence_store.h/.cpp` | UTF-8 module-relative paths, binary reads, atomic snapshot writes, write-ahead journal recovery, and deferred-write retries. |
| `file_path_utils.h/.cpp` | Renamed-DLL-safe module discovery and UTF-8/extended-length Windows path conversion. |
| `input_device.h/.cpp` | Semantic inputs, normal and recovery-priority command queues, clutch-held gear-up burst sequencing, cancellation, and press/release events. |
| `shifter.h/.cpp` | RPM/load/cruise shift decisions, ratio-backed burst upshifts, acknowledged sequential fallback/downshifts, confirmation, and timeout handling. |
| `coasting_controller.h/.cpp` | In-gear coasting eligibility and RPM-safe targets, authoritative `SailingPhase` lifecycle, neutral recovery, and manual override handling. |
| `adaptive_learner.h/.cpp` | Gear-pair/load/speed-trend buckets, automatic shift-context capture, post-shift RPM/speed summaries, cruise RPM-floor adjustment, and backward-compatible versioned persistence. |
| `trip_tracker.h/.cpp` | Runtime efficiency metrics and periodic report formatting. |
| `config.h/.cpp` | Defaults, parser, value clamping, and live reload. |
| `shift_types.h` | `SailingPhase`, `ShiftPurpose`, and `PowertrainContext`. |
| `tests/unit_tests.cpp` | Component-level tests for parsing, calculations, state machines, input scheduling, and trip metrics. |

## Powertrain model

`PowertrainContext` contains the truck's forward ratios, differential ratio, wheel radius, RPM limit, detected load, grade estimate, retarder/motor-brake state, and speed limit.

When ratios and differential ratio are available, estimated engine RPM is calculated from road speed, wheel radius, gearbox ratio, and differential ratio. Wheel radius is initially estimated and then slowly calibrated from speed/RPM/ratio samples. Moving neutral recovery selects a ratio-backed gear near 1250 RPM (capped at 1700 RPM) and rejects candidates above the detected engine limit minus a 150 RPM margin. If speed telemetry is invalid, ratios are unavailable, or no ratio-backed gear is safe, recovery is deferred rather than guessing. At or below 2.5 m/s, it uses the configured takeoff gear. After cruise is re-engaged, the next ratio-backed gear is checked at both current road speed and the cruise target speed, with the same engine RPM ceiling and safety margin; if no candidate fits both, EcoDrive holds the current gear rather than issuing a speculative upshift.

Neutral recovery holds the clutch while it advances through one gear at a time. Each step waits for the engine-gear telemetry to confirm the previous step; the clutch is released only after the selected safe target gear is confirmed. A timeout or external gear change aborts recovery and releases the clutch.

Cruise sailing starts while cruise is engaged, speed is at least 8 m/s and 0.25–2.0 m/s above the saved set speed, both physical and effective throttle are released, service brake is inactive, and no shift or in-gear coast transition is active. The entry decision occurs on the first eligible frame; the ordinary in-gear coast debounce does not delay it. Automatic retarder and motor-brake activity do not block entry. EcoDrive records the target and measured entry gear/RPM/speed before requesting Neutral, then switches to Automatic. Crossing the saved set speed or overspeeding while already sailing does not itself request Drive. The game remains in Neutral until physical pedal input above 2%, manual drive intent, effective cruise torque demand above 5%, an observed cruise cancellation, or the low-speed safety threshold (2.5 m/s) requests restoration. Service brake, retarder and motor-brake activity alone do not end Neutral sailing. The game's Automatic mode selects a forward gear; EcoDrive returns to Sequential only after that selection is confirmed as ratio- and RPM-safe. A physical-pedal or cruise-torque-demand recovery requests cruise resume after a safe gear is confirmed; explicit cancellation suppresses resume. The SDK does not expose a distinct player cruise-cancel event, so a cancellation simultaneous with the game's initial Neutral-entry disable cannot be distinguished from that expected side effect.

### Neutral-sailing phase ownership

`CoastingController` is the sole owner of the Neutral-sailing lifecycle. Its
`SailingPhase` value is the authoritative workflow state; Shifter and
Telemetry consume derived predicates and cannot independently advance the
lifecycle with competing handoff booleans.

The normal cruise-sailing path is
`idle → neutral_entry_pending → neutral_sailing →
automatic_selection_pending → sequential_return_pending`. Neutral entry is
not considered complete until gear telemetry confirms gear 0. A failed
Neutral command or a manual takeover aborts the transaction. Once the driver
or a safety condition requests recovery, Automatic remains responsible for
gear selection until a ratio- and RPM-safe forward gear is confirmed. The
return-to-Sequential phase remains active until SCS actually emits the second
`transemi` press; a queued command alone is not treated as a completed mode
change.

After the return keypress, a required cruise restart passes through
`cruise_resume_pending` and only moves to `post_neutral_recovery` after the
resume command is accepted by the input device. When cruise restart is not
required, the flow moves directly to post-neutral recovery. A Sequential
restore outside cruise sailing uses `gear_restore` before the same
cruise-resume/post-neutral completion stages. `completed` and `aborted` are terminal outcomes for that transaction; a
new sailing entry may also replace a recovered post-neutral phase once the
post-recovery entry hold has expired. Input-device inactivity uses the non-preserving reset path and
abandons any assumed mode handoff. A telemetry-only reset may preserve an
active Automatic handoff and its associated ratio/input sequence snapshot.

Facts that are not workflow phases remain separate: whether cruise was
observed active after Neutral entry (so its later disappearance is a real
cancellation), whether cruise should be resumed, whether a semantic keypress
has actually been emitted, and which component currently owns the clutch.
In particular, the game's expected cruise-disable side effect during Neutral
entry does not by itself mark the cruise session as cancelled.

### Automatic handoff diagnostics and safe recovery

While waiting for ETS2 Automatic to select a safe forward gear, EcoDrive writes a status line every five seconds when shift logging is enabled. It reports elapsed wait, current gear and road speed, whether `transemi` and `geardrive` are queued or have actually been emitted, and the last rejected gear with its reason (missing/invalid ratio, rolling/configured minimum, or predicted RPM). These are input-delivery observations only. The SCS SDK does not provide authoritative gearbox-mode readback, so an emitted mode-toggle key is **not** proof that the game changed modes. There is deliberately no timeout-driven inverse toggle, sequential gear pulse, or clutch release.

If the handoff remains waiting, use a conservative manual recovery:

1. Bring the truck to a complete stop with the service brake in a safe location. Do not try to solve the wait by repeatedly pressing the gearbox-mode toggle.
2. Check the gearbox mode and selected gear using ETS2's own in-game display. EcoDrive cannot determine that state from the SDK.
3. Use ETS2's own controls while stationary to select Sequential mode if needed, then select a suitable low-speed forward gear. Confirm that the in-game display shows both Sequential and a forward gear.
4. Increase `gearbox_mode_resync_request` in `ecodrive.cfg` by one and save the file. The value must be greater than every request already processed in this plugin session; the value present at plugin startup is only a baseline. This is an operator acknowledgement, not a command to toggle the mode.
5. EcoDrive accepts the request only with an active semantic input device, fresh required telemetry, speed at or below `0.10 m/s`, and a valid forward gear. It cancels unsent commands and stale controller state, then resumes automatic control on a later frame. It does not emit `transemi`, a gear-up/down, Neutral, or Drive selection during this reset. If a request is made while moving, in Neutral/Reverse, or with the input device inactive, that counter value is consumed and the lockout remains; increase it again after the safe conditions are met.

An input-device deactivation or shutdown during an unfinished managed Neutral/gearbox recovery—including `cruise_resume_pending` and `post_neutral_recovery` after the return-toggle press has been emitted—also sets a persistent resynchronization lockout. Reactivating the semantic device does not silently assume Sequential or resume shifting; the driver must complete the procedure above. Manual mode changes outside a handoff cannot be observed by the SDK either, so use the same procedure whenever the actual in-game mode may have diverged from EcoDrive's assumption. If the displayed mode is ambiguous, remain stopped and do not send a speculative inverse toggle or gear command.

Manual input remains subject to the existing restore safety checks: an unsafe or unverified gear readback must not release a protected recovery hold. A diagnostic wait message never changes that safety policy.
The optional grade estimate is derived from the Euler pitch in `truck.world.placement`, converted from SCS turn units to radians and then to slope percentage with `tan(pitch) * 100`. EcoDrive rejects non-finite or implausible pitch samples, clamps the estimate to +/-25%, and applies an elapsed-time exponential moving average with a 0.1582-second time constant (approximately 90/10 at 60 Hz). The old local-acceleration proxy is not used. New configurations enable grade detection by default; existing configurations that explicitly set `grade_detection_enabled=false` remain opted out. At the telemetry boundary, disabled, stale or invalid pitch grade is replaced with 0% for every controller and learning context, preventing cached pitch from leaking into decisions or grade-bucketed observations. The raw pitch estimate remains diagnostic-only and is labelled unvalidated in snapshots; compare it with steady-speed flat-road acceleration baselines across truck and suspension configurations before relying on it.

### Bounded telemetry trace capture

When `telemetry_trace_enabled=true`, the frame-end callback snapshots each eligible control frame, including paused states for input inactivity, missing/stale required telemetry, incomplete truck metadata, and stopped engines. Each JSONL frame stores its sequence/status and elapsed-update time; truck identity and transmission ratios; powertrain context; telemetry values and per-channel freshness/availability; controller and shift state; queued versus emitted input state; the configuration snapshot; and actual semantic input press/release events delivered to SCS. Gear acknowledgements are represented by the game-reported gear and previous-gear values in the frame stream rather than inferred from a requested destination.

The SCS input callback writes each emitted press/release to a fixed 64-event ring. The frame-end callback drains that ring into the current frame and records any overflow count. The trace writer uses a bounded 120-frame queue and a dedicated worker thread for JSON serialization and disk writes; it flushes every 60 frames. If the writer queue fills, capture stops rather than silently losing a frame. A configured file-size limit (1–64 MB) similarly stops capture before a record would exceed the cap. A new capture rotates the previous file to `ecodrive-trace.jsonl.previous`. The capture is disabled by default and is independent of `logging_level`.

The production controller orchestration and shift-decision/acknowledgement sequence is extracted into `TelemetryFrameProcessor`. The current trace writer emits schema 3. In addition to the schema 2 replay inputs, each frame can carry stable decision codes for accepted shift requests, skip-shift planner rejection, and Neutral-sailing/Automatic-handoff phase transitions (including from/to phase values). These are event fields: they are populated only on the frame where a new decision occurs, and skip-shift rejection codes are de-duplicated until the reason changes. The session header records schema, build ID, format, and byte limit. The current shift codes use the `shift.accepted.*` family; skip planner rejections use stable `skip_shift.rejected.*` values (disabled, destination limit, unavailable ratio, throttle gate, cargo limit, speed trend, RPM window, landing window, or no safe candidate). Sailing transition codes identify the cause, including Neutral entry requested/confirmed/failed, restore started/confirmed/cancelled, Automatic gear confirmed, Sequential return requested, cruise resume queued, recovery-gate changes, manual override, and input-interruption abandonment. Human-readable `ecodrive.log` output remains unchanged.

`TelemetryTraceReader` validates the JSONL records, requires contiguous frame indices and a matching end-marker count, checks schema/build compatibility, rejects malformed or truncated captures, and reconstructs the recorded `TelemetryFrameInput`, `PowertrainContext`, and `Config`. Schema 1 captures are intentionally not replayable because they omit some decision inputs. Schema 2 captures remain replayable with empty decision-code fields; schema 3 adds the structured decision diagnostics. The reader can pass an active frame to the same `TelemetryFrameProcessor` used by the live plugin. It uses only the telemetry-reported gear; `requested_gear` and recorded input edges remain diagnostics, never simulated acknowledgements.

Non-active status frames remain available for the replay driver to handle lifecycle resets. The fake-host input-sink contract now compares accepted command intents with actual press/release edges and keeps gear acknowledgement telemetry-only. The golden replay target now also exercises a two-step skip-shift burst across multiple frames, including clutch/gear press-release ordering and telemetry-only intermediate/final gear acknowledgement. The remaining replay gap is the complete Neutral → Automatic → game-selected gear → Sequential/cruise recovery lifecycle, plus broader skip-shift abort/fallback fixtures. The reader and processor do not invoke SCS APIs.

## Build targets and plugin boundary

The project builds the controller and supporting implementation once as the `ecodrive_core` static library. The `ecodrive` Windows DLL contains only the SCS Input/Telemetry lifecycle entry points from `src/plugin.cpp` and links the core library. The unit-test executable links the same core library and compiles the small plugin wrapper into its test host so the SCS lifecycle callbacks can be exercised against the fake host.

DLL-only compile definitions (`_USRDLL` and `SCS_PLUGIN_EXPORTS`) and the `ecodrive.def` export list are applied only to the DLL target. Compile-time guards reject leakage of those definitions into the core or test host. CTest also inspects the built DLL export table and requires the four SCS entry points. This keeps the core reusable without turning the test executable into a plugin DLL or requiring the game runtime.

## Persistence recovery

Persistence recovery is record-based after a supported schema header has been accepted. Adaptive profiles are loaded into a temporary bucket table; malformed, out-of-range, duplicate or truncated bucket rows are skipped, while the first occurrence of a bucket index owns that ID. A profile containing rows but no valid bucket is rejected and leaves the current learner unchanged. The truck catalogue similarly maps each original CARD-row ordinal to its compacted in-memory index: malformed or duplicate cards are skipped, and JOB/GEAR rows referencing a rejected, missing or duplicate card are discarded rather than attached to a different truck. Unknown row types are skipped and counted. Invalid headers, stream I/O errors, and files with no usable records fail closed without mutating the current catalogue/profile. Empty header-only snapshots remain valid. Adaptive shift files use schemas v1–v3; the truck-knowledge catalogue uses schemas v1–v5, with schema v4 adding a separate PRIOR provenance row and schema v5 adding passive shift-quality summary rows.

Each loader exposes a persistence report with seen, retained and rejected row counts; the catalogue also reports dependent JOB/GEAR rows skipped. When some records survive, Telemetry logs the recovery totals and serializes the recovered in-memory snapshot through the existing atomic writer. A failed atomic write is retained in the deferred-save queue and write-ahead journal for retry after restart. Complete snapshot saves, journal updates and deferred retries are serialized so a retry of an older snapshot cannot overtake a newer save. An invalid deferred domain snapshot is discarded before falling back to the last atomic on-disk copy, so it cannot later overwrite a good file. If no valid record survives, no sanitized empty snapshot is written. Adaptive-profile and truck-catalogue saves both go through `PersistenceStore::save_snapshot()`, which applies the same atomic replacement, write-ahead journalling, latest-pending-snapshot and stale-pending-cleanup policy; their serializers and versioned file formats remain separate. Adaptive-profile schemas 1–3 and truck-catalogue schemas 1–5 remain supported.

## Persistent truck knowledge and progressive learning

EcoDrive retains adaptive shift buckets in exact truck/transmission files. The key includes truck identity, forward-gear count, differential ratio, and reported forward ratios. These profiles are loaded on a valid truck configuration and saved approximately once per minute, on configuration changes, and at shutdown. Changing jobs does not reset the learner; changing trucks saves the outgoing profile and loads the incoming profile.

**Implemented on PR #11:** a second, versioned catalogue file, `ecodrive-trucks.dat`, now stores truck cards across the whole plugin lifetime. Each card records stable identity, brand/model, forward-gear count, reported ratios (including missing-ratio metadata), differential ratio, RPM limit, calibrated wheel radius/sample count, valid driving seconds, accepted observation count, last-used time, and cargo-mass-band history. The catalogue is loaded once per plugin session, retained in memory while switching between trucks, and atomically saved on truck/configuration changes, job boundaries, approximately once per minute, and shutdown. It uses the same deferred-save retry mechanism as adaptive profiles, so a failed write does not discard the latest in-memory snapshot.

New cards count only steady, moving, in-gear driving toward their 300-second (five-minute) warm-up. Standstill, gear transitions, braking, clutch engagement, neutral cruise sailing, and stale/incomplete telemetry are excluded. Adaptive observations continue to accumulate during warm-up, but local recommendations remain disabled until both 300 valid driving seconds and 30 accepted observations have been recorded. Existing exact adaptive profile files remain immediately usable; their established-profile exemption is persisted in the truck card so a later restart does not mistakenly treat a legacy profile as a partially trained new truck. This preserves backward compatibility without forcing a warm-up on already learned trucks.

Adaptive shift profiles now write `ECODRIVE_LEARNING 3`. Version 2 preserves the existing gear-pair/load/speed-trend learning buckets and adds aggregated context for each bucket: starting RPM and speed, throttle, cargo mass, grade, cruise set speed, brake/clutch state, retarder level, motor-brake state, acknowledgement delay, average post-shift speed change, and minimum/peak RPM during the observation window. Accepted observations still require a confirmed one-step cruise-economy upshift and a valid 120-update post-shift window. Invalid context and any intermediate RPM above the configured engine limit discard the observation. A gear-command timeout is counted separately as an acknowledgement failure; it does not inflate successful-observation counts or influence the RPM-floor recommendation. Version 1 and version 2 profiles remain readable; version 1 profiles have no historical context, while version 2 profiles have context but no confidence history. Both are migrated conservatively and rewritten as version 3 on the next save.

Each bucket also stores speed-loss and post-shift-RPM variance, sample quality, confidence, and its last update time. Sample quality reflects both outcome stability and the ratio of acknowledged shifts to timed-out commands. Confidence rises with repeated evidence (reaching its sample-count ceiling after eight accepted observations) and decays with a 90-day half-life. The local adaptive RPM-floor recommendation requires at least five accepted observations and confidence of at least 0.50; local per-gear biases also require the destination truck's warm-up to be complete and fresh, stable operating context. Low-confidence or noisy buckets leave the baseline unchanged. Legacy v1/v2 buckets are assigned moderate, not full, confidence and conservative spread estimates because their historical variance cannot be reconstructed.

The catalogue creates reusable cards only when at least some usable transmission geometry is available. Exact identity+gearbox matches take precedence. When no exact card exists, the compatible-prior selector evaluates every eligible card (including another transmission variant of the same identity and cards from other identities), but only with complete position-aligned ratios, the same gear count, both differential ratios present, ratio and differential differences no greater than 3%, and engine RPM-limit difference no greater than 5%. It ranks candidates by the equally weighted normalized average-ratio, differential and RPM-limit distances; ties are broken deterministically. Candidates must be locally trained, contain at least 30 quality samples, have a valid last-used timestamp and be no older than 180 days. The selector returns one donor, its geometry score, confidence, timestamp and age; it never blends donors or uses brand/model names as compatibility evidence.

### Shift-quality feedback into cruise-economy control

The Shifter evaluates acknowledged supported automatic shifts over a bounded 120-update post-shift window. Interrupted, invalid, wrong-gear, clutch-disengaged and ambiguous observations are censored. Completed results are aggregated in the active truck/transmission card in `ecodrive-trucks.dat` schema v5, keyed by original shift purpose and source/destination gear pair. The catalogue retains aggregate counts, score mean/variance, RPM/speed outcomes, grade and cargo context; it does not store raw frame telemetry.

Only an exact-card adjacent `cruise_economy` summary can influence the matching cruise upshift. It requires at least eight completed results, grade within 2 percentage points of the saved mean, cargo within the greater of 5 tonnes or 35% of current cargo, and score standard deviation no greater than 20 points. The recommendation is staged by evidence count: poor results raise that pair's RPM floor by 10/15/25 RPM at 8/16/32 samples; consistently clean results lower it by 5/10/15 RPM. Mixed or unstable outcomes return a neutral recommendation. The summary is recomputed from persisted aggregates, so later outcomes can roll an earlier recommendation back toward zero without a latched command or separate mutable adjustment state.

When grade detection is disabled, the telemetry boundary supplies 0% grade and quality matching uses that neutral band; stale grade is not required in the disabled mode. Once a matching summary owns a pair, it suppresses the parallel adaptive shift-bucket adjustment for that same decision, even when the quality recommendation is neutral. The live throttle/speed baseline remains, and separate per-gear truck-performance evidence may still contribute its bounded bias. The result changes only the cruise-economy RPM floor, never a requested gear. The 950–1200 RPM working band, ratio-derived landing checks, engine-limit margin, anti-hunting holds, brake/load downshifts, and all protective interlocks remain authoritative. A compact diagnostic is logged only when a qualified recommendation changes and shift logging is enabled.

The current SCS gear telemetry cannot distinguish a manual input that coincides exactly with an automatic requested-gear acknowledgement. Feedback is therefore limited to repeated exact-card cruise-economy evidence; other shift purposes remain diagnostic until their own control policies are separately validated.

The donor's adaptive file is loaded into a separate read-only `AdaptiveLearner`; the destination's local learner and card observations are not changed. Donor shift buckets are checked against the destination engine RPM limit. Only equivalent one-step gear-pair / throttle / speed-trend buckets are eligible, and cargo band, grade, throttle, cruise target, brake, clutch, retarder and motor-brake context must match. Donor post-shift RPM is scaled by the destination/source overall ratio for the candidate gear; the scale is also included in the confidence penalty. During the destination's 300-second / 30-observation warm-up, the result can change only the existing cruise-economy RPM floor by at most +/-25 RPM. It cannot issue a gear command, affect ordinary Sequential upshift thresholds, satisfy local warm-up, or bypass live ratio/RPM/clutch safety gates. The nudge fades linearly to zero as local warm-up completes. A schema-v4 PRIOR row persists the source identity, geometry score, confidence, evidence timestamp and age without copying donor observations or wheel-radius calibration. Cargo-band job history remains separate and is not copied. Existing adaptive schemas v1–v3 and catalogue schemas v1–v3 remain readable and migrate on save to their current versions.

### Remaining integration work

- **Shift-quality scope:** the evaluator records supported automatic shift outcomes across purposes, but only exact-card cruise-economy upshifts currently feed the bounded RPM-floor recommendation described above. Other purposes remain diagnostic until separately validated.
- **Cargo outcomes:** per-gear card observations and job cargo-band speed-loss history are persisted. Cargo job history does not yet influence control; only strictly context-matched cargo evidence is used by existing adaptive/donor matching.
- **Operations:** read-only truck-knowledge diagnostics and safe active-profile reset/export controls are implemented. Keep the donor and destination adaptive files separate; validate the operator workflow after installing a build.

## State and timing considerations

- Channel values such as RPM, speed, throttle, brake, clutch, gear, cruise and fuel are atomic.
- `PowertrainContext` and truck/job configuration are protected by `state_mutex_` when being updated or copied.
- Input requests use atomics for the normal command slot, the single-step recovery-priority slot, frame gates and cruise-resume attempt state. Input event and cancellation paths are serialized; logger access is separately synchronized. Cruise-resume retry delays use a monotonic clock. Gear changes are queued one at a time and the next step waits for engine-gear telemetry acknowledgement.
- Control timers retain their `_updates` config names for backwards compatibility, but thresholds are scaled as 60 Hz-equivalent units using monotonic elapsed frame time. Long frame pauses are capped at 250 ms per update so timers do not all expire immediately when the game resumes.
- RPM, speed, effective throttle, brake, gear and clutch use the SCS `each_frame` channel flag. Physical-pedal throttle is optional, but also requests `each_frame` when registered. The runtime pauses automatic control and cancels queued commands if any required channel has not refreshed for two seconds.
- The Shifter scores each acknowledged supported shift over a 120-update post-shift
window. It censors interrupted or ambiguous observations, including wrong-gear
and clutch-disengaged samples. Completed summaries are attributed to the
original purpose and gear pair and saved in the active truck card. Qualified
exact-card cruise-economy summaries provide the bounded RPM-floor feedback
described above; other purposes remain diagnostic-only.

Adaptive learning advances by elapsed time and is saved periodically, when the detected truck/transmission changes, and during shutdown.
- During a multi-upshift burst, intermediate readbacks count as progress only when their gear is reachable using the number of gear-up presses already emitted. A readback that jumps beyond emitted pulses is treated as external/manual input; the Shifter never queues more burst pulses in response to telemetry.
- The burst has a hard four-step input-layer limit and a three-step planner limit. Shifter records the pulse counter before requesting a burst so even an unusually fast input callback cannot be missed.
- Shift confirmation is ticked every telemetry frame. Ordinary gear commands, sequential fallback steps, and neutral restoration steps have 120-update (2-second) acknowledgement windows. Once all burst pulses and button releases have drained, the controller gives delayed final telemetry 45 update-equivalents before starting a sequential adjacent-gear fallback from the last confirmed gear. A timeout or lifecycle abort cancels only EcoDrive-owned future work and preserves any SCS button release already due.

## Current validation priorities

The component suite covers calculations and state transitions, but some behavior can only be confirmed inside ETS2/ATS.

1. Validate telemetry freshness handling and the new timer scaling at different frame rates.
2. Confirm job statistics reset on a new delivery while session totals continue to accumulate.
3. Confirm saved learning is reloaded for the same truck/transmission and stays separate when transmission ratios change.
4. Continue checking grade estimation, safe landing-RPM calculations, brake signals and retarder signals across representative trucks and transmissions.

## Injectable clocks and deterministic replay

Runtime timing now flows through a shared `TimeSource` interface. Production
uses the real steady and system clocks. Tests and a future trace replay runner
can inject a manually advanced source and supply the original elapsed time
without depending on machine speed or wall-clock scheduling.

The same source is passed from `Telemetry` to `InputDevice`, `Shifter`,
and `AdaptiveLearner`. Monotonic time controls telemetry freshness, frame
elapsed time, automatic-shift cooldowns, and delayed cruise-resume retries.
Wall time controls persisted adaptive-observation timestamps and confidence
decay. Existing constructors keep the production clock by default.

The unit tests verify the delayed input retry boundary, the exact automatic
shift-cooldown boundary, adaptive timestamps, and telemetry freshness with a
manually advanced clock. This is the deterministic-clock prerequisite only:
the JSONL trace reader, per-frame configuration/state restoration, replay
driver, and golden trace comparisons are still follow-up work. Replay must
continue to treat requested commands, emitted SCS input edges, and telemetry
gear acknowledgements as separate events.

## Build and CI

The CMake project uses C++17 and builds the `ecodrive` shared library. With `BUILD_TESTING=ON`, it also builds `ecodrive_unit_tests` and registers it with CTest. The Windows GitHub Actions workflow builds Debug and Release, runs CTest in both configurations, and uploads the Release DLL. GitHub Releases are published only from explicit `v*` version tags, so merging a pull request cannot overwrite an existing release tag.

See the root [README](../README.md) for build and installation instructions.
