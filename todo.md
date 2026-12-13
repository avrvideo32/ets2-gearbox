# EcoDrive TODO — latest log audit

Audit date: 2026-12-13  
Branch reviewed: `main`  
Log reviewed: `ecodrive.log` (3,669 lines; 454,638 bytes at audit time)  
Latest observed CI: the five most recent workflow runs completed successfully, including the latest `main` push. Passing CI does not validate SCS input behavior in ETS2/ATS.

This checklist records issues found by comparing the latest log with the current source. Items are not marked complete until the stated code/tests or in-game checks have actually passed.

## Priority 0 — safety: neutral recovery and clutch confirmation

- [ ] **P0 — Verify clutch engagement before the first rolling-neutral gear command.** The log contains 29 `FAST RESTORE step` entries. During successful sequences, the plugin advances from neutral through gears 1, 2, 3… while still travelling at roughly 19–21 m/s. There are 49 telemetry snapshots above 2,300 RPM, with a peak of 15,662 RPM; the extreme readings occur in low intermediate gears during these recovery sequences (for example, log lines 253, 339, 1,746, 2,330 and 3,281). The code requests a clutch hold before sequencing, but `CoastingController::update_restore_logic` only waits the configured two updates before issuing gear-up; it does not wait for fresh `truck.effective.clutch` telemetry to confirm that the clutch is actually disengaged. Add a clutch-confirmation gate before the first gear step and keep the drivetrain disengaged until the final RPM-safe target is confirmed. If the clutch never confirms, abort safely and do not send gear-up.
  - **Automated proof:** add tests that no restore gear command is emitted until a fresh clutch sample confirms the required state; cover missing, stale, delayed, and never-confirmed clutch samples, plus cancellation and timeout cleanup.
  - **In-game proof required:** confirm that the SCS `dclutch` semantic input really disengages the clutch on the test truck/transmission and that RPM stays within the engine limit throughout neutral recovery. Do not treat the logged RPM values alone as proof of mechanical over-rev; verify the meaning/readback in game.

- [ ] **P0 — Investigate and eliminate the seven rolling-neutral first-gear timeouts.** All seven `shift timeout -> requested 1, actual 0` events occur during a restore from neutral at approximately 16.6–22.4 m/s (log lines 462, 1,679, 1,898, 2,295, 2,556, 3,256 and 3,383). The log shows clutch press followed by gear-up press/release, but gear telemetry remains zero until timeout. Determine whether the game rejects the command, whether the clutch state is wrong, or whether the selected transmission does not accept this recovery sequence. Preserve the existing safe behavior of aborting rather than repeatedly issuing an unacknowledged command.
  - **Automated proof:** test first-step rejection, no gear acknowledgement, delayed acknowledgement, input-device inactivity, and recovery cancellation; assert that clutch and queued commands are released and that no stale sequence resumes.
  - **In-game proof required:** reproduce once with shift/input logging enabled on the New Actros and record effective clutch, RPM, speed, gear, and input events around the first restore step. Repeat with another transmission type before declaring the fix complete.

## Priority 1 — confirmed logic defects / shift quality

- [ ] **P1 — Preserve active cargo data when truck configuration is refreshed.** The log reports `Active job cargo mass: 20991 kg` at line 7, then receives the valid Mercedes-Benz New Actros truck configuration at line 9. In `Telemetry::handle_configuration`, every truck-configuration callback resets `powertrain_context_.cargo_mass_kg` to zero and clears `has_job`; the later truck callback therefore erases the job mass. Subsequent telemetry snapshots report `Cargo 0.0t` instead of the active 20,991 kg load. Cache the latest job configuration and reapply it after truck metadata refresh, or otherwise preserve the active-job state safely.
  - **Automated proof:** add integration tests for the observed ordering (incomplete truck config → job config → complete truck config), and the reverse ordering (job config → truck refresh). Verify cargo mass, `has_job`, load-adaptive thresholds, and takeoff-gear calculations remain correct.

- [ ] **P1 — Separate cruise torque demand from driver/load downshift intent.** The log records 54 `LOAD downshift` events, including repeated 12→11 requests around 931–937 RPM while the telemetry mode is `CRUISE_ECO` (for example lines 117 and 127, then repeated later). The frame loop passes effective engine throttle (`sim_throttle`, which includes cruise-control torque demand) to both `Shifter::on_speed_sample` and `update_automatic_shifter`. The sustained-load detector can therefore interpret cruise acceleration as ordinary driver-requested load, while the cruise-economy path is also managing upshifts. This is a credible source of gear hunting.
  - Define an explicit policy for a truck that is under cruise torque demand: allow a protective downshift only when it is genuinely needed to maintain speed, but prevent cruise-economy upshifts and load-downshift logic from repeatedly fighting each other.
  - Prefer using physical-pedal throttle for driver-intent decisions while retaining effective throttle / measured speed response for engine-load decisions. Add appropriate hysteresis, cooldown, and a minimum stable interval so adjacent gears do not oscillate.
  - **Automated proof:** add tests for cruise on/off × physical pedal released/pressed × effective throttle high/low × stable/falling speed. Include a regression for the logged 12↔11 pattern and verify that a protective downshift remains possible under genuine sustained load.

- [ ] **P1 — Keep adaptive learning isolated to genuine cruise-economy shifts.** The log contains many adaptive observations, including BAD results near the high-RPM neutral-restore sequences. The learner is designed to evaluate cruise-economy upshifts, but its speed-update path has no direct shift-purpose parameter; confirm that a pending observation cannot survive into neutralization, restore, a manual shift, or unrelated gear changes. Explicitly cancel any pending cruise observation when a non-cruise shift/neutral recovery supersedes it, and reject implausible RPM samples before they can update a bucket.
  - **Automated proof:** begin a cruise-economy observation, interrupt it with neutral sailing/restore and with manual or protective shifts, then assert no observation is recorded from those unrelated states. Add boundary tests for implausible RPM and speed samples.
  - Inspect the saved learning profile for this truck after the fix; provide a reset/migration note if polluted samples need to be discarded.


- [ ] **P1 — Make cruise-speed capture and recovery independent of live cruise telemetry after neutral is selected.** When EcoDrive commands neutral for cruise sailing, ETS2 may immediately clear the live `truck.cruise_control` channel (zero means inactive). The plugin must preserve the last valid nonzero cruise set speed captured before neutral, then compare live road speed against that saved target itself. When speed falls back to the target (using the configured recovery margin and overspeed safety exit), it must select a ratio-verified, RPM-safe gear and re-engage it; it must not wait for the cruise channel to become nonzero before deciding when to recover. After the gear is confirmed, restore/resume cruise at the saved target only when the cruise session is still authorized. If the player explicitly cancels cruise, restore a safe gear without silently re-enabling cruise. This is a core cruise-sailing behavior, not an optional optimization.
  - **Automated proof:** simulate the SCS sequence where cruise reports a valid set speed before neutral, then reports zero immediately after neutral selection while road speed continues to fall. Verify the saved target remains unchanged, recovery starts at the target threshold even though live cruise telemetry remains zero, the RPM-safe gear is selected and confirmed, and cruise resume uses the saved target. Add separate cases for an explicit cancellation, overspeed safety exit, invalid/stale speed, and no RPM-safe gear.
  - **In-game proof required:** confirm in ETS2 that neutral selection clears the live cruise channel, EcoDrive still detects the saved-target crossing from road speed, restores a safe gear, and resumes cruise at the original set speed without driver intervention. Record the speed, target, selected gear, landing RPM, and cruise state in `ecodrive.log`.

## Priority 2 — telemetry availability, state clarity, and diagnostics

- [ ] **P2 — Handle the unavailable retarder telemetry channel explicitly.** Startup reports `WARNING optional telemetry channel registration failed: truck.brake.retarder (result -5)`. Initialization correctly continues because the channel is optional, but the log contains no nonzero retarder samples and no `RETARDER downshift` events. Confirm the channel name/type/result against the SCS SDK and supported game versions. Track whether the channel registered successfully; when unavailable, report the feature as unavailable rather than presenting a permanent zero as measured retarder state. Use the motor-brake channel only as a documented fallback where its semantics are sufficient.
  - **Automated proof:** test optional-channel registration failure and confirm core shifting still works while retarder-dependent logic is gated.
  - **In-game proof required:** verify retarder steps are detected and safe retarder downshifts occur in a truck/game version that exposes the channel.

- [ ] **P2 — Ignore or defer incomplete truck-configuration callbacks.** At startup, the plugin logs an empty truck identity with zero forward gears before it receives the valid Mercedes configuration (log lines 5 and 9). Do not load/reset a learning profile or treat this transient incomplete callback as a real truck. Wait for a usable identity and gear count/ratio metadata, then initialize the truck-specific profile once the configuration is complete. Keep safe defaults while metadata is incomplete.

- [ ] **P2 — Rate-limit repeated “cruise recovery held” diagnostics.** The same `cruise recovery held; no gear is RPM-safe at both current and target speed` message is emitted on 31 consecutive/near-consecutive frames in one wait period. Keep the safety hold, but log on state transition or at a low periodic interval; include current speed, saved cruise target, available candidate gears, and the reason no candidate is safe. Avoid flooding the log while the vehicle is waiting safely.

- [ ] **P2 — Make cruise-economy rejection decisions easier to diagnose.** There are 52 `cruise economy rejected gear` events. These are protective blocks rather than automatically bugs, but the log does not provide enough context to tell whether rejection is caused by a genuinely weak gear, a grade/load transition, or an overly aggressive shift decision. Log the source gear, target gear, cruise set speed before/after, throttle source/value, speed loss, and block expiry. Review whether retry is correctly suppressed until the stated timer/gear/target condition changes.

- [ ] **P2 — Expand telemetry snapshots for shift-safety investigations.** Current snapshots include RPM, speed, throttle, brake, gear, grade, retarder, cargo, and speed limit, but omit effective clutch, physical-pedal throttle, cruise set speed, motor-brake state, and optional-channel availability. Add these values (clearly labelling unavailable/stale channels) so future logs can distinguish driver intent, cruise torque, clutch state, and missing telemetry. Keep logging bounded/configurable.

## Priority 3 — manual validation and release confidence

- [ ] **P3 — Re-run the relevant manual-drive scenarios after the P0/P1 fixes.** Update `docs/MANUAL_VALIDATION.md` with actual outcomes; do not mark these complete from CI alone:
  - M2/M3: heavy cargo and load-adaptive behavior, confirming the 20,991 kg job mass is still visible after truck configuration settles.
  - M5: automatic, sequential, and manual transmission behavior.
  - M11/M12: rolling neutral recovery and standstill takeoff; check clutch confirmation, first-step acknowledgement, RPM, and cancellation.
  - M13/M17: cruise sailing, saved-target monitoring after the game clears live cruise telemetry in neutral, autonomous recovery when road speed falls to the saved target, safe gear re-engagement, cruise resume at the saved target, and explicit cruise cancellation behavior.
  - M7/M8: retarder and service-brake downshifts.
  - M14/M15: pause/menu/input-device transitions and representative behavior at 30/60+ FPS.
- [ ] **P3 — Keep grade estimation disabled until G1–G6 are completed.** The current default `grade_detection_enabled=false` is correct. Do not enable it as a fix for the load/cruise behavior; first validate flat, uphill, downhill, crest, and different-truck cases independently.
- [ ] **P3 — Record a reproducible test manifest for each submitted log.** Include game/version, DLL commit or release, truck/transmission, cargo, relevant config values, and whether the physical-pedal and retarder channels registered. This makes future log comparisons meaningful.

## Findings that are not automatically defects

- The two “required telemetry missing or stale” / “telemetry current again” transitions show the safety pause and recovery path working; investigate only if the pauses occurred during normal uninterrupted gameplay.
- The 31 “cruise economy block cleared after cruise target change” messages may correspond to real cruise-target changes. The current code intentionally clears the failed-gear block when the target changes materially. Log the old/new targets before changing this behavior.
- The 52 rejected cruise-economy shifts indicate the protection is engaging; the priority is to explain why the attempted gear loses speed and ensure the load-downshift and cruise-economy strategies do not fight.
- Latest GitHub Actions runs were green. That verifies the current code builds/tests in CI, not that the semantic clutch, gear, cruise, or retarder inputs work in-game.

## Suggested work order

1. P0 clutch readback gate and rolling-neutral timeout diagnosis.
2. P1 cargo-state preservation and integration regression tests.
3. P1 cruise/load downshift coordination and gear-hunting regression tests.
4. P1 cruise target capture and autonomous neutral-sailing recovery when live cruise telemetry drops to zero.
5. P1 adaptive-observation isolation.
6. P2 retarder availability and incomplete truck-configuration handling.
7. P2 diagnostic/log-noise improvements.
8. P3 manual-drive validation and release notes.
