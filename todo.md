# EcoDrive TODO — latest log audit

Audit date: 2026-12-13  
Branch reviewed: `main`  
Log reviewed: `ecodrive.log` (3,669 lines; 454,638 bytes at audit time)  
Latest main CI at audit time: the five most recent workflow runs completed successfully, including the latest `main` push.  
Latest work-branch CI: PR #11 run [#333](https://github.com/avrvideo32/ets2-gearbox/actions/runs/49153547416) passed Debug build/CTest, Release build/CTest, and Release DLL artifact upload for source/test commit `84755ff`. Passing CI does not validate SCS input behavior in ETS2/ATS.

This checklist records issues found by comparing the latest log with the current source. Items are not marked complete until the stated code/tests or in-game checks have actually passed.

## Priority 0 — safety: neutral recovery and clutch confirmation

- [ ] **P0 — Do not treat a failed first restore step as a manual override; preserve the neutral-recovery state.** There are seven `shift timeout -> requested 1, actual 0` events (lines 462, 1,679, 1,898, 2,295, 2,556, 3,256 and 3,383). In `Shifter::on_gear_update`, a `ShiftPurpose::restore` timeout calls `coasting_.on_manual_override(input, g, ...)` even though the log says the truck is still in gear 0. That routine clears the remembered cruise target, cruise-sailing flags, restore target and post-neutral recovery state, then releases the clutch hold. The failed restore is therefore treated like an intentional driver takeover, and the saved target needed for autonomous recovery is discarded.
  - After the seven timeouts, the log shows 19–61 further gear-0 telemetry snapshots before a nonzero gear appears. Four paths later show gear 1 at 18.98–20.40 m/s with reported RPM of 13,143–15,662 (lines 1,746, 2,330, 3,281 and 3,428); two other paths later show gear 11 at about 20 m/s. These readbacks are a serious safety warning, although the absent clutch readback means the RPM samples alone do not prove mechanical over-rev.
  - **Implemented on draft PR #11:** a restore timeout now enters a protected failure state instead of the manual-override handler. It retains the saved cruise target, restore target, clutch hold and recovery interlock; cancels the queued command; requires a fresh post-timeout clutch sample plus a one-second backoff before retrying; allows at most three timeouts per restore session; accepts the exact timed-out gear if its acknowledgement arrives late; and allows a different manually selected gear to take over deliberately. A terminal failure keeps the clutch held and stops automatic retries.
  - [x] **Automated proof:** regressions cover the first `0 -> 1` timeout, saved-target retention, no retry without a fresh clutch sample, bounded retry, exact late acknowledgement, permanent failure, no duplicate pulse, and explicit manual takeover. PR #11 CI run #333 passed Debug and Release CTest.
  - [ ] **In-game proof required:** reproduce a first-step timeout and confirm the truck remains in a controlled safe state; verify it does not engage first gear at highway speed and that saved-target recovery can still proceed after a safe gear is selected.

- [ ] **P0 — Make the cruise-sailing entry window compatible with its recovery thresholds.** The source permits neutral sailing when speed is at least (target + 0.75) m/s, but immediately requests normal recovery at or below (target + 1.0) m/s; a separate overspeed exit fires at or above (target + 2.5) m/s. The lower thresholds overlap, and there is no entry guard against starting above the overspeed limit. The full log has **nine** sailing requests, and all nine confirm gear 0 before restoration begins:
  - Six entries (lines 1,665, 1,884, 2,282, 2,543, 3,243 and 3,370) start only (0.75–0.76) m/s above target, already inside the (target + 1.0) m/s recovery band. They immediately restore for the logged reason `cruise speed threshold reached`.
  - Three entries (lines 236, 322 and 449) start (2.64), (5.25) and (4.21) m/s above target, already beyond the (target + 2.5) m/s overspeed-exit limit. They immediately start a forced safety restore.
  - **Correction to the initial audit:** neutral was genuinely selected. All nine requests have `shift confirmed -> gear 0` and `cruise sailing confirmed in neutral` log entries. The trip report reaches **3m 36s of coast time** by 36.3 km; `TripTracker::on_rpm_sample` counts this time only when reported gear is 0. So it is wrong to say the truck never spent time in neutral. The problem is that the controller immediately starts a restore attempt on every entry, and most attempts then fail as described in the next P0 item.
  - **Implemented on draft PR #11:** neutral sailing now has a closed entry window from `target + 1.5 m/s` through `target + 2.0 m/s`. This leaves 0.5 m/s hysteresis from both the `+1.0 m/s` recovery threshold and the `+2.5 m/s` overspeed exit. Both the eligibility check and the command-sending method enforce the window, so callers cannot bypass it. Restore logging now records the specific exit reason (driver pedal, brake/retarder, cruise torque, cancellation, overspeed, saved-speed or low-speed threshold).
  - [x] **Automated proof:** tests cover the entry-window edges, the previously observed `+0.75`, `+1.0`, `+2.5` and out-of-range speeds, and verify rejected starts send no neutral command. PR #11 CI run #333 passed Debug and Release CTest.
  - [ ] **In-game proof required:** confirm a real neutral coast interval occurs before recovery, and that recovery starts only at the intended speed threshold. Record entry speed, target, neutral duration, exit reason, and restored gear.

- [ ] **P0 — Verify clutch disengagement readback before each rolling-neutral restore gear command.** The log contains 29 `FAST RESTORE step` entries. The plugin attempts acknowledged one-gear-at-a-time restoration at road speeds around 16.6–21.6 m/s. Across the complete log there are 49 telemetry snapshots above 2,300 RPM, peaking at 15,662 RPM; several later low-gear readings occur after a failed first restore step. `truck.effective.clutch` was not included in the original snapshots, so the log could not establish whether the drivetrain was actually disconnected at those moments.
  - **Implemented on draft PR #11:** clutch telemetry samples now carry a monotonically increasing sequence. Each restore pulse requires a fresh `truck.effective.clutch` sample at or above `0.95` received after the clutch hold was requested and after the preceding gear acknowledgement. The clutch remains held through the final gear confirmation and is released only after another fresh disengaged-clutch sample. Missing, stale, old or insufficient samples do not authorize a gear command.
  - [x] **Automated proof:** tests cover no sample, a pre-hold sample, a fresh but insufficient `0.5` sample, delayed `1.0` confirmation, a new sample after each intermediate gear acknowledgement, final-gear release gating, invalid gear metadata, and stale-telemetry reset. PR #11 CI runs #326 and #333 passed Debug and Release CTest.
  - [ ] **In-game proof required:** confirm that the SCS `dclutch` semantic input really disengages the clutch on the New Actros and that RPM stays within the engine limit throughout neutral recovery. Then repeat on a second transmission type. Do not treat the logged RPM values alone as proof of mechanical over-rev; verify the effective-clutch readback in game.

- [ ] **P0 — Diagnose why ETS2 does not acknowledge the neutral-to-first gear command.** The seven first-step timeouts occur at 16.6–22.4 m/s (lines 462, 1,679, 1,898, 2,295, 2,556, 3,256 and 3,383). Each shows `dclutch -> PRESS`, then `gearup -> PRESS/RELEASE`, but telemetry remains at gear 0 until timeout. The log alone cannot distinguish an SCS semantic-input issue, clutch readback/actuation problem, transmission mode limitation, or game-side rejection. Diagnose the actual cause rather than increasing the timeout or blindly retrying.
  - **Automated proof:** test first-step rejection, no gear acknowledgement, delayed acknowledgement, and input-device inactivity. Assert that no duplicate pulse is sent while one is outstanding and that the timeout path enters the dedicated safe failure state described above.
  - **In-game proof required:** reproduce on the New Actros with effective clutch, RPM, speed, gear, and semantic-input readback visible. Then repeat on a different transmission type before considering the input path fixed.

## Priority 1 — confirmed logic defects / shift quality

- [ ] **P1 — Preserve active cargo data when truck configuration is refreshed.** The original log showed a valid 20,991 kg job mass being erased by a later truck-configuration callback, causing telemetry snapshots to report `Cargo 0.0t`.
  - **Implemented on PR #11:** keep the latest job payload independently of truck metadata. A truck refresh now rebuilds ratios, RPM limit and truck identity while restoring the active cargo mass/`has_job` state. A subsequent job callback replaces the cached payload; an empty job clears both the cached and live context. Lifecycle reset clears the cache.
  - **Automated proof added:** integration coverage exercises incomplete truck config → job config → complete truck refresh, verifies the 30-tonne load survives and still drives the heavy-cargo takeoff floor, and checks an empty job clears it. Debug CTest passed on PR #11 run #349; Release validation is still running.
  - **In-game proof:** confirm cargo remains visible in telemetry after the New Actros configuration settles and that loaded takeoff behavior is appropriate.

- [ ] **P1 — Separate cruise torque demand from load-downshift decisions to stop cruise gear hunting.** The original log records 54 `LOAD downshift` events while in `CRUISE_ECO`, including repeated 12→11→12 cycles around 931–937 RPM.
  - **Implemented on PR #11:** when cruise is inactive, the existing sustained-load downshift behavior is unchanged. When cruise is active, effective throttle still represents engine torque demand, but it no longer triggers a load downshift at stable speed; the controller requires a sustained measurable speed loss of at least 0.05 m/s per update before treating the current ratio as inadequate. The existing stable-update requirement and load-downshift upshift holdoff remain in force. Genuine falling-speed protective downshifts are still allowed.
  - **Automated proof added:** stable-speed cruise torque demand produces no load downshift; sustained speed loss still permits a safe protective downshift. PR #11 Debug CTest passed in run #349; Release validation is still running.
  - **In-game proof:** verify the logged 12↔11 pattern is gone under steady cruise, while a genuine uphill/load speed loss can still trigger a protective downshift.

- [ ] **P1 — Prevent invalid high-RPM observations from contaminating adaptive learning.** The original log contained 18 of 82 adaptive results above 2,300 RPM, including a 14,174 RPM 1→2 result.
  - **Implemented on PR #11:** adaptive observations now receive the configured truck RPM limit and are discarded if the final sample exceeds it. Saved profiles are pruned on load when a bucket's stored average RPM exceeds that truck's current limit; discarded bucket counts are logged. Normal observations remain unchanged.
  - **Automated proof added:** tests reject the 14,174 RPM observation, preserve a normal 1,300 RPM observation, and prune an obviously out-of-range saved bucket while retaining a normal 1,800 RPM bucket. PR #11 Debug CTest passed in run #349; Release validation is still running.
  - **Compatibility limitation:** profile format v1 stores only averages, not individual samples. A historical outlier diluted below the engine limit by many normal samples cannot be identified retrospectively; all new observations are gated.
  - **In-game/profile proof:** after merge, inspect the New Actros profile and confirm no new out-of-range adaptive results are written. A clean profile reset is not performed automatically.


- [ ] **P1 — Verify saved cruise-speed monitoring and exact set-speed restoration after neutral.** The controller captures `remembered_cruise_speed_` before neutral and uses road speed against that saved value in `should_restore_from_cruise_sailing`; it does not need the live cruise channel to become nonzero for the speed-threshold check while the sailing state remains active. However, the log does not prove this end-to-end: seven first-step restore timeouts currently clear the saved target via the manual-override path, and the snapshots do not include the live cruise set speed. After the P0 recovery-failure fix, verify that a zero `truck.cruise_control` value after neutral does not erase the saved target or stop road-speed monitoring.
  - After a successful restore, verify that cruise resumes at the **original saved set speed**, not merely that the cruise-active channel becomes nonzero. In the first completed restore, the entry target is 18.06 m/s (line 236), but the later `CRUISE RECOVERY` diagnostic reports a live target of 19.44 m/s (line 304). This may reflect a game/player target change, so it is not yet a confirmed defect; log the saved target and post-resume live target side by side and establish the cause.
  - The code currently treats a transition from a previously observed active cruise channel to zero during sailing as a cancellation. Because the channel is already observed dropping when neutral is selected, determine whether a later explicit player cancel can actually be distinguished. Use a separate input/cancel event if available; otherwise document and test a conservative policy instead of inferring player intent from this channel alone.
  - **Automated proof:** simulate cruise active before neutral, then a zero live channel while speed falls. Verify saved-target retention, threshold detection while live cruise remains zero, ratio-safe gear confirmation, and exact saved set-speed restoration. Add separate tests for explicit cancel, overspeed, invalid/stale speed, and no safe gear.
  - **In-game proof required:** confirm the truck coasts in neutral, detects the saved-target crossing independently of the live cruise channel, re-engages safely, and resumes the original set speed only when authorized. Record entry target, saved target, live channel value, exit reason, restored gear and landing RPM.

## Priority 2 — telemetry availability, state clarity, and diagnostics

- [ ] **P2 — Handle the unavailable retarder telemetry channel explicitly.** Startup reports `WARNING optional telemetry channel registration failed: truck.brake.retarder (result -5)`. Initialization correctly continues because the channel is optional, but the log contains no nonzero retarder samples and no `RETARDER downshift` events. Confirm the channel name/type/result against the SCS SDK and supported game versions. Track whether the channel registered successfully; when unavailable, report the feature as unavailable rather than presenting a permanent zero as measured retarder state. Use the motor-brake channel only as a documented fallback where its semantics are sufficient.
  - **Automated proof:** test optional-channel registration failure and confirm core shifting still works while retarder-dependent logic is gated.
  - **In-game proof required:** verify retarder steps are detected and safe retarder downshifts occur in a truck/game version that exposes the channel.

- [ ] **P2 — Ignore or defer incomplete truck-configuration callbacks.** At startup, the plugin logs an empty truck identity with zero forward gears before it receives the valid Mercedes configuration (log lines 5 and 9). Do not load/reset a learning profile or treat this transient incomplete callback as a real truck. Wait for a usable identity and gear count/ratio metadata, then initialize the truck-specific profile once the configuration is complete. Keep safe defaults while metadata is incomplete.

- [ ] **P2 — Rate-limit repeated “cruise recovery held” diagnostics.** The original log emitted this message 60 times in one hold period.
  - **Implemented on PR #11:** log the hold on entry and at most once per 120 telemetry updates. The diagnostic now includes current gear, current speed, saved cruise target, candidate gear range and RPM limit. The safety hold itself is unchanged.
  - **Automated proof added:** a 60-update hold emits one message; a further 70 updates emit only one additional reminder. CI validation is running.

- [ ] **P2 — Make cruise-economy rejection decisions easier to diagnose.** There are 52 `cruise economy rejected gear` events. These are protective blocks rather than automatically bugs, but the log does not provide enough context to tell whether rejection is caused by a genuinely weak gear, a grade/load transition, or an overly aggressive shift decision. Log the source gear, target gear, cruise set speed before/after, throttle source/value, speed loss, and block expiry. Review whether retry is correctly suppressed until the stated timer/gear/target condition changes.

- [ ] **P2 — Verify fuel telemetry units and the trip-consumption calculation.** The final report shows only 0.02 L consumed over 36.3 km (0.1 L/100 km). `TripTracker` calculates consumption from decreases in `truck.fuel.amount`; the log does not establish that the registered channel is being reported in litres or that these small changes represent actual burn. Confirm the SCS channel's units and sampling behavior, then compare the reported amount with the in-game fuel change. If the channel is unavailable or not a reliable litre value, label consumption unavailable rather than presenting a misleading efficiency figure.
  - **Automated proof:** test valid litre deltas, noise below the threshold, refuelling, sparse samples, and channel unavailability/unit conversion.
  - **In-game proof required:** compare the plugin report with the truck's actual fuel decrease over a meaningful distance.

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
- The 39 “cruise economy block cleared after cruise target change” messages may correspond to real cruise-target changes. The current code intentionally clears the failed-gear block when the target changes materially. Log the old/new targets before changing this behavior.
- The 52 rejected cruise-economy shifts indicate the protection is engaging; the priority is to explain why the attempted gear loses speed and ensure the load-downshift and cruise-economy strategies do not fight.
- Latest GitHub Actions runs were green. That verifies the current code builds/tests in CI, not that the semantic clutch, gear, cruise, or retarder inputs work in-game.

## Suggested work order

1. **Merge PR #11 only after review, then run M11 in ETS2 on the New Actros.** Verify that the clutch readback reaches at least 0.95 before each restore pulse, that it stays held through the final gear acknowledgement, and that release happens only after a new post-acknowledgement sample.
2. **During M11, investigate the neutral-to-first acknowledgement.** Record the semantic `dclutch` and `gearup` press/release events, effective-clutch readback, gear, speed and RPM. Check normal recovery, a controlled failed/late acknowledgement if reproducible safely, bounded retries, and manual takeover. Repeat on another transmission type.
3. **Run M13 in ETS2.** Start cruise sailing only 1.5–2.0 m/s above the set speed, confirm a genuine neutral coast interval, then verify the saved-speed and overspeed exits and their logged reason. Confirm the selected gear is safe and cruise resumes only after confirmation.
4. P1 preserve cargo-state data across truck configuration refreshes.
5. P1 separate cruise torque demand from load-downshift decisions and remove the confirmed gear hunting.
6. P1 reject high-RPM adaptive observations and prevent learning before neutral recovery is complete.
7. P1 verify saved cruise target monitoring, explicit cancellation, and exact set-speed restoration.
8. P2 verify fuel telemetry units and consumption reporting; handle unavailable retarder telemetry.
9. P2 handle incomplete truck callbacks and reduce repetitive recovery diagnostics.
10. P3 complete remaining manual validation and release notes.

PR #11 has passing automated Debug/Release CI, but its three P0 code fixes remain unchecked until the in-game scenarios above are recorded.
