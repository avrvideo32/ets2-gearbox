# Manual in-game validation

This checklist complements the automated CTest suite. It is intentionally a manual-drive plan: synthetic telemetry tests cannot prove how the SCS game reports every truck, suspension, road surface, transmission or frame-rate combination.

Do not mark a scenario passed until it has been driven in ETS2 or ATS and the observed result has been recorded. Keep `grade_detection_enabled=false` for the baseline runs. The world-pitch grade estimate must not affect shifts until its separate validation section has passed.

## Record the test environment

Record these details with each test session:

| Field | Value |
|---|---|
| Game and version | |
| EcoDrive commit / DLL version | |
| Truck make and model | |
| Transmission type and forward gear count | |
| Available forward ratios (if known) | |
| Cargo mass / trailer | |
| Config changes from defaults | |
| Display / game frame rate | |
| Route and weather / road conditions | |
| Result and log filename | |

Before testing, back up `ecodrive.cfg` and `ecodrive.log`. Enable `telemetry_logging=true` and `shift_logging=true` for the session. Telemetry log snapshots include RPM, speed, throttle, brake, gear, grade, retarder, cargo and speed-limit values. Restore the normal logging settings afterward.

## World-pitch grade estimate — keep grade influence disabled

Run these checks with `grade_detection_enabled=false`. The logged estimate can be observed without allowing it to bias shifting.

| ID | Drive scenario | Expected observation | Actual result / notes |
|---|---|---|---|
| G1 | Hold a steady speed on a long, visibly flat road; avoid braking and acceleration. | Grade estimate settles close to 0% and does not sustain a false uphill/downhill reading. | |
| G2 | Repeat on a second flat section at a different speed. | No material speed-dependent grade bias. | |
| G3 | Hold a steady speed on a sustained uphill section. | Grade settles positive and changes smoothly rather than following throttle or suspension movement. | |
| G4 | Repeat on a sustained downhill section. | Grade settles negative with comparable smoothness. | |
| G5 | Repeat G1–G4 with a different truck and with a trailer / heavier cargo. | Sign remains correct; truck pitch, suspension and trailer state do not create persistent false grade. | |
| G6 | Cross a crest, dip, bridge joint or uneven surface at steady throttle. | Short pitch transients are smoothed and do not look like a sustained hill. | |

**Enablement decision:** only consider setting `grade_detection_enabled=true` after G1–G6 have been recorded across representative vehicles. Then repeat comparable uphill, downhill and flat sections and verify that grade-based RPM bias / shift decisions occur only where intended, without false shifts on flat roads. If the estimate has the wrong sign, is persistently offset, or follows suspension motion, leave the setting disabled and investigate before changing its defaults.

## Gearbox and drive behaviour

| ID | Drive scenario | Expected behaviour | Actual result / notes |
|---|---|---|---|
| M1 | Light cargo, flat road, accelerate through several gears using the user's normal sequential/manual transmission setup. | At 45% throttle or above, when all intermediate ratios and landing RPM are verified, early multi-upshifts may target up to gear 7. Each step waits for game gear telemetry before the next pulse. Below the gate or with incomplete ratios, EcoDrive falls back to one step; no skipped or duplicate shifts. | |
| M2 | Heavy cargo on the same route; compare with M1. Include steady cruise on a flat road, then a sustained uphill speed loss. | Active cargo mass remains visible after truck configuration settles. Cruise torque demand at stable speed must not cause repeated 12↔11 hunting. During sustained speed loss, cruise-economy upshifts are inhibited; a genuine sustained speed loss must still permit a protective downshift. The upshift hold clears only after a sustained stable/recovering speed trend. | |
| M3 | Set `takeoff_gear` above 2 and compare `load_adaptive_shifting_enabled` off/on with a 18 t load and a load above 25 t. | Disabled uses the configured takeoff gear; enabled may lower it for heavier cargo, bounded by the game-reported forward gear count. | |
| M4 | Use trucks with different forward gear counts and ratio coverage. | The configured maximum is capped to the truck's actual gear count. Missing ratios do not cause speculative multi-gear jumps; unsafe targets are deferred. | |
| M5 | Repeat representative plugin shifts in the user's sequential/manual transmission setup. | Manual gear input cancels an automated sequence immediately; EcoDrive remembers the selected gear and does not issue corrective standstill downshifts over an intentional selection. | |
| M6 | Approach a sustained uphill section with meaningful throttle and falling speed. | A hillclimb downshift occurs only after the stable-loss threshold and RPM / gear safety checks; a brief speed dip does not trigger it. | |
| M7 | Descend a sustained hill and apply the retarder in steps. | If `truck.brake.retarder` registered, the reported level follows the in-game setting and retarder-related downshifts are safe. If registration failed, snapshots show `Retarder N/A`, the feature-unavailable warning is logged once, and no retarder downshift is inferred from a false zero. | |
| M8 | Apply service brake at speed, then release it. | Brake downshift behaviour follows its configured threshold; cruise-economy upshifts respect the load-downshift holdoff. | |
| M9 | Select reverse and move, then return to neutral. | No automatic forward gear command is issued in reverse. Trip accounting treats moving reverse as driven time, not neutral coast. | |
| M10 | Select neutral manually while stationary, then while rolling without requesting drive. | Manual neutral is preserved when there is no throttle / active-cruise demand. | |
| M11 | While rolling in neutral, request drive with throttle; repeat with cruise active. Include a game-selected target gear and an unexpected low-gear readback. | Recovery waits for a ratio-verified speed-safe gear. `truck.input.clutch` is the player's physical clutch input and may remain 0.00 while EcoDrive holds the semantic `dclutch`; use `truck.effective.clutch` to confirm the simulated clutch is disengaged. Each restore pulse requires a fresh effective-clutch sample of at least 0.95 after the hold request and after each acknowledged gear. If ETS2 reports the exact precomputed safe restore target instead of the intermediate requested gear (for example 0 -> requested 1 -> game reports 12), accept it only when its ratio is known and predicted RPM is at least 150 RPM below the engine limit. Keep the clutch held until a fresh post-selection sample confirms disengagement. A timed-out step keeps the saved target and clutch hold, retries only after a fresh sample plus the one-second backoff (at most three failures), and accepts an exact late acknowledgement. A different or unsafe gear readback must not silently clear recovery; manual takeover is allowed only after the same RPM-safety check. Missing, stale, or lower clutch samples must not authorize a pulse. | |
| M12 | Repeat neutral recovery at walking speed / standstill. | The configured takeoff gear can be used at low speed; clutch and gear commands are released on cancellation or timeout. | |
| M13 | Cruise active above the set speed: release the physical pedal, let speed fall through the saved set speed without touching the pedals, then press the accelerator. | Neutral entry begins on the first eligible frame once speed is at least 0.25 m/s above target and physical/effective throttle are released; no one-second in-gear coast delay is applied. EcoDrive remains in Neutral/Automatic through the saved set speed; crossing the saved target alone must not emit `geardrive`. Physical pedal or effective cruise-control torque demand, brake/retarder, low-speed and overspeed safety exits may request restoration. | |
| M30 | Enable in-gear coasting on a transmission with at least two ratio-backed RPM-safe lower gears. Let the truck coast, then repeat with throttle/brake intervention between acknowledgements. | The first adjacent downshift starts the sequence. Each later gear-down pulse occurs immediately after the preceding gear is confirmed in telemetry; no blind burst is sent. The next landing RPM is recalculated at the latest road speed. Driver input, cruise activation, braking or an unsafe next ratio cancels the remaining sequence. | |
| M31 | Repeat M30 with ETS2's Smart Sequential Shifting option disabled and enabled. | Record whether one sequential input changes one gear or multiple gears. If the game completes the full requested gear change, EcoDrive completes on that telemetry acknowledgement; if an unexpected gear is selected, the current sequence must stop rather than add another pulse. Compare the observed timing; do not infer a fixed interval from another plugin. | |
| M14 | Trigger a shift or neutral-recovery handoff, then pause the game / enter a menu / temporarily lose input-device access while a command or clutch hold is pending. Resume driving. | Held inputs and clutch are released safely. All pending commands and transient handoff/control state are cleared on inactivity; no old mode, Drive, gear or clutch command is replayed after reactivation. Stale telemetry pauses only the affected logic, and fresh samples restore eligible control without a false manual-override report or duplicate pulse. | |
| M15 | Repeat a representative shift, cruise-sailing cycle and telemetry-loss recovery at 30, 60 and higher frame rates where available. | Update-based timeouts and holdoffs remain consistent; no extra shifts or retries appear at higher callback rates. | |
| M16 | Change selected settings in `ecodrive.cfg` while the game is running; include `takeoff_gear`, `load_adaptive_shifting_enabled`, and one threshold. Then omit those keys in a later save. | A stable file update is applied without restarting. Safe-to-refresh derived state follows the new settings; settings omitted from the new file return to defaults. | |
| M18 | After normal cruise-economy shifts, inspect adaptive logs and the truck-specific learning profile. Repeat after loading a test profile containing an out-of-range historical peak, without inducing an unsafe shift in-game. | No new adaptive result is recorded above the truck's configured RPM limit. Saved buckets are discarded if either their average or (for v2/v3 profiles) recorded peak exceeds the current truck limit, even when the average is otherwise in range. Normal buckets remain. v1 profiles without peak data remain compatible and receive only the average check. Do not deliberately induce a high-RPM event in a moving truck. | |
| M19 | Start the game while the plugin receives its initial placeholder/partial truck configuration, then wait for the real truck metadata. | Automatic shifting, coasting and adaptive learning remain paused while identity or forward-gear count is missing. Once the actual truck identity and gear count arrive, the pause clears and the correct truck-specific profile is loaded; no profile is created for the placeholder. | |
| M20 | Use a truck/transmission with no existing exact adaptive profile. Drive normally for at least three minutes, including a menu pause, neutral cruise sailing, braking and a few stable in-gear sections. | Only steady moving, in-gear, clutch-released driving counts toward the 180-second warm-up. Pauses, neutral sailing, braking, retarder/motor brake, gear transitions and stale telemetry do not count. Adaptive observations accumulate, but learned RPM-floor recommendations remain gated until both 180 valid seconds and 30 accepted observations exist. The promotion is logged and persisted immediately. | |
| M21 | Start in a known Sequential gearbox mode and repeat with Automatic already active. Enter cruise sailing and observe any required mode transition, then allow the truck to coast and recover. | EcoDrive emits a mode toggle only when its tracked assumption differs from the mode needed for the handoff. If already Automatic, it stays Automatic and lets ETS2 select a gear; no redundant toggle is sent. If EcoDrive temporarily changes a known Sequential session to Automatic for game-side gear selection, it returns to Sequential after a safe gear is confirmed. The game-selected gear must meet the current rolling minimum and 500–1,700 RPM prediction while remaining at least 150 RPM below the configured engine limit. The SDK has no mode readback: logs must distinguish emitted toggle commands from actual mode confirmation. Do not manually press the gearbox-mode key during the handoff. | |
| M27 | During cruise control, let speed recover to within 0.5 m/s of the set target and observe the next economy upshift. Repeat on a loaded climb while more than 0.5 m/s below target. | The next ratio's predicted landing RPM must meet the adaptive economy floor. An economy upshift is allowed only when road speed is within 0.5 m/s of target; it remains blocked while the truck is still materially recovering speed below target. | |
| M28 | While neutral coasting, press the throttle briefly at different road speeds. | Throttle input immediately ends neutral coasting and begins the normal safe gear-reengagement path. No debounce or extra coast delay is introduced. The driver's throttle remains the game's input; EcoDrive does not add its own throttle command. | |
| M29 | While an automated shift or neutral-recovery sequence is pending, manually select a gear. | Manual gear input immediately overrides automation. Cancel the conflicting sequence, clear queued plugin gear commands, and release plugin-held clutch/input safely. EcoDrive must not issue a corrective shift over the driver's selection. | |
| M23 | Enter cruise-sailing Neutral, request recovery, and leave ETS2 in Neutral for several minutes of simulated time. Repeat once when the original mode was Sequential and once when it was already Automatic. | No timer-driven mode toggle, sequential gear pulse or plugin clutch hold occurs while the game is selecting a gear in Automatic. A ratio-backed gear is accepted only when it meets the current rolling minimum and RPM safety range. After a safe gear is confirmed, restore the original mode only if EcoDrive itself changed it; if the handoff began in Automatic, remain in Automatic. Unknown, too-low or RPM-unsafe gears must not trigger an unsafe return to normal shifting. |
| M24 | Test telemetry/input inactivity and SCS Input API shutdown/reinitialization during a mode/Drive handoff. | Any transition to inactivity clears all pending commands and transient handoff state, including the assumed-mode state. Held inputs are released and no queued toggle/Drive/gear command survives to replay after reinitialization. Re-enable mode-dependent control only from a safe, documented startup assumption; the SDK cannot verify the actual game mode. |
| M26 | During game-side Automatic gear selection, let ETS2 select a ratio-backed gear different from the original calculated target. | Accept any gear that meets the current rolling minimum and predicted-RPM safety limits; the original target is not a frozen requirement. After confirmation, return to the mode that was active before the handoff only if EcoDrive temporarily changed it. If the gearbox was already Automatic, do not toggle back to Sequential. |
| M25 | With a heavy cargo load, run a sustained uphill section after a cruise-economy upshift, including the point where a LOAD downshift pulls the truck back one gear. | If the truck load-downshifts from the gear reached by the recent cruise-economy upshift, EcoDrive blocks that same upshift ratio for the retry interval, even when the short post-shift cooldown has expired. It must not immediately repeat the 11→12→11 cycle; normal economy upshifts should still work after the block expires or the cruise target changes. | |

| M17 | Start cruise sailing, then deliberately cancel cruise while neutral before automatic gear restoration; repeat on a route/game build where cruise is cleared immediately on neutral entry. | If telemetry first reports cruise active and then inactive, the plugin restores a safe gear without re-enabling cruise and ordinary gear commands remain available. Record whether the game clears cruise immediately on neutral; with only the SDK set-speed channel (zero when inactive), that case may be indistinguishable from an immediate player cancellation. | |\n\n## Trip and persistence checks

| ID | Drive scenario | Expected behaviour | Actual result / notes |
|---|---|---|---|
| P1 | Record a job, refuel, then continue driving. | Refuelling does not subtract previously consumed fuel or create a negative consumption total. | |
| P2 | Change trucks / transmission configuration between jobs. | The fuel baseline is rebased to the new vehicle; trip totals are not inflated by comparing different tank levels. Adaptive-learning profiles remain separated by truck and transmission. | |
| P3 | Drive a known route, include a long pause / menu interruption, and compare reported distance and time. | A paused frame does not create a large fictitious distance or drive-time jump. | |
| P4 | Complete jobs and inspect both job and session reports. | Job reset clears job totals while session totals continue; reverse, coast, cruise-eco and restore shift counts are reported consistently. | |
| P5 | Complete multiple jobs with the same truck using different cargo masses, then inspect `ecodrive-trucks.dat` and the job-start logs. | Each job increments only its cargo band. Completed adaptive shift observations update the matching band using the cargo mass present when the observation began. A new job reports whether prior outcomes exist; base truck/transmission learning remains intact across jobs. | |
| P6 | Exit and restart the game with a partially trained new truck, then repeat with an established exact profile from an older installation. | Partial warm-up time/sample counts persist and remain gated after restart. An established legacy exact profile remains immediately usable on every restart; it must not be reclassified as a new truck. Exact-card calibrated wheel radius is restored, and switching to another truck does not mix its learning. |
| P7 | Drive for several minutes while observing `FuelAmount`, `FuelDelta`, `FuelPending`, `FuelSamples`, and `TripFuel`; include a brief refuel or tank increase if practical. | Fuel accounting takes one valid sample per minute, independently of the trip-report interval. Minute-to-minute decreases form a coarse trip total; an increase rebases the fuel baseline without subtracting previously counted consumption. The total is broadly plausible against the in-game display; exact frame-level precision is not expected. | |

## Result log

For each run, record the scenario ID, date, game version, truck / transmission, cargo, config values, frame rate, pass/fail, and a short observation. Attach only the relevant excerpt from `ecodrive.log`; do not add a telemetry recorder or replay subsystem for this validation.

| Scenario ID | Date / vehicle | Pass / fail | Notes / log excerpt |
|---|---|---|---|
| | | | |
| | | | |
| | | | |


### M22 — Dynamic Automatic neutral-recovery handoff

1. Enable shift logging and cruise sailing, then enter Neutral through the normal cruise-sailing path.
2. If the tracked starting mode is Sequential, confirm the plugin emits only the required `transemi` transition to Automatic for game-side gear selection. If it is already Automatic, confirm no redundant toggle is emitted. At recovery, confirm the `geardrive` press is emitted only when required by the handoff.
3. Allow the truck speed to change materially while ETS2 is entering Drive (for example, brake from highway speed toward 50 km/h). Verify the selected gear is evaluated against the current rolling minimum and predicted RPM, not the originally calculated target gear.
4. Verify an unknown-ratio gear, a gear below the rolling minimum, or a predicted RPM outside 500–1,700 RPM / the configured limit margin is rejected while Automatic remains active. A valid gear in the safe range should restore Sequential only when EcoDrive temporarily changed the original Sequential mode; if the original mode was Automatic, it should remain Automatic.
5. Confirm there are no plugin clutch or sequential gear pulses during game-side Automatic gear selection. After safe gear confirmation, return to the original mode only if EcoDrive temporarily changed it; if the original mode was Automatic, do not toggle. Confirm cruise resumes only after the required mode restoration (if any) is emitted.
