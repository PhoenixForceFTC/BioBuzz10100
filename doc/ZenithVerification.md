# Zenith implementation verification

Updated 2026-10-31. Software, observed UI workflow and physical robot acceptance are separate.

| Check | Result |
| --- | --- |
| Working tree / baseline | Earlier implementation baseline: 154 ordinary tests. Fresh pre-audit baseline: 178 ordinary tests, zero failures/errors/skips, APK/lint pass. Existing uncommitted integration work was preserved; the audit did not begin from a clean tree. |
| `npm ci --ignore-scripts` | Passed using the existing lockfile; 11 packages installed, zero reported audit vulnerabilities. Initial sandbox DNS failure was resolved by the approved network execution; dependencies/pins were not changed. |
| `npm run zenith:validate` | Passed for both canonical routines; zero errors. Java/catalog names, arguments and resource/profile contracts agree. |
| `npm run zenith:test` | 12 Node tests passed; zero failures/skips. Includes deterministic deployment, add/rename/delete, raw generated pollen duplicate, preservation of edited obsolete/unmanaged outputs, duplicate wrappers, confinement, bad profiles, bounds, malformed/version/stem/ID errors, ignored group-timeout rejection and pin/resource mismatch. |
| Team deployment dry-run, deployment, `npm run zenith:check` | Passed. A second deployment/check requests zero writes/removals. The only non-reserved generated entry is IntegrationExampleAuto; pollen retains its Test wrapper. |
| `.\tools\verify-teleop.ps1 -FullSim` | Passed: 185 ordinary tests and 24 simulation tests, zero failures/errors/skips; 17 TeleOp inventory entries checked; generated Java compiled, APK packaged and lint passed. Includes the actual UI-created routine regression. The temporary generated autonomous compiled without a Java edit. |
| Simulation decision / limits | Run because shared output coordination, gate/feed, turret and shutdown behavior changed. FullSim exercises actual isolated mechanisms and both competition wrappers, including faults/STOP and raw-versus-normalized camera cases. It is not a full autonomous physics or webcam model. See the model provenance and matrix; normalized-camera success remains conditional, while raw-convention rejection is preserved. |
| `.\scripts\check-zenith-apk.ps1` | Passed: all 8 packaged Zenith JSON assets match the deployment manifest, including source routines, field/robot/waypoint/profile metadata and manifest. Unexpected packaged JSON is rejected. |
| Temporary routine cleanup / APK classes | Source rename/delete removed both temporary managed wrappers/assets. A final DEX descriptor check found only IntegrationExampleAuto in the managed generated package; temporary NewAutoAuto and UiRoundtripCheckAuto are absent. Canonical example/pollen files match their pre-UI SHA256 hashes. |
| `git diff --check` | Passed. |
| Real Zenith UI round trip | Core local workflow passed in portable v0.1.2: both canonical routines opened; all 43 actions/23 conditions listed; start/curve/marker, numeric/enum/Boolean arguments and a bounded wait saved/reopened; native group/branch edits preserved other JSON data. Source rename/delete plus team deploy removed temporary outputs. Exact retained artifact and limits are in [ZenithUiAcceptance.md](ZenithUiAcceptance.md). |
| Physical robot commissioning | Not performed. Drive tuning, physical envelope, servo timing/posture, camera eligibility, shot profile/preset/release timing, STOP/fault recovery and match paths remain unverified. |

The Java tests execute actual factory/coordinator code and use the installed AutoBuilder/Ivy/Pedro libraries. They cover registry/resource parity, invalid numeric types/NaN/infinity/ranges, unselected invalid branches, isolated pollen initialization, manual versus automatic ownership, retained full queue/reverse, gate delay/inhibit, stale/once-only cleanup, independent fake flywheel dynamics, preset inhibition, timed outcomes, resumable stop, exception preservation, known-pose mirroring/reference invalidation and a native-builder run of the canonical example. Native fixtures also cover heading modes/mirroring, curves, distance/endpoint markers, bounded waits, all/race/deadline, deferred starts and cancellation. They do not establish real motion or calibration.

Five audit regressions add parallel reseed/feed conflict rejection, native condition-wait outcomes, terminal-result preservation through interrupted cleanup, Java/editor drive-number agreement, and execution of the actual UI-saved source. New fixtures initially exposed missing test-observer/duplicate-registration plumbing; these were corrected without weakening assertions. Concurrent sensor simulation failures were resolved by the separate raw/normalized convention work; the final 24-test suite passes. These checks do not establish physical Limelight pipeline switching or resolve the real-camera convention. Build output retains Java 8 target/Gradle deprecation notices; lint retains zero errors and 14 warnings (12 native-library 16 KB alignment warnings, 2 unused resources).

The pinned scanner emits 43 duplicate direct-map argument advisories and related repeated helper-discovery information. The validation wrapper condenses identical messages without discarding errors. Exact team contract checks and runtime-factory tests independently cover this limitation. Both cleared-area routine files intentionally use a field without a scoring season plugin, so the CLI also prints that notice. The example's literal poses are unmeasured editor examples. These are not competition route coordinates.

No measured/verified flag was enabled, no dependency pin was upgraded by this Zenith audit, no APK was installed on a Control Hub, and no match strategy was fabricated. The final package was rebuilt after temporary routine cleanup and all eight assets match the manifest. Follow the [remaining acceptance boundaries](ZenithUiAcceptance.md) and [robot commissioning procedure](ZenithGuide.md) before claiming the plan's full definition of done. [The audit](ZenithIntegrationAudit.md) records the phase comparison, current hardware configuration, fixes and upstream references.

## Update 2026-11-21: volley command and final-TeleOp feed alignment

**Currency check.** Zenith runtime `v0.1.2` and CLI `0.1.2` are the latest releases. The Pedro core snapshot and Ivy `1.1.1` pinned here are the stack Zenith v0.1.2 documents; Maven Central now also lists Pedro core 3.0.2 and `tuning` 1.0.3. Neither was bumped: Zenith's tested API is the pinned snapshot and the tuned values were measured on it.

**Changes.**
- New `volley` command (catalog now 44 commands): TeleOp's full auto-shoot, the same sequence as the path planner's volley, with ready timeout, `FIRE`/`SKIP`, `KEEP`/`IDLE`/`OFF` and the GP2 trims.
- Zenith autonomous now uses the final TeleOp's continuous feed. Before, `BioBuzzRobot` built its `ShotCoordinator` from `ShootingConfiguration.firing()` (timed staggered feed: 0.10 s gate delay, 0.20 s feed window) and never entered continuous mode, so `shoot`, `feedManual` and the hand-built volley differed from TeleOp. `BioBuzzRobot.createShotCoordinator` now uses `CompetitionFeedController.firing()` as `PlannerRobot` already did, and `AutonomousOutputCoordinator` applies the same continuous policy as `CompetitionShotPipeline.feed`. **This changes on-robot autonomous feeding behavior** and is not yet run on the robot.
- One test assertion was changed on purpose: `manualFeedWaitsForGateAndAlwaysStopsBothStages` asserted the old 0.10 s gate delay and is now `manualFeedStartsGateAndBothStagesTogetherAndAlwaysStopsThem`. `productionShotCoordinatorUsesTheFinalTeleOpContinuousFeed` pins the production wiring.

| Check | Result |
| --- | --- |
| `npm run zenith:validate` | 0 errors; Java/catalog names, arguments and resources agree (44 commands). Also run on the `volley-check` fixture copied into `autos/` temporarily: 0 errors. |
| `npm run zenith:test` | 13 passed. |
| `npm run zenith:deploy`, `zenith:check` | Deployed; check reports 0 writes, 0 removals. |
| `./gradlew :TeamCode:testDebugUnitTest` | 343 passed, 0 failed, 0 skipped (includes 7 new volley/continuous-feed tests and a native-builder volley routine). |
| `./gradlew :TeamCode:assembleDebug` | Passed; the APK's `assets/autos/robot.json` contains `volley` and its trims. |
| Simulation decision | Ran `:TeamCode:simTeleOpTest`: 46 of 49 pass, 3 fail (`bothAlliancesRegulateTheFlywheelWithBangBangFusion`, `benchLoadsHoldsFullFeedsAndReloadsThroughActualMotorOutputs`, `benchFusionControllerSpinsUpHoldsAndFeedsThroughActualOpMode`). The same 3 fail on the untouched commit (checked by stashing this work), so they predate it; they concern flywheel regulation (1281 vs 1400 RPM expected) and the bench transfer cycle, not autonomous. SimLoop has no autonomous scenario, so the new feed policy and `volley` are covered by the unit tests above only. |
| Not run | Lint, `verify-teleop.ps1` (Windows PowerShell), `check-zenith-apk.ps1`, any robot run, and the Zenith editor round trip with the new command. |

## Update 2026-11-23: every TeleOp function in Zenith, Pedro tuning parity

**Pedro tuning.** `autos/robot.json` already carried the V1 Foresight tuning (second tuner run, 2026-11-19) and matched `PedroConfiguration` exactly; no value changed. The parity test now checks all 19 stored values (it checked 12): the near-path translational gains, heading gain, coast/brake feedforward and heading brake coefficients were added, plus a byte-for-byte check that the APK asset copy equals the source. `accelInPerS2` (40) and `maxAngularVelRadPerS` (3) remain UNMEASURED examples; they only affect editor time estimates.

**Changes (catalog now 52 commands, 27 conditions).**
- Runtime alignment with TeleOp: Zenith autos now use TeleOp's bang-bang + feedforward fusion flywheel controller and turret encoder correction (shared `CompetitionShotPipeline.configureTurret`, also used by both TeleOps and `PlannerRobot`; before, `BioBuzzRobot` left the subsystem default PIDF). They drive the three status lights with TeleOp's rules (fault blink, intake, shooter, reference) and run the linear slide controller (zeroed in INIT like TeleOp, updated every loop after START, unpowered at STOP). **This changes on-robot autonomous flywheel behavior** and is not yet run on the robot.
- New actions: `intakeForce` (RB), `slideRaise` / `slideLower` / `waitSlideSettled` (stick clicks on either gamepad), `flywheelIdle`, `aimTrim` (GP2 trims), `relocalize` (GP2 D-pad Left's Limelight refinement, mid-route), `lightsShow`. New `side` value `NEAREST` for `aim` / `selectTarget` / `volley` (TeleOp RT's cell rule). New conditions `slideUp`, `slideDown`, `slideFault`, `relocalized`. New FULL_ROBOT channels `slide`, `lights`.

| Check | Result |
| --- | --- |
| `npm run zenith:validate` | 0 errors; team contract (names, arguments, resources, profiles) agrees for 52 commands. The new fixture `teleop-functions-check` validated directly with the CLI: 0 errors. |
| `npm run zenith:test` | 13 passed. |
| `npm run zenith:deploy`, `zenith:check` | Deployed (robot.json + manifest); check reports 0 writes, 0 removals. |
| `.\gradlew.bat :TeamCode:testDebugUnitTest` | 356 passed, 0 failed, 0 skipped. 10 new tests: production INIT wiring, slide raise/lower/wait SUCCESS, stalled slide FAULT and retry, missing slide rejected at INIT, forced intake past full (and inhibit/next-step behavior), NEAREST cell switching, idle RPM and trims, lights override then TeleOp colors, `relocalize` rejected without a Limelight, and a native-builder run of `teleop-functions-check`. |
| `.\gradlew.bat :TeamCode:assembleDebug`, `.\scripts\check-zenith-apk.ps1` | Passed; 7 packaged Zenith assets match the manifest. |
| Simulation decision | Ran `simTeleOpTest` `SimRuntimeTest` + `CompetitionSimTest` (the TeleOp edit is a refactor to the shared helper): 16 of 17 pass. `bothAlliancesRegulateTheFlywheelWithBangBangFusion` fails with 1281 vs 1400 expected, identically with the original TeleOp lines restored (checked), and is one of the three failures recorded on 2026-11-21. SimLoop has no autonomous scenario, so the new actions are covered by the unit tests only. |
| Not covered | `relocalize` success path (needs a Limelight fixture), lint, any robot run, and the Zenith editor round trip with the new commands. |

## Update 2026-11-23: Zenith parity audit

Full record: [ZenithParityAudit.md](ZenithParityAudit.md). The editor's ledger showed `volley` launching nothing; the audit checked every TeleOp function, all 52 commands and every condition against the Java and the planner engine.

**Changes.**
- Planner model (`autos/robot.json`): `capacity` 4 (FROM JAVA, new `TransferSubsystem.QUEUE_CAPACITY_BALLS`); `ledger.launches` 4 on `volley`, `shoot`, `feedManual` (SET BY HAND: a timed feed empties the queue; ball timing UNMEASURED) and 0 on `shootPreset`, `gateOpen`; `ledger: "full"` on `queueFull`, `queueSensorHigh`; `shooter.settleS` 0.15 s and team field `shooter.turretDeadZone` (FROM JAVA); `stationary` on the drive-stopping commands; corrected summaries. New condition `commandSucceeded` (catalog now 52 commands, 28 conditions).
- Robot behavior (**changes autonomous behavior, not run on the robot**): the auto's gate/transfer/intake requests now go through TeleOp's `CompetitionShotPipeline.feed` instead of a drifted copy (automatic collection pauses while shooting or inhibited, reverse intake pauses loading, loading never runs while inhibited); automatic aim without a calibrated solution holds the manual RPM (shared `holdManualRpmWithoutSolution`; before, the flywheel stayed at 0 from START); `turretHome` clears the auto-aim trims like GP2 X. TeleOp behavior is unchanged (the RPM rule was extracted, not altered).
- Guard and tools: `validateTeam` fails a shooter-feeding command with no launch model, an intake command with one, or a queue condition without a reading; `npm run zenith:ledger` prints the planner ledger headlessly; `npm run zenith:validate` prints its team warnings.

| Check | Result |
| --- | --- |
| `npm run zenith:validate` | 0 Zenith errors; team contracts (including the new piece model) agree. |
| `npm run zenith:test` | 18 passed (5 new). |
| `npm run zenith:deploy`, `zenith:check` | Deployed; check reports 0 writes, 0 removals. `new-auto` is now packaged too (it was in `autos/` but had never been deployed). |
| `.\gradlew.bat :TeamCode:testDebugUnitTest` | 369 passed, 0 failed, 0 skipped (13 new). |
| `.\gradlew.bat :TeamCode:assembleDebug`, `.\scripts\check-zenith-apk.ps1` | Passed; 8 packaged Zenith assets match the manifest. |
| `.\tools\verify-teleop.ps1 -Sim -Scenario Competition,Mechanisms` | Gradle stage passed (tests, `assembleDebug`, `lintDebug` 0 errors / 19 existing warnings). The first run failed its inventory step on three baseline names renamed before this audit; they now name their successors (audit, gap 22). Rerun: the inventory step passes ("testDebugUnitTest verified: 369 tests, zero failures/errors/skips"); the script then runs the simulations and exits 1 on the same 3 recorded flywheel-model failures (25 of 28 pass). |
| Simulation decision | TeleOp-shared code changed, so the simulation stage ran directly: `SimRuntimeTest` + `CompetitionSimTest` + `MechanismsSimTest`, 25 of 28 pass. The 3 failures are the already-recorded flywheel-model ones (1281 vs 1400 RPM; bench transfer cycle never reaches readiness). SimLoop has no autonomous scenario: the autonomous changes are covered by unit tests only. |
| Not run | Any robot run; the Zenith desktop editor (not reloaded or driven); `-FullSim`. |

## Update 2026-12-10: turret gear train and full-circle travel

The turret drive changed to `108T → 20T` compounded with `25T → 122T`, and the encoder `40T` gear now meshes
with the `122T` turret gear. The 355-degree servo span covers `392.8279` degrees of turret travel; software limits
are `±194.4139` degrees (2-degree margin inside each endpoint). Every bearing is reachable, so `autos/robot.json`
now declares full-circle `shooter.turretRangeRad` and the old `shooter.turretDeadZone` field and `TURRET_DEAD_ZONE`
team warning were removed. Automatic aim selects the nearest equivalent yaw branch and traverses the viable arc
rather than crossing an endpoint; readiness compares wrapped pointing. `turretSetYaw` now accepts
`-194.4139..194.4139`, and `TurretControl.MAX_YAW_DEG_PER_SECOND` is `577.28` turret deg/s.

Checks are recorded at the end of [TeleOpVerificationMatrix.md](TeleOpVerificationMatrix.md); no robot run has
been made with the new gear train.
