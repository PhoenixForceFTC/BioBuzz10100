# Zenith ↔ robot ↔ TeleOp parity audit (2026-11-23)

Done from [ZenithParityAuditPrompt.md](ZenithParityAuditPrompt.md) on the `V1` working tree (uncommitted 2026-11-23 work included, nothing committed). Three questions for every routine built in the Zenith editor:

1. Does each step do on the robot what the editor says?
2. Does every competition TeleOp function have a Zenith action that uses the same subsystem code and constants?
3. Does the editor's preview (ledger, capacity, collision, timing, branch and wait readings) match what the robot will do, and say what it assumes where the robot cannot know?

**Result.** 1: yes for all 52 commands (names, parameters, bounds, defaults, enums and channels match `AutonomousCommands.java`); several summaries said more or less than the Java and were corrected. 2: yes, and the four places where the auto had drifted from TeleOp are fixed by sharing TeleOp's code. 3: was **not** true; the launch, capacity and queue-condition gaps are fixed, the rest are listed as upstream limitations or unmeasured values. **Everything here is software only. No change was run on the robot.**

Check a preview yourself, without the desktop app:

```powershell
npm run zenith:ledger
```

It prints, for every `autos/*.auto.json` (or the files you name), each step's pieces held before and after, launches, collections, tips and branch readings, with every assumption marked. `npm run zenith:validate` prints the same team warnings.

---

## 1. TeleOp → autonomous

Source of truth: `MecanumTeleOp` (both `RedMecanumTeleOp` / `BlueMecanumTeleOp` wrappers), `CompetitionShotPipeline`, `ShootingConfiguration`, the subsystems.

"Same code" means the auto reaches the same subsystem method and constant, not a copy. Status: OK, **FIXED** (this audit), BY DESIGN (an intended difference, documented), N/A (not meaningful without a driver).

| TeleOp control or behavior | Zenith action | Same code? | Difference / status |
| --- | --- | --- | --- |
| GP1 left stick (drive), right stick X (turn, full speed, no cap) | `path`, `driveHold`, `driveStop` | Pedro follower (`PedroDrive`), not `MecanumDrivetrain.driveRobotCentricRateLimited` | BY DESIGN. The reversal rate limiter is TeleOp-only. The TeleOp javadoc and `CompetitionTeleOp.md` claimed an RT turn cap the code does not have: **FIXED** (docs). |
| GP1 LS / RS click | `depollinatorHome` / `depollinatorDeploy` | `DepollinatorSubsystem.deploy()/home()` | OK |
| GP1 RT (auto-aim yaw, hood, RPM at the own cell on the robot's half) | `aim` with `side: NEAREST` | `ShotCoordinator` (`setFollowNearestCell`), `AutoAimAdjustments` | OK. Aim mode is `AUTONOMOUS_RELOCALIZING` (route tag corrections) vs TeleOp `TELEOP_ODOMETRY`: BY DESIGN ([plan](MatchAutonomousPlanCycle.md#autonomous-tag-relocalization)). |
| GP1 RT with no calibrated solution: flywheel holds the manual RPM | `aim`, `volley`, `shoot` | was a gap: the auto left the flywheel at its last value (0 at START), so a `volley` FIRE fallback could feed into a stopped flywheel | **FIXED**: shared `CompetitionShotPipeline.holdManualRpmWithoutSolution`; the auto's manual RPM is the last positive `flywheelSetRpm`/`flywheelSpinUp`/`flywheelIdle`, else 3000. Test `automaticAimWithoutASolutionHoldsTeleOpsManualRpm`. |
| GP1 RT + LT (fire when ready) | `volley`, `shoot` | shared `FiringCoordinator` (`CompetitionFeedController.firing()`, continuous) | OK |
| GP1 A / GP2 RT (feed now, readiness bypassed) | `feedManual`; `volley` `onTimeout: FIRE` | same firing manual path | OK |
| GP2 LT (inhibit: gate closed, transfer stopped, collection paused) | `feedInhibit` / `feedResume` | was a copy in `AutonomousOutputCoordinator.apply` that let `loadOn`/`loadUntilFull` load and `intakeOn` collect while inhibited | **FIXED**: the auto now hands its requests to `CompetitionShotPipeline.feed`. `feedResume` leaves stage-1 loading off until `loadOn` (TeleOp always loads): BY DESIGN, now stated in the summary. Test `loadingNeverRunsWhileFeedIsInhibited`. |
| GP1/GP2 RB (intake + stage 1 forward past full) | `intakeForce` | `CompetitionShotPipeline.feed` (`intakeForward`) | OK (was a copy, now shared) |
| GP1/GP2 LB (reverse intake only, pause stage-1 loading) | `intakeReverse`, `intakeSet` < 0 | was a copy that kept loading during reverse | **FIXED** (shared). Test `reverseIntakePausesStage1LoadingLikeTeleOpLb`. |
| Automatic collection (intake forward while there is room; pauses while shooting or inhibited) | `intakeOn`, `intakeSet` > 0 (+ `loadOn`), `loadUntilFull` | was a copy that never paused while shooting | **FIXED** (shared `IntakeQueueController` via the pipeline). Loading is a latched step choice in autos: BY DESIGN. Test `intakeOnIsTeleOpsAutomaticCollectionThatPausesWhileShootingOrInhibited`. |
| Queue full (0.5 s HIGH, intake stops, 0.5 s stage-1 run-on, LOW resumes) | `queueFull`, `loadUntilFull` | `TransferSubsystem` / `TransferController` | OK |
| GP2 RS-X (manual yaw; yaw trim while RT) | `turretSetYaw`, `turretAdjustYaw`, `turretHold`; `aimTrim` / volley `yawTrimDeg` | `TurretSubsystem`, `AutoAimAdjustments` (±10°) | OK. Target setpoints instead of a rate stick: BY DESIGN. |
| GP2 D-pad Up/Down (hood 0.5° or hood trim) | `hoodSet`, `hoodAdjust`; `aimTrim` `hoodTrimDeg` (±5°) | same | OK |
| GP2 B (hold) + D-pad Up/Down (transfer power ±0.1, 2026-12-17) | none | `TransferSubsystem.TRANSFER_POWER` | Autos always use the 0.7 default for ready shots, and full power for loading and forced feeds like TeleOp: BY DESIGN. |
| GP2 Y/A (manual RPM ±50 or RPM trim) | `flywheelSetRpm`, `flywheelSpinUp`; `aimTrim` `rpmTrim` (±500) | same, bounds `TurretSubsystem.SHOOTER_MAX_RPM` | OK |
| GP2 D-pad Right (clear trims) | `aimTrim` all 0, `aimOff` | same | OK |
| GP2 X (rehome turret; also clears trims) | `turretHome` | `homeTurretAndZeroEncoder` | trims were kept: **FIXED** (`turretHome` clears them). Test `turretHomeClearsAutoAimTrimsLikeTeleOpGp2X`. |
| GP2 D-pad Left (corner pose, then Limelight refinement) | `setFieldPose` (authored pose) + `relocalize` | `AutoStartRelocalization` + `ShotCoordinator` refinement | OK; the author types the corner pose (TeleOp's are in the wrappers' `getFieldRehomePose`). |
| GP1 B / X or GP2 left / right stick click (slide down / up) | `slideLower` / `slideRaise`, `waitSlideSettled` | `LinearSlideSubsystem` | OK |
| Flywheel idles at 3000 RPM from START | `flywheelIdle`, `volley` `after: IDLE` | `CompetitionShotPipeline.FLYWHEEL_IDLE_RPM` | Autos start with the flywheel off: BY DESIGN. |
| Flywheel controller (bang-bang + feedforward fusion), encoder correction | automatic | `CompetitionShotPipeline.configureTurret` | OK |
| Status lights, fault blink | automatic; `lightsShow` | `RobotStatusLights` | OK |
| Start-pose relocalization, pose handoff to TeleOp | automatic | `AutoStartRelocalization`, `AutoPoseHandoff` | OK |
| Safety stops (STOP, 29 s deadline, Pinpoint fault) | automatic | `RobotShutdown` | OK |
| Rumble cues, GP2 Back diagnostics | none | | N/A |

## 2. The 52 commands against `AutonomousCommands.java`

Checked for every command: parameter names, types, `min`/`max`, defaults and enum values against `number(a, key, default, min, max)`, `argEnum`, `bool`; `requires` against the leased channels; `estimateS`; `stationary`/`movesRobot`; the summary; and piece effects. **No parameter, bound, default, enum or channel disagreed.** (Team validation and `AutonomousIntegrationTest.actualRegistryMatchesCatalogAndResourceKeys` / `numericArgumentsRejectNonFiniteWrongTypesAndBoundsDuringInit` keep it that way.)

`estimateS` is `0` for instant setters, `seconds` for timed actions and `unknown` for readiness waits (the editor then uses the step's `timeoutS`). `loadUntilFull` (`seconds`, ends early at full) and `volley` (`seconds + readyTimeoutSeconds`) are upper bounds, as the provenance says. Pieces: **L** = launch model in `robot.json` `ledger.launches`, **C** = collection is declared per step (`expect.collectFrom`), — = moves no pieces.

| Command | Parameters (all match Java) | Channels | Pieces | Finding / fix |
| --- | --- | --- | --- | --- |
| `intakeOn` | — | intake | C | Summary rewritten for TeleOp's automatic-collection rules (fix B above) |
| `intakeOff` | — | intake | — | Summary: ends `intakeForce` |
| `intakeReverse` | — | intake | ejects, not counted | Summary: LB, pauses loading |
| `intakeSet` | power [-1, 1] | intake | C | Summary rewritten |
| `intakeRun` | power [-1, 1], seconds | intake | C | OK |
| `intakeForce` | — | intake, transfer | C | OK |
| `loadOn` / `loadOff` | — | transfer | — | Summary: pause rules |
| `transferStop`, `feedStop`, `gateClose` | — | transfer, gate | — | Summaries left out that they turn loading off: **D, fixed** |
| `loadUntilFull` | seconds | intake, transfer | C | OK |
| `feedManual` | seconds | transfer, gate | **L 4** | Said "after gate delay"; continuous feed has none: **D, fixed**. Launch model: **C, fixed** |
| `gateOpen` | seconds | gate, transfer | **L 0** | Explicit "launches nothing" (transfer stopped) |
| `feedInhibit` / `feedResume` | — | gate, transfer | — | Summaries rewritten (TeleOp GP2 LT; resume leaves loading off) |
| `depollinatorDeploy` | — | depollinator | — | Said "Use expanded footprint". Since 2026-11-29 `expandedIn` is the measured depollinator-up envelope and the deployed 357.283 mm front is recorded in `shooter.robotGeometry`; Zenith still validates only the up box: **D, documented** |
| `depollinatorHome` | — | depollinator | — | OK |
| `slideRaise`, `slideLower`, `waitSlideSettled` | timeoutSeconds (5) | slide | — | OK |
| `turretHome` | timeoutSeconds (5) | turretYaw, gate, transfer | — | Clears trims now (B, fixed) |
| `turretSetYaw`, `turretAdjustYaw`, `turretHold`, `waitTurretReady` | yawDeg [-194.4139, 194.4139], deltaDeg [-388.8278, 388.8278], timeoutSeconds | turretYaw | — | OK; range widened 2026-12-10 for the new gear train (delta bound rounded inward inside the 388.827868... Java limit) |
| `hoodSet`, `hoodAdjust`, `hoodHome`, `waitHoodReady` | travelDeg [0, 30], deltaDeg [-30, 30] | hood | — | OK |
| `flywheelSetRpm`, `flywheelSpinUp`, `flywheelStop`, `flywheelIdle` | rpm [0 or 1, 4700] | flywheel (+gate, transfer for stop) | — | OK (4700 flywheel RPM cap at 14.05 V = 6580 motor RPM through the 20T:28T belt) |
| `selectTarget`, `aim`, `aimOff`, `aimTrim` | side, frame, spin; trims ±10/±5/±500 | turretYaw, hood, flywheel, gate, transfer | — | `aim` holds the manual RPM without a solution (B, fixed) |
| `shoot` | seconds | 5 shooter channels | **L 4** | Launch model: **C, fixed** |
| `prepareShotPreset` | preset | 5 shooter channels | — | OK |
| `shootPreset` | preset, seconds | 5 shooter channels | **L 0** | The only preset is UNMEASURED and never feeds; explicit "launches nothing" |
| `volley` | side, frame, seconds (2.5), readyTimeoutSeconds (3), onTimeout, after, 3 trims, latestStartS [0, 29] | 5 shooter channels | **L 4** | The bug that started this: **C, fixed** |
| `driveHold` | xIn, yIn, headingRad, seconds | drive | — | `movesRobot` OK |
| `driveStop`, `setFieldPose`, `stopAll`, `pollenVisionDisable` | | drive (+others) | — | They stop the drive: now `stationary: true` (preview carries no speed past them). `setFieldPose` summary ("when READY") corrected |
| `relocalize` | timeoutSeconds (3) | drive, turretYaw, limelight, gate, transfer | — | OK (`stationary`) |
| `lightsShow` | color (`RobotStatusLights.Color`), seconds | lights | — | OK |
| `collectPollen` | seconds (28) | drive, intake, transfer, gate, pollenCamera | C | OK (`movesRobot`) |
| `pollenVisionEnable`, `limelightSetPipeline` | pipeline [0, 0] | pollenCamera; limelight, gate, transfer | — | OK |

No command tips a hive: the robot has no mechanism for it. Tips come only from launched pollen through the field's tip table.

## 3. The conditions

All 28 Java `BooleanSupplier`s exist and match their summaries after these fixes. One condition was added: **`commandSucceeded`** (last bounded result SUCCESS). Reason: after a `volley` the preview assumes success, but a `branch` on `commandFailed` then took its failure (`then`) side, because the preview takes `then` for any condition it cannot read. Branching on `commandSucceeded` puts the expected path on `then`.

| Condition | Preview reading | Status |
| --- | --- | --- |
| `queueFull`, `queueSensorHigh` | `ledger: "full"` (the robot holds `capacity.max`, 4) | **C, fixed** (before: always the `then` side) |
| `gateFeedDelayElapsed` | none | Summary said 0.20 s; Java is 0.10 s (`GateSubsystem.FEED_DELAY_AFTER_OPEN_COMMAND_SECONDS`): **D, fixed** |
| `feedingActive` | none | Summary said "after gate delay": **D, fixed** |
| `loadingActive`, `feedInhibited`, `localizationReady`, `driveIdle`, `turretHomed`, `turretAtTarget`, `hoodTrackingEstimated`, `flywheelAtSpeed`, `aimReady`, `shotReady`, `pollenVisible`, `pollenCameraReady`, `limelightFresh`, `selectedGoalTagVisible`, `depollinatorDeployedCommanded`, `depollinatorHomeCommanded`, `depollinatorSettledEstimated`, `slideUp`, `slideDown`, `slideFault`, `relocalized`, `commandFailed`, `commandSucceeded`, `matchTimeLow` | none possible: mechanism, sensor or clock state the season ledger does not keep | Upstream limitation. A `branch` takes `then`; a condition `wait` runs to its `timeoutS` in the instant sim. `npm run zenith:validate` warns `BRANCH_ASSUMED`. |

There is no "empty" condition: the robot has no sensor that knows the queue is empty, so none was invented.

## 4. Robot model fields the planner reads

| Field | Before | Now | Source of truth |
| --- | --- | --- | --- |
| `capacity` (`max`, `elementKind`) | missing: no CAPACITY check, no "full" reading | `{ pollen, 4 }` | FROM JAVA `TransferSubsystem.QUEUE_CAPACITY_BALLS` (new named constant for the existing "fourth ball" design; **UNMEASURED:** a counted test that full is confirmed at exactly 4) |
| `shooter.turretRangeRad` | missing | full circle (`-π..π`) since 2026-12-10 | The original 1:1 turret could not aim within 5° of the robot's left (+90°), so this field was withheld and `shooter.turretDeadZone` was invented. The new drive travels 392.8279° and reaches every bearing, so `shooter.turretDeadZone` and the team `TURRET_DEAD_ZONE` check were removed and the range is now FROM JAVA (`TurretSubsystem`). |
| `shooter.settleS` | 0.35 s, labelled as the old timed-feed recovery | 0.15 s | FROM JAVA `ShootingConfiguration.READY_STABLE_SECONDS`. Zenith v0.1.2 never reads it (paths use `kinematics.settleS`). |
| `mouths` (intake geometry) | missing | missing | **UNMEASURED** (side, width, depth, offset). Also: even with mouths, Zenith's intake checks only see a command with a `state` parameter (`zenith-core/dist/checks/intake.js` `intakeCall`); ours have none. Team decision needed. |
| `heightIn` | 18 in, UNMEASURED EXAMPLE | unchanged | **UNMEASURED**. It matters: the hive cells' envelope starts at z = 25.5 in, so with 18 in the planner lets the robot drive under the hive cells (only the frame bars and legs block). Measure with the slide raised. |
| `kinematics.accelInPerS2`, `maxAngularVelRadPerS` | 40, 3, UNMEASURED | unchanged | No Java source (`PedroConfiguration.MAX_ACCELERATION_IN_PER_SEC_SQUARED` is `NONE`). Time estimates only. |
| `footprint.expandedIn` (depollinator deployed) | chassis box | measured depollinator-up envelope, 2026-11-29 | `startIn`/`expandedIn` are 436.877 x 320.700 mm with `centreOfRotationIn` (-1.310, 0.000) in, so Zenith's centred box is offset fore/aft but laterally centred on the Pinpoint pose (right set symmetric 2026-11-30). The deployed front 357.283 mm (105.581 mm more, 542.458 mm overall) is in `shooter.robotGeometry.footprintIn.deployedFrontIn` and drawn by the in-repo planner; it is deliberately not in `expandedIn`, which would over-check every wall start. |
| `stationary` on drive-stopping commands | false | true | FROM JAVA (they call `drive.stop()`) |

**Footprint (measured 2026-11-29; right made symmetric 2026-11-30).** The team measured the envelope from the Pinpoint/chassis-square centre: front 251.702 mm with the depollinator up (357.283 mm deployed), rear 185.175 mm, left 160.35 mm. The right side is now set equal to the left at 160.35 mm, per the team's 2026-11-30 instruction; the 74.50 mm fixed linear-slide blocker extension is no longer modelled. `footprint.startIn`/`expandedIn` are the 436.877 x 320.700 mm sums and `centreOfRotationIn` is the derived (-1.3096, 0) in offset, so Zenith's single box is offset fore/aft but laterally centred on the tracked pose. The deployed front is recorded in `shooter.robotGeometry.footprintIn.deployedFrontIn` and drawn by `tools/path-planner/biobuzz-path-planner-v4.html`; only the up envelope is validated. This resolves the old "which end" question: the depollinator extends from the front.

## 5. Field and season model

- **Preload.** The field's `startRules.holds` (4 pollen) is the *partner's* preload in the season plugin; each routine's own preload is its `start.holds`. With `capacity` set, a start holding more than 4 is now a CAPACITY error.
- **Capacity 4** (`rules.capacity`, used by the plugin's `onCollect`) equals the robot's 4.
- **Hive cells, loading zones, start rules** cite BIOBUZZ Competition Manual V1 sections in the field file. `aimZIn` 59.5 in matches Java (`FieldGeometry.OPENING_AIM_HEIGHT_METERS`, the middle of the 53.5 in opening), and the hive pivots at x = ±12.75 in match `FieldGeometry.HIVE_CENTER_SPACING_INCHES`. **Not verifiable here:** the field file gives no manual citation for capacity 4, the preload or the tip table `[8, 7, 6, 3, 1, 0]`; they come from the season plugin (DSim and the owner's rulings). With 3 staged nectar the table tips the hive at **3** pollen; `MatchAutonomousPlan.md` says "the first 4 pollen tip it" (a 4-ball volley does tip it).
- **Legal launch area.** The plugin requires the robot in the raised cell's floor quarter, 6 in outboard of its face (SET BY HAND in the field file). The robot's measured shot range (12–60 in from the opening) is checked only by `AutoVolleyRangeTest`.
- **Launch.** The plugin always launches at the alliance's *raised* cell; it ignores the step's `side`. A shot at a lowered cell (a FAR volley before a partner tips, or NEAREST on the lowered half) shows a LEGAL_APPROACH error and loose pieces. That matches the physics (it does not score) but blocks team deploy: model it with a planner `transfer` step for the partner's tip, or `"expect": {"count": 0}`.
- **Collect.** The plugin stops at capacity, as the robot does. **Tip.** Only through the table, as on the robot.

## 6. Preview against the robot, every routine

Run with the planner's own engine (`loadAutoAndPlan`, `resolveSeason(field).rules`, `runLedger`), before and after the fixes:

| Routine | Step | Before: launched / held after | After: launched / held after | Robot (Java) |
| --- | --- | --- | --- | --- |
| `autos/new-auto` | `volley` | 0 / 4, no tip | 4 / 0, red hive tips, faces NORTH | aims, waits ≤ 3 s, feeds 2.5 s; cannot count, so "4 left" is the stated assumption |
| fixture `volley-check` | `volley1` | 0 / 4 | 4 / 0, tips | feeds 1 s (shorter than the 2.5 s default the assumption rests on) |
| fixture `volley-check` | `volleyResult` (`commandFailed`) | `then` (failure side), unreadable | unchanged; `BRANCH_ASSUMED` warning suggests `commandSucceeded` | decided at run time |
| fixture `new-auto` | `waitUntil queueFull` | unreadable | reads "full": holds 4 = capacity, so true at once | sensor HIGH with 4 aboard, full after 0.5 s |
| fixture `new-auto`, `teleop-functions-check` | intake steps | nothing collected, silently | nothing collected; `COLLECT_UNDECLARED` warning | the robot collects whatever it reaches |
| fixture `curves-and-actions` | `branch selected` | `then`, unreadable | unchanged (test-only condition) | |
| `autos/pollen-navigation-test` | — | ledger inert (cleared test field, no season plugin) | same | |

Timing: unchanged except that steps after `driveStop`/`setFieldPose`/`stopAll`/`pollenVisionDisable` now start from rest in the estimate.

## 7. Gaps, classified

| # | Class | Gap | Status |
| --- | --- | --- | --- |
| 1 | C | `volley`, `shoot`, `feedManual` launched nothing in the preview | Fixed: `ledger.launches` 4 (see the rule below); ball timing unmeasured |
| 2 | C | `shootPreset`, `gateOpen` had no stated model | Fixed: explicit `launches: 0` |
| 3 | C | No `capacity`: no CAPACITY check, no "full" reading | Fixed (FROM JAVA); counted test unmeasured |
| 4 | C | `queueFull` / `queueSensorHigh` unreadable | Fixed |
| 5 | C | 24 other conditions unreadable; preview takes `then` | Upstream limitation; `commandSucceeded` added; `BRANCH_ASSUMED` warning |
| 6 | C | Collection never counted unless a step says so | Upstream limitation (no command-level collect hint); `COLLECT_UNDECLARED` warning |
| 7 | C | A `launches` hint turns a step's `expect.count` into a launch, collect counts included | Upstream (`ledger.js` `launchCount`); guarded: intake commands may not carry a hint |
| 8 | C | The row says "launched 4" when fewer are held | Upstream (`ledger.js` reports the hint); EMPTY_SHOT warns, `zenith:ledger` explains, `expect.count` makes it exact |
| 9 | C | Turret dead zone not expressible | Closed 2026-12-10: the new gear train reaches every bearing, so `shooter.turretRangeRad` is the full circle and both the custom field and the team `TURRET_DEAD_ZONE` check are gone; Zenith's own TURRET_RANGE now passes |
| 10 | C | Volley failure paths (timeout without homed turret, SKIP, too late, inhibit) not visible | Inherent: the robot decides at run time; preview shows the success path |
| 11 | C | `mouths`, `heightIn`, accel/turn rate, deployed depollinator footprint | Fixed but unmeasured: listed in section 9 |
| 12 | C | `shooter.settleS` wrong provenance | Fixed (FROM JAVA; unused by Zenith) |
| 13 | C | Drive-stopping commands not `stationary` | Fixed |
| 14 | B | Auto intake/loading/gate arbitration was a drifted copy | Fixed (shared `CompetitionShotPipeline.feed`) |
| 15 | B | No manual-RPM fallback without a solution | Fixed (shared helper) |
| 16 | B | `turretHome` kept the trims | Fixed |
| 17 | B | `feedResume` leaves loading off; autos start with the flywheel off | By design, documented |
| 18 | A | none found | |
| 19 | D | robot.json summaries (gate delay, loading-off side effects, depollinator footprint, `setFieldPose`, intake rules) | Fixed |
| 20 | D | TeleOp turn-cap claim (javadoc, `CompetitionTeleOp.md`) | Fixed |
| 21 | D | `ZenithIntegrationAudit.md` (43/23 counts, 0.20 s gate delay, 18 in footprint), `ZenithFunctionCoverage.md` ("same continuous policy" while it was a copy), `ZenithFullRobotGuide.md` status (now `archive/`) | Fixed |
| 22 | D | `tools/teleop-test-baseline.json` names three tests that were renamed earlier (`FiringCoordinatorTest#configuredCycleWaitsPointTwoSeconds...`, `ShooterVelocityTuningTest#initialFusionGainsReproduceTheInstalledSpeedObservation`, `LinearSlideControllerTest#placeholderTravelIsShortAndTimeoutCoversIt`), so `verify-teleop.ps1` failed its inventory step | Renamed to their successors from the same commits: `configuredCycleWaitsPointOneSecondsAfterGateCommandAndFeedsTwoTenths` (9a2ac01, 0.10 s gate delay), `defaultFusionGainsAreTheTeamTunedValuesWithinTheirLimits` (a9d7354, team-tuned gains), `measuredTravelIsUnderOneTurnAndTimeoutCoversIt` (91041b3, measured slide travel); each keeps the original check. Also listed the slide test added in 91041b3, `measuredReadingsGiveMeasuredTravelWithFallingAngle`. **Fixed** (on request, 2026-11-23). |

## 8. The launch-count rule (decision)

**Every command that feeds the shooter through the transfer (`volley`, `shoot`, `feedManual`) carries `"ledger": { "launches": 4 }` = `capacity.max`.** SET BY HAND: a timed feed is taken to empty the queue. The volley's 2.5 s default is `FallbackAutoController.FEED_SECONDS`, documented "for every preload to leave", but first-ball and per-ball times are UNMEASURED. The season plugin launches at most what the robot holds, so the pieces are right whenever the feed really does empty the queue.

Why this one: it is what the robot does (a timed feed, no count), it works in the editor without hand-editing JSON (a new `volley` shows its launch straight away, which the per-step-`expect` route would not), and it keeps an exact override: a step's `expect.count` replaces the hint (`0` models a shot that cannot score solo and avoids its LEGAL_APPROACH error). Its known cost: the row says "launched 4" when fewer are held (EMPTY_SHOT warns, `zenith:ledger` says what really leaves). `shootPreset` and `gateOpen` carry `launches: 0`. Intake commands carry nothing, because a hint would turn their collect count into a launch.

## 9. Values added or changed, with provenance

| Value | Provenance |
| --- | --- |
| `TransferSubsystem.QUEUE_CAPACITY_BALLS = 4` (Java) | Names the existing design intent ("fourth ball" in `TransferSubsystem`, `IntakeQueueController`); counted test UNMEASURED |
| `capacity: { pollen, 4 }` | FROM JAVA (`TransferSubsystem.QUEUE_CAPACITY_BALLS`) |
| `ledger.launches: 4` on `volley`, `shoot`, `feedManual` | SET BY HAND = capacity; ball timing UNMEASURED |
| `ledger.launches: 0` on `shootPreset` | FROM JAVA (`AutonomousShotPresets.DIAGNOSTIC.measured = false`) |
| `ledger.launches: 0` on `gateOpen` | Transfer stopped; UNMEASURED whether a ball at the gate leaves |
| `ledger: "full"` on `queueFull`, `queueSensorHigh` | FROM JAVA (sensor placed at the fourth ball) |
| `shooter.settleS: 0.15` | FROM JAVA (`ShootingConfiguration.READY_STABLE_SECONDS`) |
| `shooter.turretRangeRad` (`-π..π`) | FROM JAVA (`TurretSubsystem` limits; the 2026-12-10 gear train reaches every bearing). Replaced `shooter.turretDeadZone`, removed with the dead zone. |
| `stationary: true` on 4 commands | FROM JAVA (they stop the drive) |
| condition `commandSucceeded` | FROM JAVA (new supplier: last outcome SUCCESS) |

`ZenithPlannerModelTest` (9 JUnit tests) keeps every FROM JAVA value equal to its constant. Pedro tuning, calibration, tag axes and the field file were not changed.

## 10. Guard against this class of gap

`scripts/zenith-project.cjs` `validateTeam` (run by `zenith:validate`, `zenith:deploy`, `zenith:check`) now reads each command's Java factory and fails when:

- a command that feeds the shooter (calls `feed(`, `volley(`, a manual/automatic feed request or a gate-only opening) has no `ledger.launches` (0..`capacity.max`, or one of its parameters);
- a command that runs the transfer into the flywheel says it launches 0, unless it feeds through a preset and no preset is measured (so `shootPreset` fails as soon as a measured preset exists);
- a command that runs the intake carries a launch hint;
- a condition that reads the queue sensor has no ledger reading, or `capacity` is missing, or a `ledger` key is one Zenith does not read.

Tests: 5 new cases in `scripts/zenith-project.test.cjs` (including two headless-ledger tests).

## 11. Upstream limitations (Zenith v0.1.2, not editable here)

| Limitation | File / function |
| --- | --- |
| One-interval turret range; no way to express a gap | `zenith-core/dist/checks/season.js` `checkSeason` (TURRET_RANGE), `checks/approachFix.js` `launcher` |
| A `launches` hint makes `expect.count` a launch count even beside `collectFrom` only; the row reports the hint, not what was held | `zenith-core/dist/ledger.js` `launchCount`, `walkLedger` |
| No command-level collection model | `ledger.js` (only `expect.collectFrom`) |
| Unreadable conditions: branch takes `then`, wait never true | `ledger.js` `readBranch`, `sim/simulate.js` `conditionClass` |
| Intake checks need a `state` parameter | `checks/intake.js` `intakeCall` |
| Launches always target the raised cell | `zenith-season-biobuzz/dist/rules.js` `currentTarget`, `onLaunch` |
| Footprint is one centred box; an asymmetric robot needs `centreOfRotationIn`, and a front-only deployed extension cannot be expressed | `footprint.js` |

## 12. Still to measure or test on the robot, in order

Add these to the [full-robot guide §6](archive/ZenithFullRobotGuide.md#6-first-robot-checks-for-the-2026-11-23-additions) (now in [ZenithGuide.md §11](ZenithGuide.md#first-robot-checks-for-the-2026-11-23-additions)) checks:

1. **Intake / loading arbitration** (changed robot behavior): bench routine `loadOn`, `intakeOn`, then `feedManual 1`: the intake stops during the feed and restarts after; `feedInhibit`: intake and transfer stop; `intakeReverse`: stage 1 stops.
2. **Manual-RPM fallback**: `aim` from a spot outside the shot table: the flywheel spins at 3000, not 0.
3. **Queue capacity**: load balls one at a time and record the count when `queueFull` turns true (expected 4).
4. **Ball timing**: time from the volley's first feed to each ball leaving; check that the 2.5 s default empties 4 (and whether a 1 s feed does).
5. **Gate-only**: with a ball at the gate and the flywheel spinning, run `gateOpen`: does it leave?
6. **Robot height with the slide raised** (for `heightIn`), then intake mouth geometry (`mouths`). The depollinator is already measured as a front-only extension (357.283 mm; 2026-11-29).
7. **Turret endpoints (changed 2026-12-10)**: aim across the robot's left and right; every bearing must be reachable, the turret must use the nearest equivalent branch and traverse the viable arc instead of crossing an endpoint, and the measured yaw must stop at ±194.4139°, two turret degrees inside each servo endpoint.
8. Then the existing §6 list (fusion flywheel, slide, `intakeForce`, NEAREST, `relocalize`, lights).

## 13. Checks run

| Check | Result |
| --- | --- |
| `npm run zenith:validate` | 0 Zenith errors; team contracts agree. Team warnings: none for `autos/` (the fixtures show `BRANCH_ASSUMED`, `COLLECT_UNDECLARED` when run through `zenith:ledger`). |
| `npm run zenith:test` | 18 passed (13 before + 5 new) |
| `npm run zenith:deploy`, `npm run zenith:check` | Deployed (`robot.json`, manifest; `new-auto` was packaged for the first time); check 0 writes, 0 removals |
| `.\gradlew.bat :TeamCode:testDebugUnitTest` | 369 passed, 0 failed, 0 skipped (356 before; 13 new: 8 in `ZenithPlannerModelTest`, 5 in `AutonomousIntegrationTest`, plus a `commandSucceeded` assertion). Added to `tools/teleop-test-baseline.json`. |
| `.\gradlew.bat :TeamCode:assembleDebug`, `.\scripts\check-zenith-apk.ps1` | Passed; 8 packaged Zenith assets match the manifest |
| Guide example (`ZenithFullRobotGuide.md` §3, now [ZenithGuide.md §9](ZenithGuide.md#a-complete-example)) | Reworked and re-validated from the doc: 0 errors, ledger as described there |
| `npm run zenith:ledger` before / after | Section 6 |
| `.\tools\verify-teleop.ps1 -Sim -Scenario Competition,Mechanisms` | First run: Gradle stage passed (unit tests rerun, `assembleDebug`, `lintDebug`: 0 errors, 19 existing warnings, none in changed files), then the inventory step failed on the three stale baseline names (gap 22). After the baseline fix: the inventory step passes ("testDebugUnitTest verified: 369 tests, zero failures/errors/skips"); the script then runs the simulations and exits 1 on the same 3 recorded flywheel-model failures (25 of 28 pass). |
| Simulation decision | TeleOp-shared code changed (`CompetitionShotPipeline`: a behavior-preserving extraction), so the simulation stage was run directly: `simTeleOpTest` `SimRuntimeTest` + `CompetitionSimTest` + `MechanismsSimTest`: 25 of 28 pass. The 3 failures are the ones already recorded (`TeleOpVerificationMatrix.md`, `ZenithVerification.md` 2026-11-21/23): flywheel 1281 vs 1400 RPM (Competition and bench) and the bench transfer cycle that never reaches readiness for the same flywheel-model reason. The bench OpMode uses none of the changed code. SimLoop has no autonomous scenario, so the auto changes are covered by unit tests only. |
| Not run | Anything on the robot; the Zenith desktop editor (not reloaded or driven, as instructed); `-FullSim`. |

## Update 2026-12-10: turret gear train and full-circle arc

The turret now uses a `108T → 20T` gear compounded with `25T → 122T` (turret/servo `1.106557`, servo/turret
`0.9037037`), and the encoder's `40T` gear meshes with the `122T` turret gear (`3.05x`, `24,985.6 ticks/rev`,
`69.40444 ticks/deg`). The 355-degree servo span covers `392.8279` degrees of turret travel, and the 2-degree
endpoint margin leaves software limits of `±194.4139` degrees. Sections above record the old 1:1, `±175` and rear
dead-zone model; the current behavior is:

- **Every bearing is reachable**, so `shooter.turretRangeRad` in `autos/robot.json` is the full circle
  (`-π..π`) and the `shooter.turretDeadZone` team field was removed. `TURRET_DEAD_ZONE` is no longer emitted by
  `zenith:ledger` or `zenith:validate`.
- **Equivalent endpoint branches**: a bearing repeats every 360 degrees. Automatic aim picks the equivalent
  nearest the previous target; when that branch leaves the arc it takes the other and traverses the viable arc.
  Readiness compares wrapped pointing, not raw continuous yaw.
- `turretSetYaw` accepts `-194.4139..194.4139`; `MAX_YAW_DEG_PER_SECOND` is `577.28` turret deg/s, and the
  encoder-correction target-jump reset is `12` degrees (about one 50 Hz loop of rated travel).
- `ZenithPlannerModelTest.turretRangeCoversTheFullCircleAndMatchesTheJavaLimits` and the Node ledger test cover
  the new model.
