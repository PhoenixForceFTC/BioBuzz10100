> **Archived 2026-11-23.** Superseded by [ZenithGuide.md](../ZenithGuide.md). Kept for history; links below may be out of date.

# Zenith routine authoring

Start here to compose autonomous routines; the step-by-step create-and-test walkthrough is [ZenithAutoGuide.md](ZenithAutoGuide.md). The software catalog contains 52 commands and 28 cached conditions (2026-11-23: every competition TeleOp function now has an autonomous action, and the [parity audit](ZenithParityAudit.md) checked each one against the Java and the editor's preview; see the [full-robot guide](ZenithFullRobotGuide.md) for the TeleOp control → Zenith action map). [The audit](ZenithIntegrationAudit.md) compares it with the plan and official runtime; [the coverage ledger](ZenithFunctionCoverage.md) maps every robot function. Software checks and the [core local UI round trip](ZenithUiAcceptance.md) pass. Physical commissioning and the explicitly listed additional UI checks remain separate acceptance work.

## What coders can change

| In Zenith, without editing Java | Requires robot/configuration work |
| --- | --- |
| Create/name routines, choose alliance/start pose, edit waypoints/lines/curves and heading modes, set path speed/timeouts. | Measure drive/braking/gains and footprint, change hardware/control laws, add new commands or measured shot presets. |
| Add any supported action below, set its parameters, place markers, sequence/parallel actions, branch or wait on named conditions. | Calibrate camera/pickup/color, shooter/release timing and servo/encoder references. Raw hardware programming remains in isolated test OpModes. |
| Save canonical source, then run team deployment/build to get one selectable OpMode per routine. | Install the built APK through the team's normal Control Hub workflow; verify the actual match route and STOP behavior. |

Use the official [Zenith v0.1.2 editor](https://github.com/Horizon-36596/zenith/releases/tag/v0.1.2) and open the local repository folder containing `zenith.json`. The browser editor also exists, but repository folder access must work before it can be used for this workflow. Its Code panel is a generated reference/export view; editing an arbitrary handwritten Java OpMode through that panel is not part of this integration.

## Source and deployment

Open the repository's `zenith.json` in a compatible Zenith editor. `autos/` is authoritative: edit routines there, never in APK assets or generated Java. The former `autos/integration-example.auto.json` example was deleted on 2026-11-23 (recover it from commit `9394a02` if useful). `autos/pollen-navigation-test.auto.json` is the separate local-coordinate collection experiment. A new match file defaults to the full robot hardware profile. Name files in lowercase kebab-case and keep their `name` equal to the file stem.

The supported workflow is **UI edit/save → team deployment → build/install**:

```powershell
npm ci --ignore-scripts
npm run zenith:validate
npm run zenith:test
npm run zenith:deploy -- --dry-run
npm run zenith:deploy
npm run zenith:check
.\gradlew.bat :TeamCode:testDebugUnitTest :TeamCode:assembleDebug
.\scripts\check-zenith-apk.ps1
```

Node 22+ is required. CLI/schema remain pinned through the lockfile; runtime is Zenith v0.1.2, Ivy 1.1.1 and Pedro 3.0.0-20260828.185437-17. Deployment invokes the pinned CLI's public planner without modifying its package. It retains the hand-written pollen Test wrapper, generates exactly one full-robot wrapper per other routine, deploys all field/robot/waypoint/profile assets, and writes content digests to `deployment-manifest.json`. Generated examples appear in the **Generated** group. Legacy red/blue placeholder wrappers are disabled; authored red/blue match files generate their own entries.

The editor's native Deploy button runs upstream generation and cannot be treated as completing the team workflow. It can produce a redundant full-robot pollen stub. `zenith:check` rejects that output; team deployment removes the recognized duplicate. Never select a raw generated pollen wrapper. Rename/delete routines in canonical source and run team deployment again: only obsolete manifest-managed outputs are deleted. Unexpected Java/assets or edited obsolete outputs are preserved with an actionable error. Source-control rollback followed by team deployment restores the corresponding generated assets; no deployment installs an APK on the robot.

In v0.1.2, **New auto** starts a generic `new-auto.auto.json` file; Ctrl+S writes it into `autos/`. The verified workflow uses source-file maintenance for rename/delete: rename the file and its JSON `name` together, update `title` for its Driver Station label, then deploy. No Java edit is needed. The UI catalog is global; the pollen profile does not filter it. Team validation rejects actions outside that test's hardware capabilities. Reopen the project after changing robot/catalog configuration so the editor reloads metadata.

Validation checks registry names, arguments, resources, profiles, stems, IDs, pins and native schema/planning. `zenith:check` additionally checks deployed freshness. The pinned scanner cannot infer these indirect factories' numeric helpers and produces repeated registry advisories; team contract checks and JUnit runtime-factory tests cover that gap. Repeated advisories are condensed, not discarded. The cleared-area field intentionally has no scoring season plugin. Planner transfer/ledger annotations never command hardware.

Keep the supplied `autos/robot.json` catalog: importing commands from Java alone cannot reconstruct its typed parameters, limits and units from these indirect factories. After code/configuration changes, `tools/verify-teleop.ps1` runs ordinary tests, packaging and lint; optional simulations have the scope documented in the verification record.

## Coordinates, parameters and ownership

| Quantity | Meaning |
| --- | --- |
| Path, start/waypoint, hold/reseed coordinates | Inches, center origin, +X audience right, +Y away from audience; headings CCW radians from +X. |
| Team pose/velocity telemetry | Meters, m/s and CCW radians/rad/s. |
| Turret yaw | Internal CCW degrees from right-facing home, [-175, 175]. Not chassis heading. |
| Hood | Downward travel [0, 30] degrees; launch elevation = +15 minus travel. Home offset and 2:1 linkage remain implemented in Java. |
| Flywheel | Output-shaft RPM [0, 4285.714], with 20T motor pulley to 28T flywheel pulley (0.7142857 flywheel rev per motor rev; goBILDA 5203 Yellow Jacket 6000 motor RPM). |
| Durations | Positive seconds up to 28; readiness waits default to 5 seconds. The global autonomous deadline is 29 seconds. |

Parameter type/default/range and unit help are in `autos/robot.json` using supported schema fields. Invalid arguments or unsupported hardware actions fail during INIT, including in unselected branches. Relative yaw/hood deltas resolve once at command START; the resulting target is checked then because preceding steps can change it.

Latched setters finish instantly but persist until replaced. Timed actions own their requirements until completion and clean up their own outputs. Requirements are `drive`, `intake`, `transfer`, `gate`, `depollinator`, `turretYaw`, `hood`, `flywheel`, `pollenCamera`, `limelight`, `slide`, `lights` (the last two FULL_ROBOT only). Put disjoint mechanisms alongside a path; do not put two writers of one channel in a parallel group or place a drive-owning command on its own path marker. Manual yaw, hood and RPM setters replace automatic ownership only for that channel. An explicit flywheel stop persists while automatic yaw/hood tracking can continue.

Absolute named hold/reseed poses are authored coordinates and receive the context's alliance transform exactly once. Live/current starts are already running-frame coordinates. `aim(side)` retains its FIELD/AUDIENCE default; `frame=AUTHORED` also swaps AUDIENCE/FAR under point symmetry. Local yaw/hood/RPM values never mirror. The pollen start seeds cleared-area coordinates without marking the sample absolute-field-referenced; this profile has no shooting hardware.

## Action semantics

| Actions | Persistence, completion and cleanup |
| --- | --- |
| `intakeOn`, `intakeOff`, `intakeReverse`, `intakeSet(power)` | Latched request, applied each loop by TeleOp's own arbitration (`CompetitionShotPipeline.feed`, since the 2026-11-23 [parity audit](ZenithParityAudit.md)). Positive = TeleOp's automatic collection at that power: a confirmed full queue stops it, LOW restores it, and it pauses while a feed runs or feed inhibit is on. Negative = TeleOp LB: reverse the intake only and pause stage-1 loading (allowed on a full queue). |
| `intakeRun(power, seconds)` | Bounded run; stop on end/cancel. An old cleanup cannot override a replacement request. |
| `intakeForce` | TeleOp RB: intake and stage-1 loading forward past a confirmed full queue. Latched until the next intake step or `stopAll`. Inhibit, a feed or a gate-only opening still pause stage 1 (the intake keeps running, like RB). |
| `loadOn`, `loadOff`, `transferStop` | Stage 1 (both linked transfer motors) loads only with room. Loading is a latched choice in autos (TeleOp always loads) and pauses, as in TeleOp, while a feed runs, during a gate-only opening, reverse intake or feed inhibit. Pause/stop retains confirmed-full knowledge. `transferStop`, `feedStop`, `gateClose` and `feedInhibit` also turn loading off until the next `loadOn`. |
| `loadUntilFull(seconds)` | Own intake/transfer until confirmed full or timeout, then stop both. HIGH must remain present for 0.5 seconds to confirm. The sensor cannot count pieces. |
| `feedManual(seconds)` | Explicit readiness BYPASS, never an automatic fallback. Continuous feed like TeleOp GP1 A: the gate-open command and the transfer (both motors) start together, with no gate delay (final TeleOp policy; Zenith matched it 2026-11-21); close/stop on end. Feed inhibit wins, even over this override. |
| `gateOpen(seconds)`, `gateClose` | Bounded gate-only opening keeps transfer stopped and loading off; close/end clears feed requests. No feed authorization is implied. The planner counts no launch for it (whether a ball resting at the gate leaves is UNMEASURED). |
| `feedStop`, `feedInhibit`, `feedResume` | Stop clears requests and preserves aim/pre-spin. Inhibit latches (TeleOp GP2 LT): gate closed, transfer stopped, automatic collection paused (`intakeForce` still runs the intake, like RB). Resume clears it without starting feed; unlike releasing GP2 LT, stage-1 loading stays off until `loadOn`. |
| `depollinatorDeploy`, `depollinatorHome` | Command posture; 30-degree home and 135-degree CW deployment. One-second settle is an UNMEASURED estimate, not position feedback. STOP retains posture. |
| `slideRaise`, `slideLower`, `waitSlideSettled(timeoutSeconds)` | TeleOp GP2 stick clicks: linear slide (fixed shot blocker) fully up / fully down, driven every loop by the slide controller with its analog feedback. The wait ends SUCCESS at the commanded end, FAULT on a stall/wrong-way/move timeout, TIMEOUT otherwise; a new slide step retries. Slide must be fully down at INIT. Rejected at INIT when `slide_servo`/`slide_encoder` are not configured. `stopAll` keeps the commanded end; terminal STOP unpowers it. |
| `turretHome(timeoutSeconds)` | TeleOp GP2 X: existing nonblocking travel/stability estimate; success, timeout or fault. Clears the auto-aim trims, as TeleOp does (2026-11-23). Cancel holds the last bounded command and invalidates unfinished home. A stationary stall is not detectable without an absolute sensor. |
| `turretSetYaw(yawDeg)`, `turretAdjustYaw(deltaDeg)`, `turretHold` | Set, adjust once, or capture measured yaw once. Hold retains a valid home. |
| `waitTurretReady(timeoutSeconds)` | Cached homing/error wait, 3-degree tolerance. No new chassis/turret speed feed cutoff. |
| `hoodSet(travelDeg)`, `hoodAdjust(deltaDeg)`, `hoodHome`, `waitHoodReady(timeoutSeconds)` | Bounded setpoints and estimated tracking. There is no hood position sensor. |
| `flywheelSetRpm(rpm)`, `flywheelSpinUp(rpm, timeoutSeconds)`, `flywheelStop`, `flywheelIdle` | Set or wait for independently sampled speed; natural spin-up success retains RPM. Timeout/cancel stops it. Spin-up never feeds. `flywheelIdle` is TeleOp's 3000 RPM idle. Since 2026-11-23 Zenith autos regulate the flywheel with TeleOp's bang-bang + feedforward fusion (`CompetitionShotPipeline.configureTurret`). |
| `selectTarget(side, frame)`, `aim(side, frame, spin)`, `aimOff` | Target change requalifies readiness. While automatic RPM has no calibrated solution, the flywheel holds the routine's last manual RPM (`flywheelSetRpm`/`flywheelSpinUp`/`flywheelIdle`), or 3000 RPM if none was set, as TeleOp RT holds its manual RPM (2026-11-23; before, it stayed at its last value, 0 at START). Aim tracks field odometry; a visible Limelight tag is not required. `spin=false` leaves yaw/hood automatic and flywheel off. Aim-off holds yaw/current hood and stops feed/spin. `side=NEAREST` is TeleOp RT's rule: the own-alliance cell on the robot's half, re-selected as the robot crosses the midline (frame ignored). |
| `aimTrim(yawTrimDeg, hoodTrimDeg, rpmTrim)` | TeleOp's GP2 auto-aim trims (±10°, ±5°, ±500 RPM) for `aim`/`shoot`; all zero = GP2 D-pad Right reset. A `volley` sets its own; `aimOff` clears them. |
| `shoot(seconds)` | Requests existing calibrated automatic aiming/feed; shared firing/recovery controller and readiness policy. No ready timeout and no fire-anyway fallback: use `volley` for those. Retains aim/pre-spin afterward; closes gate and stops transfer. Counts timed attempts, not balls; the planner ledger assumes it launches what the robot holds (see [What the preview counts](#what-the-preview-counts)). |
| `volley(side, frame, seconds, readyTimeoutSeconds, onTimeout, after, yawTrimDeg, hoodTrimDeg, rpmTrim)` | TeleOp's full auto-shoot (GP1 RT+LT, with the GP1 A fallback), same sequence as the path planner's volley: aim at the cell with automatic yaw/hood/RPM (a side already latched by `aim` is kept), wait up to `readyTimeoutSeconds` for readiness, feed continuously for `seconds`, then apply `after` (`KEEP`, `IDLE` = 3000 RPM, `OFF`). Not ready in time: `FIRE` feeds with readiness bypassed only with a homed turret, `SKIP` feeds nothing. Inhibit wins. Outcomes: `SUCCESS`; `TIMEOUT` (fed before READY, or skipped); `INHIBITED`; `CANCELLED`. Trims are TeleOp's GP2 auto-aim trims, held until the next volley or `aimOff`. `latestStartS` (default 0 = automatic, the 29 s deadline minus `seconds`) skips a volley that is still aiming past that match-clock second, reported as `TIMEOUT` "SKIPPED: too late". Defaults 2.5 s feed, 3 s ready timeout, `FIRE`, `KEEP`. The planner ledger assumes the feed launches what the robot holds (up to 4); see [What the preview counts](#what-the-preview-counts). |
| `prepareShotPreset(preset)`, `shootPreset(preset, seconds)` | Fixed robot-local setpoints and shared firing controller. Only `diagnostic-example` exists; it is UNMEASURED and cannot automatically feed, so the planner ledger counts no launch for `shootPreset` (team validation fails once a measured preset exists, until robot.json gives it a launch count). Unknown names fail INIT. Add measured presets and verified release timing in Java configuration before automatic preset use. |
| `driveHold(xIn,yIn,headingRad,seconds)`, `driveStop` | Pedro bounded hold or immediate stop/cancel. End/cancel stops drive. |
| `setFieldPose(xIn,yIn,headingRad)` | Owns drive/gate/transfer; stop/cancel following and feeding, invalidate shot history/readiness, seed known pose, require a new sensor sample before readiness. Never resumes an old path. Not an IMU recalibration action. |
| `relocalize(timeoutSeconds)` | TeleOp GP2 D-pad Left's Limelight refinement, mid-route: stops the drive and feeding, the turret looks at the raised hive cell on the robot's half, and 5 consistent tag frames (≤ 0.15 m, translation only) write the refined pose into Pinpoint once (SUCCESS). Otherwise TIMEOUT and the pose is kept. Stationary: never on a path marker. Releases automatic yaw; the next `aim`/`volley` re-latches it. Rejected at INIT without a Limelight. |
| `lightsShow(color, seconds)` | One color on all three status lights for `seconds`, then TeleOp's light rules return (intake / shooter / reference; a new fault blinks red). Instant. The autos now drive the lights exactly like TeleOp otherwise. |
| `collectPollen(seconds)` | Cached calibrated camera observations; bounded Pedro search/pickup. Camera/pose loss stops motion. Outcomes distinguish navigation fault, timeout and completion. Trajectory/duration estimates remain unknown. |
| `pollenVisionEnable`, `pollenVisionDisable` | Control the existing INIT processor; enabling requires a new frame. Disable cancels/stops collection. No mid-loop camera construction. |
| `limelightSetPipeline(pipeline)` | Owns Limelight/gate/transfer. Stop feeding, accept only configured pipeline 0 and invalidate observations/history. Since 2026-11-18 full-robot autonomous seeds the authored start pose, refines it from hive tags during INIT and corrects the aiming pose from tags during the route (`BioBuzzRobot.TAG_RELOCALIZATION_ENABLED`; [plan](MatchAutonomousPlanCycle.md#autonomous-tag-relocalization)). |
| `stopAll` | Resumable stop of motors/drive/feed and bounded positional hold; keeps valid home/reference. Terminal STOP additionally shuts down turret/camera resources. |

Every branch reads cached conditions. Use `commandFailed` after a bounded named action or native condition wait; its last SUCCESS/TIMEOUT/INHIBITED/FAULT/CANCELLED outcome, reason, step and timestamp survive following instant setters and duration-only waits. An outer native timeout interrupts its inner named command and therefore reports CANCELLED; put a native timeout slightly beyond the named bound if you want its own TIMEOUT outcome. Native condition waits must declare `timeoutS` and report TIMEOUT if their condition remains false. Native paths retain upstream arrival/timeout behavior and do not set the team's `commandFailed` outcome. This condition is the last completed result, not a summary of every member of a parallel group. Use specific readiness predicates after parallel preparation.

Group `timeoutS` is unsupported by Zenith v0.1.2 and is rejected by team validation. Bound the group's leaf paths, actions and waits. Exceptions, localization loss and the global deadline stop the robot; the initiating fault/deadline outcome survives cancellation cleanup. A normal failed preparation can branch to an authored safe stop/park. `stopAll` does not terminate the file; later actions can resume outputs, so place the remaining scoring work inside the success branch.

Conditions are: `queueFull`, `queueSensorHigh`, `loadingActive`, `feedingActive`, `gateFeedDelayElapsed`, `feedInhibited`, `localizationReady`, `driveIdle`, `turretHomed`, `turretAtTarget`, `hoodTrackingEstimated`, `flywheelAtSpeed`, `aimReady`, `shotReady`, `pollenVisible`, `pollenCameraReady`, `limelightFresh`, `selectedGoalTagVisible`, `depollinatorDeployedCommanded`, `depollinatorHomeCommanded`, `depollinatorSettledEstimated`, `slideUp`, `slideDown`, `slideFault`, `relocalized`, `commandFailed`, `commandSucceeded`, `matchTimeLow`. The last uses the fixed team threshold of five seconds remaining. These are named booleans; parameterized predicates are not a supported extension.

| Condition group | How to use it |
| --- | --- |
| Queue/loading | `queueSensorHigh` is raw digital status; `queueFull` requires continuous HIGH for 0.5 seconds and clears immediately on LOW. `loadingActive` and `feedingActive` describe actual commanded stage activity. Neither counts balls. In the editor's preview both queue conditions read as "the robot holds 4" (`ledger: "full"`). |
| Gate/inhibit | `gateFeedDelayElapsed` says the 0.10 s open-command delay has elapsed (continuous feed does not wait for it); it does not authorize shooting. `feedInhibited` reports the latched override. |
| Drive/localization | `localizationReady` includes READY/fresh/reference checks. `driveIdle` means Pedro IDLE; holding a reached endpoint is HOLD, so this is not a path-arrival predicate. |
| Shooting | `turretHomed`, `turretAtTarget`, `hoodTrackingEstimated`, `flywheelAtSpeed` expose individual readiness. `aimReady` only means the current solution is aimable. `shotReady` also needs valid feeding calibration and yaw/hood/RPM readiness; the firing controller still applies its stability/recovery policy. |
| Cameras | `pollenCameraReady` is camera status; `pollenVisible` also needs autonomous eligibility and a usable target. `limelightFresh` and `selectedGoalTagVisible` use cached validated observations. A visible tag alone does not authorize feeding. |
| Depollinator | Home/deployed predicates report commanded posture; settled is elapsed estimated travel time, not sensor feedback. |
| Slide / relocalization | `slideUp`/`slideDown` are the slide controller's reached ends (analog feedback); `slideFault` a stall/wrong-way/timeout. `relocalized` means a hive-tag refinement wrote the pose (INIT start pose or a `relocalize` step). |
| Flow | `commandFailed` inspects the preceding relevant bounded result; `commandSucceeded` is its success side (false before any result), for branches whose expected path should be on the `then` side the preview shows; `matchTimeLow` becomes true at five seconds remaining while running. |

## What the preview counts

The editor's ledger (pieces held, launched, scored, hive tips) and its CAPACITY, EMPTY_SHOT, LEGAL_APPROACH and TURRET_RANGE checks run on the planner model in `autos/robot.json`, not on the robot. The robot itself cannot count balls: the queue sensor only knows "full" (4) or "not full". The model, decided in the [parity audit](ZenithParityAudit.md) (2026-11-23):

| Robot action | What the preview assumes | Override per step |
| --- | --- | --- |
| `volley`, `shoot`, `feedManual` | Launches what the robot holds, up to 4 (`ledger.launches` = `capacity.max`, SET BY HAND: a timed feed empties the queue; ball timing UNMEASURED), into your alliance's raised cell. A readiness timeout, `SKIP`, inhibit or "too late" is not seen: the preview shows the success path. The row says "launched 4" even when fewer are held; only what is held leaves the robot (EMPTY_SHOT warns). | `"expect": {"count": N}` for an exact row; `{"count": 0}` for a shot that cannot score solo (it also avoids a LEGAL_APPROACH error); `launchesInto` names the cell |
| `shootPreset`, `gateOpen` | Launch nothing (the only preset is UNMEASURED and never feeds; a gate-only opening keeps the transfer stopped). | as above |
| Intake actions, `loadUntilFull`, `collectPollen` | Collect nothing. | `"expect": {"collectFrom": "<place>", "count": N}` on the step that reaches the pieces (for example `gardenRed` for the red garden, or `flower1`); collection stops at 4 |
| Reverse intake | Ejects nothing. | a planner-only `transfer` step from `robot` to the floor |
| Hive tips | Only from launched pollen through the field's tip table (3 pollen tip the staged cell). No robot action tips a hive. | `expect.tip` |
| `branch` on `queueFull` / `queueSensorHigh` | Read from the ledger: true when the robot holds 4. | |
| `branch` on any other condition | Cannot be read: the preview takes the **then** side; the robot decides at run time. A condition `wait` the instant sim cannot read runs to its `timeoutS`. | put the path you expect in `then` |

`npm run zenith:ledger` prints the same ledger without the editor, with every assumption marked, and `npm run zenith:validate` prints its team warnings (`BRANCH_ASSUMED`, `COLLECT_UNDECLARED`, and `TURRET_DEAD_ZONE`: the turret cannot aim within 5 degrees of the robot's left, which Zenith's own TURRET_RANGE check cannot express). Team validation fails if a command that feeds the shooter has no launch count, if an intake command gets one (Zenith would turn its `expect.count` into a launch), or if a queue condition loses its reading.

## Common recipes

For collection along a planned path, put `intakeOn` and `loadOn` before the path, then use `queueFull` as an end condition if desired. Stop intake/loading afterward. Tell the preview what the path picks up with `"expect": {"collectFrom": "<place>", "count": N}` on the path (or the `loadUntilFull` step): the robot cannot count pieces, and without it the ledger collects nothing (`npm run zenith:validate` warns `COLLECT_UNDECLARED`). A marker may set intake or depollinator posture; a drive-owning action on that path conflicts with the path itself. Resource locks on instant setters end immediately, while their requested state persists.

For fixed manual preparation, sequence `turretHome`, a failure branch, `turretSetYaw`, `hoodSet` and `flywheelSpinUp`; wait on required readiness before an explicitly chosen feed action. For calibrated automatic shooting, `aim` pre-spins/tracks and `shoot` requests automatic feed; `feedStop` ends feeding while keeping aim/pre-spin. Prefer `volley` for a complete shot: it adds the ready timeout, the fire-anyway or skip policy and the after-state. The shot table is team-measured (final 2026-11-19), so automatic feeding runs once the turret, hood and RPM are ready; only the `shootPreset` example preset is still unmeasured.

This sequence fragment illustrates a failed preparation branch. Insert it in the steps list of an existing valid routine; it supplies no route or competition shot calibration:

```json
{
  "id": "boundedPreparation", "kind": "sequence", "steps": [
    { "id": "home", "kind": "command", "name": "turretHome",
      "args": { "timeoutSeconds": 3 }, "timeoutS": 3.1 },
    { "id": "homeResult", "kind": "branch", "condition": "commandFailed",
      "then": [ { "id": "failedHomeStop", "kind": "command", "name": "stopAll" } ],
      "else": [ { "id": "beginAim", "kind": "command", "name": "aim",
        "args": { "side": "AUDIENCE", "frame": "FIELD", "spin": true } } ] }
  ]
}
```

For a bounded native readiness wait, select a named condition and set `timeoutS`, then branch on `commandFailed` or check the specific condition. For estimated depollinator settling, wait on `depollinatorSettledEstimated`; verify clearance using the maximum deployed envelope, which is still unmeasured. The deleted `integration-example` routine (commit `9394a02`) showed curves, parallel pre-spin, endpoint markers, estimated waits and an inhibited manual-feed demonstration.

## Verification boundaries and handoff

Pedro tuning checks are not on record; `TUNING_VERIFIED` has been `true` since 2026-11-21, so it no longer blocks autonomous START. Pollen intrinsics/color/pickup eligibility, shot profiles retain their existing gates; release timing no longer gates firing (2026-11-15). The chassis (396 x 374 mm) and the width with the depollinator down are measured (2026-11-21); the depollinator-down length (537 mm measured) is not applied yet because Zenith models only a centred box and the end it extends from is unrecorded, and robot height is still a placeholder. See [TuningVerificationChecklist.md](TuningVerificationChecklist.md) section 5. Use the maximum mechanism envelope conservatively before approving clearance. No metadata or example sets a measured flag to bypass these requirements.

Standalone Drivetrain, Pinpoint, Pedro, Intake, Transfer, Gate, Depollinator, Turret, Limelight, camera/shot calibration and disconnected-servo programmer OpModes remain the maintenance path. Raw motor/PIDF/pod/encoder/servo programming is intentionally outside routine actions; adding hardware/control laws/calibration still requires Java/configuration changes.

The [UI acceptance record](ZenithUiAcceptance.md) contains the completed v0.1.2 procedure, exact UI-created regression source and generated entry, rejected/corrected wait, and rename/delete cleanup. Additional checks when extending the project include named-waypoint editing and each new parameter/control type. UI estimates, including a zero total for unknown collection timing, are not runtime or physics guarantees. Mandatory team validation/build remains part of authoring even when the UI reports zero errors.

Robot acceptance then measures drive dynamics/signs/turns/braking/clearance, material handling delay/full behavior, turret home/bounds, estimated servo travel and flywheel recovery, camera calibration and shot timing. Test STOP and faults in a cleared area. Only then author actual alliance match strategy with measured coordinates, per-step bounds and an explicit stop/park policy.
