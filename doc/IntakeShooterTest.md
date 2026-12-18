# Intake, index and shooter bench test

November 4 software integration: [final TeleOp audit](TeleOpConsistencyChecklist.md) records collection while aiming, GP2 auto offsets, independent status lights and the retained current controls. Bench tuning/interlocks remain explicitly documented diagnostic policies.

**Test status: complete October 26, 2026.** The operator confirmed all transfer and intake tests complete, and turret rotation, shooting/angle and gate tests good. See [mechanism test sign-off](HardwareReviewImplementationStatus.md#mechanism-tests--complete-october-26-2026). Numerical calibration remains separate.

Select **Test: Intake + Index + Shooter** in the Driver Station's Test group.
It initializes the intake, both transfer motors, full sensor, gate, turret servos,
turret encoder, flywheel and the turret Limelight, plus the Pinpoint when one is
configured. It does not initialize the drivetrain or depollinator. Use Gamepad 1;
Gamepad 2 has the competition manual feed (RT), inhibit (LT) and bumpers plus the
hive selector; flywheel fusion gains and the bang-bang threshold are live in FTC
Dashboard, and GP2 X resets them. The status lights and the Pinpoint
are optional and only reported when missing; without them the bench still runs, it
just cannot localize.

The turret homes during INIT to robot-right (90 degrees), with the hood at its
highest launch elevation (+15 degrees). Clear its travel before INIT. After START,
release Back, B, both bumpers and all triggers once to enable motor controls. Once
armed, intake and stage 1 begin automatic loading; the flywheel stays off until RT is held.

**Encoder wiring (November 13, 2026):** The intake has no encoder. The turret
Through-Bore encoder is plugged into the encoder input for `intake_motor` (Expansion
Hub port 1) and read through `intake_motor`; the turret never resets that port or
changes intake power, direction or mode, and it removes the SDK's motor-direction
sign so the channel's direction setting cannot flip yaw calibration. Standalone
configurations can still use a `turret_encoder` alias for port 1. Transfer stage 1
(`transfer_motor_1`, Expansion Hub port 2) now has its own motor encoder on port 2.
The intake runs the requested power directly in every OpMode; the intake jam
"jiggle" recovery was removed, so there is no automatic stall detection or reversal.

**Stage 1 speed:** stage 1 (goBILDA 5203 6000 RPM Yellow Jacket) runs open loop
(`RUN_WITHOUT_ENCODER`) at full power for loading, the intake-forward override, the
0.5 s fourth-ball run-on and manual feed, and at 0.7 by default for RT + LT shots. Its own encoder is read only for the
"Transfer Stage 1 Speed (RPM, motor encoder)" telemetry line.

**Adjustable transfer power (December 18, 2026).** The bench Dashboard field
`TRANSFER_POWER` sets the forward stage-1 power for RT + LT shots (loading and manual
feed stay at full power), bounded
0..1 each loop and defaulting to 0.7 (1.0 until
the December 17, 2026 loaded tune). GP2 D-pad up/down changes it by +0.10 /
-0.10 per press (clamped 0..1, rounded to two decimals). Live edits apply on the next
loop and do not change the competition TeleOps or autonomous: both start from
`TransferSubsystem.TRANSFER_POWER`, and the TeleOps adjust it with GP2 B + D-pad Up/Down. The GP1 RB + LB purge still reverses both
linked motors at full power (`TransferSubsystem.REVERSE_POWER`). Telemetry shows
`Transfer power setting` and the Dashboard packet includes `Transfer power`.

Simulation decision: the fixture now drives the `intake_motor` encoder from physical
turret yaw. The Mechanisms and both competition-wrapper scenarios assert that stage 1
stays out of velocity control at the commanded open-loop power while loading and feeding.
No ball-contact or loaded-transfer model is claimed. Five encoder-routing tests cover
initialization order, direction-sign removal, the alias and independence from
transfer loading. No robot deployment was verified.
Verification after the wiring update: `tools/verify-teleop.ps1 -Sim -Scenario
Mechanisms,Sensors,Competition` passed 195 ordinary tests and 15 simulations with
zero failures, errors or skips, plus debug APK packaging and lint. These existing
scenarios include the actual bench TeleOp, turret diagnostic and both competition
wrappers; modeled shaft motion does not establish loaded intake behavior.

**Shooting = competition TeleOp (November 19, 2026).** This bench test now runs the
same shooting policy as Red/Blue `MecanumTeleOp`, through the shared
`CompetitionFeedController`: CONTINUOUS feed only (the bench's STAGGERED mode, its
GP2 RB toggle and the GP2 LB timing controls were removed, matching the competition
change the same day), an automatic RT + LT shot that waits for readiness, a GP2 RT
manual feed, a GP2 LT inhibit, automatic collection paused while shooting and
bang-bang + feedforward fusion regulation. GP1 rumble (queue full; RT held until
ready) and the shooter/intake status lights also follow competition. Bench-only
safeguards remain: release-to-arm after START, and GP1 Back stops and disarms (it was
B until GP1 B became a bench-only manual feed).

**Intake ball-count light and tuning (December 1, 2026; white blink while feeding added December 7).**
`led_intake` shows the estimated ball count (WHITE 0, RED 1, ORANGE 2, YELLOW 3, GREEN 4),
shared with competition TeleOp and autonomous; it blinks WHITE while a shot actually feeds,
then returns to the 0-ball WHITE. On the bench, the Dashboard exposes `BALL_SPIKE_DELTA_AMPS` and
`BALL_SPIKE_MIN_AMPS` (defaults 1.0 A delta and 1.5 A minimum, final team values);
the detailed telemetry shows the learned free-run current, the
sensor/current counts and the last event. Raise the threshold if free-run noise counts a
ball; lower it if a ball entry is missed. The sensor blip is the primary signal and the
current bump covers a missed blip. The intake current is sampled at 20 Hz, so a very short
bump can be missed; the sensor and the confirmed full state still cap the count at four.
The counter needs no intake encoder: the encoder input for `intake_motor` (Expansion Hub port 1)
carries the turret Through-Bore encoder, so re-plugging an intake encoder there would remove
turret yaw feedback unless the turret encoder moved to another port and its aliases changed.

**Hive localization and the range line (December 6, 2026).** With a Pinpoint and the
turret Limelight connected, the bench localizes the robot on the field and reports the
perceived distance to a hive opening: the same shot-table range the competition TeleOp
would look up (`ShotPlanner.launchRangeMeters`, the turret-pivot distance with the muzzle
offsets applied; the muzzle is at the pivot today, so it is the plain pivot range). GP2's
left stick picks the hive (left/right = RED/BLUE, up/down = FAR/AUDIENCE, one step per
press); the Dashboard `HIVE_BLUE` and `HIVE_AUDIENCE` fields select the same thing and are
read every loop. The turret stays manual.

- **HIVE RANGE** shows the selected hive and the range in metres/inches, or
  `unknown (not localized)` until the camera has localized the robot.
- **Hive localization** shows `LOCALIZED`, `ODOMETRY ONLY`, `NOT LOCALIZED` or
  `OFFLINE: Pinpoint MISSING / Limelight MISSING`, the age of the last accepted camera
  frame and the decision (acquiring, checking odometry against the camera, drift
  corrected, re-localized, or the rejection reason).
- **Hive pose (field)** shows the localized x/y/heading.

The camera may localize from any mapped raised hive tag in view (IDs 30-45, either
alliance, either cell); the selected hive only chooses the opening the range is measured
to, so the operator can watch the range to one hive while the camera sees another. This
is the same `PoseHistory` acquisition/drift/re-localization path the competition TeleOp
uses, so the bench pose and range are what competition aim would see, without adding a
second firing coordinator to the bench.

`led_status` (the third light) shows bench camera localization: BLUE = localized and the camera
confirmed the pose within the last 2 s, ORANGE = field pose known but the camera has not
confirmed recently (turret moving, hive out of view, or a hive just selected), YELLOW =
turret homing, RED = homing fault. (Competition and autonomous use GREEN for any fresh
field pose; see [CompetitionTeleOp.md](CompetitionTeleOp.md).) INIT localizes too, but camera frames only count after
the turret is homed, because the encoder zero defines the capture-time yaw.

Bench notes:

- Moving the robot by hand is tracked by Pinpoint. Pushing it while the camera sees a hive
  keeps the pose honest; carrying it or spinning it out of view leaves odometry alone and
  the light turns ORANGE.
- Localization needs `ShootingConfiguration.FIELD_RELOCALIZATION_ENABLED` (true) and the
  measured camera mount; otherwise the status line says why instead of guessing.
- A large disagreement is corrected only after 10 consistent multi-tag frames, and the
  status line reports the count. That rejects a bad tag read, but a robot carried to a new
  spot needs about half a second of steady view to catch up.
- The range is a turret-pivot distance to the opening aim point, not a launch solution:
  hood and RPM stay manual in this test, and no camera input drives the turret.

**Bench-only differences (later November 19, 2026, by request; this test only).**
There is no flywheel idle: the 3000 RPM idle is a competition-TeleOp-only change, so
the bench flywheel is off unless RT is held, then runs at the selected RPM.

**Firing matches competition (November 21, 2026).** The bench uses the competition
firing coordinator (`CompetitionFeedController.firing()`): every feed, RT + LT or
manual, opens the gate and starts transfer stage 1 (both linked motors) in the same
loop. The earlier bench-only 0.10 s gate-to-stage-1 wait was removed, because it was
added again on every restart after a ball pulled the flywheel out of the continuation
band and made continuous fire feel staggered.

| Control | Action |
| --- | --- |
| Bumpers released, armed, not shooting | Automatic intake/index: forward on LOW; intake stops (no reversal) after 0.5 s HIGH, stage 1 runs on 0.5 s then stops; LOW resumes forward/loading |
| Hold GP1 or GP2 RB | Force intake and stage-1 loading forward, overriding full (competition override) |
| Hold GP1 or GP2 LB | Reverse intake only and pause stage-1 loading; a shot already feeding continues, as in competition |
| Hold GP1 RB + LB | Purge: reverse the intake and stage 1 (both linked motors) together at full power; GP2 LT still stops the transfer |
| Other bumpers held together | Stop intake and loading |
| Armed, RT released | Flywheel off (no bench idle; the 3000 RPM idle is competition-only) |
| Hold RT | Run the flywheel at the selected RPM; release turns it off (coast). RT alone does not pause collection |
| Hold RT + LT | Automatic shot: once readiness holds for 0.15 s, open the gate and run the transfer (both motors) at the selected power in the same loop; keep feeding until either trigger is released or feed readiness is lost |
| Hold GP1 B or GP2 RT | Manual feed (GP1 B is bench-only; competition uses GP1 A / GP2 RT): open the gate and run the transfer at once, bypassing homing/RPM/aim readiness (works with the flywheel off) |
| Hold GP2 LT | Inhibit: force the gate closed and stop the transfer; overrides every feed without disarming |
| Tap Y / A | Increase / decrease flywheel output RPM by 100 |
| Tap D-pad right / left | Increase / decrease flywheel output RPM by 10 (fine); all RPM steps clamp to 0..4700 flywheel RPM; starts at 3000 RPM |
| D-pad up / down | Lower / raise launch elevation by 0.5 degrees per press |
| Right stick X | Rotate turret; release holds its target |
| Tap GP2 left stick left / right | Select the **RED** / **BLUE** hive for the range line (one step per press) |
| Tap GP2 left stick up / down | Select the **FAR** / **AUDIENCE** cell for the range line (one step per press) |
| Tap GP2 D-pad up / down | Increase / decrease RT + LT shot transfer power by 0.10 (clamped 0..1; default 0.70; loading and manual feed stay full, purge stays full reverse) |
| X | Rehome yaw and hood when bumpers and triggers are released |
| GP2 X | Reset fusion kS/kV/kP and the bang-bang threshold to their initial settings (not RPM) |
| GP1 Back | Stop intake, transfer and flywheel and close gate; release Back, B, bumpers and triggers to resume |
| Press GP1 left stick | Toggle **open-loop max**: RT then runs the flywheel at full power (full battery voltage, `RUN_WITHOUT_ENCODER`, no velocity loop); press again to return to fusion. Toggling stops the flywheel, closes the gate and resets feed measurements |

Each button acts once per press. RPM changes apply on the next loop; a change of
up to 160 RPM does not interrupt a feed already running (see below), but a new shot
requalifies at the new target.

**Automatic shot readiness.** RT + LT requires a homed turret, measured flywheel
speed within 100 output RPM of the selected target, the competition yaw check (up to
3 degrees of error, `ShotReadiness.angleReady`, with no turret-rate requirement; until
November 21, 2026 the bench used 4 degrees plus a 3 degrees/s motion limit), hood travel
complete, the yaw stick released and no RPM or hood change this loop, all holding for
the shared 0.15-second ready delay. The gate and stage 1 then start together, as in
competition. Feeding continues, with no timed window or recovery pause,
while the competition's looser continuation check holds: yaw error within 3 degrees,
hood settled and flywheel within 160 output RPM of the target. If that is lost the
gate closes, the coordinator records RECOVERY, and the shot requalifies the full
0.15 s before reopening. Releasing either trigger, pressing B, losing home or GP2 LT
stops feeding. Bench readiness does not include an aim solution: the turret is manual and
the optional camera localization only reports the hive range (see above), so bench
readiness stands in for the competition aim check. Software counts feed starts, not
launched balls.

**Manual feed (GP1 B or GP2 RT)** opens the gate and runs the transfer at
full forward power while held, with no readiness, feed window or recovery. GP2 LT, GP1 Back,
STOP and open-loop switches retain priority; startup and open-loop switches still require
releasing the motor controls to re-arm. A manual feed with RT released feeds with the
flywheel off (there is no bench idle); hold RT first to shoot at the selected RPM.

**Collection while shooting:** an RT + LT request, a manual feed, an open gate or
RECOVERY pauses automatic intake and stage-1 loading, exactly as in competition. The
bumpers still override the intake direction. Feeding always wins over the loading
pause.

Simulation decision for the competition shooting port (November 19, 2026): run
`Mechanisms`. The four actual-bench scenarios now check, through the real OpMode, that
the gate and both linked transfer motors start together with automatic collection
paused (`benchLoadsHoldsFullFeedsAndReloadsThroughActualMotorOutputs`), the GP2 RT
manual feed with the flywheel off, the GP2 LT inhibit and GP1 Back stop/re-arm
(`benchManualFeedAndInhibitFollowCompetitionThroughActualOpMode`), fusion regulation
from START and the former GP2 B switch to PIDF (removed 2026-12-16)
(`benchFusionControllerSpinsUpHoldsAndFeedsThroughActualOpMode`), and +/-10 RPM fine
steps in telemetry (`benchActualOpModeStartsAndStopsSafely`). These scenarios had been
failing in INIT since at least November 18 because FTC Dashboard's static setup needs
the robot's native library; the OpMode now skips Dashboard off Android. `Competition`
was not rerun because the shared competition classes were not changed. Loaded ball
spacing, actual gate clearance and flywheel recovery under load still require
physical testing.

Simulation decision for removing the bench idle and adding the 0.10 s gate-to-stage-1
delay (November 19, 2026): ran `MechanismsSimTest` (11 passed). Through the real OpMode,
the transfer-cycle, manual-feed and fusion scenarios now assert that both transfer
motors stay off for the first 0.10 s after every gate opening and then feed (traces
showed 0.10-0.12 s at the 0.02 s tick), and that the flywheel stays at rest with
fusion OFF until RT and drops to OFF on release. `IntakeShooterTestControllerTest`
(21) covers the delay for automatic, manual, post-inhibit and requalified feeds, plus
a check that the competition coordinator still feeds in the same loop as the gate.
`Competition` was not rerun: no shared competition class changed. (Superseded November 21,
2026: the 0.10 s delay was removed; see below.)

Simulation decision for matching competition firing (November 21, 2026): ran
`MechanismsSimTest`. The transfer-cycle and manual-feed scenarios now assert both
transfer motors feed in the same tick the gate opens. With the current 6100 RPM / 14 V
flywheel fixture, 9 of 11 pass; the transfer-cycle and fusion scenarios fail before
any feed because the frictionless sim flywheel overshoots during spin-up and then
coasts above the ready band indefinitely (a sim model limit: no drag). With the earlier
5400 RPM fixture swapped in temporarily, all 11 pass, including the new firing
assertions; the fixture was left at the measured 6100 RPM. `IntakeShooterTestControllerTest`
(21), `CompetitionFeedControllerTest` and `FiringCoordinatorTest` pass. `Competition` was not
rerun: no shared competition class changed. Physical ball spacing still needs robot testing.

The flywheel uses only the bang-bang + feedforward fusion controller, the
competition TeleOp's `MecanumTeleOp.FLYWHEEL_CONTROLLER` with the competition tuned
defaults. The earlier GP2 B switch between fusion and the FTC SDK's encoder velocity
PIDF controller in `RUN_USING_ENCODER`, the PIDF Dashboard fields and the GP2
PIDF gain controls were removed December 16, 2026. There is no controller toggle in
the bench now; it stays on fusion (or open-loop max below) for the whole run. GP2 X
resets the fusion kS/kV/kP and the bang-bang threshold to their initial settings.
The selected RPM and the live fusion tuning are retained.

**Open-loop max (GP1 left-stick press)** bypasses the fusion controller: while RT is
held, `TurretSubsystem.runShooterOpenLoop(1.0)` applies full power with the motor in
`RUN_WITHOUT_ENCODER`, so speed depends on battery voltage and load. The encoder is
still read for telemetry and readiness. RPM readiness becomes "measured at or above the
selected RPM", so RT + LT auto shots still wait for spin-up; manual feed is unchanged.
The next closed-loop command or stop restores the fusion command.

Fusion uses `RUN_WITHOUT_ENCODER` (encoder readings still work) and runs every main
loop, including recovery, using one cached velocity sample per loop:

- **Speed error above the bang-bang threshold** (default 45 motor ticks/s, about 69
  flywheel RPM; live Dashboard field `FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND`,
  bounded 0..3070.667 motor ticks/s): bang-bang. Full power when slow, zero power (FLOAT coast) when
  fast. There is no reverse braking.
- **Error within the threshold:** feedforward, `kS + kV * target + kP * error`, scaled
  by `12 V / battery`. `kS` overcomes static friction, `kV` holds the target speed and
  `kP` is a small correction for the remaining error.

Final values (December 17, 2026, loaded 4-ball tune): `kS` 0.06, `kV` 0.00034500184133738 and
`kP` 0.00325, with a 45 motor ticks/s bang-bang threshold. They replace the earlier December 17
values (kV 0.00036136164133738, kP 0.0015, threshold 60), the November 20, 2026 gains
(kS 0.04, kP 0.0021) and the December 7 kV refit (0.000378; before that,
0.00038404662763466). These are motor power at
12 V; `kV` and `kP` are per motor tick/s. The competition TeleOps, autonomous and this
bench use the same values. Edit `FUSION_KS`, `FUSION_KV`, `FUSION_KP` and
`FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND` live in Dashboard. Releasing RT or stopping
commands zero power and coasts in FLOAT. The command never opposes the spin
direction, so lowering the target by 200 RPM or more simply coasts down to the
band, which takes longer than a powered brake would. The bench has no PIDF path;
other turret diagnostics still default to PIDF (P=40, I=0, D=0 with
voltage-compensated F). GP2 X resets both the gains and the threshold; changing
either does not stop the motor or reset measurements.

Actual/selected RPM, active controller (bench always
`BANG_BANG_FUSION`), fusion zone (BANG-BANG or FEEDFORWARD),
commanded power and error in ticks/s plus the tuned kS/kV/kP and bang-bang threshold,
lowest RPM in the last/current feed, and
elapsed/last return to RPM tolerance (seconds) are displayed. Return time also
includes spin-up, and ends at first entry into the RPM tolerance, before the
separate stable-readiness check. To compare bang-bang and feedforward behavior at the
same target, battery condition and ball supply, change
`FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND` in Dashboard: a lower threshold makes more
errors bang-bang, a higher threshold keeps more error in the feedforward law. Feed/recovery
timing and RPM interlocks are identical across the threshold. Full power cannot
compensate for insufficient motor power under sustained load. If the zone keeps
flipping between BANG-BANG and FEEDFORWARD while holding a target, the feedforward is
too far off to stay inside the band: correct `kV` (or `kS`) before raising `kP`.
Comparing against hub PIDF now requires a separate diagnostic OpMode or build.

The installed hood uses increasing PWM to lower away from its upper stop: home
is 0.618310 and full downward travel is approximately 0.787324. D-pad Up increases
travel; Down returns toward home and does nothing if already at home. Both angle
commands and raw servo commands are bounded to the permitted side of home. Verify
with one Up press and then one Down press before attempting the full range.

The goBILDA 5203 Yellow Jacket 6000 RPM catalog motor drives the flywheel through a 20T motor pulley and a 28T flywheel pulley (2026-12-14).
The flywheel turns 20/28 (0.7142857) of the motor (28 motor revs per 20 flywheel revs); the reported installed maximum and target cap
is 4700 flywheel RPM at 14.05 V, equivalent to 6580 motor RPM. The motor encoder remains 28 counts/rev. The bench has no idle (the
competition TeleOp's 3000 RPM idle is competition-only). The RT selected target starts
at the competition idle RPM, 3000 (`MecanumTeleOp.FLYWHEEL_IDLE_RPM`; it was 2800,
then briefly 3500, on November 19, 2026). Calibration displays flywheel output RPM. It does not save session files.

Turret PWM direction is reversed for the reported mounting so the right stick
moves the turret in the corresponding direction. The external encoder correction
is OFF by default to prevent an extra software trim after stopping. The Axon
servos still hold position using their internal controllers, and the Through-Bore
encoder still reports angle/rate and qualifies initial feed readiness. Check that
physical clockwise motion increases the displayed robot heading. If it does not,
verify encoder sign before enabling external correction. Only `Test: Turret` uses
B to toggle optional correction; in this combined test GP1 Back is the motor stop.

If RT spins the flywheel but RT + LT does not feed, read **FEED STATUS** at the top
of telemetry. It identifies missing trigger input, a held GP2 LT inhibit, required homing,
flywheel RPM error, turret settling or hood travel. Actual/selected RPM and yaw
error/rate appear directly below it. A spinning flywheel alone does not establish
RPM readiness: its encoder cable must be connected to encoder port 0. If home is
required, release the motor controls, press X, and wait for homing to finish before
trying again. During an active feed, FEED STATUS shows AUTO FEED or MANUAL FEED, and
recovery/readiness reasons between attempts.

**Transfer investigation (October 31, 2026):** The reported symptoms are no stage-1
motion with RB and no two-stage feed with RT + LT. All transfer callers were traced:
this bench test, the shared red/blue competition loop, transfer-only test, guided
shot calibration and autonomous output coordinator. Each applies transfer outputs
in its active loop; no missing update call was found. The actual bench OpMode also
loads and feeds in SimLoop with an empty sensor signal and modeled turret/flywheel
feedback. This does not reproduce or resolve the reported physical failure.

The **TRANSFER STATUS** line shows this loop's commanded stage-1 power (one command for
both linked transfer motors since 2026-11-18),
loading/feed/full-hold reason and digital sensor state before verbose diagnostics.
**Transfer Stage 1 Devices** shows both configured motor names and SDK connection
information; compare those with Expansion Hub ports 2/3.
With controls armed, RB alone and a LOW sensor should show S1 1.00 (both motors)
and LOADING; qualified feed also shows 1.00. These are commands,
not proof of shaft motion. A 1.00 command with no motion requires checking the active
configuration/controller/motor path on the robot. A 0.00 command requires checking
the displayed full confirmation, OpMode pause or FEED STATUS first. Correct motor cabling
does not establish the full sensor's digital state or flywheel/yaw readiness.

HIGH continuously for 0.5 seconds confirms full even if the physical queue is empty;
LOW immediately clears full and resumes intake/index loading. Check sensor placement,
threshold and raw state if an empty queue reports HIGH/FULL. Polarity, full hold,
motor directions and shooting interlocks were preserved pending physical evidence.
Simulation was chosen to check actual bench loading/reverse/conflicting bumpers,
full hold, gate-delayed qualified feed, release and reload, alongside both actual
competition wrappers. It does not validate electrical delivery, sensor calibration,
Lynx timing or loaded ball movement.

Verification of this investigation: `verify-teleop.ps1 -Sim -Scenario
Mechanisms,Sensors,Competition` passed 185 ordinary tests and 15 simulation tests,
debug APK packaging and lint (0 errors, 14 existing warnings). The competition
manual-feed scenario exercised GP1 LT and GP2 RT separately for both alliances.
Log: `build/transfer-verification.log`. No robot deployment or physical fix was verified.

Start empty: check directions and clearance, then spin the flywheel and exercise
gate/feed into a clear catch area. Next hold RB to collect one ball, release RB,
hold RT until speed is steady, and add LT to feed. Release LT after the ball exits.
Add more balls only after that works. The transfer (both linked motors) loads, and feeds forward during qualified feeding.
Before the first full-power run after the 2026-11-18 linkage change, confirm both motors push the
transfer the same way (both FORWARD); motors fighting each other stall and overheat.
The full sensor must remain HIGH for 0.5 seconds to stop the intake (it does not
reverse). Stage 1 runs on another 0.5 seconds to seat the fourth ball, then holds. Pause, feed, or shutdown cancels the run-on. LOW resumes loading
immediately; a new continuous 0.5 s HIGH starts a new run-on. Check sensor
placement and that this delay does not cause a jam. Full does not prevent shooting.

B removes motor commands; the flywheel coasts and a ball already in the shooter
can still exit. Stop the OpMode and wait for motion to stop before clearing jams.
STOP or a loop exception attempts to stop every motor and close the gate.

Verification of the hive range line (December 6, 2026): `:TeamCode:testDebugUnitTest`
and `:TeamCode:assembleDebug` pass, including the new `HiveLocalizerTest` (acquisition from
the visible hive, range to a different selected hive, hive change without losing the field
pose, camera loss keeping odometry but dropping the camera-confirmed blue light, and no localization before
the turret is homed). `MechanismsSimTest` was run with the bench fixture still lacking a
Pinpoint and camera: 9 of 11 passed, including the bench start/stop and manual feed/inhibit
scenarios, so the OpMode still runs and reports localization OFFLINE. The two failures
(`bench-transfer-cycle` and `bench-fusion`) reproduce byte-for-byte on the unmodified tree,
so they are pre-existing and unrelated to this change. No robot deployment
or physical localization accuracy was verified; the team marked Pinpoint pod signs, offsets and
calibration as expected on 2026-12-17. The camera mount and tag geometry still need the physical
checks in [the tuning checklist](TuningVerificationChecklist.md).

See [shared motor baseline, fusion tuning and hood reference](ShooterVelocityTuning.md) for the 4700 flywheel RPM target cap, live Dashboard fusion tuning and threshold, and calibration compatibility.

## December 16, 2026: bench PIDF path removed, fusion-only with live threshold

The bench OpMode (`Test: Intake + Index + Shooter`) now uses only the competition
bang-bang + feedforward fusion controller; its PIDF fields, gain controls, GP2 B
controller toggle and PIDF telemetry/packets were removed. The Dashboard exposes
`FUSION_KS`, `FUSION_KV`, `FUSION_KP` and
`FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND` (bounded 0..3070.667 motor ticks/s, default 45 since the December 17 loaded tune)
with GP2 X resetting all four; live edits apply to the bench turret and do not stop
the flywheel. The tuned defaults stay the competition values.

Verification: `:TeamCode:testDebugUnitTest :TeamCode:assembleDebug` passed (51 suites
/ 413 tests, 0 failures/errors/skips) and full `:TeamCode:simTeleOpTest` passed (6
suites / 51 tests), including the updated bench fusion scenario (fusion from START,
GP2 B inert, no PIDF telemetry, unchanged hold/feed timing). No robot run or
deployment; see [ShooterVelocityTuning.md](ShooterVelocityTuning.md) and
[TeleOpVerificationMatrix.md](TeleOpVerificationMatrix.md).

## Reported flywheel maximum: 4700 output RPM at 14.05 V

The bench and competition flywheel target cap is now 4700 flywheel output RPM at
14.05 V, equivalent to 6580 motor RPM through the 20T:28T belt (3070.667 motor encoder
ticks/s; 28 ticks/rev). This supersedes the catalog-derived 6000 motor RPM (4285.714
output RPM) cap and the November 20, 6100 motor RPM at 14 V observation. RPM
selections still clamp to 0..4700 flywheel RPM in both the OpMode and the controller;
the live Dashboard bang-bang threshold is bounded to 0..3070.667 motor ticks/s. The
then-current 60 ticks/s threshold, fusion gains and 100/160 RPM readiness and continuation
tolerances are unchanged.

Verification: `:TeamCode:testDebugUnitTest :TeamCode:assembleDebug` passed (51 suites
/ 413 tests, 0 failures/errors/skips), full `:TeamCode:simTeleOpTest` passed (6 suites
/ 51 tests), and `:TeamCode:lintDebug` passed. No robot run or physical deployment;
see [ShooterVelocityTuning.md](ShooterVelocityTuning.md) for the conversion and
verification details.
