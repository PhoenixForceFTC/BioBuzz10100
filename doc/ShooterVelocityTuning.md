# Shooter speed and loaded tuning

The shooter is a [goBILDA 5203 Yellow Jacket 6000 RPM motor](https://www.gobilda.com/5203-series-yellow-jacket-motor-1-1-ratio-24mm-length-8mm-rex-shaft-6000-rpm-3-3-5v-encoder/)
driving the flywheel through a 20T motor pulley and a 28T flywheel pulley (2026-12-14).
`ShooterSpeed` configures 6000 motor RPM at 12 V and 28 encoder counts/revolution, and
converts through the belt: 28 motor revolutions per 20 flywheel revolutions, i.e. flywheel
RPM = motor RPM * 20/28 (0.7142857). Motor and flywheel RPM were equal under the old 1:1 drive.
The 6000 RPM catalog no-load speed is a configuration estimate, not a loaded measurement.
`BareMotorSpecifications` holds the separate goBILDA 5000 drivetrain baseline of
5800 RPM; its [20:80 gear and 30:91 belt reduction](Drivetrain.md) applies only to
the wheels. Shooter speed and encoder conversion use their own 20:28 belt configuration.

Shooter commands, profiles and calibration allow up to 4285.714 flywheel RPM (6000 motor RPM
through the 20:28 belt), with no software headroom reserve. Competition TeleOp idles at 3000 flywheel RPM (2026-11-19); the combined bench test
has no idle (flywheel off unless RT is held), and its RT target starts at 3000 with +/-100 coarse and +/-10 fine steps. Readiness tolerances
remain expressed in output RPM. A low battery or continuous ball load can reduce
achievable speed. Do not widen readiness tolerance to hide that. The shot table and PIDF
gains were not changed for the belt; the team will retune both. Re-measure shot
rows and loaded PIDF response after this mechanical change; production profiles
remain uncalibrated.

Both competition TeleOps (`MecanumTeleOp.FLYWHEEL_CONTROLLER`, November 15, 2026)
regulate the flywheel with the bang-bang + feedforward fusion controller described
below. Every other turret-based OpMode, including autonomous, defaults to hub
velocity PIDF in `RUN_USING_ENCODER`. Starting gains are P=40, I=0, D=0. P was doubled from 20 for
stronger response to shot-induced speed error. Integral remains off initially to
avoid windup near maximum speed, but can be tuned during the bench test. Feedforward at 12 V is
`32767 / (6100 / 60 * 28) * (14 / 12)`, approximately 13.429 at 12 V
(11.511 at 14 V). This uses the reported installed speed; see the November 20 observation below. Every 0.2 seconds its F coefficient
is multiplied by `12 / batteryVolts`, using the lowest valid hub voltage reading.
Invalid or unavailable voltage uses the 12 V reference. These are initial gains,
not gains validated on this flywheel. There is no second software velocity PID
loop. [FTC PIDF documentation](https://ftc-docs.firstinspires.org/en/latest/programming_resources/shared/pidf_coefficients/pidf-coefficients.html)
describes the per-port controller settings.

In **Test: Intake + Index + Shooter**, Gamepad 1 retains the shooting controls.
Gamepad 2 can adjust gains while testing:

| GP2 control | Change |
| --- | --- |
| B | Toggle bang-bang + feedforward fusion (default since 2026-11-19, as in competition) / PIDF in this bench test; stops motors and requires GP1/GP2 motor controls released to re-arm |
| D-pad Up / Down | P +1 / -1, bounded 0..100 |
| D-pad Right / Left | Feedforward multiplier +0.05 / -0.05, bounded 0.5..1.5 |
| Y / A | I +0.05 / -0.05, bounded 0..5 |
| X | Reset P, I, D, feedforward multiplier and the fusion kS/kV/kP to the initial settings |

Bench settings are shared with FTC Dashboard and remain in memory across bench restarts
until the Robot Controller app restarts. Record validated values in
`ShooterVelocityTuning` to apply them to every turret-based OpMode. Current P/I/D/F,
feedforward multiplier, actual/target RPM, battery voltage, motor current, and the
lowest RPM observed during the last/current feed are displayed. The speed-headroom
percentage is an estimate from voltage and free speed, not measured motor duty.

## Live FTC Dashboard tuning

FTC Dashboard 0.6.0 is installed in TeamCode, with its transitive FTC SDK dependencies
excluded so the project retains SDK 12.0.0. See the official
[setup](https://acmerobotics.github.io/ftc-dashboard/gettingstarted) and
[configuration/telemetry reference](https://acmerobotics.github.io/ftc-dashboard/features).

1. Build and deploy the Robot Controller app once. Connect the laptop to the Control
   Hub's Wi-Fi and open [Dashboard](http://192.168.43.1:8080/dash).
2. Select **Test: Intake + Index + Shooter** on the Driver Station. In Dashboard's
   Config view, expand **IntakeShooterTestOpMode**. Editable fields are `P`, `I`, `D`,
   `F_SCALE` and `TARGET_RPM` (flywheel output RPM, not motor RPM), plus the fusion
   controller's `FUSION_KS`, `FUSION_KV` and `FUSION_KP`.
3. Start, then release the bumpers/triggers to arm; the flywheel runs only while GP1 RT is held
   (no idle), at the selected RPM (3000 at start). GP1 Y/A (+/-100) and D-pad Right/Left (+/-10) adjust the same target as Dashboard. Hold
   RT + LT for the competition continuous feed once ready; GP1 B or GP2 RT feeds manually; GP1 Back stops
   motors and closes the gate.
4. Apply one field change at a time in Config. Gains are read each active loop and
   sent to the hub only when changed. Gamepad gain edits modify those same fields;
   refresh Config to see gamepad edits. GP2 X resets gains, including D, but not RPM.
5. Add `Target RPM` and `Measured RPM` to a graph. Add `Error RPM` and `Feeding (0/1)`
   to observe sag and recovery. Packets are sampled at up to 20 Hz; electrical readings
   retain their 5 Hz sample rate. `Selected RPM` is the operator setting even while
   stopped; `Target RPM` is the actual command and becomes zero when spin is released.

Applied P/D are bounded to 0..100, I to 0..5, F scale to 0.5..1.5 and target to
0..3700 flywheel RPM. Non-finite gains retain the prior valid setting; a non-finite
RPM selection commands zero. Graph/Driver Station gains show the bounded values
actually selected; Config can still display an out-of-range requested value.
The hub F coefficient remains `BASE_F * 12 / batteryVolts * F_SCALE`: edit the
multiplier rather than replacing voltage compensation. PIDF gains do not affect
fusion mode, and the fusion gains (bounded to kS 0..0.3, kV 0..0.002, kP 0..0.02)
do not affect PIDF. Other OpModes keep their compiled defaults; no Dashboard values
automatically transfer into competition. Save winning gains in Java source and
rebuild. Save P/I/D in `INITIAL_P`/`INITIAL_I`/`INITIAL_D` and the F multiplier in
`INITIAL_F_SCALE` in `ShooterVelocityTuning`.

Keep I/D zero initially, tune steady-state F then loaded P, and compare repeated
shots at consistent target, feed pattern and battery voltage. Minimum-feed RPM
only samples while the transfer is commanded on; a later ball impulse may be missed.
Return-to-tolerance time includes spin-up and does not prove sustained stability.
Use the RPM graph to inspect overshoot and dwell; network telemetry may miss short dips.

Simulation decision for this integration: use existing Mechanisms/Competition
regressions for bench interlocks and unchanged competition defaults, plus ordinary
fake-hardware tests for live hub coefficients, bounds, voltage compensation and
unchanged-setting writes. SimLoop has no Android Dashboard/WebSocket service or
calibrated shot-load model; browser editing, graphs and physical recovery require
Control Hub testing. No new OpMode or simulation scenario is introduced.

Verification on November 2, 2026: `tools/verify-teleop.ps1 -Sim -Scenario
Mechanisms,Competition` passed 187 ordinary tests, debug APK packaging, lint
(zero errors, 14 existing warnings), and 12 selected simulation tests. This includes
the actual bench load/feed/STOP scenarios and both competition wrappers. The new
`ShooterLiveTuningTest` checks live coefficient updates without restarting the RPM
command, unchanged-setting write suppression, invalid/bounded gains and retained
voltage compensation. Dashboard/browser operation and loaded physical tuning were
not run on a Control Hub.

## Controller comparison and loaded trials

The bang-bang + feedforward fusion controller (added November 11, 2026, replacing
the plain bang-bang option) is used by both competition TeleOps and is available
through the combined bench test's controller toggle. It switches the motor to RUN_WITHOUT_ENCODER and uses each main
loop's cached encoder sample; the hub PIDF loop is not active in that mode.

- Speed error above 80 motor ticks/s (`FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND`,
  171 motor RPM and about 122 flywheel RPM at the 20:28 belt): bang-bang. Full power when slow; zero power and a FLOAT
  coast when fast, as the earlier plain bang-bang did. The team chose coasting over
  the reverse-power braking in the source description (November 11, 2026).
- Error within 80 ticks/s: `(kS + kV * target + kP * error) * 12 / batteryVolts`,
  clipped to 0..1 in the commanded direction. Velocities are motor ticks/s; battery
  voltage is the same 5 Hz lowest-valid-hub reading used for PIDF, with the 12 V
  reference as the fallback.
- The command never opposes the spin direction. A zero target (spin released,
  STOP, controller switch) is zero power and a FLOAT coast.

Default values in `ShooterVelocityTuning`: `INITIAL_FUSION_KS` 0.04 and
`INITIAL_FUSION_KP` 0.0021 are team-tuned on the robot in the bench test on
November 20, 2026 at about 14 V (about 0.17 power at the 80 ticks/s edge).
`INITIAL_FUSION_KV` is 0.000378, refit on December 7, 2026 from the free speed and a
3000 RPM hold. The law's free-speed fit is `kV = (1 - kS) / v_free`: with kS 0.04 and the
measured 5430-5464 RPM at 12 V (2534-2550 ticks/s) that is 0.000376-0.000379, i.e.
0.566-0.571 power at 1400 ticks/s. The hold read `Fusion power` 0.499 at 13.7 V while
spinning, i.e. 0.570 at 12 V, bracketed by that range; the implied free speed is about 5440 RPM.
It replaces 0.00038404662763466 (fitted from 6100 RPM at 14 V) and an earlier 0.000366
that came from `1/v_free - kS/T`, which omits the kS offset at the hold, so it commanded
0.552 at 3000 RPM and implies 5621 RPM free at 12 V, above the measured ceiling. The
older starting estimates were kS 0.05, kV about 0.000392 and
kP 0.001. The new fit is unloaded: loaded sag and recovery still need the bench trials
below. Both competition TeleOps and the bench test start from these. To retune, the
suggested order is:
set kP to 0 and adjust kV until an unloaded mid-range target holds steady, check a
low and a high target and move kS if the bias differs between them, then restore
and raise kP in small steps for loaded recovery. If the zone alternates between
BANG-BANG and FEEDFORWARD while holding, the feedforward alone settles outside the
band; fix kV/kS first. Watch `Fusion power`, `Fusion bang-bang (0/1)` and
`Error ticks/s` in Dashboard. Because overspeed only coasts, a lowered target is
reached at the wheel's natural coast-down rate.

GP2 gain adjustments (D-pad, Y/A) are retained for switching back to PIDF but do
not affect fusion; fusion gains are edited in Dashboard. The competition TeleOps
always use fusion (no toggle); other OpModes start in PIDF and cannot select fusion. Switching resets minimum-feed-RPM and return-time
measurements. Compare both modes with identical target, battery and loading; last
return-to-tolerance time includes spin-up and is not a measured ball-to-ball
recovery time. These settings cannot be called optimized until loaded trials
confirm sag, overshoot, recovery time and shot distance. Migrate the winning
controller and gains into the competition TeleOps only after that comparison.

Simulation decision for the fusion controller: added the Mechanisms scenario
`benchFusionControllerSpinsUpHoldsAndFeedsThroughActualOpMode`, which runs the real
bench OpMode through spin-up, hold and a feed (originally staggered; since 2026-11-19 fusion is the default
and the feed is the competition continuous policy, with GP2 B checked switching to PIDF). The
flywheel fixture responds far faster than the real wheel and has no friction, ball
load or voltage sag, so it checks wiring and interlocks, not tuning. In that
fixture each 20 ms loop moves the wheel by more than the width of the band, so
spin-up alternates full power and coast three times before landing inside it; it
then holds 2836 RPM for a 2800 RPM target (+36 RPM, the frictionless fixture not
needing kS) inside the unchanged +/-100 RPM readiness tolerance. The scenario also
asserts that the commanded power is never negative.

First verify unloaded speed is steady at the intended target. During repeated
loaded trials, adjust P in small steps and compare RPM sag and overshoot. Reduce P
if oscillation increases. Adjust feedforward scale in small steps when the
steady-state speed remains consistently biased. Change one setting at a time.
If speed remains below target under sustained feed despite reasonable P/F, add I
in small steps; reduce it again if recovery overshoots or oscillates. Battery
sampling remains at 5 Hz, while the hub's velocity feedback runs continuously.
Unchanged gains are not rewritten on every battery sample; F is updated when its
computed value changes by at least 0.02 or the operator explicitly adjusts gains.
If the voltage-adjusted speed estimate is near 100%, lowering the target or
reducing the ball feed rate may be necessary; PID gains cannot supply additional
motor power. RT + LT now follows the competition continuous feed (2026-11-19): after 0.15 s of bench readiness the gate and
transfer run together until a trigger is released or the flywheel leaves the 133 RPM continuation band.

Hood home is shifted 14 hood degrees down from the original servo position 0.5,
to approximately 0.578873 (2:1 linkage, 355-degree servo travel). The 2026-12-06 correction moved it
one hood degree further down from the previous 13-degree-offset home, so the physical muzzle at home
now matches the team's +15-degree reference.
The full 30-degree downward range ends near 0.747887. D-pad Up still increases
downward travel; Down returns toward home. This is a commanded angle reference,
not an independent measurement of projectile launch angle. Calibration displays averages without saving files. The unused historical export parser retains version checks for earlier references.

## Manual kP-first pass (alternative order)

Some flywheel guides tune the other way round: zero the feedforward, raise kP until the wheel
settles, then add kS until the steady error is gone. On this law that needs two changes. The
wheel runs only while GP1 RT is held (no idle), so hold RT through each pass and set
`TARGET_RPM` in Dashboard. kS is clipped to 0..0.3 (`MAX_FUSION_KS`) while a 12 V hold at
3000 RPM needs 0.569, so with kV at zero kS alone can only null the error below about
1630 RPM (about 1470 if kV is left at 0.000378); run this pass at 1200. And outside the
+/-80 ticks/s band the law is bang-bang, so with kS = kV = 0 a pure-P
loop holds only when kP is at least the holding power divided by 80 (0.0032 at 1200 RPM), and
then sits below the target by that power divided by kP. Stable here means the zone stops
flapping, not that the error reaches zero; the droop is what kS fills. Use the kV-first
order above when free speed is measurable; use this pass when the wheel or motor changed, or
free speed is not available.

Bench pass, in order:

1. kP only at 1200 RPM, kV 0 and kS 0. Raise kP from 0.001 in 0.001 steps. The zone flaps
   through 0.003, which is expected with the feedforward zeroed; the "fix kV/kS first" rule
   in `doc/IntakeShooterTest.md` applies once the feedforward is in, not here. The first step
   that holds is 0.004 (the floor is the holding power over 80, 0.0032); at 0.005 it should
   hold near 1090 RPM, about 110 low, with a steady `Fusion power`. Note the smallest kP that
   holds, for comparison with the loaded value in step 4.
2. kS fill, same target, kV still 0. Raise kS in 0.05 steps. At kP 0.005 each step adds about
   21 RPM; the 1200 RPM hold needs 0.252 at 12 V, so 0.25 lands almost exactly (`Fusion power`
   shows the 12/V-scaled command, about 0.220 on a 13.7 V pack). If the error is still positive
   at 0.29 the target is too high for this stage: drop to 1000 RPM, which needs 0.216, and
   repeat.
3. Split the constant. The 0.25 found in step 2 is kS + kV * 1200 RPM, not kS. Move to 3000
   RPM with a provisional kS 0.04 and put kP back at 0.0021 first: step 1's 0.005 was sized to
   hold with no feedforward, so it would hide a kV error by 2.4x and make the corrected loop
   hunt. Then raise kV from 0.0003 in 0.00002 steps (about 29 RPM per step at kP 0.0021; use
   0.00001 for the final null) until `Error ticks/s` is about zero: (0.569 - 0.04) / 1400 =
   0.000378. Split the step-2 number with that slope to confirm kS: 0.252 - 0.000378 * 560 =
   0.040, which is what stays in Dashboard.
4. Loaded pass, in the RT + LT trials above: hold through a volley and watch `Lowest flywheel
   RPM in last/current feed` and `Last return to RPM tolerance (s)`. Raise kP by 0.001 for slow
   recovery and stop one step before the hold hunts; `MAX_FUSION_KP` is the hard bound, not the
   step-1 gain. Accept when the volley keeps feeding (dip inside the +/-133 RPM continuation
   band) and the wheel is back inside +/-100 RPM before the next ball, with the return time
   steady shot to shot.

With a wheel that matches the free-speed fit this reproduces the shipped 0.04 and 0.000378.
This walkthrough has not been run on the robot.

## Rapid-fire 4-ball pass (bench)

The loaded trials above judge one ball's dip and recovery. Rapid fire is a different
test: four balls (the queue capacity) must leave in one continuous feed, with the gate
never closing. The pass/fail is `Feed starts (shot attempts)` +1 for the whole volley and
`Feeding (0/1)` unbroken, not the size of the RPM dip.

The gate's keep-feeding band is +/-133 RPM (about +/-62 ticks/s), tighter than the
+/-80 ticks/s bang-bang band, so `Fusion bang-bang` can read 0 while the gate is closed.
Use `Feeding`, `Feed state` and `Feed starts`, not the bang-bang line.

1. Set `FUSION_KS` 0.04, `FUSION_KV` 0.000378, `FUSION_KP` 0.0021 and `TARGET_RPM` 3000
   in Dashboard; `Flywheel regulation` must read `BANG_BANG_FUSION`. Type the gains
   explicitly if the installed build predates them, and re-type after GP2 X.
2. Hold RT at 3000 for 3 s. `Error ticks/s` within +/-10 and `Fusion power` about
   0.570 * 12 / battery V (0.499 at 13.7 V). A steady positive error (wheel slow) means
   kV is low: raise it about 0.00001 per 10 ticks/s. Negative means lower it. Do not
   use kP for a steady bias.
3. Baseline the supply with GP1 LS (open-loop max), release all controls to re-arm, and
   hold RT + LT through four balls. The RPM gate is bypassed. If this groups or pauses,
   the transfer, not the fusion controller, limits rapid fire; hold RB to keep the
   intake running and see doc/TransferVolleyDiagnosis.md. If it is continuous, go on.
4. Reset the min-feed metric with GP2 B twice (fusion -> PIDF -> fusion) and re-arm.
   Load four. Hold RT, wait for `At speed` and the 0.15 s stable window, then add LT and
   hold both until the last ball leaves.
5. Record `Feed starts` delta (must be 1), `Feeding` (one block), `Feed state` (no
   RECOVERY), `Lowest flywheel RPM` (gate at 2867; aim for 2920+), `Battery V` start/end
   (recharge below 12.0 V) and the `Measured RPM` graph for the true dip. Repeat three
   times; the worst volley is the result.
6. Raise `FUSION_KP` in 0.0005 steps for a sag past target - 133; lower it a step for an
   overshoot past target + 133 (the gate is two-sided) or for a hunting hold. Stop one
   step before the hold hunts; most tunes land at 0.0021-0.004.
7. Repeat at the highest rapid-fire target (3220 RPM in the shot table). If it cannot
   pass, keep 3000/3010 for rapid fire and 3220 for single shots; do not widen the
   +/-100 or +/-133 tolerances or narrow the 80 ticks/s band.
8. Re-check one passing volley on a partly discharged pack (12.3-12.5 V). Save the
   winning kP in `ShooterVelocityTuning.INITIAL_FUSION_KP`, update
   `ShooterVelocityTuningTest` and the default paragraphs, rebuild and deploy.

`Lowest flywheel RPM` is a running minimum since the last controller or open-loop
toggle, not a per-volley value, and it stops updating when the gate closes; the
`Measured RPM` graph shows the actual dip. `Last return to RPM tolerance (s)` includes
spin-up and is overwritten by the last event, so it is not a per-ball metric.

## December 7, 2026: fusion feedforward fitted to free speed and a 3000 RPM hold

Three bench measurements fit one line. Free speed is 6154 RPM at 13.6 V while spinning
(6129-6179; 13.75 V resting) and 5350 RPM at 11.75 V, i.e. 5430-5464 RPM at the 12 V
reference. The 3000 RPM hold read `Fusion power` 0.499 at 13.7 V while spinning
(13.85 V stopped), which is 0.570 at the 12 V reference. That figure assumes
`Error ticks/s` was near zero at the hold; a steady error would mean kP supplied part
of the command and the feedforward was smaller. The free-speed fit
`kV = (1 - kS) / v_free` gives 0.000376-0.000379 across that spread, i.e. 0.566-0.571 at
1400 motor ticks/s, bracketing the measured 0.570, so the hold confirms `kV = 0.000378`
with kS 0.04; the implied free
speed is about 5440 RPM at 12 V. The two-point fit puts kS at 0.038-0.046, so the shipped
0.04 sits inside the free-speed spread. The earlier free-speed-only 0.000366 came from
`1/v_free - kS/T`, which omits the kS offset at the hold: it commanded 0.552 at 3000 RPM
and implies 5621 RPM free at 12 V, above the measured ceiling. kS and kP are otherwise
unchanged. This is an unloaded
fit only: loaded sag, overshoot and recovery still require the RT + LT trials above.
Two free-speed fits now coexist by design: `REPORTED_MAX_OBSERVED_RPM` (6100 motor RPM at
14 V, 5229 motor RPM at 12 V) still drives the PIDF F coefficient and the `Shooter speed
headroom estimate`, so that line reads about 101% at a 4285.714 flywheel-RPM target (6000 motor RPM) on a 13.6 V pack
even though the motor reaches about 6154 RPM there; the fusion fit uses about 5440 motor RPM at
12 V. All of these gains and fits are motor-shaft values, so the 2026-12-14 20:28 belt
changed the flywheel-RPM conversion but not the gains. The bench, both competition TeleOps and autonomous share the default.
Verification: 390 unit tests pass; the two simulation suites keep their five documented
pre-existing failures; no robot run.

## November 20 maximum-speed observation: 6100 RPM at 14 V

The team measured the installed flywheel motor at 6100 motor RPM maximum at full power and 14 V,
superseding the November 1 report of 5400 RPM below. `REPORTED_MAX_OBSERVED_RPM` is now
6100, which lowers the PIDF feedforward to about 13.429 at 12 V and the initial fusion kV to
about 0.000392. The old 5400 RPM value overstated the power needed for a target speed, which
is consistent with the fusion controller holding about 150 RPM above operating targets
(inside the 80 ticks/s band, so it never coasted). The 6000 motor RPM command ceiling (4285.714
flywheel RPM since the 2026-12-14 belt) and 100 RPM readiness tolerance are unchanged. These are still starting values: kV, kS and kP
need the unloaded and loaded tuning passes on the robot.

The same day the team tuned the fusion gains on the robot: kS 0.04, kV 0.00038404662763466,
kP 0.0021. kS and kP are still the defaults; kV was refit on December 7, 2026 from the free
speed and a 3000 RPM hold (see the controller section above).

Simulation decision: none run for this constant change. The sim flywheel fixture was moved to
6100 RPM at 14 V to match the observation; focused unit tests cover the derived gains.

## November 1 robot observation and tuning follow-up (superseded speed)

The team corrected the maximum to 5400 RPM (superseding the earlier 4700 RPM report).
The current observation is 5400 RPM maximum at a 6000 RPM command, 14 V, in both PIDF and
bang-bang modes, plus 100–200 RPM underspeed at operating targets blocking shooting.
The selected lower targets, instantaneous bang-bang power and loading conditions
are still pending. This is an installed-speed observation, not a catalog change.
The 6000 RPM command ceiling and 100 RPM readiness tolerance remain unchanged.
A 6000 RPM request with 5400 RPM feedback remains outside readiness.

Use the observation as an initial feedforward estimate: full-scale output divided
by the encoder velocity at 5400 RPM, then scaled by 14 / current battery voltage.
This assumes approximately linear voltage/speed behavior; it requires physical
tracking and overshoot validation at operating targets. It cannot increase a
full-power physical ceiling. Bang-bang continues to request full power whenever
its cached encoder sample is below target; PIDF gains do not affect that mode.

Simulation decision: use the existing bench readiness/feed scenario first with
old feedforward and the earlier, superseded 4700 RPM / 14 V fixture. That historical
baseline is retained in the verification matrix. Re-run Mechanisms and Competition
with the corrected 5400 RPM / 14 V fixture and updated feedforward. The motor response rate is still synthetic,
with no ball impulse, current limit, voltage sag or calibrated drag. The plant
uses the independent reported observation, not controller-desired speed. No
readiness assertion or production calibration flag is relaxed.
