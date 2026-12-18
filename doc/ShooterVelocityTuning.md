# Shooter speed and loaded tuning

> **Status 2026-12-17:** the team marked the flywheel 4700 RPM at 14.05 V maximum, recovery time and current checks as expected. Shot calibration and the other tuning items below stay open.

The shooter is a [goBILDA 5203 Yellow Jacket 6000 RPM motor](https://www.gobilda.com/5203-series-yellow-jacket-motor-1-1-ratio-24mm-length-8mm-rex-shaft-6000-rpm-3-3-5v-encoder/)
driving the flywheel through a 20T motor pulley and a 28T flywheel pulley (2026-12-14).
`ShooterSpeed` uses the team-reported installed maximum of 4700 flywheel output RPM at 14.05 V
and 28 encoder counts/revolution, and converts through the belt: 28 motor revolutions per
20 flywheel revolutions, i.e. flywheel RPM = motor RPM * 20/28 (0.7142857). Motor and flywheel
RPM were equal under the old 1:1 drive. The motor's 6000 RPM catalog no-load rating is not the
configured shooter ceiling; the reported 4700 output RPM at 14.05 V is 6580 motor RPM at that
voltage (3070.667 motor encoder ticks/s). The superseded catalog-derived setting was 6000 motor
RPM / 4285.714 output RPM. `BareMotorSpecifications` holds the separate goBILDA 5000 drivetrain
baseline of 5800 RPM; its [20:80 gear and 30:91 belt reduction](Drivetrain.md) applies only to
the wheels. Shooter speed and encoder conversion use their own 20:28 belt configuration.

Shooter commands, profiles and calibration allow up to 4700 flywheel RPM (6580 motor RPM at
14.05 V through the 20:28 belt), with no software headroom reserve. Competition TeleOp idles at 3000 flywheel RPM (2026-11-19); the combined bench test
has no idle (flywheel off unless RT is held), and its RT target starts at 3000 with +/-100 coarse and +/-10 fine steps. Readiness tolerances
remain expressed in output RPM. A low battery or continuous ball load can reduce
achievable speed. Do not widen readiness tolerance to hide that. The shot table and PIDF
gains were not changed for the belt; the team will retune both. Re-measure shot
rows and, where a diagnostic still uses it, loaded PIDF response after this mechanical change; production profiles
remain uncalibrated.

Both competition TeleOps (`MecanumTeleOp.FLYWHEEL_CONTROLLER`, November 15, 2026),
Zenith autonomous (`CompetitionShotPipeline.configureTurret`) and the combined bench test
regulate the flywheel with the bang-bang + feedforward fusion controller described
below. Other turret-based diagnostics default to hub
velocity PIDF in `RUN_USING_ENCODER`. Starting gains are P=40, I=0, D=0. P was doubled from 20 for
stronger response to shot-induced speed error. Integral remains off initially to
avoid windup near maximum speed; tune PIDF only in a diagnostic OpMode/build that still
exposes a PIDF path (the combined bench test no longer does). Feedforward at 12 V is
`32767 / (6580 / 60 * 28) * (14.05 / 12)`, approximately 12.494 at 12 V
(10.671 at 14.05 V). This uses the reported installed maximum (4700 flywheel RPM = 6580
motor RPM at 14.05 V); see the speed-update section below for the superseded history. Every 0.2 seconds its F coefficient
is multiplied by `12 / batteryVolts`, using the lowest valid hub voltage reading.
Invalid or unavailable voltage uses the 12 V reference. These are initial gains,
not gains validated on this flywheel. There is no second software velocity PID
loop. [FTC PIDF documentation](https://ftc-docs.firstinspires.org/en/latest/programming_resources/shared/pidf_coefficients/pidf-coefficients.html)
describes the per-port controller settings.

In **Test: Intake + Index + Shooter**, Gamepad 1 retains the shooting controls.
The bench uses the same bang-bang + feedforward fusion controller and tuned defaults as
both competition TeleOps and autonomous; its earlier PIDF alternative, GP2 B controller
toggle and PIDF gain controls were removed December 16, 2026. The fusion gains and the
bang-bang activation threshold are live FTC Dashboard settings:

| Control | Change |
| --- | --- |
| GP2 X | Reset fusion kS/kV/kP and the bang-bang threshold to their initial settings (not RPM) |
| Dashboard `FUSION_KS`, `FUSION_KV`, `FUSION_KP` | Live fusion feedforward/gain edit, bounded to kS 0..0.3, kV 0..0.002, kP 0..0.02 |
| Dashboard `FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND` | Live bang-bang activation threshold, bounded 0..3070.667 motor ticks/s (default 45) |

Bench settings are shared with FTC Dashboard and remain in memory across bench restarts
until the Robot Controller app restarts. Record validated values in
`ShooterVelocityTuning` to apply them to every turret-based OpMode. Current fusion
kS/kV/kP and threshold, actual/target RPM, battery voltage, motor current, and the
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
   Config view, expand **IntakeShooterTestOpMode**. Editable flywheel fields are
   `TARGET_RPM` (flywheel output RPM, not motor RPM), `FUSION_KS`, `FUSION_KV`,
   `FUSION_KP` and `FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND` (motor ticks/s). The
   bench has no PIDF fields.
3. Start, then release the bumpers/triggers to arm; the flywheel runs only while GP1 RT is held
   (no idle), at the selected RPM (3000 at start). GP1 Y/A (+/-100) and D-pad Right/Left (+/-10) adjust the same target as Dashboard. Hold
   RT + LT for the competition continuous feed once ready; GP1 B or GP2 RT feeds manually; GP1 Back stops
   motors and closes the gate.
4. Apply one field change at a time in Config. Fusion gains and the threshold are read
   each active loop and applied to the fusion command on the bench's flywheel instance;
   there are no hub PIDF coefficient writes in the bench. GP2 X resets kS/kV/kP and the
   threshold (not RPM) to the initial settings; refresh Config to see that reset.
5. Add `Target RPM` and `Measured RPM` to a graph. Add `Error RPM` and `Feeding (0/1)`
   to observe sag and recovery. Packets are sampled at up to 20 Hz; electrical readings
   retain their 5 Hz sample rate. `Selected RPM` is the operator setting even while
   stopped; `Target RPM` is the actual command and becomes zero when spin is released.

Applied fusion gains are bounded to kS 0..0.3, kV 0..0.002 and kP 0..0.02; the
bang-bang threshold is bounded to 0..3070.667 motor ticks/s (the motor speed ceiling at the
6580 motor RPM / 4700 flywheel RPM maximum); target is bounded 0..4700 flywheel RPM. Non-finite
gains or threshold retain the prior valid setting; a non-finite RPM selection commands
zero. Graph/Driver Station values show the bounded values actually selected; Config can
still display an out-of-range requested value. The fusion law applies the 12 V /
batteryVolts scale to its command directly. Other OpModes keep their compiled defaults;
no Dashboard values automatically transfer into competition. Save winning gains in
`ShooterVelocityTuning.INITIAL_FUSION_KS`, `INITIAL_FUSION_KV`, `INITIAL_FUSION_KP` and
`FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND` and rebuild.

For the bench's fusion controller, follow the fusion tuning order below; compare
repeated shots at consistent target, feed pattern and battery voltage. Minimum-feed RPM
only samples while the transfer is commanded on; a later ball impulse may be missed.
Return-to-tolerance time includes spin-up and does not prove sustained stability.
Use the RPM graph to inspect overshoot and dwell; network telemetry may miss short dips.

Historical record for the original live-PIDF Dashboard integration (the bench has no
PIDF path since December 16, 2026): use existing Mechanisms/Competition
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
the plain bang-bang option) is the only flywheel controller in both competition TeleOps,
autonomous and the combined bench test (December 16, 2026: the bench PIDF alternative
and GP2 B toggle were removed). It switches the motor to RUN_WITHOUT_ENCODER and uses each main
loop's cached encoder sample; the hub PIDF loop is not active in that mode.

- Speed error above the bang-bang threshold (`FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND`,
  default 45 motor ticks/s: about 96 motor RPM and 69 flywheel RPM at the 20:28 belt;
  live Dashboard setting 0..3070.667 in the bench):
  bang-bang. Full power when slow; zero power and a FLOAT
  coast when fast, as the earlier plain bang-bang did. The team chose coasting over
  the reverse-power braking in the source description (November 11, 2026).
- Error within the threshold: `(kS + kV * target + kP * error) * 12 / batteryVolts`,
  clipped to 0..1 in the commanded direction. Velocities are motor ticks/s; battery
  voltage is the same 5 Hz lowest-valid-hub reading used for PIDF, with the 12 V
  reference as the fallback.
- The command never opposes the spin direction. A zero target (spin released,
  STOP, controller switch) is zero power and a FLOAT coast.

Final values in `ShooterVelocityTuning` ([December 17, 2026 loaded 4-ball tune](#december-17-2026-loaded-4-ball-tune)):
`INITIAL_FUSION_KS` 0.06, `INITIAL_FUSION_KV` 0.00034500184133738,
`INITIAL_FUSION_KP` 0.00325 and `FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND` 45 motor ticks/s.
They replace the same day's earlier bench values (kV 0.00036136164133738, kP 0.0015, threshold 60), the November 20, 2026 gains (kS 0.04, kP 0.0021) and the December 7 kV
refit (0.000378; before that, 0.00038404662763466). Both competition TeleOps, the bench
test and autonomous start from these.

Earlier history: kS 0.04 and kP 0.0021 were team-tuned on November 20, 2026 at about
14 V with an 80 ticks/s bang-bang threshold; kV 0.000378 was refit on December 7, 2026
from the free speed and a 3000 RPM hold (5430-5464 RPM at 12 V, `kV = (1 - kS) / v_free`
gives 0.000376-0.000379). Loaded sag and recovery still need on-robot trials. To retune, the
suggested order is:
set kP to 0 and adjust kV until an unloaded mid-range target holds steady, check a
low and a high target and move kS if the bias differs between them, then restore
and raise kP in small steps for loaded recovery. If the zone alternates between
BANG-BANG and FEEDFORWARD while holding, the feedforward alone settles outside the
band; fix kV/kS first. Watch `Fusion power`, `Fusion bang-bang (0/1)` and
`Error ticks/s` in Dashboard. Because overspeed only coasts, a lowered target is
reached at the wheel's natural coast-down rate.

The bench's fusion gains and bang-bang threshold are edited in Dashboard (and reset
together by GP2 X); there are no GP2 gain-adjust buttons. The competition TeleOps
always use fusion (no toggle); other turret diagnostics still default to PIDF and
cannot select fusion. Changing a gain or the threshold does not stop the bench motor or
reset feed measurements. To compare bang-bang and feedforward behavior at the same
target, battery and loading, move `FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND`: a lower
threshold puts more error in bang-bang, a higher threshold keeps more error in the
feedforward law (up to 3070.667 ticks/s). Comparing against hub PIDF now needs a separate
diagnostic OpMode or build because the bench cannot switch controllers. Return-to-tolerance time includes spin-up and is not a measured ball-to-ball
recovery time. These settings cannot be called optimized until loaded trials
confirm sag, overshoot, recovery time and shot distance.

Simulation decision for the fusion controller: added the Mechanisms scenario
`benchFusionControllerSpinsUpHoldsAndFeedsThroughActualOpMode`, which runs the real
bench OpMode through spin-up, hold and a feed (originally staggered; since 2026-11-19 fusion is the default
and the feed is the competition continuous policy, with GP2 B checked switching to PIDF). The
flywheel fixture responds far faster than the real wheel and has no friction, ball
load or voltage sag, so it checks wiring and interlocks, not tuning. In that
fixture each 20 ms loop moves the wheel by more than the width of the band, so
spin-up alternates full power and coast three times before landing inside it; it
then holds at the target inside the +/-100 RPM readiness tolerance (the frictionless
fixture not needing kS). The scenario also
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
transfer run together until a trigger is released or the flywheel leaves the 160 RPM continuation band.

Hood home is shifted 21 hood degrees down from the original servo position 0.5,
to approximately 0.618310 (2:1 linkage, 355-degree servo travel). The 2026-12-17 check found
the hood physically at +15 degrees when the code commanded +12.5 degrees, so home moved down
another 2.5 hood degrees from the previous 18.5-degree-offset home; the physical muzzle at home
now matches the team's +15-degree reference.
The full 30-degree downward range ends near 0.787324. D-pad Up still increases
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

With a wheel that matches the free-speed fit this walkthrough reproduces the earlier
0.04 and 0.000378 values; the final shipped values are listed above.
This walkthrough has not been run on the robot.

## December 17, 2026: loaded 4-ball tune

Tuned in **Test: Intake + Index + Shooter** with RT + LT rapid fire. RPM is flywheel output RPM, read from
Dashboard graphs (20 Hz, so a short dip can be missed). Feeding stops more than 160 RPM from the target.

| Target | Battery | kP / threshold / transfer power | Lowest RPM on graph | Result |
| --- | --- | --- | --- | --- |
| 2740 | 14.05 V | 0.0025 / 60 / 0.8 | 2633 | Inside the 160 RPM limit |
| 3080 | 14.04 V | 0.0025 / 60 / 0.8 | 2939 | Inside the limit by about 19 RPM |
| 3230 | 14.04 V | 0.0025 / 60 / 0.8 | 3092 | Inside the limit by about 22 RPM |
| 3230 | 12.49 V | 0.0025 / 60 / 0.8 | 3061 | Feed paused before the last ball |
| 3230 | 12.35 V | 0.0025 / 45 / 0.8 | 3031 | Feed paused before the last ball |
| 3230 | 12.26 V | 0.003 / 45 / 0.8 | 2969 | All four fired, deep dip |
| 3230 | 12.42 V | 0.0035 / 45 / 0.7 | 3061 | One dip; two-step encoder jumps while holding |
| 3230 | 12.4 V, three volleys | 0.00325 / 45 / 0.7 | 3031, 3061, 3061 | One main dip each; final values |

All rows use kS 0.06 and kV 0.00034500184133738. The encoder speed reads in steps of about 31 flywheel RPM, so a
one-step bounce around the target is not a tuning error. The final dips are still slightly below the 3070 RPM limit at
3230, so a low battery can occasionally pause a volley.

Not yet checked with the final values: a charged battery, 2740 RPM, and that all four balls score.

## Rapid-fire 4-ball pass (bench)

> The steps below predate the December 17 tune. Use the current defaults above, the 160 RPM continuation limit (not
> 133) and the 45 ticks/s threshold (not 80).

The loaded trials above judge one ball's dip and recovery. Rapid fire is a different
test: four balls (the queue capacity) must leave in one continuous feed, with the gate
never closing. The pass/fail is `Feed starts (shot attempts)` +1 for the whole volley and
`Feeding (0/1)` unbroken, not the size of the RPM dip.

The gate's keep-feeding band is +/-133 RPM (about +/-62 ticks/s), tighter than the
+/-80 ticks/s bang-bang band, so `Fusion bang-bang` can read 0 while the gate is closed.
Use `Feeding`, `Feed state` and `Feed starts`, not the bang-bang line.

1. Set `FUSION_KS` 0.04, `FUSION_KV` 0.000378, `FUSION_KP` 0.0021,
   `FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND` 80 and `TARGET_RPM` 3000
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
4. The minimum-feed RPM resets when each new feed block starts; run the baseline or one
   throwaway feed if needed, then re-arm. Load four. Hold RT, wait for `At speed` and
   the 0.15 s stable window, then add LT and hold both until the last ball leaves.
5. Record `Feed starts` delta (must be 1), `Feeding` (one block), `Feed state` (no
   RECOVERY), `Lowest flywheel RPM` (gate at 2867; aim for 2920+), `Battery V` start/end
   (recharge below 12.0 V) and the `Measured RPM` graph for the true dip. Repeat three
   times; the worst volley is the result.
6. Raise `FUSION_KP` in 0.0005 steps for a sag past target - 133; lower it a step for an
   overshoot past target + 133 (the gate is two-sided) or for a hunting hold. Stop one
   step before the hold hunts; most tunes land at 0.0021-0.004.
7. Repeat at the highest rapid-fire target (3190 RPM in the shot table). If it cannot
   pass, keep 3000/3010 for rapid fire and 3190 for single shots; do not widen the
   +/-100 or +/-133 tolerances or narrow the 80 ticks/s band.
8. Re-check one passing volley on a partly discharged pack (12.3-12.5 V). Save the
   winning kP in `ShooterVelocityTuning.INITIAL_FUSION_KP`, update
   `ShooterVelocityTuningTest` and the default paragraphs, rebuild and deploy.

`Lowest flywheel RPM` is the running minimum within the current feed block and stays at
the last feed's value when the gate closes; the `Measured RPM` graph shows the actual
dip. `Last return to RPM tolerance (s)` includes spin-up and is overwritten by the last
event, so it is not a per-ball metric.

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

## December 16, 2026: bench is fusion-only with live bang-bang threshold

`Test: Intake + Index + Shooter` no longer has a PIDF path: the GP2 B toggle, PIDF
Dashboard fields (`P`, `I`, `D`, `F_SCALE`), PIDF gain controls and PIDF reset are
removed. It runs the competition bang-bang + feedforward fusion controller with the
same tuned defaults, and its Dashboard Config adds
`FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND` (bounded 0..3070.667 motor ticks/s, default 45 since the December 17 loaded tune; the 2026-12-16 values were 0..2800 and 80)
alongside `FUSION_KS`, `FUSION_KV` and `FUSION_KP`. GP2 X resets all four fusion
settings. `ShooterVelocityTuning` keeps the default-threshold signatures and adds
threshold-parameterized overloads; `TurretSubsystem` stores the threshold per instance.
Other OpModes keep their PIDF defaults and compile-time behavior; competition and
autonomous fusion defaults are unchanged.

Verification: `:TeamCode:testDebugUnitTest :TeamCode:assembleDebug` passed (51 suites
/ 413 tests, 0 failures/errors/skips), full `:TeamCode:simTeleOpTest` passed (6 suites /
51 tests) including the updated `benchFusionControllerSpinsUpHoldsAndFeedsThroughActualOpMode`,
and `:TeamCode:lintDebug` passed. The flywheel fixture has synthetic response and no
friction or ball load; loaded tuning still requires robot trials. See
[verification matrix](TeleOpVerificationMatrix.md).

## Reported flywheel maximum: 4700 output RPM at 14.05 V

The team reported the installed maximum as **4700 flywheel output RPM at 14.05 V**,
superseding the catalog-derived 6000 motor RPM / 4285.714 output RPM cap and the
November 20, 6100 motor RPM at 14 V observation. Through the 20T:28T belt (28/20 = 1.4
motor revs per flywheel rev), 4700 flywheel RPM is **6580 motor RPM** and **3070.667
motor encoder ticks/s** (28 ticks/rev) at 14.05 V.

- `ShooterSpeed.REPORTED_MAX_OBSERVED_FLYWHEEL_RPM`, `FLYWHEEL_MAX_RPM` and
  `FLYWHEEL_MAX_TARGET_RPM` are 4700; `REPORTED_MAX_OBSERVED_RPM` and `MOTOR_MAX_RPM`
  are 6580; `REPORTED_MEASUREMENT_VOLTAGE_VOLTS` is 14.05. The superseded
  `MOTOR_MAX_RPM`/cap was the 6000 RPM catalog rating / 4285.714 output RPM.
- `ShooterVelocityTuning.BASE_F` now derives from 6580 motor RPM at 14.05 V:
  `32767 / (6580 / 60 * 28) * (14.05 / 12)` = about 12.494 at 12 V (10.671 at 14.05 V).
  `MAX_FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND` is 3070.667, bounding the live
  Dashboard threshold; targets clamp to 0..4700 flywheel RPM.
- The then-current December 17, 2026 fusion gains and 60 ticks/s threshold and the 100/160
  RPM readiness tolerances are unchanged. Shooter commands, profiles and calibration
  stay in flywheel output RPM; PIDF/F and fusion gains remain motor ticks/s.
- `autos/robot.json` `flywheelSetRpm` and `flywheelSpinUp` max is 4700, deployed to
  `TeamCode/src/main/assets/autos/robot.json` and the deployment manifest; the path
  planner `RPM_MAX` default and `REPO_MAX_RPM` are 4700.
- Shooter fixtures representing the installed hardware (`BioBuzzSimHardware`,
  `ShooterLiveTuningTest`, `BioBuzzSimModel`) use 4700 flywheel RPM = 6580 motor RPM
  at 14.05 V.

Verification: `npm run zenith:validate` and `zenith:test` passed (21/21),
`zenith:deploy` wrote the generated robot asset and manifest, `zenith:check` reported
0 writes and 0 removals, and `scripts/check-zenith-apk.ps1` confirmed all 9 packaged
Zenith assets match the deployment manifest. `:TeamCode:testDebugUnitTest
:TeamCode:assembleDebug` passed (51 suites / 413 tests, 0 failures/errors/skips);
`:TeamCode:lintDebug` passed; full `:TeamCode:simTeleOpTest` passed (6 suites / 51
tests). Limits: the flywheel fixture is synthetic (no friction, ball load or voltage
sag) and this is not a physical maximum measurement; the team marked the flywheel
4700 RPM at 14.05 V, recovery time and current as expected on 2026-12-17. Loaded
tuning and shot calibration remain unverified. No robot run or physical deployment.
