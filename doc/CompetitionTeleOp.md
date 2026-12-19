# Competition TeleOp decisions - October 27, 2026

November 4 software integration: [final TeleOp audit](TeleOpConsistencyChecklist.md) records collection while aiming, GP2 auto offsets, independent status lights and the retained current controls. Bench tuning/interlocks remain explicitly documented diagnostic policies.

December 17 update (current): hood angle and flywheel RPM follow the measured shot table automatically whether or not GP1 RT is held, and GP2 D-pad Up/Down and Y/A are bounded automatic trims; there is no separate manual hood/RPM mode. GP1 RT still aims the turret (yaw), GP2 RS-X jogs manually only while RT is released, and automatic firing still requires RT + LT. With no calibrated automatic solution the flywheel holds the 3000 RPM idle target regardless of RT. See "RT aim, RT + LT shooting" below.

December 15 restore (yaw and firing contract retained): competition auto aim returned to the November 20 RT-gated contract. GP1 RT aims the turret; GP2 RS-X jogs manually only while RT is released; GP1 LT alone neither aims nor feeds, and automatic feed still requires RT + LT.

These settings apply to both Red and Blue competition TeleOps. Standalone diagnostics and primitive autonomous examples retain their own procedures unless explicitly listed here.

November 3 consistency review: the team chose to retain the newer working-tree
controls below (continuous feeding, 3500 RPM and explicit
manual feed bypass). This supersedes the earlier proposed B manual-aim toggle,
staggered startup and 3000-RPM standby. See the
[software consistency audit](TeleOpConsistencyChecklist.md)
for the completed integration changes, current controls, light assignments and
remaining calibration inputs. No physical testing is required for this audit.

The shared [drivetrain](Drivetrain.md) uses goBILDA 5000 bare motors with 20T:80T
gears and coaxial 30T:91T belt pulleys driving 104-mm goBILDA 30A mecanum wheels,
for 12.133333 motor rev/wheel rev. Both
wrappers use the same 28-tick motor encoder scale and 5800 RPM catalog-tested
no-load baseline. INIT reports the reduction and derived wheel specs; active
telemetry distinguishes motor ticks/s from wheel RPM.

November 5 drive correction: shared motor directions are now left FORWARD and
right REVERSE, swapping forward/back, both strafes and both turns in both wrappers.
GP1 left stick remains translation; right stick X remains rotation, at full stick speed
whether or not RT auto-aims (the turn cap was removed; see "No turn cap" below; corrected 2026-11-23).

November 2 field rehome: press **GP2 D-pad Left** with the robot stationary in the
alliance corner opposite its pollen depot, rear and side against the walls and
front pointing inward parallel to the end wall. Blue uses the audience-right
corner, facing -X (180 degrees); Red uses the far-left corner, facing +X (0 degrees).
The nominal center poses are Blue `(1.643625, -1.668450 m, 180 deg)` and Red
`(-1.643625, 1.668450 m, 0 deg)`, using the measured 2026-11-29 rear 185.175-mm and
left 160.35-mm extents. Each alliance wrapper defines its own `getFieldRehomePose()`.
This sets localization; it does not drive the robot to the corner. It works during
INIT and ACTIVE, once per press (including a button held across START), without
requiring a visible tag or turret hardware. Like the autonomous pose handoff, the corner pose is written
only after the Pinpoint has reported READY for 0.5 s (`PinpointOdometry.READY_SETTLE_SECONDS`) following
the INIT IMU recalibration (`CornerRehomeRequest`, 2026-11-11 audit): an INIT press during calibration shows
**Corner rehome: WAITING** and applies once settled; START discards a press still waiting; after START an
unsettled Pinpoint shows REFUSED and the press must be repeated (the robot may be moving, so it is never queued). It sets Pinpoint position and heading
without IMU recalibration, clears prior camera correction/capture history through
the existing reference ID, and requests a non-blocking Limelight refinement.
The turret points toward the nearest alliance hive while the camera collects
five distinct frames captured after the press, within a three-second window.
All usable mapped raised tags in each frame contribute, weighted by the existing
range/area quality estimate. Capture-time chassis/turret history compensates
latency. Frames require at least 100 ms of turret history stable within 0.5 degrees,
remaining stable through the latest sample. Tag height/plane, frame age, same-reference history, 150-mm correction
limit and 60-mm tag/frame agreement checks reject incompatible observations.
The result combines the camera estimate with the existing 20-mm corner placement
uncertainty; repeated frames are not treated as independent calibration evidence.
The wall-aligned heading is retained. The refined **Aiming field pose** is used
for shooting, while raw Pinpoint telemetry continues to show the corner-seeded
odometry frame. Normal periodic vision corrections resume afterward.

**Automatic aim and the turret endpoints (2026-12-10).** The `108T → 20T` gear compounded with `25T → 122T`
turns the turret `1.106557x` the servo, so the 355-degree servo span covers `392.8279` degrees. Software limits
are `-194.4139` to `+194.4139` degrees, keeping 2 degrees inside each servo endpoint. Every bearing is reachable,
but the final `28.8279` degrees at each end overlap in pointing and are physically distinct: the turret cannot
cross from one endpoint region to the other. A bearing repeats every 360 degrees, so automatic aim chooses the
equivalent nearest the previous yaw *target*; if that branch lies outside the arc, it takes the other equivalent
and traverses the viable arc (up to the full `388.8279` degrees) rather than crossing an endpoint. The previous
target is the rule's memory; with the measured yaw, a bearing jittering across the back flipped the target between
equivalent branches every loop and noise near an endpoint reversed an unwind mid-travel, so the turret jerked back
and forth. Readiness compares wrapped pointing, not raw continuous yaw: target `+190` and measured `-170` are the
same direction and both read as on target. Releasing auto-aim or the stick also keeps any learned encoder offset
(2026-11-17); zeroing it moved the turret by the offset and the correction moved it back 0.25 s later.

**Auto-aim edge-case fixes (2026-11-10).** From the auto-aim audit, shared by both competition TeleOps and Test: Auto Aim:
- *Cell switching hysteresis.* The selected cell changes only 5 cm past the field midline
  (`TeleOpFieldReference.SIDE_SWITCH_HYSTERESIS_METERS`). Before, a few millimeters across Y = 0 swung the aim
  25-65 degrees and restarted feed readiness, and weaving along the midline could repeat that every loop.
- *Encoder correction kept while tracking.* A learned external yaw correction now survives continuous target
  motion; only a target jump over 12 degrees in one update (about one 50 Hz loop of rated turret travel; cell
  switch, unwind, new target) or a lost home resets it. Before, it was dropped every 3 degrees of target motion, which (for a servo settling 4 degrees short)
  left auto aim outside the 3-degree shot tolerance 17% of the time at 2 deg/s and 90% at 5 deg/s.
- *Turret endpoint branch memory* (see above; extended to the new gear train).
- *GP2 hood/RPM buttons.* D-pad Up/Down and Y/A are bounded automatic trims on the measured shot table at all
  times, whether or not RT is held (judged before trims so an out-of-range trim can still be undone). They do not
  drive a separate manual hood/RPM mode; without a calibrated solution the flywheel holds the 3000 RPM idle
  fallback. GP2 RS-X trims yaw whenever RT is held.

**Automatic aim while turning (2026-11-06).** Three changes keep the turret on the goal while the chassis turns:
- *Same-loop servo write.* `TurretSubsystem.update()` now only reads sensors; every OpMode calls
  `applyYawCommand()` after auto aim / manual yaw set the target. Previously the servo received the previous
  loop's target, a full loop late.
- *Aim lead.* The servo command uses the pose predicted `TurretControl.AIM_LEAD_SECONDS` ahead (Pinpoint
  heading rate and fixed-frame velocity). Readiness and telemetry still use the bearing now, because the ball
  leaves now. This is actuation-delay compensation only; projectile lead remains removed.
- *No turn cap.* GP1 rotation runs at full stick speed whether or not RT is held (the former
  `AutoAimSpinLimiter` 300 deg/s cap was removed 2026-11-19). Turning faster than the turret can track will
  make it lag the goal; the shot still waits for the readiness check.

`AIM_LEAD_SECONDS` is an UNMEASURED starting value (25 ms). To measure it on the robot:
1. **Test: Turret**, hold full RS-X both ways: **Turret peak measured rate** is the loaded turret speed (compare it
   with how fast drivers spin while aiming).
2. **Test: Auto Aim**, localize, hold RT and turn the chassis by hand at a steady rate: **Turret lag (ms)**
   reports the residual lag and a **suggested lead**. Put that in `AIM_LEAD_SECONDS`; the residual should then
   read near 0 ms. The same lines appear on the GP2 Back diagnostics page in both competition TeleOps.
After the first field reference, odometry owns the pose and the Limelight only corrects consistent drift
(more than 4 cm or 1.5 degrees). A disagreement over 0.5 m or 8 degrees re-localizes the pose only after 0.5 s of
consistent multi-tag frames (2026-11-10); the driver view then shows **Camera pose check**. See
[Limelight diagnostics](LimelightGoalStateDiagnostics.md).

**Odometry pod directions (2026-11-13).** Auto aim trusts Pinpoint translation, so a pod counting the wrong way
mirrors that robot axis. On the robot this showed as the turret turning the *opposite* way while driving across the
hive (losing the goal for good once the camera looked away) and overshooting during fast in-place spins until the
camera drift correction pulled it back. A hand-push check found the X (forward) pod reversed; `X_POD_DIRECTION` is
now FORWARD (Y stays REVERSED). After any pod rework run **Test: Pinpoint Odometry Only**: GP1 A zeroes, then a
forward push must read +X, a left push +Y, and a CCW spin +heading with X/Y staying within a few cm.

Keep the chassis stationary until **Field rehome refinement** reports
**VISION REFINED** or **CORNER ONLY**. Chassis speed above 0.05 m/s or rotation
above 5 deg/s, manual GP2 turret steering, or GP2 X cancels refinement. Automatic
feeding waits while refinement is pending; manual feed/inhibit priorities remain.
With the updated 49-degree Limelight (lens axis 41 degrees from vertical), the
same-side raised tags sit about 20-23 degrees below the lens axis from the
corner, at or just outside the 41-degree vertical field's ~20.5-degree half
height, so expect **CORNER ONLY** when that cell is raised. If the needed tags
are visible and accepted from a closer or more favorable pose, refinement can
still report **VISION REFINED**; otherwise the three-second timeout falls back
to **CORNER ONLY**.
Missing, inconsistent or rejected camera data times out to the known corner
reference, with an explicit telemetry status. Driving remains responsive.
These quality/uncertainty settings are software heuristics; the installed camera
convention, field map and mount must be physically validated to establish accuracy.
GP2 X still homes only the turret. Startup still supports tag acquisition anywhere;
no corner pose is assumed until the operator presses the button.

November 5 gate update: Both final Red/Blue TeleOps start CONTINUOUS: once a feed is authorized, the gate-open command and the transfer command (both linked transfer motors; 0.7 default power for automatic shots, full power for manual feed, since 2026-12-17) occur together, without a gate delay. Automatic readiness and GP2 LT inhibit still apply; manual feed bypasses readiness. STAGGERED opens the gate, starts stage 1 at 0.15 s (the Axon MINI+ rated 100° travel at 6 V; the earlier goBILDA-tuned value was 0.10 s), and closes the gate after a 0.20 s feed (0.35 s total open window). Recovery is 0.00 s. With the gate closed after a completed timed feed, stage 1 keeps running (past full) through the readiness wait; at the next opening it stops until the next feed starts. Since 2026-11-18 the transfer has a single stage: `transfer_motor_2` is mechanically linked to stage 1 and always gets the same command. Release, inhibit, invalid automatic solution, tracking loss or STOP cancels transfer feeding; tracking-loss recovery does not continue closed-gate feed. Mode changes reset the sequence. Gate-command delay updated 2026-12-17 to the Axon MINI+ rated 0.15 s / 0.20 s feed / 0.00 s recovery, shared by competition, autonomous, the bench test, transfer-only and shot-calibration OpModes through `ShootingConfiguration`; stage 1 timing and the closed-gate run use `StaggeredFeedTiming`.

The gate servo takes its signal from Expansion Hub servo port 3 and its power from the 6 V servo injector (since 2026-12-14). Since 2026-12-13 it is an Axon MINI+ (355° over 500–2500 us, REVERSE): logical closed `0.5` (177.5°), logical open `0.2183098592` (77.5°); after REVERSE the physical shaft is 177.5° closed to 277.5° open, a 100° swing CW from the output shaft. It receives immediate full-position targets without software ramping for maximum available speed. The 0.090 s/60-degree rating at 6.0 V (0.15 s for the 100° swing) is catalog reference; the command-to-feed delay uses it, and loaded gate travel is marked expected by the team (2026-12-17).

November 2 collection overrides (both final alliance TeleOps): hold RB on either
gamepad to force the intake and transfer stage 1 forward, bypassing the full sensor
for loading. Hold LB to reverse only the intake and pause stage-1 loading. Hold GP1
RB + LB together for the purge (2026-12-10): the intake and the transfer (both linked
motors) reverse together at full power, and GP2 LT still stops the transfer. Other
opposing bumpers, including across controllers, stop collection. Release bumpers to resume
automatic sensor-based collection. Gate commands, firing timing and shot
readiness are unchanged. Shooting requests, gate travel, recovery feeding and GP2 LT
retain priority over stage-1 loading overrides.

December 17 transfer power: intake loading (automatic, RB and the fourth-ball run-on) and manual feeds (GP1 A or
GP2 RT) always run at full power (`TransferSubsystem.FULL_POWER`). Automatic RT + LT shots feed at 0.7
(`TransferSubsystem.TRANSFER_POWER`) at every START. Hold **GP2 B** and press **D-pad Up / Down** to change that shot
power by 0.1, between 0.3 and 1.0. If a manual feed is held during RT + LT, full power wins. While B is held the
D-pad does not trim the hood. The change lasts for that OpMode run only; D-pad Right and turret rehome do not
reset it, and the GP1 RB + LB purge always reverses at full power. The driver view shows
`Shot transfer power (GP2 B + D-pad Up/Down)`. The slower shot default lets the flywheel recover between balls; see
[the loaded tune](ShooterVelocityTuning.md#december-17-2026-loaded-4-ball-tune).

October 27 localization verification passed all 159 unit tests (zero failures, errors or skipped tests), `:TeamCode:assembleDebug` and `:TeamCode:lintDebug` (0 errors, 14 existing warnings). New coverage includes acquisition from all 16 mapped tags at arbitrary headings, capture-time motion compensation, field-axis velocity rotation, rejected/duplicate observations, field-reference resets and continued tracking without camera visibility. This is desktop validation; no deployment or robot measurement was performed.

Desktop verification on October 26 passed all 153 tests (zero failures, errors or skipped tests), `:TeamCode:assembleDebug` and `:TeamCode:lintDebug` (0 errors, 14 existing warnings). Coverage includes correction hysteresis and persistent bounds, current-pose aiming during motion, 3-degree readiness, stage-2-off loading (stage 2 has since been removed, 2026-11-18), 0.20 s gate-command delay and longer feed timing, all 16 tag coordinates and their fusion, and a 180-second no-camera run without an automatic-feeding timeout. This does not measure loaded servo stopping behavior or shooting accuracy. No deployment was performed.

| Item | Competition behavior | Intake + index + shooter test |
| --- | --- | --- |
| Flywheel | Follows the measured shot table automatically whether or not RT is held; holds 3000 output RPM idle when no calibrated/aimable solution is available (was 3500 until 2026-11-19); Y/A trims automatic RPM by 50 and D-pad Right clears trims | No idle: RT runs the selected RPM and release turns it off; Y/A steps 100, D-pad Right/Left 10; GP1 Back stops motors |
| Full queue | After 0.5 s HIGH, intake stops (no reversal); stage 1 runs on 0.5 s, then holds until LOW | Same full-queue policy |
| Collection override | RB: intake + stage 1 forward past full; LB: intake reverse only, pause loading; GP1 RB + LB: purge, intake and stage 1 reverse together at full power (GP2 LT still stops the transfer); other opposing bumpers: stop collection | Existing bench controls and interlocks |
| Transfer loading | Stage 1 (both linked motors) loads until full | Same rule |
| Transfer power, loading and manual feed | Full | Full |
| Transfer power, RT + LT shots | 0.7 default; GP2 B + D-pad Up/Down +/-0.1 (0.3 to 1.0) | 0.7 default; GP2 D-pad Up/Down +/-0.1 or Dashboard (0 to 1) |
| Feeding mode | Always continuous (staggered removed 2026-11-19) | Same continuous policy (2026-11-19) |
| Manual feeding | GP1 A or GP2 RT bypasses readiness and feeds immediately; GP2 LT inhibits | GP1 B or GP2 RT (GP1 A lowers RPM); GP2 LT inhibits |
| Staggered feeding | Not available in competition (removed 2026-11-19) | Not available (removed 2026-11-19); bench yaw checks |
| Turret release | Capture measured yaw once on stick/auto-aim release, discarding queued travel | Preserve diagnostic commanded-target hold |
| External yaw correction | Enabled: start above 3 degrees after 250 ms at <=3 deg/s; stop adjusting below 1.5 degrees; kept while tracking, reset by a >10-degree target jump | Disabled by default |

Continuous commands the transfer (both motors) immediately with the gate.

November 19 update: both final Red/Blue TeleOps are CONTINUOUS only. The staggered mode and its GP2 B toggle were removed from competition, so no staggered gate delay, timed feed window or recovery pause blocks a shot; manual feed bypasses readiness and automatic feed still waits for aim/hood/RPM readiness. The shared timing values in `ShootingConfiguration` are unchanged and final.
See [shared transfer sequence and diagnostic controls](TransferAndShooting.md).

**RT aim, RT + LT shooting (2026-11-20).** Holding GP1 RT aims the turret at the hive. The nearest cell of the selected alliance is chosen from odometry: the far cell once field Y exceeds +5 cm, the audience cell once Y is below -5 cm, and the previous selection within that midline band. Switching cells resets automatic feed readiness. D-pad left/right no longer selects a competition target.

GP1 RT aims the turret only: it never opens the gate or feeds, and ordinary collection keeps running. Hood angle and flywheel RPM always follow the measured shot table for the current pose and cell, whether or not RT is held; with no calibrated/aimable solution the flywheel holds the 3000 RPM idle target. Releasing RT stops automatic turret aim (yaw), while hood and RPM stay automatic and offsets persist. GP2 D-pad Up/Down and Y/A trim the automatic hood/RPM at any time (bounded; D-pad Right clears all trims). GP2 RS-X jogs the turret while RT is released; while RT is held, RS-X is the yaw trim instead. The steady GP1 rumble while RT is held stops when the shot is ready, and that stop is the cue to press GP1 LT. GP1 LT starts the shooting sequence (automatic feeding) once the shot is ready, and only while RT is held; LT alone does nothing, and releasing either trigger cancels automatic shooting. GP1 A keeps the manual readiness override. The robot does not classify hive state in this mode; drivers decide whether the selected cell is raised and when to request shooting.

The field origin is its center; +X points toward blue and +Y toward the far/scoring-table end. Both competition TeleOps can initialize at an arbitrary autonomous finish position and heading. They do not automatically assign a corner pose; GP2 D-pad Left explicitly sets the alliance rehome pose. Pinpoint resets/calibrates during INIT while stationary, providing local motion until a field reference exists: the autonomous pose handoff (below), a corner rehome, or Limelight acquisition.

**Autonomous pose handoff (2026-11-10).** Competition autonomous (`BioBuzzRobot`, both alliances) saves its READY, field-referenced Pinpoint pose every loop in `AutoPoseHandoff` (RAM only, this Robot Controller app session). At TeleOp INIT the stored pose is consumed and, if it is from the same alliance and at most 60 s old (`MAX_AGE_SECONDS`), written to the Pinpoint once it has reported READY for 0.5 s after its INIT IMU recalibration. The driver view shows **Auto pose handoff**: APPLIED (with the pose), Waiting, Ignored (other alliance / too old) or None. Auto aim then works from the first ACTIVE loop without a visible tag, and Limelight drift checks continue as usual. Since 2026-12-19 the auto also waits for the braked robot to come to rest before it ends (at most 1 s, never past 29.75 s), so the saved pose includes the final coast. It is never applied after START (the robot may be moving), so wait for APPLIED before pressing START. Opening the other alliance's TeleOp, or leaving INIT and entering it again, uses up the stored pose. A new autonomous INIT or an autonomous localization fault clears it; an app restart loses it. Match rules keep the robot still between periods, but practice does not: if the robot was moved, press GP2 D-pad Left (corner rehome), which also discards a pose not yet applied. If the camera can see two or more raised hive tags, a pose that wrong is also re-localized from the camera after 0.5 s of consistent frames (**Camera pose check : RE-LOCALIZED**); without a view of the tags, the corner rehome is the fix. Acquisition runs during INIT and continues after an early START, whether or not RT is held. The homed turret and three distinct, consistent frames of a nominal raised hive tag are required. Tags 30-45 from either alliance/cell can localize; the firing target remains the selected alliance's nearest cell. The existing corner dimensions also define the explicit alliance rehome poses above. Pinpoint pod offsets remain +32/-74 mm.

Opening X is +/-0.32385 m (blue/red). Drawing-derived nominal aim height is 1.51257 m (opening mid-height), tag height 1.2676124 m, opening Y magnitude 0.38322519 m and tag-row Y magnitude 0.31383184 m. `FieldGeometry` and `HiveTagGeometry` share the TU06 dimensions. The Y values retain the approved half-length projection, whose exact pivot-to-surface transform still needs CAD/field verification. See [field reference](FieldReference.md).

At acquisition, the mapped tag's outward normal establishes chassis field heading, and its metric position establishes chassis field position, accounting for the measured camera pitch/offset, turret encoder angle and capture-time odometry history. Three observations must agree on the local-to-field transform within 0.15 m and 8 degrees; stale/missing capture history, poses outside the field, incompatible tag height/plane and unusable tag poses are rejected. The initial solution is absolute, so the subsequent 0.5 m correction limit does not prevent acquisition far from local zero. Position and velocity vectors are rotated into field axes together; corrections never create velocity spikes by differentiating a reset.

After acquisition or explicit corner rehome, Pinpoint tracks relative movement and heading and Limelight corrects position and heading only when five consistent frames within 1 s average more than 4 cm or 1.5 degrees from odometry (blended in over 0.4 s, at least 0.5 s between applied corrections; every settled frame is checked). These use either alliance/cell's mapped raised tags; disagreements over 0.5 m or 8 degrees take the slower re-localization described above. Pinpoint is only reseeded when the operator requests corner rehome. Changing the nearest shooting cell or rehoming the turret preserves the field transform. An odometry reset discards it; local zero requires tag acquisition again, while corner rehome supplies an explicit field reference. Vision remains independent of RT and never directly centers the turret or approves hive state for firing.

Before tag acquisition or explicit corner rehome, telemetry reports WAITING and automatic field aiming/feed remain inhibited; robot-centric driving, manual turret control and manual feeding remain available. Point the camera at a raised hive using the chassis or GP2 yaw control if no suitable tag is visible. Once localized, loss of camera visibility leaves odometry tracking active. The team requests a no-drift assumption: no elapsed-time uncertainty growth, camera-loss penalty or uncertainty cutoff blocks feeding. Uncertainty remains telemetry. Stale/invalid odometry still rejects automatic aiming/feed. No cross-OpMode saved pose is assumed.

Yaw tracking works from odometry even before the shot table is entered. Distance-based hood/RPM needs the empirical profile; release timing does not gate automatic feeding (current values are used as-is). Send distance, average flywheel-output RPM and average launch angle (or clearly labeled hood travel). Linear interpolation is already implemented between rows; out-of-range requests are rejected. Projectile lead, flight-time data and dedicated route firing flags have been removed. Range, yaw, hood and RPM still update from the current pose while moving. Calibration only displays session averages on the Driver Station; stopping discards the in-memory session and no files are saved.

The Axon MAX+ positional controllers perform normal motion. Full manual stick requests the rated 6 V shaft speed through the `1.106557x` turret gearing: 60/0.115 = 521.74 servo deg/s, or 577.28 turret deg/s; steady speed is linear outside the 0.08 deadband. Two short 10-ms velocity filters ease command acceleration changes; a 5-ms position-command filter softens destination changes and stops. Release captures the encoder once, not continuously. External correction applies bounded positional adjustments, allowing a 250-ms settled interval between them, until error drops below 1.5 degrees. The successful offset is retained to hold position and is capped at 25 degrees. It does not run a continuous PID. Target changes above 12 degrees in one update (about one 50 Hz loop of rated turret travel) reset qualification; smaller odometry changes do not constantly restart it. Actual loaded acceleration, jerk, speed and stopping distance depend on the servos' internal controllers and mechanics. Competition feed readiness accepts yaw error <=3 degrees and the existing hood/RPM checks. There is no chassis-speed, turret-speed, acceleration or stationary qualification gate. READY is shown only after 0.15 s of continuous tight checks (yaw within 3 degrees, hood tracking, shooter at speed); LT then starts automatic feeding immediately while RT is held. Manual feed bypasses readiness. Drivers decide when to take the risk of firing while moving.

Gate direction, depollinator direction and hood home retain the installed implementation: gate logical 0.5 closed to 0.2183098592 open with REVERSE direction (physical shaft 177.5° to 277.5°, 100 degrees CW on the Axon MINI+'s 355-degree span); depollinator 15 to 150 degrees (135 degrees CW); hood home approximately 0.618310 with 30 degrees downward travel to approximately 0.787324. The turret-only test is unchanged. Pollen collection and general autonomous work remain deferred primitive examples. Full-robot autonomous (`BioBuzzRobot`) uses the vision-corrected field pose when `BioBuzzRobot.TAG_RELOCALIZATION_ENABLED` is true: hive-tag frames refine the seeded start pose during INIT (`CHECK PLACEMENT` warns on a large disagreement), periodic checked corrections run during the route at one per 0.5 s, and a `relocalize` step can refine the pose mid-route from raised hive tags. It retains the route-selected target, continuously updates aim/RPM while navigating, and requests feed only in scoring/preload states without an extra motion gate.


## Remaining calibration and intentional differences

The known competition behavior mismatches in this review are resolved, including the former time-based uncertainty cutoff. This is desktop verification, not a claim that the installed robot has no defects. The team marked the gate, slide, turret, flywheel, hood and Pinpoint physical checks as expected on 2026-12-17 (see HardwareReviewImplementationStatus.md); camera-mount validation and opening/tag Y remain open.

- Shot table: `ShootingConfiguration.PROFILE` carries the team-measured rows (24–60 in from 2026-12-17, 12 in calculated from the 24–36 in line; average flywheel-output RPM and labeled launch elevation converted to hood travel) and is marked calibrated, so automatic hood/RPM and calibrated feeding are available when the pose and selected cell are valid. The team approved these values for use throughout competition and autonomous code; confirm loaded range and accuracy on the robot. The legacy example profile remains uncalibrated.
- Loaded gate/feed/recovery timing is marked expected by the team (2026-12-17). Current settings (shared by every OpMode; gate delay set 2026-12-17 to the Axon MINI+ rated 0.15 s for 100° at 6 V) are 0.15 s after the gate command, 0.12 s feed-to-exit estimate, 0.20 s stage-1 feed (0.35 s total open), 0.00 s recovery and stage 1 running while the gate is closed. Continuous starts transfers immediately. These values no longer block automatic firing (the `RELEASE_TIMING_MEASURED` gate was removed 2026-11-15).
- Check that Limelight pipeline 0 uses 36h11, 3.25-in. individual tags and returns valid metric tag poses. Java uses the documented 334-mm-high, 49-degree-upward camera mount with the lens 98.65073001 mm behind the turret pivot (lens axis re-measured 2026-12-16 as 41 degrees from vertical, i.e. 49 degrees above horizontal; angle updated 2026-12-03 from 50; height and offset re-measured 2026-12-13 from 332.539 mm and 97.367 mm; lens axis; front glass 41 degrees from horizontal / 49 degrees from vertical); camera settings were not remotely changed. On the field, INIT each competition TeleOp at several known positions/headings, with the robot level and stationary during Pinpoint calibration. Confirm LOCALIZED and the reported aiming field pose, including heading; repeat with each visible hive and several turret angles. Cover the camera and move/turn the chassis, then uncover it and check that tracking and bounded corrections continue. Verify waiting behavior with no tag, and that lowered/moving cells cannot establish the nominal raised reference. The field map, tag orientation convention and capture timing still need this physical validation.
- Opening/tag Y coordinates remain drawing-model approximations until the pivot-to-surface CAD transform or an installed-field reference is available. Relative tag spacing and the source drawing dimensions are already entered; no need to remeasure sixteen unrelated tags.

The combined intake/shooter bench test shares the competition shooting policy (2026-11-19) but intentionally retains its own RPM adjustment steps, GP1 Back stop and GP1 B manual feed; it also has no flywheel idle and uses angle-only 3-degree yaw readiness, with the gate and stage 1 starting together (bench continuous feed, no delay). Competition idles at 3000 RPM and has angle-only 3-degree feeding readiness (no B stop). Both stop (never reverse) the intake on confirmed full. Turret-only diagnostics, pollen pickup tuning and match routes remain deferred as requested.

## Desktop verification and human review

Both actual alliance wrappers run in the optional local SimLoop suite. Use
`.\tools\verify-teleop.ps1 -Sim -Scenario Competition,Sensors` or drive one with
`.\tools\review-teleop.ps1 -OpMode RedMecanumTeleOp` / `BlueMecanumTeleOp`.
See [record/replay controls](../simloop/README.md) and [the evidence matrix](TeleOpVerificationMatrix.md).
The normalized-camera and synthetic-calibration fixtures are explicit test conditions, not authorization
to change production calibration or evidence that the installed Limelight axes have been validated.

Verification result (November 5, 2026): 40 affected controller tests and 18 existing Competition/Mechanisms simulation tests passed with zero failures/errors. This includes both real alliance wrappers and the isolated gate/transfer/bench checks. `:TeamCode:assembleDebug` passed. `git diff --check` passed. Full unit-suite, lint, FullSim and robot deployment were omitted for this focused change. Physical direct-hub speed and loaded clearance were not verified.

## Driver Station telemetry

Both competition TeleOps show a short driver view by default, most important first:

| Line | Meaning |
|------|---------|
| Shot | AUTO HOLD (RT aims, RT + LT fires) with RT released, AIMING (hold LT to fire) with RT held, WAITING FOR AIM / HOOD / RPM, READY, MANUAL FEED or BLOCKED (GP2 LT), plus the firing state; a FAULT or INHIBITED state also shows its reason |
| Flywheel (RPM) | Measured / target output RPM and OFF, SPINNING UP or READY. The target follows the measured shot table whether or not RT is held; with no calibrated/aimable solution it is the 3000 RPM idle fallback. Regulated by bang-bang + feedforward fusion with the 2026-12-17 team values (see ShooterVelocityTuning.md) |
| Launch elevation (deg) | Commanded launch angle above horizontal |
| Turret | HOMED with measured heading, or the homing state and reason |
| Battery (V) | Shooter-hub battery voltage |
| Field localization | LOCALIZED, retained/stale, or WAITING with the vision reason |
| Camera pose check | Only around a camera/odometry disagreement over 0.5 m / 8 deg: CAMERA DISAGREES (size and confirming progress, or why it cannot confirm) for 1 s, RE-LOCALIZED (correction size) for 3 s |
| Auto pose handoff | INIT only (diagnostics while active): APPLIED with the pose, Waiting, Ignored with the reason, or None |
| Corner rehome (GP2 D-pad Left) | INIT: WAITING for a settled Pinpoint, then APPLIED. ACTIVE: shown only while a press was refused or discarded at START |
| Field rehome refinement | Shown after a GP2 D-pad Left corner rehome: VISION REFINED or CORNER ONLY with the reason |
| Auto trims | Yaw / hood / RPM offsets, shown while aiming or while any trim is non-zero |
| Pose (in, deg) | Pinpoint X / Y / heading and EXPLICIT FIELD or LOCAL; a Pinpoint warning appears only when it is not READY |
| Transfer, Collection | Transfer state (LOADING, FULL, FEEDING SHOT, ...) and intake override and power |
| Depollinator | DEPLOYED/HOME |
| Slide (B/RS up, X/LS down) | DOWN, MOVING_UP, UP or MOVING_DOWN with position / target (deg), or FAULT with the reason and the direction the next press moves; UNAVAILABLE if not configured |
| Loop (Hz) | Control loop rate |

### Status lights: intake ball count, white blink while feeding (December 7, 2026)

The intake light (`led_intake`) shows the estimated number of balls in the robot, not the intake
direction. While a shot is actually feeding, it blinks WHITE (0.25 s on / off,
`RobotStatusLights.BLINK_HALF_PERIOD_SECONDS`); because any real feed resets the estimate to zero,
it returns to the 0-ball color (solid WHITE) when the feed ends. The shooter light (`led_shooter`)
keeps its readiness/state colors: yellow standby/preparation/recovery, green automatic tracking
checks pass, violet gate opening/feeding, blinking violet manual bypass, red inhibit/fault. The
third light (`led_status`) still shows turret home and field-reference availability.

| Balls | Color |
| --- | --- |
| 0 | WHITE |
| 1 | RED |
| 2 | ORANGE |
| 3 | YELLOW |
| 4 | GREEN |

`BallCounter` counts each distance-sensor blip and each intake-current bump while the intake
runs forward; the larger count is shown, and a confirmed full queue is always four. Any real
feed (automatic, timed or manual) resets it to zero and ignores the fourth ball's outgoing
HIGH until the sensor reads LOW. Reverse intake does not count, and a ball that was only
counted by current and then reversed out is dropped. The estimate is a driver aid: the
transfer and shot logic still use only the confirmed full sensor. A new fault blinks all
three lights red first, as before.

### Controller rumble (November 18; GP1 cues reworked November 19)

Both competition TeleOps share two rumble helpers. Each cue fires once per event, never every loop.

`DriverRumble` (GP1, the driver):

| Cue | When |
| --- | --- |
| Two short strong pulses | The transfer queue becomes full: stop collecting, go shoot |
| Steady light rumble | RT (aim; hood and RPM follow automatically) is held and the shot is not ready yet; it stops when the shot is ready or RT is released, and that stop is the cue to press GP1 LT. It resumes if readiness stays lost for 0.25 s with RT still held |

`MatchClockRumble` (both gamepads):

| Cue | When |
| --- | --- |
| Two short blips | 20 s left in the 2:00 TeleOp period |
| One 1 s rumble | 5 s left |

The clock starts at TeleOp START, like the Driver Station timer. A START after both marks gives only the 5 s rumble. Warning times are starting values in `MatchClockRumble`. Rumble calls are wrapped so a failed call can never stop the OpMode. Autonomous does not rumble.

### Depollinator (December 10)

GP1 **left-stick click** homes the depollinator to 15 degrees (arm up). GP1 **right-stick click** deploys it to 150 degrees (arm down, 135 degrees CW). Commands are edge-triggered; home wins simultaneous presses. GP1 **B** and **X** now raise and lower the slide.

### Linear slide (November 7; claw removed November 19; 6 V injector December 14)

Both competition TeleOps share the slide controls. **GP1 B** or a **right-stick click on GP2** raises the side
linear slide fully up and **GP1 X** or a **left-stick click on GP2** lowers it fully down (no longer a toggle; pressing the
button for the position it is already commanded to is harmless; both at once lowers). The slide is driven by a single continuous-mode
Axon MAX+ on Expansion Hub servo port 5 (`slide_servo`; feedback `slide_encoder` on Control Hub analog 1), and the shot blocker is permanently
attached. There is no claw. The slide has been powered from the 6 V servo injector since 2026-12-14 (previously
the Hub rail), so its applicable Axon MAX+ rating is the 6.0 V 0.115 s/60° (521.74°/s), not the old 4.8 V
0.140 s/60° (428.57°/s). Full 700° travel is about 1.34 s at the rated speed, unloaded; the move timeout is 6.37 s.
These are catalog figures; the team marked slide full travel, analog angle scale, timeout and stall/loop-gap fault as expected on 2026-12-17. The slide must be **fully down at INIT**: the Axon analog feedback only
covers one turn, so turns are counted from that position. The analog scale is independent of the servo supply. The slide is not powered during INIT.
A stall (under 5 degrees of progress in 0.5 s), wrong-direction movement or overall timeout cuts
slide power and shows FAULT. Either button retries: B or RS click raises again, X or LS click lowers; telemetry shows both. A missing slide
shows UNAVAILABLE instead of stopping the OpMode. Autonomous does not use the slide.
**GP2 left stick Y** is fine control (2026-12-19): push up to raise, down to lower, from 10% to 30% power
(`LinearSlideController.JOG_MAX_POWER`, about 157°/s rated and 4.5 s for full travel), stopping at both ends of
travel. Releasing the stick holds the slide there. The raise and lower buttons take priority: after one is pressed, or after a
FAULT, center the stick before jogging again.
The angle read at INIT is fully down. Fully up is 700 degrees (about 1.94 turns, `LinearSlideController.MAX_TRAVEL_DEG`)
counterclockwise viewed from the servo face, during which the analog angle falls (`SERVO_DIRECTION = FORWARD`,
`ENCODER_INVERTED = true`; set 2026-11-20). Every INIT reading re-zeros the slide, so the down position is the
last angle read before START.

### GP1 rumble and fault lights (November 19)

Both competition TeleOps rumble **GP1 only** (`DriverRumble`; the November 18 cue set,
including all GP2 cues and the time warnings, was removed by request on November 19):

| Feel | When |
|------|------|
| Two short strong pulses | The transfer queue just became full (also after a preload confirms shortly after START) |
| Steady light rumble (40%) | GP1 RT (aim) is held and the shot is not ready yet (the same READY as the Shot line); stops the moment it is ready or RT is released, and that stop is the cue to press GP1 LT. If readiness is lost for 0.25 s with RT still held, it resumes |

The full-queue pulses play out, then the RT rumble resumes if it is still wanted. GP2 never
rumbles. Logitech F310 controllers have no rumble motors; Xbox 360, PS4 and Etpark controllers
rumble. The GP2 Back diagnostics page shows `Rumble GP1`. STOP cancels the rumble.

**Fault lights.** In INIT and ACTIVE, when a fault appears, all three status lights blink red
(0.25 s on / off) for 2 s (`RobotStatusLights.FAULT_ALERT_SECONDS`), then return to their normal
colors. Faults: turret homing FAULT, linear slide FAULT, a Pinpoint device fault (pod not
detected or IMU runaway; a single discarded bad read is not one) and a firing FAULT state. Each
fault alerts when it starts, including one already present at INIT; a second fault restarts the
2 s, and a fault that persists does not keep blinking. The diagnostics lights line shows
`FAULT ALERT` while it blinks. Rumble strength and the light blink are not yet checked on the robot.

Missing status lights are listed only when one is absent. INIT shows alliance, turret, localization, pose and the GP2 X / D-pad Left / Back reminders. Press GP2 Back (INIT or ACTIVE) to add the full subsystem diagnostics below the driver view; press again to hide them.
