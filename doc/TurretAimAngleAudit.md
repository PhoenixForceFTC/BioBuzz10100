# Turret aim at oblique angles — audit, research and diagnosis

**Date:** 2026-12-11

**Subject:** the last code before the 2026-12-10 turret gear change, `fd83034^` = `47d55a2` ("before turret gear chnge").

**Scope:** every code path that can move the competition aim — `ShotCoordinator` → `PoseHistory` → `ShotPlanner` → `TurretControl`/`TurretSubsystem`, the Limelight tag pipeline, shot readiness, and the calibration/docs that feed them. Intake, transfer, slide and autonomous navigation are covered only where they feed the shot (for example the chassis-fixed transfer that can deflect the ball).

**Symptom reported:** aiming is good head-on and within roughly 10–20° of the hive; at 30–60° angled shots miss much more.

**Status of the evidence.** Static audit plus a synthetic experiment that runs the real acquisition, drift and bearing code. **No robot was run for this report.** The 2026-12-10 gear train (`fd83034`) is a code-only change on top of the old hardware and is **not** an explanation for these symptoms; its constants appear below only as explicitly labelled hypotheticals. A green desktop test is not physical acceptance. Everything marked *needs robot data* is a hypothesis with a stated measurement that would confirm or kill it.

---

## 1. Short answer

1. **The bearing math is exact.** `ShotPlanner` computes the planar bearing including the muzzle offset; the synthetic run reproduces the true command to 1e-9 at every angle. Every degree of miss is an input error: pose, turret angle, aim point, tag heading, or ball exit.

2. **The old competition path enabled the encoder correction** (`CompetitionShotPipeline.java:32` at `fd83034^`). The loop drives the *reported* yaw onto the command. A pure **command-scale** error (servo travel, horn, `ROTATION_GEAR_RATIO`) is therefore corrected in steady state and cannot by itself explain a steady miss. A **feedback-scale** error (reported degrees per physical degree ≠ 1) survives, because the loop cannot see it.

3. **Frame correction — read this before blaming the encoder.** Turret yaw 0 is the servo home pointing robot-right; head-on is about +90°. A raw feedback-scale error is `(1/e − 1)·ψ`, which is **largest head-on** (10.3° for `e = 1.13`) and **smaller at 60° off** (3.4°). That is the opposite of the reported pattern. The pattern appears only after the practical head-on zero is included: the team trims the aim at head-on, or the camera fusion establishes the heading there. Then the observable residual is `−(1/e − 1)·β`, zero head-on and 6.9° at 60° for `e = 1.13` (12° for `e = 1.25`), with a **zero encoder residual** and readiness green. **The scale hypothesis is therefore conditional on a head-on zero; it is not the automatic first answer.**

4. **The opening is narrower at an angle.** The opening is 20 in wide and the ball is about 2.8 in, so the effective width is about 17.2 in. At 1.2 m the angular half-width is 10.3° head-on, 9.0° at 30° and 5.2° at 60°. A **constant 7° error** fits at 0° and 30° and misses at 60°. A hit/miss log alone cannot distinguish a constant error from an angle-dependent one; **measure the lateral miss or the pointing error, not just hit rate.**

5. **Ranked candidates for the old setup:** (1) mechanical exit direction / cross-feed (cleanest exact pattern, invisible to `Yaw error`); (2) pose heading from the turn to the angled shot, with the camera gated out (Pinpoint heading scale/drift, acquisition freeze); (3) tag-heading bias at oblique incidence; (4) feedback scale with a head-on zero; (5) latency/transient during large turret moves; (6) aim-point map; (7) shot table. The first physical check is the fixed-chassis swept-turret shot matrix; the first software check is the camera azimuth turret calibration.

6. **Kalman fusion:** right destination, wrong first step. A pose-only filter cannot remove a systematic feedback-scale or mechanical error. If the filter's measurement model uses the same reported turret yaw, it converges confidently to the same wrong pose; if its heading is driven by tag orientation, it can reproduce the 2026-11-05 failure with better mathematics. A filter with a turret-scale state and an independent tag-azimuth measurement could estimate `e`, but that is a calibration estimator, not the pose filter. Do it after the turret and heading are measured.

7. **Angle-proportional turret gain:** as a **single measured scale** it is a legitimate calibration parameter; as a **per-angle table** it is unsound and would mask the opening-narrowing geometry or a mechanical fault. The old turret has 355° of travel and a ±175° limit; a per-angle key must also be branch-aware.

8. **One afternoon of shots distinguishes everything.** Ten balls at 0°, 30° and 60° with the chassis and range fixed, then the same after a 60° robot turn, then while strafing; log lateral miss, `Yaw error`, pose, camera decision. §9 maps the patterns to causes.

---

## 2. What the old setup actually was

At `fd83034^` (`47d55a2`):

| Item | Old value | Note |
|---|---|---|
| Servo-to-turret ratio | `ROTATION_GEAR_RATIO = 1.0` | 1:1, `TurretSubsystem.java:75` |
| Servo travel | `AXON_MAX_TRAVEL_DEG = 355°` | `AxonMaxPlus.PROGRAMMED_TRAVEL_DEG` |
| Turret travel | 355° | `ROTATION_TRAVEL_DEG` |
| Yaw limits | ±175° (`−180 + 5` … `180 − 5`) | `TurretSubsystem.java:80-81` |
| Encoder ratio | `108/40 = 2.7` encoder revs per turret rev | `TurretSubsystem.java:103` |
| Encoder scale | `8192 × 2.7 / 360 = 61.44` ticks/deg | `TurretSubsystem.java:105` |
| Zero | `TURRET_ZERO_ROBOT_HEADING_OFFSET_DEG = −90°` | servo 0.5 points robot-right, `:167` |
| Encoder sign | `+1.0` | `ENCODER_DIRECTION_SIGN` |
| Servo sign | `−1.0` | `ROTATION_SERVO_DIRECTION_SIGN` |

- **Encoder correction: on.** `CompetitionShotPipeline.configureTurret` calls `turret.setEncoderCorrectionEnabled(true)` (`CompetitionShotPipeline.java:32`). `TurretControl` margin 3°, stop 1.5°, settle 0.25 s, max 3°/s, max correction 25°, reset step 10° (`TurretControl.java:24`, etc.). The old `doc/SoftwareConfiguration.md` says a target change above 3° resets the episode; the code says 10°. Documentation mismatch.
- **Aim lead:** `AIM_LEAD_SECONDS = .025`, `MAX_AIM_LEAD_SECONDS = .15` (`TurretControl.java:34-35`).
- **Camera mount (measured 2026-12-13, pitch re-measured 2026-12-16):** pivot +50.68184865 mm forward, camera −98.65073001 mm behind the pivot, camera yaw 0, pitch 49° (lens axis 41° from vertical; was 45°), height 334 mm (`ShootingConfiguration.java`). The camera rides on the turret; the lens is 98.7 mm behind the turret pivot.
- **Pose capture:** `ShotCoordinator.updatePose` records `turret.getEncoderAngleDegrees()` with every sample (`ShotCoordinator.java:234`). `PoseHistory.tagHeading` and `tagPosition` use that capture-time turret yaw (`PoseHistory.java:245-257`). **A turret-angle error is a heading error in the camera transform.**
- **Pose gates:** acquisition 3 frames at 8°/15 cm (`PoseHistory.java:13-15`); freshness 0.35 s; turret/chassis motion ≤20°/s over ±0.1 s (`:27`); drift 5 frames, 4 cm/1.5° deadband, 0.4 s blend (`:37`); large disagreement >8° or >0.5 m → 10 frames / 0.5 s with ≥2 tags; tag plane 30° ± 10°.
- **Readiness:** `|solution.yaw − encoder yaw| ≤ 3°` (`ShotCoordinator.java:184`, `ShotReadiness.java`). It validates the **turret**, not the aim. The old code subtracts raw values, not wrapped pointing; a target near +175° and an encoder near −175° would report a false 350° error. The current tree fixes this with `pointingErrorDegrees`, but the old robot had the raw comparison.
- **Old planner limit:** `ShotPlanner` rejected `|yaw| > 175°` (`ShotPlanner.java:89`), consistent with the old ±175° travel. The current code removed that check because the new turret covers 392.8°; that is a forward-looking change, not an old-setup explanation.
- **Feed stable interval:** `READY_STABLE_SECONDS = .15` s (`ShootingConfiguration.java`). Readiness itself has no velocity requirement (`ShotReadiness` comment). A fast slew can be "ready" for 0.15 s while still moving; a transient is possible.

---

## 3. The aim chain and the loops

Competition TeleOp runs `AimMode.TELEOP_ODOMETRY`. The aim point is nominal, not observed: `fieldOdometryOnly == true`, so tags correct the **pose**, never the aim point.

- **Bearing:** `yaw = wrap(azimuth − heading − zeroYaw)`, `azimuth = atan2(target − pivot) − asin(muzzle.y/range)` (`ShotPlanner.java:88`, `TeleOpFieldReference.java:74-76`). `muzzle = (0,0)`, so the azimuth is the plain pivot-to-target bearing. `zeroYaw = −90°` because servo home points robot-right.
- **Lead:** the servo gets the bearing at `pose.led(25 ms)` (`ShotPlanner.java:100`); the lead is an unmeasured estimate.
- **Execution:** `angleDegreesToRotationServoPos(deg) = clip(0.5 + deg·1.0·(−1)/355, 0, 1)` (old `TurretSubsystem`).
- **Feedback:** `getEncoderAngleDegrees() = ticks / 61.44` (old `TurretSubsystem.java:489`).
- **Correction:** when the encoder disagrees with the command by >3° while the turret is slower than 3°/s for 0.25 s, `TurretControl` adds up to ±25° to the command. It resets on a target jump >10°.
- **Readiness:** the 3° gate above.

### The two loops

| Regime | Camera | Encoder correction | Physical pointing | Encoder residual |
|---|---|---|---|---|
| R0 open loop | not accepted | off | `(g − 1)·ψ` | `(1 − g·e)·ψ` |
| R1 camera only | accepted | off | closed loop; camera biases heading | nonzero |
| **R2 encoder loop** | **gated out** | **on** | **`(1/e − 1)·ψ`** | **0 by construction** |
| **R3 both** | **accepted** | **on** | **0** | **0** (pose heading bias `(1 − e)·ψ`) |

In R2 the servo command is `ψ + offset`, where the loop chooses `offset` so that `e × physical = ψ`; the physical angle is `ψ/e`. In R3 the camera sees `physical − reported = ψ(1/e − 1)`, biases the pose heading by that amount, and the new command is `e·ψ`, which puts the physical angle back on `ψ`. The pose heading carries a bias of `(1 − e)·ψ`.

**The key old-setup consequence:** a command-scale error `g` (servo travel, horn, ratio) is corrected by the encoder loop in steady state. A feedback-scale error `e` is not. The old miss must be `e ≠ 1`, a command (pose/bearing/aim-point) error, a mechanical exit error, or a transient. The report's scale cases are therefore all **feedback** cases.

**The 20°/s gate makes R2 the normal driving regime.** At 2 m, strafing at 1 m/s needs about 28°/s of turret rate to hold the aim, above the gate. During normal driving nearly every frame is rejected with "Turret moving near camera capture", and the pose is Pinpoint-only. The camera is accepted mainly when the robot and turret are still — which is also when the head-on calibration happens. That combination can create the practical head-on zero: the camera corrects/zeroes the scale error head-on, then the angled shot is taken with the camera gated out, and the residual appears.

---

## 4. The frame correction and the measured sensitivity

`AimAngleSensitivityTest` builds physically exact tag frames with `TagFixtures`, runs real acquisition plus drift checks at `β = 0/15/30/45/60°`, and computes the aim command through `TeleOpFieldReference.yawRadians`. `β` is the angle off head-on; the internal turret yaw is `ψ = 90° − β`. `e` is reported yaw per physical yaw. The test injects calibration errors; it does not simulate camera noise, servo dynamics, ball flight, or the full `TurretControl` loop.

### 4.1 Raw feedback-scale law (no head-on zero)

`error(β) = (1/e − 1)·(90 − β)`:

| `e` | 0° | 15° | 30° | 45° | 60° |
|---|---|---|---|---|---|
| 1.05 | −4.29 | −3.57 | −2.86 | −2.14 | −1.43 |
| 1.13 (122T vs 108T) | −10.33 | −8.61 | −6.89 | −5.16 | −3.44 |
| 1.25 (135T vs 108T) | −18.00 | −15.00 | −12.00 | −9.00 | −6.00 |

The magnitude is **largest head-on**. This is why the raw encoder-scale hypothesis alone contradicts the reported symptom.

### 4.2 After a head-on zero (manual trim or camera fusion at head-on)

`residual(β) = (1/e − 1)·(90 − β) − (1/e − 1)·90 = −(1/e − 1)·β`:

| `e` | 0° | 15° | 30° | 45° | 60° | Slope |
|---|---|---|---|---|---|---|
| 1.13 | 0.00 | 1.72 | 3.44 | 5.16 | 6.89 | +0.115 |
| 1.25 | 0.00 | 3.00 | 6.00 | 9.00 | 12.00 | +0.200 |

At 60°, 6.9° is 14.5 cm at 1.2 m and 24.1 cm at 2 m; 12° is 25.5 cm at 1.2 m and 42.5 cm at 2 m. Readiness is green because the encoder residual is zero.

### 4.3 The opening's angular tolerance shrinks with angle

The opening is 20 in (0.508 m) wide; the pollen ball is about 2.8 in (0.071 m), so the effective width is 17.2 in (0.437 m). At 1.2 m:

| β | Angular half-width |
|---|---|
| 0° | 10.32° |
| 15° | 9.98° |
| 30° | 8.96° |
| 45° | 7.34° |
| 60° | 5.20° |

A **constant 7° error** fits at 0° and 30° and misses at 60°. A constant 9° error fits at 0° but misses at 30° and 60°. **Hit rate alone is therefore not evidence of an angle-dependent turret error.** This is the single most important confound in the reported symptom.

### 4.4 What the camera and target errors do

| Injected fault | Result in the test | Angle dependence |
|---|---|---|
| Healthy synthetic geometry | 0.00° at every β (1e-9) | none |
| Turret zero offset +3° | +3.00° at every β | constant |
| Camera yaw +3° actual vs coded | −3.24° at every β | constant |
| Camera pitch +1°/+3° actual | accepted; command moves <0.05° | none |
| Camera pitch +5° actual | rejected ("Tag is not in nominal raised geometry") | camera availability only |
| Camera forward −50/−150 mm | absorbed; command moves <0.1° | none |
| Target map Y +10 cm at 1.2 m | 2.56° at β = 30 (test geometry) | geometry-dependent, small |
| Tag uncertainty head-on vs grazing | identical weight | none (unmodelled) |

The camera pitch result is a useful negative: a pitch calibration error large enough to matter is **rejected** by the nominal tag-height/plane check before it can bias the pose. It can remove camera availability, but it cannot silently produce a 15° aim error. The camera position error is absorbed by pose fusion. A camera yaw error is a constant, not the reported pattern.

### 4.5 The new gearing is hypothetical here

The 2026-12-10 constants are current: 122T ring, `108:20 · 25:122`, turret/servo 1.106557, encoder 3.05:1, 69.404 ticks/deg. The test keeps them only as a forward-looking check. The hypothetical "encoder 40T pinion on the 108T servo gear" case gives `e = 0.8` and 15° at 60° after a head-on zero; that is a **new-gearing** risk, not the old hardware. It must not be used to explain the old symptom.

---

## 5. Ranked hypotheses for the old setup

The ranking is by how cleanly each candidate predicts the exact "good head-on, worse at 30–60°" pattern **and** how little unverified hardware it assumes — it is not a probability. The fixed-chassis sweep (§8.1) and the camera azimuth turret calibration (§8.3) are the two measurements that collapse it.

### H1 — Mechanical exit direction / cross-feed *(highest single physical candidate; not software)*

The turret carries the flywheel; the transfer feeds from the chassis. **If the transfer-to-shooter path is not axisymmetric**, a ball entering the shooter with a lateral velocity component exits deflected. The deflection depends on the turret's rotation **relative to the chassis**, which is the angle the turret has to swing away from its head-on position. If the driver keeps the chassis heading and lets the turret aim, that swing is 0° head-on and 30–60° at the angled shots. `Yaw error` reads zero, readiness is green, and no software constant can fix it. **This candidate is only as good as the opening-tolerance confound is ruled out:** first show that the lateral miss grows with turret swing while the chassis is fixed, not just that the hit rate falls with angle.

There is no model or test for this in the repo. The discriminator is a **fixed-chassis swept-turret shot matrix**: robot fixed, range fixed, turret at 0/±15/±30/±45/±60° from its head-on position, N balls each; measure the lateral impact pattern. If the pattern shifts sideways with turret swing while `Yaw error ≈ 0`, it is mechanical. Fix the ball path/feed geometry, not the aim.

### H2 — Pose heading error from the turn to the angled shot *(high; software)*

The old 20°/s gate rejects camera frames while the turret tracks. Normal strafing at 2 m and 1 m/s needs ~28°/s, so the pose is Pinpoint-only during the turn. A heading scale/offset error accumulates with the turn; head-on shots from the start pose do not turn. A 5% Pinpoint heading scale over 60° is 3° = 10.5 cm at 2 m; a 15° miss needs 25%, so verify the Pinpoint scale/geometry before accepting this. The camera fusion at head-on can zero a feedback-scale error there; the angled shot then inherits the residual (§4.2). The acquisition freeze adds a constant bias: `acquireFieldReference3d` sets `correctionYaw` from three frames at one turret angle and keeps it until drift exceeds 8° (`PoseHistory.java:193`).

**Test:** acquire square to the wall, then shoot at 60°; drive a square and return; log pose heading vs a known field line; compare head-on shots from the start pose vs after a 60° turn; add accepted/rejected camera counters by reason. If the miss shrinks after a 1–2 s still period with tags in view, the camera gate is involved.

**Fix:** verify Pinpoint heading scale/geometry; do not freeze heading from one turret angle; use the gyro/Pinpoint heading as the trusted heading and vision for position (MegaTag2 style); add a slow multi-tag heading correction with a small cap.

### H3 — Tag-heading bias at oblique incidence *(medium-high; software/vision)*

`tagHeading` takes the heading 1:1 from the tag's horizontal +X edge (`PoseHistory.java:245-250`). `TagObservation.uncertaintyMeters()` depends only on range and area; `fuseFrame` uses the minimum uncertainty and an unweighted circular mean. At 30–60° incidence, PnP yaw is least trustworthy, yet the same tag gets the same weight. The repo's diagnostics record plane angles of 24–33° for passing tags and 58° for a rejected one (2026-11-13), and 36–46° earlier (`doc/LimelightGoalStateDiagnostics.md:60-63`, `:151-152`). If a frame is accepted at the angled shot, the heading bias moves the aim; if gated, it does not.

**Test:** log per-tag heading, plane, range and area plus the fused heading; compare single-tag vs multi-tag frames; hold the robot still and view a tag at 0/30/60° incidence. Add incidence/ambiguity weighting and reject high-incidence tags.

**Fix:** MegaTag2-style heading prior, multi-tag PnP, incidence-weighted fusion; do not derive the competition heading from one tag's +X edge.

### H4 — Feedback scale `e ≠ 1` with a head-on zero *(medium; five-minute hardware check)*

The old documentation says `e = 1` (108T:40T, 61.44 ticks/deg). If the hardware matches, this hypothesis is dead. If the real ring/encoder ratio differs, `e ≠ 1`; the raw error is worst head-on, so it matches the symptom only after a head-on zero (manual trim or camera fusion). 122T real vs 108T coded: `e = 1.13`, 6.9° at 60°; 135T: `e = 1.25`, 12°. The encoder loop makes `Yaw error` zero and readiness green. The camera can cancel the pointing error into the pose heading (R3), but if gated out at the shot, the error persists.

**Check:** count the ring/encoder teeth; measure the encoder ratio; command a physical 90° with a protractor; or use the camera azimuth sweep (§8.3). **Fix:** give the encoder its own measured constant, separate from `ROTATION_TURRET_GEAR_TEETH`; add explicit `TURRET_COMMAND_SCALE` and `TURRET_FEEDBACK_SCALE`; calibrate with the camera sweep. Do not bury it in a per-angle table.

### H5 — Latency / transient during large turret moves *(medium; software/mechanical)*

`AIM_LEAD_SECONDS = 25 ms`; documented capture age was 0.167 s at 1280×960 with 8 new frames/s, and the team planned to return to 960×720 (`doc/LimelightGoalStateDiagnostics.md:180-181`). At 20°/s of bearing rate, 0.167 s is 3.3°. A driver lining up an angled shot produces bearing rate, and a large turret move has servo lag/compliance. Readiness uses the encoder and has no velocity requirement; the 0.15 s stable interval can be satisfied while the turret is still moving. If the encoder is ahead of the physical turret (backlash/compliance) or the shot is taken on the lead, the physical angle can lag the command.

**Test:** stationary 0/30/60° vs strafing; log command, encoder, camera-measured physical angle, and time since the last large turret move. If still shots group and moving shots do not, it is latency. **Fix:** measure the actual capture age and set the lead; add a settle requirement; do not shoot during a large turret move.

### H6 — Aim-point / opening map error *(medium-low; data)*

The target is nominal: x = hive pivot ±12.75 in, y = opening offset, z = 59.5 in; `OPENING.verified = false`, `GOAL_OBSERVATION_VALIDATED = false` (`ShootingConfiguration.java`). A fixed field-frame offset produces a bearing error that varies with the approach geometry; 10 cm is 2.56° at the test geometry, and 15° would need about 55 cm. The opening is probably centered on the hive, but it is not surveyed. The 2026-11-05 tag-order correction shows how a left/right map error can survive; do not assume the nominal map is exact. **Test:** survey the opening center and the hive pivot; shoot from 0/30/60° at a fixed range. **Fix:** update `FieldGeometry` and `autos/robot.json` if the survey disagrees.

### H7 — Shot table / vertical *(low for the angle trend)*

Range and hood/RPM do not depend on yaw, so a vertical error should be range-dependent, not angle-dependent. The 2026-12-17 hood-home correction still leaves ranges below 24 in to check on the robot (the 12 in row is calculated); the 24–60 in rows were replaced 2026-12-17 (`ShootingConfiguration.java`); close it out, but it does not explain an angle trend.

### H8 — Encoder-correction reset / wrap corner cases *(low-medium; transient)*

The reset step is 10° in code but 3° in the old docs. A cell switch or a >10° target jump resets the learned offset; at angled shots the target may jump more. The old readiness subtracts raw yaw values; near ±175° a target and encoder on opposite sides of the wrap can report a false 350° error. The current tree fixes the wrap with `pointingErrorDegrees`, and the new turret's >360° travel changes the branch logic. These are real old-code issues, but they do not produce a smooth 30–60° trend; clean them up while fixing the main cause.

---

## 6. Other audit findings

Ordered by threat to the aim:

1. **Readiness validates the turret, not the aim.** A wrong pose, zero, aim point or tag map all pass. There is no independent check that the muzzle would hit the opening. *High.*
2. **The encoder is not cross-checked against anything.** In the current tree, command scale, tick scale and the camera transform all derive from `ROTATION_TURRET_GEAR_TEETH`; in the old tree the tick scale and the camera transform share the encoder yaw, and the command scale is a separate 1.0 assumption. Either way, the "independent" checks share one physical encoder. *High.*
3. **The camera is gated out exactly when it is needed.** The 20°/s gate rejects tracking frames during normal driving; there is no accepted/rejected counter by reason. *High; add counters.*
4. **Acquisition freezes a heading measured at one turret angle** and only revises it when drift exceeds 8°. *Medium-high.*
5. **The fusion weight is not a weight.** `min(uncertainty)` plus an unweighted circular mean; no incidence, ambiguity or per-tag covariance. *Medium.*
6. **`CORRECTION_GAIN = 0.35` is dead on the competition path.** It applies in `observe3d`; `checkDrift3d` blends the full mean correction over 0.4 s beyond the deadband. The constant and docs still read as active. *Low (documentation hazard).*
7. **Deadband 1.5° / 4 cm is a hard floor.** Combined with (3), a 1–3° systematic heading error can live forever. *Medium, by design.*
8. **`GOAL_OBSERVATION_VALIDATED = false`, `OPENING.verified = false`.** Correct refusals, but the aim point's only provenance is `FieldGeometry`; the opening X is the hive pivot, not an independently measured opening center. *Medium.*
9. **`AIM_LEAD_SECONDS` is unmeasured**, and the "Suggested aim lead" telemetry is never recorded into the constant. *Low-medium.*
10. **Docs vs behavior:** old `doc/SoftwareConfiguration.md` says the correction resets above 3°; code says 10°. Old docs assert 1:1, 355°, 61.44 ticks/deg; verify the hardware rather than trusting the prose. *Low, but directly relevant to H4.*
11. **Old raw readiness near the endpoints** (see H8). The current tree's `pointingErrorDegrees` is the right fix; don't mistake it for an old-run behavior. *Low.*
12. **The 2026-12-10 change has its own forward-looking risks:** the encoder pinion mesh, the 122T ring assumption, the >360° branch/overlap, and the code-only status. These are not old-symptom causes, but they should be checked on the new hardware before the first match. *Forward-looking.*

---

## 7. What other teams do (and what it implies here)

**Limelight MegaTag2.** The documentation states MegaTag2 "provides excellent results at any distance given a single tag", is "ambiguity-free", and — the key line — **"assumes that you know your robot's heading (yaw)"**, with `SetRobotOrientation(...)` fed from the robot's estimator every frame. It solves position with the heading as a **prior** instead of trusting the tag's orientation. The canonical WPILib integration adds the result with `setVisionMeasurementStdDevs(VecBuilder.fill(.7,.7,9999999))` — an enormous standard deviation on heading, so **vision can never rotate the pose** — and rejects updates while spinning fast or with zero tags.
Sources: [MegaTag2](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-robot-localization-megatag2), [3D AprilTags](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-3d), [3D coordinate systems](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-coordinate-systems).

This is the **inverse** of the old design: `PoseHistory.tagHeading` derives chassis heading from the tag's +X edge — precisely the measurement MegaTag2 was built to stop trusting. The repo's own history shows why (`doc/LimelightGoalStateDiagnostics.md:121-134`): before 2026-11-05 heading came from the tag normal, three tags disagreed by 12°, and the error was kept for the whole match.

**PhotonVision / WPILib.** `PhotonPoseEstimator` supports `MULTI_TAG_PNP_ON_COPROCESSOR`, documented as "the most accurate" because it combines all visible tag corners in one solve, with per-strategy fallbacks for single tags. WPILib's `PoseEstimator` adds vision measurements with distance-dependent standard deviations rather than all-or-nothing gates.
Sources: [PhotonVision robot pose estimator](https://docs.photonvision.org/en/latest/docs/programming/photonlib/robot-pose-estimator.html), [WPILib pose estimators](https://docs.wpilib.org/en/latest/docs/software/advanced-controls/state-space/state-space-pose-estimators.html).

**FTC turret examples.** The common FTC patterns are (a) a camera servo loop on `tx` with no field pose, or (b) a camera fixed to the chassis using MegaTag2/`getBotpose`, with the turret angle computed from the field pose. A concrete example of (a) is `Technical-Turbulence-FTC/DecodeFTCMain` (`utils/Turret.java`), which runs a `tx`-error PID on the turret servo with a tunable `limelightPosOffset`; it closes the loop on the tag's image position and never builds a field pose. That is robust to turret scale because the camera and the turret are the same loop, but it cannot aim at a nominal field point or lead a moving target.

A turret-mounted camera that produces a **field** pose is unusual because the turret angle must be right for the transform to work — exactly the coupling in H2/H3/H4. Teams that do it successfully treat the **turret encoder as a trusted input to the transform and the gyro as the trusted heading**, and use vision for position. That only works if the encoder scale is right; the old code cannot tell whether it is.

---

## 8. Recommended plan

### 8.1 Fixed-chassis swept-turret shot matrix (mechanical first)

The mechanical hypothesis is the only one that cleanly predicts "good head-on, worse at 30–60°" without a software error, and it is invisible to `Yaw error`. Do this before changing code:

1. Fix the robot's chassis position and heading. Put a backstop at a constant range (or use the opening as the backstop at a fixed range).
2. Disable automatic aim and command the turret through 0/±15/±30/±45/±60° from its head-on position (the existing turret jog or a test OpMode). Test both signs: a mechanical feed asymmetry will not show on one side only.
3. At each angle, fire N balls; record the lateral impact relative to the **commanded turret line**, plus `Yaw error`, encoder yaw, and commanded yaw.
4. If the lateral pattern shifts with turret swing while `Yaw error ≈ 0`, it is mechanical cross-feed. If the pattern stays centered on the commanded line but the hit rate at the opening falls at 60°, it is the opening's angular tolerance, not the turret.

### 8.2 Log the miss and the pose

Per shot attempt record: commanded yaw, encoder yaw, `Yaw error`, pose `(x, y, heading)`, range, turret yaw, robot heading, whether the last camera frame was accepted and why (`Pose fusion decision`), time since the last large turret move, and the measured miss (hit / left / right / high / low). Ten shots at 0/30/60° immediately after driving to each angle; then ten after 1–2 s still with tags in view; then ten while strafing. §9 maps the patterns.

### 8.3 Measure the turret with the camera azimuth sweep

The camera can see the turret rotate independently of the encoder: for a fixed tag, the tag's apparent azimuth in the level camera frame changes by exactly minus the turret's true rotation.

1. Park the robot so one tag (or a small cluster) stays in view across the sweep; do not move the chassis.
2. Home the turret. **Disable the encoder correction for the sweep** (or log the actual servo command `u_i`), because with the loop on, the target and the servo command differ by the correction offset. For target yaw `c_i` across ±30–60° in 10° steps, record the encoder yaw `θ_i`, the servo command `u_i`, and the tag's leveled azimuth `a_i` from `TagObservation.levelPosition` (`atan2(left, forward)`).
3. Fit `physical Δθ = −Δa`. Then:
   - **feedback scale** `e = Δθ_encoder / Δθ_physical` (slope of `θ_i` vs `−a_i`),
   - **command scale** `g = Δθ_physical / Δu` (slope of `−a_i` vs `u_i`; with the correction off, `u_i = c_i`),
   - **zero offset** from the intercept (`zeroYaw + cameraYaw`).

One sweep gives all three, with no field map and no protractor. Add it to `doc/SoftwareConfiguration.md` as the turret calibration procedure. Do it **after** the five-minute visual check (ring/encoder teeth, servo programmer travel), because the visual check tells you what the numbers should be.

### 8.4 Verify Pinpoint heading

Drive a square and return to the start; log heading error vs the field lines. Repeat after a 60° turn. If the heading scale is off, fix `PinpointOdometry`/the pod geometry before blaming the turret. The old 20°/s gate means the camera cannot mask this during the turn.

### 8.5 Fix the estimator, not just the turret

1. **Separate the encoder reference from the ring constant.** Add `TURRET_ENCODER_GEAR_TEETH` or a measured `TURRET_TICKS_PER_DEGREE`; stop deriving `TURRET_TO_ENCODER_GEAR_RATIO` from `ROTATION_TURRET_GEAR_TEETH`.
2. **Add explicit calibration constants** `TURRET_COMMAND_SCALE` and `TURRET_FEEDBACK_SCALE`, default 1.0, multiplied into the servo and encoder conversions. Keep **one** measured scale, not a per-angle table.
3. **Trust the gyro/Pinpoint heading; use vision for position.** Match MegaTag2: heading from odometry plus the turret encoder, vision corrects position with a range/incidence-weighted variance, heading only by the slow multi-frame multi-tag path with a small cap.
4. **Give the fusion a real weight:** inverse-variance, incidence (`1/cos`, clipped), ambiguity/area; update `tagUncertaintyDoesNotModelIncidenceOrPoseAmbiguity`.
5. **Count frames:** accepted/rejected by reason in telemetry, so the team can see whether the camera contributes at all in a match.
6. **Add a continuous independent turret cross-check:** compare the camera azimuth to the encoder whenever a tag is visible; warn above ~1.5°. This is the check the robot is missing.
7. **Close out the opening survey and the 2026-12-06 hood table.**
8. **Only then** consider a 3-state EKF `(x, y, θ)` and a single angle scale. A **pose-only** filter cannot fix H1 or H4; it can smooth H2/H5 once the model is right.

### 8.6 On the Kalman filter and the angle-proportional gain

- **Kalman: right destination, wrong first step.** A 3-state EKF with Pinpoint prediction and per-tag 3D poses is cleaner than the acquire/drift/relocalize ladder, and it is what WPILib/PhotonVision teams use. **Where a filter does help:** fusing Pinpoint and vision with per-measurement covariance, predicting through latency, and rejecting outliers — worth doing after the calibration. But a **pose-only** filter cannot fix H1 or H4: if `e ≠ 1`, the measurement model inherits the same wrong turret angle and the filter converges confidently to the same wrong pose. A filter that adds a **turret-scale state** and uses the tag azimuth as an independent measurement could estimate `e`, but that is a calibration estimator, not the pose filter, and the direct camera sweep (§8.3) is simpler and more transparent. A filter whose heading is driven by tag orientation reproduces the 2026-11-05 failure with better mathematics. Do it after steps 1–6.
- **Angle-proportional turret gain: don't, as a table.** If "angle-proportional" means a **single gain on the bearing** (`ψ_corrected = ψ/(1 + k)`), that is mathematically the same as measuring `e`; it is legitimate only after the head-on zero is fixed and the error is shown to be proportional to ψ, and it will not fix the opening-tolerance confound or a mechanical exit error. As a **per-angle fudge** it is unsound: the old turret spans 355° with ±175° limits, and the new one spans 392.8° with two physical branches, so a per-angle key must be branch-aware; it would also mask H1 and the opening-narrowing geometry. Fix the cause, then use one measured scale.

---

## 9. What would change my mind

| Observation | Conclusion |
|---|---|
| Miss large immediately after driving, shrinks after 1–2 s still with tags in view | H2/H4: pose heading or feedback scale with the camera gated out. Check the encoder ratio and the camera counters. |
| Miss persists while still with tags accepted at the shot angle | H1 (mechanical) or H2/H3 (heading/aim point). Check the lateral impact pattern and the per-tag heading. |
| Miss persists while still with no tags accepted | H4 (feedback scale); the camera never corrects. |
| Miss constant across all angles, but hit rate falls at 60° | The opening's angular tolerance (§4.3), not an angle-dependent turret error. Measure the lateral miss. |
| Miss constant in **lateral distance** across angles | Heading/zero/aim point (H2/H3/H6), not the turret scale. |
| Miss only while strafing | H5 (latency). |
| Miss ∝ `sin(turret swing relative to chassis)` with `Yaw error ≈ 0` | H1 (mechanical cross-feed). |
| Miss differs between left and right angled shots | Mechanical feed asymmetry (H1) or an aim-point/heading sign error; repeat the sweep on both sides. |
| Miss flips sign with the approach side | Aim-point/heading bias, not a symmetric scale error. |
| Vertical trend with range, not angle | H7 (shot table). |
| `Yaw error` large at 30–60° | A visible scale/zero error; apply §8.5.1 and re-measure. |
| Perfect correlation with the turn to the shot, not the absolute angle | H2 (Pinpoint heading / camera gate). |

---

## 10. Files touched and verification

- **Added** `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/AimAngleSensitivityTest.java` — 17 tests quantifying the old-setup sensitivities through the real `PoseHistory` / `TeleOpFieldReference` code, including the raw-vs-head-on-zero frame correction, the encoder-loop silent error, the opening's angular tolerance, the camera pitch/yaw/position checks, and the hypothetical new-gearing cases. Run with
  `.\gradlew.bat :TeamCode:testDebugUnitTest --tests "org.firstinspires.ftc.teamcode.AimAngleSensitivityTest"`.
  The printed table is the source of every number in §4.
- No production code was changed. The full ordinary unit suite is green: **410 tests, 0 failures**, and `:TeamCode:assembleDebug` passes (2026-12-11 run). **No robot was run; every number here is synthetic.**
- The report is `doc/TurretAimAngleAudit.md`.
