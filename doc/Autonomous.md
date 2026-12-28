# Autonomous

An auto is a JSON file in `autos/`, drawn in the **Zenith** editor. Deploying turns it into a Driver Station OpMode. Pedro Pathing drives the paths, Ivy runs the steps, and `BioBuzzRobot` connects both to the same subsystem code TeleOp uses.

```
Zenith editor -> autos/*.auto.json -> npm run zenith:deploy -> generated OpMode + APK assets -> full install
```

## Current routines

All are in the Driver Station's **Generated** group. Each blue entry runs the red file mirrored, so editing the red file changes both.

| Red (file in `autos/`) | Blue (`opmodes/autonomous`) | Route |
| --- | --- | --- |
| Red Upside (`red-upside`) | `BlueUpsideAutonomous` | Audience start, preload volley, two collections with far volleys |
| Red Downside (`red-downside`) | `BlueDownsideAutonomous` | Far-side start, 3 s wait, preload volley, one collection and far volley |
| Red 2.5 Tip (`red-2-5-tip`) | `Blue2Point5TipAutonomous` | Preload, garden, flower 1, flower 0, ending with an audience volley |
| Red 3 Tip (`red-3-tip`) | `Blue3TipAutonomous` | 2.5 Tip plus one more collection and audience volley |
| Red 3 Tip Optimized (`red-3-tip-optimized`) | none | Red 3 Tip with paths reworked by the Zenith route optimizer |
| Red 3 Tip Spill (`red-3-tip-spill`) | `Blue3TipSpillAutonomous` | Preload; garden and flower 1 to the far cell; flower 0, then the balls spilled by the first tip, to the audience cell. Enters and leaves both flowers straight with the depollinator down; every volley is 24-60 in. The spill position is assumed. `AutoRouteReplayTest` checks this on fake hardware |
| Red 3 Tip Partner (`red-3-tip-partner`) | `Blue3TipPartnerAutonomous` | Preload; garden and flower 1 to the far cell; four balls left by the alliance partner, then flower 0, to the audience cell. The partner leaves its preload in a touching row on y = 12, ball centres x = -57 to -65.4 (Blue: mirrored), and stays clear of the route. Not yet run on the robot. Zenith warns `EMPTY_SHOT` and counts two tips because it cannot model those balls |
| Red 2 Stable Tip (`red-2-stable-tip`) | `Blue2StableTipAutonomous` | 2.5 Tip, but the last volley is on the far side |
| Red 2 Triple (`red2-triple`) | `Blue2TripleAutonomous` | 2.5 Tip variant with the last volley on the far side |
| Red Drawn (`red-drawn`) | `BlueDrawnAutonomous` | Hand-drawn audience-start route (2026-12-21) |

Also available, in the **Test** group: **00 Raw Forward 13 in (no Pedro)**, a slow straight drive using only the motors and Pinpoint. It is the fallback if Pedro is ever unusable.

**Known limits.** No robot run of the blue mirrors is on record. Five routines (`red-2-5-tip`, `red-3-tip`, `red-3-tip-optimized`, `red-2-stable-tip`, `red2-triple`) are estimated to run past the 29 s limit in the worst case, and two shoot from an approach the planner calls illegal; the team accepted those in `autos/routines.json`. `red-3-tip-spill` is also over in the worst case (36.3 s, counting every timeout), so its last volley can be skipped. `red-2-stable-tip` fires `volley-2` from 64.5 in, outside the measured 12-60 in table, which makes `AutoVolleyRangeTest` fail.

## Every auto does this by itself

- Homes the turret and zeroes the slide in INIT. The slide must start down.
- Refines the start pose from hive tags in INIT when it can see them. **CHECK PLACEMENT** means the robot is not where the file says. Tag corrections continue during the route.
- Stops everything at 29 s, on STOP, on an exception, or when the Pinpoint is lost.
- Homes the turret and depollinator at the end (up to 1 s, never past 29.75 s).
- Saves its final pose for TeleOp of the same alliance, valid for 60 s. After testing an auto, wait that out, restart the Robot Controller app or do a corner reset; otherwise TeleOp starts from a stale pose.

A Pinpoint gap shorter than 0.25 s only brakes the wheels, then the path resumes. A longer gap with at least two failed reads ends the run as a FAULT.

## Setup

1. Node.js 22+, JDK 17 or 21, Android Studio. In the repo: `npm ci --ignore-scripts`.
2. Zenith editor **v0.1.2** exactly ([release page](https://github.com/Horizon-36596/zenith/releases/tag/v0.1.2)). Open the repo root. It should list 52 commands and 28 conditions; reopen the project whenever `autos/robot.json` changes.

Versions are pinned as a set: Zenith 0.1.2, Ivy 1.1.1, Pedro `3.0.0-20260828.185437-17`. Don't update one alone. Pedro core is kept in `libs/maven` because Maven Central deleted that snapshot; it is rebuilt from Pedro commit `108e09be3b`. Zenith 0.1.2 does not work with the released Pedro 3.0.0-3.0.2: piecewise headings turn at the wrong place and path markers crash.

## Coordinates

- Inches from the field centre. **+X** is the audience's right, **+Y** is away from the audience.
- Headings are radians, counter-clockwise from +X.
- Place the **Pinpoint point**, not the middle of the box. With its back on the audience wall the robot is at y = -64.71; against a side wall it is 6.313 in away.
- Draw routes for **Red**. Blue is the same file turned 180° about the centre: (x, y) becomes (-x, -y).
- Every `aim`, `volley` and `selectTarget` needs `frame: AUTHORED`, or Blue aims at the wrong cell. `side: NEAREST` doesn't need it.

A blue wrapper is a short Java class that names the red file and creates `new BioBuzzRobot(TurretSubsystem.Alliance.BLUE)`. Copy one from `opmodes/autonomous`. Only one mirror per routine is allowed.

## Building a routine

File names are lowercase kebab-case, and `name` inside the file must match. `title` is what the Driver Station shows.

| Step | Use |
| --- | --- |
| `path` | Drive a line or curve. Slow it with `speedFraction`. Markers can start an action partway |
| `command` | Run one action from the table below |
| `wait` | Seconds, or `until` a condition |
| `parallel` | Run steps together: `all`, `race` or `deadline` |
| `sequence`, `branch` | Group steps; choose between two groups |
| `transfer` | Bookkeeping for the preview only |

Rules that prevent most problems:

1. Give every path, blocking command and conditional wait a `timeoutS`, a little longer than the action's own limit.
2. Never run two steps that use the same mechanism in one parallel group.
3. Keep the worst case under 29 s, counting every timeout in full.
4. Shoot from 12-60 in, measured from the turret pivot to the hive opening.
5. Pre-aim with `aim` before the drive, so the turret and flywheel are ready on arrival.
6. Stay 2 in off a wall before turning in place. Leave the wall before deploying the depollinator, which adds 4.16 in to the front. The editor does not check that extra length.
7. End with `stopAll`. It stops outputs but not the routine, so put it last.
8. Always follow `intakeForce` with `intakeOff`; it stays on.

### Volley

`volley` is TeleOp's RT + LT: aim, wait until ready, feed for a fixed time, then finish.

| Parameter | Default | Meaning |
| --- | --- | --- |
| `side` | `AUDIENCE` | `AUDIENCE`, `FAR` or `NEAREST` |
| `frame` | `FIELD` | Use `AUTHORED` in match routines |
| `seconds` | 2.5 | Feed time. The robot can't count balls |
| `readyTimeoutSeconds` | 3 | Longest wait for ready |
| `onTimeout` | `FIRE` | `FIRE` shoots anyway if the turret is homed; `SKIP` doesn't |
| `after` | `KEEP` | `KEEP` aiming, `IDLE` at 3000 RPM, or `OFF` |
| `yawTrimDeg`, `hoodTrimDeg`, `rpmTrim` | 0 | ±10°, ±5°, ±500 |
| `latestStartS` | 0 | Latest match second to start feeding. 0 means 29 minus `seconds` |

```json
{ "id": "preAim", "kind": "command", "name": "aim",
  "args": { "side": "FAR", "frame": "AUTHORED", "spin": true } },
{ "id": "volley1", "kind": "command", "name": "volley", "timeoutS": 5,
  "args": { "side": "FAR", "frame": "AUTHORED", "seconds": 2.5, "readyTimeoutSeconds": 2, "after": "IDLE" } }
```

### Actions

"Stays on" means the step ends at once but its effect lasts until something replaces it.

| Action | What it does |
| --- | --- |
| **Collecting** | |
| `intakeOn` / `intakeOff` | Automatic intake: stops when full, resumes when not. Stays on |
| `loadOn` / `loadOff` | Let the transfer load the queue. Stays on |
| `loadUntilFull` (`seconds`) | Intake and load until full or out of time |
| `intakeForce` | Intake and transfer forward even when full. Stays on |
| `intakeReverse`, `intakeSet` (`power`), `intakeRun` (`power`, `seconds`) | Other intake control |
| `transferStop` | Stop the transfer until the next `loadOn` |
| **Feeding** | |
| `feedManual` (`seconds`) | Feed now, skipping readiness |
| `feedStop` | Stop feeding, keep aiming |
| `feedInhibit` / `feedResume` | Block all feeding / allow it again. Use `loadOn` to load again |
| `gateOpen` (`seconds`) / `gateClose` | Gate only |
| **Shooting** | |
| `aim` (`side`, `frame`, `spin`) | Aim and spin up. Stays on |
| `volley`, `shoot` (`seconds`) | `volley` as above. `shoot` has no ready timeout |
| `selectTarget`, `aimOff`, `aimTrim` | Change cell, stop aiming, trim |
| `prepareShotPreset`, `shootPreset` | Fixed setpoints. No measured preset exists, so they never feed |
| **Turret, hood, flywheel by hand** | |
| `turretHome`, `turretSetYaw`, `turretAdjustYaw`, `turretHold`, `waitTurretReady` | Yaw is counter-clockwise from robot-right, ±194.41° |
| `hoodSet`, `hoodAdjust`, `hoodHome`, `waitHoodReady` | 0-30° of downward travel |
| `flywheelSetRpm`, `flywheelSpinUp`, `flywheelIdle`, `flywheelStop` | 0-4700 flywheel RPM |
| **Driving and position** | |
| `driveHold`, `driveStop` | Hold a pose, or stop |
| `setFieldPose` | Set a known pose, for example squared on a wall |
| `relocalize` (`timeoutSeconds`) | Stop, look at a raised cell, correct the pose once |
| **Other** | |
| `depollinatorDeploy` / `depollinatorHome` | Wait on `depollinatorSettledEstimated` |
| `slideRaise` / `slideLower`, `waitSlideSettled` | Shot blocker |
| `lightsShow` (`color`, `seconds`) | One colour on all lights; handy while testing |
| `limelightSetPipeline` | Only pipeline 0 is configured |
| `collectPollen`, `pollenVisionEnable`, `pollenVisionDisable` | Pollen camera experiment |
| `stopAll` | Stop every output |

### Conditions

For `wait` and `branch`:

- **Queue and gate:** `queueFull`, `queueSensorHigh`, `loadingActive`, `feedingActive`, `gateFeedDelayElapsed`, `feedInhibited`
- **Shooting:** `turretHomed`, `turretAtTarget`, `hoodTrackingEstimated`, `flywheelAtSpeed`, `aimReady`, `shotReady`
- **Driving:** `localizationReady`, `driveIdle` (holding a path end is not idle), `relocalized`
- **Cameras:** `limelightFresh`, `selectedGoalTagVisible`, `pollenVisible`, `pollenCameraReady`
- **Mechanisms:** `depollinatorDeployedCommanded`, `depollinatorHomeCommanded`, `depollinatorSettledEstimated`, `slideUp`, `slideDown`, `slideFault`
- **Flow:** `commandSucceeded`, `commandFailed`, `matchTimeLow` (5 s left)

A bounded action ends as SUCCESS, TIMEOUT, INHIBITED, FAULT or CANCELLED, shown as *Last bounded action*. Branch on `commandSucceeded` right after it, because the next bounded action replaces the result. The editor always previews the `then` side.

The editor also estimates pieces and hive tips. That is a model: the robot ignores every `expect` value. `npm run zenith:ledger` prints it.

## Check, deploy, install

```powershell
npm run zenith:validate
```

```powershell
npm run zenith:deploy
```

```powershell
npm run zenith:check
```

```powershell
.\gradlew.bat :TeamCode:testDebugUnitTest :TeamCode:assembleDebug
```

```powershell
.\scripts\check-zenith-apk.ps1
```

```powershell
.\tools\deploy.ps1 -Full
```

- `zenith:check` must report 0 writes and 0 removals.
- Autos always need `-Full`. Hot reload only carries Java.
- Don't use the editor's own Deploy button; it creates a duplicate wrapper.
- Never edit `TeamCode/src/main/assets/autos/` or `zenith/generated/`. Commit them together with the source.
- To accept a finding on purpose, add a reason under `waivers` in `autos/routines.json`.
- `autos/old/` is not deployed. It holds only the pollen experiment's route.

## Testing a new routine

Go up one rung at a time, and back down when one fails.

1. **Editor:** no errors, and the time fits.
2. **Software:** the checks above. To run the real commands on fake hardware, copy the file into `TeamCode/src/test/resources/zenith/` and add a case to `AutonomousIntegrationTest`.
3. **INIT only:** Pinpoint READY, turret homed, no CHECK PLACEMENT.
4. **Wheels off the floor:** watch each mechanism. Paths end on their timeouts.
5. **On the floor, slow:** `speedFraction` about 0.3, someone ready on STOP.
6. **Full speed with balls.** If shots miss, fix the start pose first and trim second.
7. **Rehearsal** from the real start, then straight into TeleOp to check the pose handoff.

At an event, keep the last good APK, change one thing at a time, and don't retune Pedro in the pit.

## Troubleshooting

| You see | Fix |
| --- | --- |
| START refused: *Measure and verify PedroConfiguration* | `TUNING_VERIFIED` is false in this build |
| START refused: *no READY, fresh autonomous start pose* | Keep the robot still in INIT. If it says *does not read back*, check the Pinpoint cable |
| Works in the editor, fails at INIT or is missing | The robot has an old APK. Do a full install |
| *requires the linear slide* / *requires a configured Limelight* | Add the device to the Robot Configuration |
| Volley says *Fed before READY* | Not ready in time: pre-aim earlier, or check range and pose |
| Volley says *SKIPPED: turret not homed* | Check the turret encoder |
| FAULT: *Pinpoint localization unavailable* | Check the Pinpoint's cable, power and pod connectors |
| Overshoots path ends and drives back | Someone added a wheel-power cap. Use `speedFraction` instead |
| `zenith:check` says outputs are stale | Run `npm run zenith:deploy` |

## Changing the Java side

A new action needs all of these together:

1. A registration in `AutonomousCommands.register()`, kept on **one line**, because the checker reads that shape.
2. A matching entry in `autos/robot.json`.
3. Tests in `AutonomousIntegrationTest`.
4. `zenith:validate`, `zenith:deploy`, `zenith:check` and a full build.

`tools/path-planner/biobuzz-path-planner-v4.html` is a separate browser planner. It uses the same field frame and volley logic but exports Java directly, built on `PlannerRobot` and `PlannerVolley`. Its saved plans are in `tools/path-planner/plans/`.

## Pollen camera experiment

**Test: Pollen Navigation** (`PollenAuto`) searches for yellow pollen with the C270 webcam and drives over it. It was never finished: colour thresholds, camera intrinsics and pickup distance are uncalibrated. It is `@Disabled` and its route is in `autos/old/`; restore both together to use it. **Test: Pollen Camera Calibration** still runs and needs only the webcam.

The field model comes from Zenith v0.1.2 under the [MIT licence](ZenithFieldLicense.txt).
