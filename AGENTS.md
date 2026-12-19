# AGENTS.md — BioBuzz 10100 (V1)

FTC Robot Controller SDK 12.0 fork. Team robot code lives in `TeamCode`; treat `FtcRobotController` and `build.common.gradle` as upstream SDK and put team changes in `TeamCode`. The team branch is `V1`; CI runs on pull requests and pushes to `V1`. Commands below are PowerShell on Windows; use `./gradlew` elsewhere.

## Small changes: edit and stop

If a change is small (changing a value, or a minor tweak to existing behavior), make the edit and stop. Do not run unit tests, builds, lint, simulation, `verify-teleop.ps1`, or the Zenith pipeline unless the user asks. This overrides the autos-first rule and the other verification steps in this file.

- Still update any copy of the value that must match (for example `PedroConfiguration.java` and `autos/robot.json`). If generated autos assets are now stale, say that `npm run zenith:deploy` is still needed.
- Say in one line what changed and that it was not tested.
- Use the full checks for larger work: new features, refactors, new OpModes or commands, or changes across several subsystems.

## Build and test

```powershell
.\gradlew.bat :TeamCode:testDebugUnitTest :TeamCode:assembleDebug   # CI's Android check
.\gradlew.bat :TeamCode:testDebugUnitTest --tests "org.firstinspires.ftc.teamcode.ShotPlannerTest"
.\gradlew.bat :TeamCode:lintDebug
```

- `.\tools\verify-teleop.ps1` runs the full unit suite, debug APK and lint. Add `-Sim -Scenario Mechanisms` (or `Sensors,Competition`; `-Scenario` requires `-Sim`) or `-FullSim`.
- One simulation test: `.\gradlew.bat :TeamCode:simTeleOpTest --tests '*GateSimTest'`.
- Keyboard review: `.\tools\review-teleop.ps1 -OpMode RedMecanumTeleOp`; close it before another Gradle build (Windows locks its jars).
- JDK 17 or 21 (CI uses 17; 21 is locally verified), Android SDK 30 / NDK 21.3.6528147, Java 8 source/target (no `var`, records, or newer language features). The SDK path comes from `ANDROID_HOME` or the ignored `local.properties`.

## Autonomous routines (Zenith)

Canonical source is `autos/*.json`; `zenith.json` points at it.

**Autos-first rule:** before any autonomous work, run the compile pipeline (`npm ci --ignore-scripts` if needed, then `npm run zenith:validate` → `npm run zenith:deploy`) so the current `autos/` sources become generated OpModes and APK assets for the driver hub. Reconcile every validation/deploy/`zenith:check` conflict, stale output, duplicate wrapper, or registry mismatch before editing anything else.

Run from the repo root (Node >= 22):

```powershell
npm ci --ignore-scripts          # only if node_modules is missing
npm run zenith:validate
npm run zenith:test
npm run zenith:deploy -- --dry-run
npm run zenith:deploy
npm run zenith:check             # must report 0 writes, 0 removals
.\gradlew.bat :TeamCode:testDebugUnitTest :TeamCode:assembleDebug
.\scripts\check-zenith-apk.ps1
```

- `TeamCode/src/main/assets/autos/` and `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/zenith/generated/` are written by `zenith:deploy`. Never edit them by hand; edit `autos/`, re-deploy, and commit the generated outputs with the source. CI runs `zenith:validate`, `zenith:test` and `zenith:check`, so a stale asset or generated stub fails CI.
- The Zenith editor's native Deploy button is not team deployment; it can create a duplicate pollen wrapper that `zenith:check` rejects. Use `npm run zenith:deploy`.
- Routine/source names are lowercase kebab-case. `pollen-navigation-test` and its hand-written `PollenAuto` Test wrapper are reserved. It is currently archived in `autos/old/` with `PollenAuto` `@Disabled`; restore both together. Deployment ignores everything in `autos/old/`.
- Adding or renaming a named command requires updating both `AutonomousCommands.java` and `autos/robot.json`; `zenith:validate` checks registry parity.
- To exercise a routine against fake hardware, copy it to `TeamCode/src/test/resources/zenith/` (never `autos/`) and run `AutonomousIntegrationTest`.
- `PedroConfiguration.java`, `autos/robot.json`, and its deployed asset must agree; `PedroAdapterTest` fails the build otherwise. Keep the strictly pinned Pedro version in `TeamCode/build.gradle` and `autos/robot.json` identical.
- `PedroConfiguration.TUNING_VERIFIED` is a human decision. It is currently `true` even though the checklist results are not recorded; do not flip it. Zenith and Pollen autos refuse START when it is false.
- Keep `SLOTH_VERSION` in `TeamCode/build.gradle` matched to the Sloth runtime pulled by `com.pedropathing:tuning` (0.3.2 in this tree).

## Architecture

- **Subsystems** are plain Java classes (`MecanumDrivetrain`, `PinpointOdometry`, `IntakeSubsystem`, `TransferSubsystem`, `GateSubsystem`, `DepollinatorSubsystem`, `TurretSubsystem`, `LinearSlideSubsystem`, `RobotStatusLights`). They take `HardwareMap` and expose update/command/telemetry methods; they must never contain `waitForStart`, `while (opModeIsActive)`, or `sleep`.
- **Test OpModes** (`@TeleOp(group = "Test")`) isolate one mechanism or a small bench combination so it can be tested without the rest of the robot. **Competition TeleOps** are `RedMecanumTeleOp` and `BlueMecanumTeleOp`; both extend `MecanumTeleOp`, which owns the shared controls and coordination. Wrappers should only supply alliance/rehome constants.
- **Autonomous** uses `BioBuzzRobot` (the `ZenithRobot` implementation) through `BioBuzzAutoFromFile`; generated stubs live in `zenith.generated`. `PollenAuto` is the reserved camera-collection Test wrapper; `RawForwardAutonomous` is the no-Pedro fallback.
- `RobotLoop` owns Lynx bulk caching and loop timing. Call `loop.begin()` once at the top of each loop. Subsystems must not clear the bulk cache or call `telemetry.update()`; the OpMode flushes telemetry once at the end.
- Team code is one flat package, `org.firstinspires.ftc.teamcode`; tests mirror it and simulation tests live in `...teamcode.sim`.
- A shared subsystem or behavior change must be applied to both competition wrappers, the isolated test OpMode(s), autonomous commands/configuration, and docs. Don't limit it to one OpMode unless the request explicitly says so.

## Mechanism invariants

- The drivetrain intentionally uses left motors `FORWARD` and right motors `REVERSE` (2026-11-05 correction). Verify all six motions before changing any motor direction.
- The two transfer motors are mechanically linked and must always receive one command. Since 2026-12-17 intake loading (including the run-on and RB) and forced/manual feeds run at full power (`TransferSubsystem.FULL_POWER`) in every OpMode and autonomous; readiness-gated shot feeds default to 0.7 (`TransferSubsystem.TRANSFER_POWER`). Competition GP2 B + D-pad Up/Down adjusts only the shot-feed power, and the purge stays at full reverse. Competition feed is CONTINUOUS only; the staggered mode and its GP2 B toggle were removed. Once readiness passes, continuous feeds (competition, bench, autonomous) command the gate and transfer in the same loop with no gate delay; only timed feeds (`Test: Transfer Only`, shot calibration) wait the 0.15 s swing. Shared timing values still live in `ShootingConfiguration` and `StaggeredFeedTiming`.
- The turret rotation servos are a locked pair: same direction, PWM range and position, enforced by `PairedServos`. Never drive one alone or give them different settings.
- The gate is an Axon MINI+ since 2026-12-13 (355° over 500–2500 us, REVERSE) and swings 100° in the opening direction: closed `0.5` (177.5°), open `0.2183098592` (77.5°). It has taken its power from the 6 V servo injector since 2026-12-14, so use the 6.0 V rating (0.090 s/60°, 0.15 s for the swing), not the 4.8 V Hub-rail column. Do not restore the retired goBILDA positions (`0.2` was 90° of a 300° span). `AxonMiniPlus` owns the spec; the team marked the 100° swing, horn spline and loaded travel as expected on 2026-12-17.
- The linear slide's Axon MAX+ is powered from the 6 V servo injector since 2026-12-14, so use the 6.0 V rating (0.115 s/60°, 521.74°/s), not the 4.8 V Hub-rail column (0.140 s/60°, 428.57°/s). `LinearSlideController` derives its 6.37 s move timeout from the 6 V speed; 700° of travel is about 1.34 s unloaded; the team marked full travel, analog scale, timeout and stall/loop-gap fault as expected on 2026-12-17. The analog feedback scale is independent of the servo supply; the slide must still be fully down at INIT.
- The flywheel motor is the same goBILDA 5203 6000 RPM Yellow Jacket (`turret_motor`, 28 ticks/rev), now with a 20T motor pulley driving a 28T flywheel pulley (2026-12-14): 28 motor revs per 20 flywheel revs (0.7142857 flywheel rev per motor rev). Shooter commands, profiles and calibration use flywheel output RPM; the reported installed maximum is 4700 flywheel RPM at 14.05 V, which converts to 6580 motor RPM (4700 * 28/20) and 3070.667 motor encoder ticks/s. PID/feedforward gains stay motor ticks/s values. The shot table is team-measured (24–60 in rows 2026-12-17; the 12 in row is calculated from the 24–36 in line) and the fusion gains are team-tuned under 4-ball load (2026-12-17: kS 0.06, kV 0.00034500184133738, kP 0.00325, 45 ticks/s threshold, at 0.7 transfer power); do not change either without team measurements.
- The turret drive is `108T → 20T` compounded with `25T → 122T` (2026-12-10): the turret turns 1.106557x the servo, so the 355° servo span covers 392.8279° and the software limits are ±194.4139° (2° inside each servo endpoint). Yaw therefore exceeds one turn: the 28.8279° endpoint overlap is reachable on two physically distinct branches, and the turret must traverse the viable arc instead of jumping between them (`TurretSubsystem.reachableYawDegrees`). Start every run with the turret within about 120° of home (servo 0.5, pointing robot-right); the wire path assumes that, and homing cannot detect a wrong start.
- Hardware-map names, wiring and remaining safety details (slide must start fully down and is powered from the 6 V injector, gate signal on Expansion Hub port 3 with 6 V injector power, Limelight/webcam on the powered USB hub) are in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/readme.md` and `doc/SoftwareConfiguration.md`. Don't rename devices without updating the Robot Configuration.

## Hardware and control conventions

- Initialize all motors/servos/I2C before `waitForStart`; never call `hardwareMap.get(...)` in the loop. Call `pinpoint.update()` once per loop and read cached values.
- No `sleep` or nested waits in TeleOp; use `ElapsedTime` and a state machine so the drivetrain never freezes. Aim for 50–100+ Hz; `RobotLoop` reports loop period and work time.
- Negate `gamepad1.left_stick_y`; use edge detection (`aWasPressed()` or previous-state flags) for toggles.
- Use `DcMotorEx`; clone `getMotorType()` before overriding ticks/RPM/gearing (mutating it changes the SDK singleton for every motor of that type). Use `BRAKE` for holding mechanisms and `FLOAT` for the flywheel.
- Name constants with units and keep shared values in the subsystem/config class rather than scattering magic numbers.
- Units are mixed by layer: Pinpoint pod offsets in mm, `MotionSample`/field geometry in meters, Pedro paths/tuning in inches. Convert explicitly at boundaries (`PedroConfiguration.INCHES_PER_METER`, `MM_PER_INCH`); don't assume one unit system.

## Calibration and vision invariants

- The Limelight is mounted upside down, and physical tag +Z points into the print. `LimelightObservation` is the single conversion point (Rz(pi) about the optical axis, plus the +Z flip). `PhysicalLimelightFrameTest` and the inverted-camera rejection regression protect this. Never change tag axes or robot calibration to make a simulation green.
- Never use Pedro's `Controller.piecewise` for translational gains: the pinned snapshot passes it the absolute error, so corrections only ever push forward/robot-left and the robot runs away from the path (found 2026-12-18). Use `PedroConfiguration.translational`; `PedroAdapterTest` checks the correction from both sides.
- `PedroConfiguration` holds measured Pedro v3 dynamics; `autos/robot.json` carries the same values plus robot geometry. Change Java first, then `autos/robot.json`, then deploy. `ZenithPlannerModelTest` keeps the geometry and planner constants in sync.
- `BioBuzzRobot` saves its latest field pose for the next TeleOp for 60 s (`AutoPoseHandoff`). After testing an auto, wait out that window, restart the Robot Controller app, or use the TeleOp corner rehome; otherwise auto aim can start from a stale pose.
- A green desktop test or simulation is not physical acceptance. Do not claim unrun verification or relax calibration/assertions to hide a failure.

## Simulation

- Ordinary `testDebugUnitTest` excludes `**/teamcode/sim/**`; simulation is opt-in (`:TeamCode:simTeleOpTest` or `verify-teleop.ps1 -Sim`). CI deliberately omits it; don't add it or weaken assertions to make CI green.
- Simulation runs the actual OpModes at 20 ms ticks and is serial; don't run two verification scripts concurrently. Preserve the whole `TeamCode/build/sim/teleop/<session>/` directory when reporting a failure; replay with `.\tools\review-teleop.ps1 -Replay '<session>\gamepads.track'`.
- New or renamed `@TeleOp` OpMode: add exactly one entry to `simloop/opmode-coverage.json` with `behavior`, `lifecycle`, or `unsupported` (plus a reason). New or renamed simulation test: update `tools/teleop-test-baseline.json` and `doc/TeleOpVerificationMatrix.md`. `-FullSim` checks the OpMode inventory.

## Deploying to the robot

- `.\tools\deploy.ps1` is a Sloth hot reload for existing Java under `TeamCode/src/main/java`.
- `.\tools\deploy.ps1 -Full` is a full APK install; use it for autos/assets, build files, libraries, `FtcRobotController`, new OpMode classes (hot reload has not been verified to register them), or the first deploy on a robot.
- Never use Sloth for autos: auto JSON files are APK assets and need a full install. A full install also clears Sloth's reload folder. Sloth 0.3.2 crashes if OnBotJava files or External Libraries are on the hub; delete them on the Program & Manage page.
- `-Stay` keeps the laptop on robot Wi-Fi; `-Return` rejoins the saved network; `-NoWifiSwitch` never touches Wi-Fi. The default Wi-Fi profile is `10100-RC`; override with `BIOBUZZ_ROBOT_WIFI`.
- The deploy script joins robot Wi-Fi after building and restores the previous network even on failure. Confirm the robot is clear before installing (it restarts the Robot Controller), and don't commit/push unless asked.
- For a full update procedure, follow the `update-robot` skill (`.claude/skills/update-robot/SKILL.md`).

## Where to read more

`README.md` (current robot state and controls), `doc/ZenithGuide.md` (routines, actions/conditions, deploy and test ladder), `doc/Autonomous.md` (Pedro/Ivy setup and pose handoff), `doc/CompetitionTeleOp.md` (competition controls and shooting policy), `doc/SoftwareConfiguration.md` (wiring and hardware names), `doc/TuningVerificationChecklist.md` (Pedro checks), and `simloop/README.md` with `doc/TeleOpVerificationMatrix.md` (simulation coverage, evidence and limits).
