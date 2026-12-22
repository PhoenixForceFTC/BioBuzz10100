# AGENTS.md: BioBuzz 10100 (Daisy, branch V1)

FTC Robot Controller SDK 12.0 fork. Team code is in `TeamCode`; treat `FtcRobotController` and `build.common.gradle` as upstream. `V1` is the finished reference for Daisy: prefer fixes and clarity over new features. CI runs on pull requests and pushes to `V1`. Commands are PowerShell on Windows; use `./gradlew` elsewhere.

## Small changes: edit and stop

For a changed value or a minor tweak, make the edit and stop. Don't run tests, builds, lint, simulation or the Zenith pipeline unless asked. This overrides every other verification step here.

- Update any copy of the value that must match (for example `PedroConfiguration.java` and `autos/robot.json`). If generated autos are now stale, say `npm run zenith:deploy` is still needed.
- Say in one line what changed and that it was not tested.
- Use the full checks for features, refactors, new OpModes or commands, and changes across subsystems.

Don't commit or push unless asked.

## Build and test

```powershell
.\gradlew.bat :TeamCode:testDebugUnitTest :TeamCode:assembleDebug   # CI's Android check
.\gradlew.bat :TeamCode:testDebugUnitTest --tests "org.firstinspires.ftc.teamcode.ShotPlannerTest"
.\gradlew.bat :TeamCode:lintDebug
```

- `.\tools\verify-teleop.ps1` runs unit tests, APK and lint. Add `-Sim -Scenario Mechanisms` (or `Sensors,Competition`) or `-FullSim`. Never run two at once.
- JDK 17 or 21, Android SDK 30, Java 8 source (no `var`, no records). The SDK path comes from `ANDROID_HOME` or `local.properties`.
- Known failure: `AutoVolleyRangeTest` rejects `red-2-stable-tip`'s `volley-2` (64.5 in, outside the 12-60 in table). Fix the route or leave it; don't loosen the test.
- Simulation is opt-in and stays out of CI. See `simloop/README.md`.

## Autonomous (Zenith)

The source is `autos/*.json`. Before any autonomous work, validate and deploy, and fix any conflict first:

```powershell
npm ci --ignore-scripts          # only if node_modules is missing
npm run zenith:validate
npm run zenith:test
npm run zenith:deploy
npm run zenith:check             # must report 0 writes, 0 removals
.\gradlew.bat :TeamCode:testDebugUnitTest :TeamCode:assembleDebug
.\scripts\check-zenith-apk.ps1
```

- Never edit `TeamCode/src/main/assets/autos/` or `zenith/generated/`. Edit `autos/`, deploy, and commit both together.
- Don't use the Zenith editor's own Deploy button.
- Routine names are lowercase kebab-case. `autos/old/` is not deployed. `pollen-navigation-test` and `PollenAuto` are reserved and disabled; restore both together.
- A new or renamed command goes in both `AutonomousCommands.java` and `autos/robot.json`.
- `PedroConfiguration.java`, `autos/robot.json` and its deployed copy must agree. So must the Pedro version in `TeamCode/build.gradle` and `robot.json`. Change Java first.
- To run a routine on fake hardware, copy it to `TeamCode/src/test/resources/zenith/`, never `autos/`.
- `PedroConfiguration.TUNING_VERIFIED` is a human decision. Don't change it.
- Keep `SLOTH_VERSION` matched to the Sloth runtime that `com.pedropathing:tuning` pulls in (0.3.2).

## Architecture

- **Subsystems and controllers** are plain classes in `org.firstinspires.ftc.teamcode`. They never contain `waitForStart`, `while (opModeIsActive)` or `sleep`.
- **OpModes** are in `opmodes/teleop`, `opmodes/autonomous` and `opmodes/test`. Red and Blue TeleOp only set alliance values; `MecanumTeleOp` owns the behaviour.
- **Autonomous** runs through `BioBuzzRobot` and `BioBuzzAutoFromFile`. TeleOp and autonomous share `CompetitionShotPipeline`.
- `RobotLoop` owns bulk caching and timing. Call `loop.begin()` once at the top of each loop. Subsystems never clear the cache or call `telemetry.update()`.
- Apply a shared change to both alliances, the matching test OpMode, autonomous commands and the docs.
- A new or renamed `@TeleOp` needs one entry in `simloop/opmode-coverage.json`. A new or renamed simulation test needs one in `tools/teleop-test-baseline.json`.

## Rules that protect the robot

Numbers and reasons are in `doc/Hardware.md`.

- **Drive:** left motors `FORWARD`, right `REVERSE`. Check all six motions before changing one.
- **Transfer:** both motors always get one command. Loading and manual feeds run at full power, automatic shots at `TRANSFER_POWER`. Feeding is continuous, with no gate delay.
- **Turret servos:** a locked pair. Use `PairedServos`; never drive one alone.
- **Turret range:** it exceeds one turn, so it must travel the long way between overlapping headings (`TurretSubsystem.reachableYawDegrees`). Start within about 120° of home.
- **Turret encoder:** shares `intake_motor`'s port. Never reset that channel.
- **Gate:** closed `0.5`, open `0.2183098592`, `REVERSE`.
- **Slide:** must be fully down at INIT.
- **Shot table and flywheel gains** are team-measured. Don't change them without new measurements.
- **Device names** must match the Robot Configuration.

## Coding rules

- Get all hardware before `waitForStart`. Read the Pinpoint once per loop.
- Use timers and state machines, never `sleep`, in TeleOp.
- Clone `getMotorType()` before changing it; the original is shared by every motor of that type.
- `BRAKE` for mechanisms, `FLOAT` for the flywheel.
- Name constants with units, in the class that owns them.
- Units differ by layer: pod offsets in mm, field geometry in meters, Pedro paths in inches. Convert at the boundary.

## Camera and path-following rules

- The Limelight is upside down and tag +Z points into the print. `LimelightObservation` is the only place that converts it. Never change tag axes or calibration to make a test pass.
- Never use Pedro's `Controller.piecewise` for translation; use `PedroConfiguration.translational`. The pinned version loses the error's sign and drives the robot away from the path.
- Don't add a wheel-power cap. Use `speedFraction`.
- After testing an auto, its pose stays valid for TeleOp for 60 s. Wait it out, restart the app or do a corner reset.
- A passing desktop test or simulation is not proof on the robot. Don't claim checks that weren't run.

## Deploying to the robot

- `.\tools\deploy.ps1 -Full` for autos, new OpModes, libraries, build files or a first install. `.\tools\deploy.ps1` reloads existing Java only.
- Confirm the robot is clear before installing.
- Follow `.claude/skills/update-robot/SKILL.md` for the full procedure.

## Docs

`README.md` is the index. Keep one document per topic and update it in place; no dated change notes.
