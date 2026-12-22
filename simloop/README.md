# Laptop simulation

Runs the real TeleOp and test OpModes against simulated hardware, using [SimLoop](https://github.com/Horizon-36596/simloop) `v0.2.0-alpha.2`. It is optional and never part of the robot app.

**What a pass means:** the controls, sequencing and safety stops work. It does not show that the robot hits a shot, because the balls, friction, loads and battery sag aren't modelled.

## Run the tests

```powershell
.\tools\verify-teleop.ps1 -Sim -Scenario Mechanisms
```

```powershell
.\tools\verify-teleop.ps1 -FullSim
```

```powershell
.\gradlew.bat :TeamCode:simTeleOpTest --tests '*GateSimTest'
```

Scenarios are `Drivetrain`, `Gate`, `Mechanisms`, `Sensors` and `Competition`. Run only one verification at a time.

## Drive it yourself

```powershell
.\tools\review-teleop.ps1 -OpMode RedMecanumTeleOp -Seconds 120
```

Click the **BioBuzz** window first. Close it before running Gradle again, because Windows locks its files.

| Key | Input |
| --- | --- |
| W A S D | Left stick |
| I J K L | Right stick |
| Z / C | Left / right trigger |
| Q / E | Left / right bumper |
| 1 2 3 4 | A B X Y |
| Arrows | D-pad |
| F / H | Left / right stick click |
| Tab | Switch gamepad |
| Shift | Half travel |
| U (hold) | Queue sensor reads full |
| O (hold) | Camera stops responding |
| P (hold) | Pinpoint fault |
| V (hold) | Turret jams |
| Escape (hold) | Stop |

`-Profile raised-audience` adds visible AprilTags, so the robot can find its position. `raised-audience-inverted` is a wrong camera setup that the robot must reject. The default, `no-tags`, has none.

Each run is saved in `TeamCode/build/sim/teleop/`. Keep the whole folder when reporting a bug, and replay it with:

```powershell
.\tools\review-teleop.ps1 -Replay 'C:\path\to\session\gamepads.track'
```

## What the model knows

- **From the robot:** gear ratios, wheel size, encoder scales, device directions, camera mount, servo ranges and tag positions.
- **Made up:** chassis grip and acceleration, turret response, flywheel response, camera noise and latency. The battery is a constant 14.05 V. Don't tune from these.
- **Not simulated:** the webcam, autonomous driving, ball movement, and Control Hub loop timing.

`BioBuzzSimHardware` and `BioBuzzSimModel` hold these values.

## Adding tests

- A new or renamed TeleOp needs one entry in `opmode-coverage.json`: `behavior`, `lifecycle` or `unsupported`.
- A new or renamed simulation test needs an entry in `tools/teleop-test-baseline.json`. The script fails if a listed test disappears.

SimLoop's starter files are used under the [BSD-3-Clause licence](LICENSE).
