# Hardware

What is on Daisy, where it is plugged in, and the numbers the code uses. The Java constants are the source of truth; the class that owns each value is named in the tables.

## Wiring and Robot Configuration names

Java finds devices by name, so these names must match the active Robot Configuration exactly.

### Control Hub

| Port | Name | Device |
| --- | --- | --- |
| Motor 0 / 1 / 2 / 3 | `leftfront` / `rightfront` / `leftback` / `rightback` | Drive motors, encoder cables connected |
| I2C 0 | `pinpoint` | goBILDA Pinpoint; both odometry pods plug into it |
| Analog 1 | `slide_encoder` | Slide servo feedback. The signal is the **white** wire of the 0-1 connector, so configure port 1, not 0 |
| Servo 3 / 4 / 5 | `led_intake` / `led_shooter` / `led_status` | Status lights (positional Servo entries). Optional: a missing light is only reported |
| USB | `limelight`, `webcam_1` | Both on the same **powered** USB hub |

### Expansion Hub

| Port | Name | Device |
| --- | --- | --- |
| Motor 0 | `turret_motor` | Flywheel motor and its encoder |
| Motor 1 | `intake_motor` | Intake motor. **Its encoder input carries the turret Through-Bore encoder**, so nothing may reset that channel |
| Motor 2 / 3 | `transfer_motor_1` / `transfer_motor_2` | Transfer. Mechanically linked: always one command, both `FORWARD` |
| Servo 0 | `turret_pitch` | Hood |
| Servo 1 / 2 | `turret_servo_1` / `turret_servo_2` | Turret rotation pair |
| Servo 3 | `gate_servo` | Gate |
| Servo 4 | `depollinator` | Depollinator arm |
| Servo 5 | `slide_servo` | Linear slide. Configure as a **CR Servo** |
| Digital 0 | `distance_sensor` | "Queue full" laser sensor, HIGH = ball at the fourth position |

All six Expansion Hub servos take power from one goBILDA 6 V Servo Power Injector (3125-0001-0001: 8-15 V in, 24 A total shared by six channels). The Hub supplies only their signals.

## Drivetrain (`MecanumDrivetrain`)

| Item | Value |
| --- | --- |
| Motors | goBILDA 5000-0002-4008 bare motors, 28 ticks/rev, 5800 RPM tested no-load at 12 V |
| Reduction | 20T:80T gears, then 30T:91T belt = **12.1333** motor rev per wheel rev |
| Wheels | 104 mm goBILDA mecanum, 30A rollers |
| Encoder scale | 339.733 ticks per wheel rev, 1.0398 ticks/mm |
| No-load estimate | 478 wheel RPM, about 2.6 m/s |
| Directions | Left `FORWARD`, right `REVERSE` |
| Other | BRAKE at zero power, 1.1x strafe compensation, wheel power slew 10/s in TeleOp |

The SDK motor type describes the bare motor shaft; the external reduction is applied once, in `MecanumDrivetrain`. TeleOp uses `RUN_USING_ENCODER`; Pedro and autonomous use `RUN_WITHOUT_ENCODER`. Measured loaded speeds are in [Tuning](Tuning.md#pedro-path-following).

## Odometry (`PinpointOdometry`)

goBILDA Pinpoint with two 4-bar pods (32 mm wheel, 2000 counts/rev, 19.894 ticks/mm).

| Pod | Offset given to the Pinpoint | Direction |
| --- | --- | --- |
| X (forward) | **+32.00 mm** (left of centre) | `FORWARD` |
| Y (strafe) | **-74.00 mm** (behind centre) | `REVERSED` |

A pod with the wrong direction mirrors that axis and makes auto aim turn the wrong way. After any pod work, check signs with **Test: Pinpoint Odometry Only**. The tracked point is the centre of the chassis square. Keep the robot still in INIT while the IMU calibrates.

## Servos

| Mechanism | Servo | Rated speed at 6 V |
| --- | --- | --- |
| Turret pair, hood, depollinator, slide | Axon MAX+ | 0.115 s/60° (521.74°/s) |
| Gate | Axon MINI+ | 0.090 s/60° (666.67°/s) |

All are programmed for 355° over 500-2500 us (`AxonMaxPlus`, `AxonMiniPlus`). The slide's MAX+ is programmed **continuous**; the others are positional. Settings that live in the Axon programmer, not in this code:

- PWM Power 85% (Axon's recommendation) to 100% (watch the temperature). Keep the factory dampening and overload protection. Turn Soft Start off for full acceleration.
- Do not invert any servo in the programmer. Increasing PWM must turn the output shaft clockwise.
- The two turret servos need **identical** settings. Program both from one saved profile whenever either is replaced.

## Mechanisms

### Turret rotation (`TurretSubsystem`, `TurretControl`)

- Two MAX+ servos drive `108T:20T` compounded with `25T:122T`, so the turret turns **1.106557°** per servo degree. `PairedServos` always writes one direction, range and position to both, because they mesh with one ring.
- Travel is 392.83°; software limits are **±194.41°**, 2° inside each servo end. Yaw is counter-clockwise from home. Every heading is reachable, but the last 28.8° at each end point the same way from two different positions, so the turret unwinds the long way instead of crossing an end.
- Home is servo 0.5, pointing **robot-right**. Start every run within about 120° of home: homing cannot detect a wrong start, and a longer approach wraps the wires.
- Feedback is a REV Through-Bore encoder (8192 counts/rev) geared 122:40, 69.404 ticks/deg. Homing captures a software zero. It is a relative encoder, so "homed" is an estimate.
- Driver headings are clockwise: front 0°, right 90°, back 180°, left 270°.

### Hood

- MAX+ with a 2:1 linkage. Home is servo **0.618310** = 15° above horizontal. Travel is 0-30° **downward** (servo 0.787324 = 15° below horizontal).
- Launch elevation = 15° - hood travel. There is no position sensor; readiness uses a time estimate.

### Flywheel (`ShooterSpeed`, `ShooterVelocityTuning`)

- goBILDA 5203 6000 RPM Yellow Jacket, 28 ticks/rev, 20T motor pulley to 28T flywheel pulley: flywheel RPM = motor RPM × 20/28.
- Maximum **4700 flywheel RPM** at 14.05 V (6580 motor RPM). All shooter settings are flywheel RPM, except the controller gains, which use motor ticks/s.
- FLOAT at zero power.

### Intake and transfer (`IntakeSubsystem`, `TransferSubsystem`)

- Intake: 1620 RPM Yellow Jacket, 10T motor to 8T intake. No encoder and no jam detection.
- Transfer: two linked 5203 motors, BRAKE, open loop. Queue capacity is 4 balls.
- Full = sensor HIGH for 0.5 s. The intake then stops and the transfer runs on for 0.5 s to seat the fourth ball. LOW resumes loading at once.
- Loading, manual feed and forced intake run at full power. Automatic shots feed at **0.7** so the flywheel recovers between balls.
- **There is no stall protection.** The transfer overheated once after running into backed-up balls. Watch its current in telemetry and clear jams by hand.

### Gate (`GateSubsystem`)

- Closed `0.5` (177.5°), open `0.2183098592` (77.5°), servo direction `REVERSE`: a 100° swing, rated 0.15 s. No position feedback.
- The horn must be splined so that 0.5 closes the gate.

### Depollinator (`DepollinatorSubsystem`)

- Home (up) 15°, deployed (down) 150°, a 135° clockwise move. Settling is a 1.0 s estimate.
- Deployed, it reaches 105.6 mm further forward than when home.

### Linear slide / shot blocker (`LinearSlideSubsystem`, `LinearSlideController`)

- One continuous MAX+ with analog feedback. The shot blocker is permanently attached.
- **The slide must be fully down at INIT.** The analog signal covers one turn, so the code counts turns from there. Fully up is 700° (1.94 turns), about 1.34 s unloaded.
- Power is cut on a stall (under 5° in 0.5 s), 30° of movement the wrong way, or a 6.37 s timeout. A new command retries.

## Robot geometry

Measured from the Pinpoint point. `ShootingConfiguration` and `TeleOpFieldReference` own these; `autos/robot.json` and the path planner carry matching copies that tests compare.

| Item | Value |
| --- | --- |
| Front, depollinator up / deployed | 251.702 / 357.283 mm |
| Rear | 185.175 mm |
| Left and right | 160.35 mm each |
| Overall, depollinator up | 436.877 × 320.700 mm (17.200 × 12.626 in) |
| Height | Never measured; `robot.json` has an 18 in placeholder |
| Turret pivot | 50.682 mm forward, centred |
| Ball exit | On the turret axis, seen from above |

## Cameras

**Limelight 3A** (`limelight`, on the turret, facing the same way as the muzzle):

| Item | Value |
| --- | --- |
| Lens height | 334 mm above the tiles |
| Lens position | 98.651 mm behind the turret pivot, centred |
| Lens axis | 49° above horizontal (41° from vertical) |
| Pipeline 0 | AprilTag 36h11, 82.55 mm (3.25 in) tags, Full 3D on |

It is mounted **upside down**. Rotating the stream in the web UI does not rotate its 3D poses, and its tag +Z axis points into the print. `LimelightObservation` corrects both, once. Nothing else may.

**Logitech C270** (`webcam_1`, pollen experiment only): 195 mm high, 248 mm forward, centred, 15° below horizontal, 320 × 240.
