## TeamCode Module — BioBuzz 10100 (`V1`)

November 5 drive-direction correction: `MecanumDrivetrain` sets left motors FORWARD
and right motors REVERSE for both alliance TeleOps, wheel tests and Pedro/autonomous.
This swaps all six motions to correct the reported reversed driving controls.

November 4 software integration: [final TeleOp audit](../../../../../../../../doc/TeleOpConsistencyChecklist.md) records collection while aiming, GP2 auto offsets, independent status lights and the retained current controls. Bench tuning/interlocks remain explicitly documented diagnostic policies.

Competition field rehome: GP2 D-pad Left sets the alliance-specific corner pose
opposite its pollen depot, once per press in INIT or ACTIVE. Seat the rear/side
against the walls, front inward: Blue audience-right at 180 degrees, Red far-left
at 0 degrees. It then aims the Limelight and fuses five fresh, consistent frames
with the corner reference; keep still until telemetry reports VISION REFINED or
CORNER ONLY (three-second timeout). With the 49-degree Limelight the same-side
raised tags sit about 20-23 degrees below the lens axis from the corner, outside
the ~20.5-degree half image height, so expect CORNER ONLY when that cell is
raised; the timeout still reports the corner reference either way.
GP2 X remains turret-only home.
See [placement and coordinates](../../../../../../../../doc/CompetitionTeleOp.md).

Final Red/Blue collection overrides: either controller's RB forces intake and
stage-1 loading forward past full; LB reverses intake only and pauses loading;
GP1 RB + LB held together is a purge that reverses the intake and stage 1 together
at full power (GP2 LT still stops the transfer); other opposing bumpers stop
collection. Release restores automatic collection. The transfer loads, and feeds
manual shots (GP1 A / GP2 RT), at full power. Automatic RT + LT shots start at 0.7; hold GP2 B
and press D-pad Up/Down to change that by 0.1 (0.3 to 1.0). Gate
and shooting/aiming/inhibit priorities are unchanged.

Final Red/Blue feeding (2026-11-19): CONTINUOUS only for automatic and manual
feed; the staggered mode and its GP2 B toggle were removed. Continuous starts the transfer (both linked
motors) with the gate command, with no gate delay, timed window or recovery pause. The shared robot-tuned
timing (`ShootingConfiguration`) is unchanged and still used by autonomous, transfer-only,
shot-calibration and the bench test.

The combined intake/index/shooter bench test uses the competition continuous feed
policy: every feed opens the gate and starts the transfer (both motors) in the same
loop. Unlike competition, the flywheel has no idle (it runs only while RT is held). See `doc/IntakeShooterTest.md`.

See the repository `doc/HardwareReviewImplementationStatus.md` for the October 23 implementation, controls and calibration boundaries. `Test: Limelight Goal State 3D` initializes only the camera. Calibration displays session averages without saving files. See the current competition policy in `doc/CompetitionTeleOp.md`.

Turret rotation, hood, depollinator and the continuous slide use **Axon MAX+**; the gate has been an **Axon MINI+** in positional mode since 2026-12-13, when it replaced the goBILDA 2000 Series Dual Mode Super Speed (2000-0025-0004). The gate swings 100° in the opening direction. References to Axon MAX mean MAX+. The MAX+ rated maximum speed at **6.0 V is 0.115 s/60°** (about **521.74°/s** at the shaft; **260.87°/s** at the hood through its 2:1 linkage), per the [manufacturer specification](https://docs.axon-robotics.com/archive/max). The slide moved from the 4.8 V Hub rail to the 6 V injector on 2026-12-14, so its applicable rating is the 6.0 V column (521.74°/s), not the old 4.8 V 0.140 s/60° (428.57°/s); 700° of travel is about 1.34 s at the rated speed, unloaded. The controller timeout uses the 6 V rating. `AxonMaxPlus` centralizes that rating and the robot's programmed 355° / 500–2500 us settings; `AxonMiniPlus` holds the gate's matching 500–2500 us / 355° settings. Travel estimates are not physical position feedback; the team marked the programmed range and loaded timing as expected on 2026-12-17. The gate therefore also spans 355° over 500–2500 us: closed `0.5` (177.5°), open `0.2183098592` (77.5°), a 100° swing CW viewed from the output shaft with REVERSE direction. Its [manufacturer specification](https://docs.axon-robotics.com/archive/mini) rates 0.090 s/60° at 6.0 V, i.e. 0.15 s for 100°; the gate has been powered from the 6 V servo injector since 2026-12-14, so that is the applicable rating. The command-to-feed delay is 0.15 s in every OpMode (competition, autonomous, bench and diagnostics), matching the MINI+'s rated 100° travel at 6 V; the team marked loaded gate travel as expected on 2026-12-17. The gate servo takes its signal from Expansion Hub servo port 3 and its power from the 6 V injector. It receives immediate full-position targets without software ramping for maximum available speed. The 0.090 s/60-degree rating at 6.0 V is catalog reference; loaded gate travel is marked expected by the team (2026-12-17).

Welcome! This module (`TeamCode`) holds our team's robot code built on **FTC Robot Controller SDK v12.0**.

**Autonomous:** All autonomous entry points use Pedro Pathing v3 and Ivy through Zenith. [BioBuzzRobot.java](BioBuzzRobot.java) registers existing mechanisms as named commands. [PollenAuto.java](PollenAuto.java) is **Test: Pollen Navigation (Pedro + Ivy)**, a separate Test-group experiment using the C270 and Pedro paths/holds. [PollenVisionTestOpMode.java](PollenVisionTestOpMode.java) tests only the camera; [PedroDriveTestOpMode.java](PedroDriveTestOpMode.java) tests only the drive/Pinpoint subsystem. Physical tuning/calibration remains required. Read [autonomous setup](../../../../../../../../doc/Autonomous.md) and [pollen calibration](../../../../../../../../doc/PollenAuto.md).

- **Architecture & Best Practices**: Read [AGENTS.md](../../../../../../../../AGENTS.md) for FTC software best practices, including how to organize code into **Subsystem classes**, individual **Test OpModes**, and **Combined Competition OpModes**.

### Confirmed Control Hub Connections

| Device | Hardware-map name | Control Hub connection | Encoder cable |
| --- | --- | --- | --- |
| Front-left drivetrain | `leftfront` | Motor port 0 | Connected |
| Front-right drivetrain | `rightfront` | Motor port 1 | Connected |
| Back-left drivetrain | `leftback` | Motor port 2 | Connected |
| Back-right drivetrain | `rightback` | Motor port 3 | Connected |
| Pinpoint odometry | `pinpoint` | I2C port 0 | Two odometry pods connect to Pinpoint |

These are wiring assignments for the active Robot Configuration; Java selects each device by its hardware-map name.

Servo power is supplied by the [goBILDA 6V Servo Power Injector 3125-0001-0001](https://www.gobilda.com/6v-servo-power-injector-6-channel-8-15v-input/). It regulates 8–15 V input to 6 V, with up to 24 A total shared across six channels; the Expansion Hub provides the control signals. All six channels are in use: the five Axon MAX+ servos (turret pair, hood, depollinator and slide) and the gate's Axon MINI+. The slide and gate moved from the Hub rail to the injector on 2026-12-14.

Both the Limelight (`limelight`) and USB webcam (`webcam_1`) connect to the **same powered USB hub**, which plugs into the Control Hub. Rename the webcam entry in the active Robot Configuration to `webcam_1`.

| Expansion Hub servo port | Configuration name | Mechanism |
| --- | --- | --- |
| 0 | `turret_pitch` | Hood/pitch |
| 1 | `turret_servo_1` | Turret rotation 1 (locked pair with port 2: same direction, PWM range and position; identical Axon programmer settings required) |
| 2 | `turret_servo_2` | Turret rotation 2 (locked pair with port 1) |
| 3 | `gate_servo` | Axon MINI+ gate (355° over 500–2500 us), 177.5° closed / 77.5° open — 100° CW with REVERSE direction; signal from port 3, power from the 6 V injector |
| 4 | `depollinator` | Axon MAX+, 15 degrees home / 150 degrees deployed |
| 5 | `slide_servo` (**CR Servo** entry) | The single Axon MAX+ in continuous mode driving the side linear slide; the shot blocker is permanently attached (no claw). Back on this port since 2026-11-20; powered from the 6 V injector since 2026-12-14 |

| Other port | Configuration name | Mechanism |
| --- | --- | --- |
| Control Hub analog 1 | `slide_encoder` (Analog Input) | Slide Axon MAX+ analog feedback; its signal wire is the **white** (n+1) wire of the 0-1 connector, so configure port **1**, not 0. Turns counted from INIT (slide must start fully down) |


### Independent status-light connections

| Control Hub servo port | Configuration name | Role |
| --- | --- | --- |
| 3 | `led_intake` | Estimated ball count (0 WHITE, 1 RED, 2 ORANGE, 3 YELLOW, 4 GREEN); blinks WHITE while a shot feeds |
| 4 | `led_shooter` | Preparation/readiness/feeding/inhibit |
| 5 | `led_status` | Turret home and field-reference availability |

Control Hub servos 0-2 are unused (the slide moved to Expansion Hub servo 5 on 2026-11-20; the claw was removed). Use positional Servo entries for the lights. Missing
lights are reported without preventing TeleOp. See the final TeleOp audit for
colors and the isolated `Test: Status Lights` controls.

### Current Implemented Code

Choose **Mecanum TeleOp - Red** or **Mecanum TeleOp - Blue** in the Competition group. Pipeline 0 can detect all IDs 30–45; competition selects the nearest cell of its alliance from odometry; drivers decide when that cell is raised. Nominal per-tag positions are documented, with periodic camera relocalization enabled. Visibility does not select a different opening or establish a scoring state. See [configuration and controls](../../../../../../../../doc/SoftwareConfiguration.md) for calibration dependencies, pose/vision timing, current-pose aiming, shared firing and autonomous routes.

| Alliance | Far / scoring-table goal | Audience goal |
| --- | --- | --- |
| Red | 30–33 | 34–37 |
| Blue | 42–45 | 38–41 |

Tag assignments follow [FIRST's BIOBUZZ manual, AprilTags section](https://ftc-resources.firstinspires.org/ftc/archive/2027/game/cm-html/BIOBUZZ%20Competition%20Manual%20-%20V1.htm). Shot profiles, individual tag geometry and camera/pivot/muzzle offsets require measured configuration; individual tag centers are not the cell opening center.

1. **Layer 1 — Subsystems**:
   - **[DepollinatorSubsystem.java](DepollinatorSubsystem.java)**: Axon MAX+ on Expansion Hub servo port 4, named `depollinator`. Uses the existing Axon MAX+ assumption of 355-degree programmed travel and 500–2500 us PWM, with increasing PWM set to CW (servo must not be programmed inverted), viewed from the output shaft. Home/up is 15 degrees (`0.04225`, raised from 30 on 2026-12-18); deploy is 150 degrees (`0.42254`), a 135-degree CW move (deployed stays at 150 so it clears the turret). Homes during INIT. GP1 left-stick click homes the arm (15 degrees, up) and right-stick click deploys it (150 degrees, down); commands are edge-triggered and hold their position after release. Home wins simultaneous presses. GP1 B and X now raise and lower the linear slide. The servo retains its last commanded position when the OpMode ends.
   - **[TransferSubsystem.java](TransferSubsystem.java)**: Single-stage transfer since 2026-11-18: `transfer_motor_1` (Expansion Hub motor port 2) and `transfer_motor_2` (Expansion Hub motor port 3) are mechanically linked and both drive stage 1; the back rollers motor 2 used to drive as stage 2 were removed. Both are `FORWARD` (motor 2 was `REVERSE` while it drove the back rollers; a wrong direction makes the linked motors fight). Both use `BRAKE` and `RUN_WITHOUT_ENCODER`, and always receive the same command at full power for loading and shots. Motor 1 (goBILDA 5203 6000 RPM Yellow Jacket) has its own motor encoder on port 2, read for speed telemetry only. There is no stall limit or safety cut-off (the `TransferStallGuard` was removed 2026-11-19 by request): stage 1 always gets its full commanded open-loop power (loading and manual feed 1.0, automatic shots 0.7 by default), even if jammed, so watch the current telemetry and clear jams by hand. Stage 1 loads with the gate closed and feeds forward during shots after gate opening. The goBILDA 3124-0001-0001 laser distance sensor is configured as a digital input named `distance_sensor` on Expansion Hub digital port 0. After START, the motor runs at full open-loop power until the digital signal stays HIGH continuously for 0.5 seconds, confirming full. Brief HIGH pulses do not stop it; LOW resets pending confirmation. Once full is confirmed, stage 1 runs on for 0.5 seconds to seat the fourth ball, then the transfer holds stopped while HIGH remains confirmed; LOW immediately resumes loading automatically. Pause, feed, and shutdown cancel the run-on. Uses a non-blocking timer, reports raw state and confirmation time, and stops on OpMode shutdown. Sensor placement and its potentiometer threshold must be set to indicate four balls loaded; software does not count balls. No gamepad binding is needed.
   - **[IntakeSubsystem.java](IntakeSubsystem.java)**: 1620 RPM goBILDA YellowJacket on Expansion Hub motor port 1, named `intake_motor`, with external 10T motor / 8T intake gearing. Uses `RUN_WITHOUT_ENCODER` and `BRAKE`. The intake has no encoder and no jam "jiggle" recovery; its encoder port 1 input carries the turret Through-Bore encoder, so the intake never resets that channel. GP1 right bumper runs forward at full power (motor CCW viewed facing the shaft), left bumper reverses, and both held together reverse at full power (the purge, which also reverses transfer stage 1). Releasing the bumpers restores automatic forward intake with space, or a stopped intake while HIGH remains confirmed. Turret feedback is read through `intake_motor`'s encoder input on port 1.
   - **[GateSubsystem.java](GateSubsystem.java)**: `gate_servo` signal on Expansion Hub servo port 3, power from the 6 V servo injector since 2026-12-14. Axon MINI+ (positional mode) since 2026-12-13, previously a goBILDA 2000 Series Dual Mode Super Speed (2000-0025-0004); 355-degree travel with 500–2500 us PWM, centralized in `AxonMiniPlus`. Logical closed/home is the servo's electrical center at 177.5 degrees (`0.5`); logical open is 77.5 degrees (`0.2183098592`). After REVERSE the physical shaft is 177.5 degrees closed to 277.5 degrees open, a 100-degree swing CW viewed from the output shaft. The command-to-feed delay is the Axon MINI+ rated 0.15 s for 100 degrees at 6 V. The horn must be splined so `0.5` closes the gate; verify the 100-degree swing in `Test: Gate Only` before running shooting controls. Closes during INIT and shutdown; automatic/manual feeding opens it after readiness or override.
   - **[MecanumDrivetrain.java](MecanumDrivetrain.java)**: Four **goBILDA 5000-0002-4008 bare motors** driving 20T:80T gears, then coaxial 30T:91T belt pulleys (**12.133333 motor rev/wheel rev**). SDK settings stay in motor units (`28 ticks/rev`, `5800 RPM` catalog-tested no-load at 12 V, internal gearing `1:1`, `RUN_USING_ENCODER`, `BRAKE`); 104-mm goBILDA mecanum wheels with 30A rollers have `339.733333 motor ticks/rev` and a `478.02 RPM` no-load estimate. Supports config names `leftfront`/`rightfront`/`leftback`/`rightback` (as well as `front_left_drive`, etc.). Shared by both alliance TeleOps and Pedro/autonomous. See [hardware and units](../../../../../../../../doc/Drivetrain.md).
   - **[PinpointOdometry.java](PinpointOdometry.java)**: Plain Java subsystem for the **goBILDA Pinpoint Odometry Computer** and two **4-Bar Odometry Pods** (`goBILDA_4_BAR_POD`, `19.8944 ticks/mm`, X pod `EncoderDirection.FORWARD` and Y pod `EncoderDirection.REVERSED`, hand-push measured 2026-11-13):
     - Forward/Backward (X) pod: `24.80 + 14.40/2 = +32.00 mm` left of center (`xOffset = +32.00 mm`), `72.20 mm` back of center.
     - Left/Right Strafe (Y) pod: `81.20 - 14.40/2 = 74.00 mm` behind center (`yOffset = -74.00 mm`), `33.80 mm` right of center.
     - A non-READY bulk read never replaces the cached pose: one dropped I2C read is reported as `NOT_READY`/`FAULT_BAD_READ` for a cycle (a zeroed buffer would read as the origin), so the last good sample is kept and stamped not ready, and every freshness gate rejects it.
   - **[TurretSubsystem.java](TurretSubsystem.java)**: Plain Java subsystem for the Turret & Limelight 3A assembly:
     - **Rotation Servos (`"turret_servo_1"`, `"turret_servo_2"`)**: 2x Axon MAX+ in Servo Mode (`500–2500 us`), Expansion Hub Servo Ports 1 & 2 (via goBILDA 6V Servo Power Injector), driving a `108T → 20T` gear compounded with `25T → 122T` on the turret (2026-12-10). The turret turns `1.106557x` the servo, so the `355°` servo span covers `392.8279°` of turret travel; software limits are `±194.4139°` with a `2°` margin inside each servo endpoint. Home (`0.5`) = robot heading `90°` (right). Headings increase clockwise: front `0°`, right `90°`, back `180°`, left `270°`; every heading is reachable and there is no excluded band. Internal yaw is counterclockwise from home, `-194.4139°..+194.4139°`. The `28.8279°` endpoint overlap exists on two physically distinct branches; the turret traverses the viable arc instead of crossing between them. Start every run with the turret within about `120°` of home: homing captures zero at servo `0.5`, and the wire path assumes a short approach.
     - **Through-Bore Encoder**: REV Through-Bore Encoder V1 (`8192 CPR`) on Expansion Hub Quadrature Port 1, read through `intake_motor` (`turret_encoder` is a standalone configuration alias). Its `40T` gear meshes with the `122T` turret gear, giving `3.05x` faster rotation, `24,985.6 ticks/turret rev` and `69.40444 ticks/deg`. Homing captures a software zero without resetting the shared channel; feedback supplies measured angle/rate and bounded encoder correction.
     - **Pitch Servo (`"turret_pitch"`)**: 1x Axon MAX+ in Servo Mode on Expansion Hub Servo Port 0, linked `2:1` with hood pitch. Home position `0.618310` (21 hood degrees below the original servo 0.5 reference; corrected 2026-12-17 so a commanded +15° is physically +15°) is the +15° command reference. Increasing PWM lowers elevation to -15° over 30° of hood travel (60° shaft travel, servo position approximately `0.787324`).
     - **Shooter Motor (`"turret_motor"`)**: goBILDA 5203 Yellow Jacket 6000 RPM motor on Expansion Hub Motor & Quadrature Port 0 (`28.0 ticks/rev`, `6580.0 configured motor RPM` from the reported 4700 flywheel RPM maximum at 14.05 V, `RUN_USING_ENCODER` for PIDF diagnostics (fusion uses `RUN_WITHOUT_ENCODER`), `FLOAT`, 20T motor pulley to 28T flywheel pulley: 28 motor revs per 20 flywheel revs, 0.7142857 flywheel rev per motor rev, 4700 flywheel RPM cap).
     - **Limelight 3A (`"limelight"`)**: Connected to Control Hub USB 3.0 via powered USB hub, lens axis angled `49°` up from horizontal toward the goal (lens axis 41° from vertical; front glass 41° from horizontal / 49° from vertical; lens axis is perpendicular to the glass; re-measured 2026-12-16 from 45°, which was set 2026-12-03 from 50°), lens center `334 mm` (`13.150 in`) above the tiles and `98.65073001 mm` behind the turret pivot along the muzzle axis (both re-measured 2026-12-13; previously 332.539 mm and 97.367 mm), pipeline `0`.
2. **Layer 2 — Standalone Mechanism Test OpModes**:
   - **[DepollinatorTestOpMode.java](DepollinatorTestOpMode.java)** (`Test: Depollinator Only`, group `Test`): Tests only `depollinator` with GP1 left-stick click to home and right-stick click to deploy, like competition.
   - **[LinearSlideTestOpMode.java](LinearSlideTestOpMode.java)** (`Test: Linear Slide`, group `Test`): Tests only `slide_servo` and `slide_encoder`. Start with the slide fully down. Same stick-click and left-stick Y fine controls as competition on GP2 (GP1 uses B / X), plus GP2 LB + left-stick Y manual slide power at 40% scale (about the old 4.8 V half-scale speed, no limits) and GP2 Back re-zero. Use it to re-measure `LinearSlideController.MAX_TRAVEL_DEG`.
   - **[LinearSlideSubsystem.java](LinearSlideSubsystem.java)** / **[LinearSlideController.java](LinearSlideController.java)**: Side linear slide, one Axon MAX+ (continuous) on Expansion Hub servo port 5, powered from the 6 V servo injector since 2026-12-14, with feedback on Control Hub analog 1, with the shot blocker permanently attached. Counts Axon analog turns from INIT and drives to fully down (0) or fully up with proportional power; stall, wrong-direction and timeout faults cut power (press again to retry). No power during INIT. The INIT angle is fully down; fully up is 700 degrees (about 1.94 turns) counterclockwise viewed from the servo face, with the analog angle falling (`SERVO_DIRECTION = FORWARD`, `ENCODER_INVERTED = true`). Every INIT reading re-zeros it, so the down position is the last angle read before START. The controller timeout uses the injector's 6.0 V Axon MAX+ rating (521.74 deg/s; the old 4.8 V Hub-rail rating was 428.57 deg/s), giving about 1.34 s unloaded full travel and a 6.37 s move timeout. These are catalog speed assumptions; the team marked slide full travel, analog angle scale, timeout and stall/loop-gap fault as expected on 2026-12-17.
   - **[TransferTestOpMode.java](TransferTestOpMode.java)** (`Test: Transfer Only`, group `Test`): Tests stage 1 automatic loading (both linked transfer motors) and the digital full sensor; both transfer motors and gate must be configured. Hold RB to request the shared timed gate-open feed cycle; release closes the gate and returns to loading. LB pauses loading and inhibits feed with priority. Hold GP1 RB + LB together to purge: stage 1 (both linked motors) reverses at full power with the gate forced closed. The flywheel is not initialized; exercise feeding empty first. After START, stage 1 loads until continuous HIGH for 0.5 seconds confirms full. Stage 1 runs on for 0.5 seconds after full confirmation, then holds while HIGH remains confirmed; LOW immediately resumes loading. Reports raw digital state, confirmation time and commanded power; stops on shutdown.
   - **[IntakeTestOpMode.java](IntakeTestOpMode.java)** (`Test: Intake Only`, group `Test`): Tests only `intake_motor` using GP1 right/left bumpers, without requiring other mechanisms.
   - **[GateTestOpMode.java](GateTestOpMode.java)** (`Test: Gate Only`, group `Test`): Tests only `gate_servo`; hold GP1 left trigger to open to 77.5 degrees (`0.2183098592`, 100 degrees CW with REVERSE direction from home), release to close to 177.5 degrees (`0.5`). Use it to confirm the MINI+'s 355-degree program, the horn spline and the loaded 100-degree swing.
   - **[DrivetrainTestOpMode.java](DrivetrainTestOpMode.java)** (`@TeleOp(name = "Test: Drivetrain Only", group = "Test")`): Tests only `MecanumDrivetrain` (joystick driving + `RB + X/Y/A/B` single-wheel test + `X/Y/A/B` fixed 30% forward/back/strafe drive).
   - **[PinpointTestOpMode.java](PinpointTestOpMode.java)** (`@TeleOp(name = "Test: Pinpoint Odometry Only", group = "Test")`): Tests only `PinpointOdometry` (push robot by hand to inspect pose and raw pod counts).
   - **[ServoZeroCalibrationOpMode.java](ServoZeroCalibrationOpMode.java)** (`Calibrate: DISCONNECTED Servo RAW`, group `Calibration`): Select ONE mechanically disconnected servo with D-pad Left/Right. After START, both bumpers toggle arming; hold RT plus A/X/Y for midpoint/0/1. No command is sent at INIT or START. Installed turret/hood, gate and depollinator use their bounded subsystem tests; coupled turret servos are tested together.
   - **[TurretTestOpMode.java](TurretTestOpMode.java)** (`@TeleOp(name = "Test: Turret", group = "Test")`): Manual turret rotation, homing, Through-Bore encoder trim, `0°–30°` downward hood travel (+15° to -15° launch elevation), and flywheel testing. Limelight and odometry are not initialized; no automatic aiming is performed.
   - **[AutoAimTestOpMode.java](AutoAimTestOpMode.java)** (`@TeleOp(name = "Test: Auto Aim", group = "Test")`): Limelight + Pinpoint + turret automatic aiming using the competition `ShotCoordinator`. GP1 `RT` aims, `RT + RB` also spins the flywheel, `A` rehomes, `B`/`X` selects Red/Blue, and competition odometry selects the nearest alliance cell. RS-X manually turns the turret with RT released. Push the chassis by hand; no drivetrain, intake, transfer, or gate initialization and no feeding. Uses competition `TELEOP_ODOMETRY` localization and encoder correction. A mapped raised tag acquires the field reference; the measured shot profile supplies calibrated hood/RPM when the pose and cell are valid. Without a calibrated/aimable solution, odometry yaw remains available and automatic firing stays inhibited.
3. **Layer 3 — Combined TeleOp**:
   - **Competition intake and full queue**: Intake runs forward on LOW and stops (never reverses) on confirmed full (0.5 s HIGH). Either controller's bumpers override; GP1 RB + LB held together purge the intake and stage 1 in reverse at full power, and other opposing directions stop. After confirmation, stage 1 runs on for 0.5 seconds to seat the fourth ball, then the transfer (both motors) holds stopped while HIGH remains confirmed; LOW resumes loading automatically. The combined bench test and autonomous use the same full-queue intake stop.
   - **Automatic shot feeding**: Holding GP1 RT aims the turret at the nearest alliance cell from field odometry; hood angle and flywheel RPM follow the measured shot table from the current pose and cell automatically whether or not RT is held (holding the 3000 RPM idle target when no calibrated/aimable solution is available). Releasing RT stops automatic aim (yaw) but hood and RPM stay automatic. The steady GP1 rumble stops when the shot is ready, and GP1 LT then starts the shooting sequence, only while RT is held; releasing either trigger cancels the shot. Drivers manage hive state; camera visibility does not gate competition feeding. Homing, shot-profile calibration, pose quality, yaw error within 3 degrees, hood and RPM readiness still apply. Chassis speed, turret speed and acceleration do not gate competition feeding. Feeding is always continuous (staggered removed 2026-11-19); holding GP2 B turns D-pad up/down into transfer power steps. Manual feeding bypasses shot readiness.
   - **Combined TeleOp controls**: Both alliance TeleOps start with no assumed field pose: they acquire one from mapped raised tags, a same-alliance autonomous pose handoff, or GP2 D-pad Left per-alliance corner rehome (Blue audience-right at 180°, Red far-left at 0°; rear and side against the walls), documented in `doc/CompetitionTeleOp.md`. GP1 sticks drive; GP1 left-stick click homes and right-stick click deploys the depollinator; GP1 B / X or a stick click on GP2 raises or lowers the slide (B / right = up, X / left = down), and GP2 left-stick Y jogs it slowly within its travel and holds on release. GP2 RS-X jogs the turret while RT is released (a measured-angle hold applies on release); while RT is held, RS-X trims the automatic yaw. GP2 X rehomes yaw. GP2 D-pad up/down and Y/A adjust the bounded automatic hood/RPM trims (0.5 deg / 50 RPM steps) at any time whether or not RT is held; D-pad Right clears all trims. GP1 RT aims the turret; hood and RPM follow the measured table automatically with or without RT; GP1 LT starts the shooting sequence only while RT is held, and releasing either trigger cancels it. GP1 A or GP2 RT manually feeds; GP2 LT inhibits feeding. Holding GP2 B makes D-pad up/down change transfer power by 0.1 (default 0.7, 0.3 to 1.0) instead of trimming the hood; D-pad Left explicitly rehomes the field pose and Right clears auto offsets. Nearest-cell selection follows field half automatically, with 5 cm of midline hysteresis. Limelight supplies periodic checked pose corrections using the nominal drawing map and documented mount. No drift or camera-loss feeding timeout is assumed. The turret-only test remains unchanged.

---

## Creating your own OpModes

The easiest way to create your own OpMode is to copy a Sample OpMode and make it your own.

Sample opmodes exist in the FtcRobotController module.
To locate these samples, find the FtcRobotController module in the "Project/Android" tab.

Expand the following tree elements:
 FtcRobotController/java/org.firstinspires.ftc.robotcontroller/external/samples

### Naming of Samples

To gain a better understanding of how the samples are organized, and how to interpret the
naming system, it will help to understand the conventions that were used during their creation.

These conventions are described (in detail) in the sample_conventions.md file in this folder.

To summarize: A range of different samples classes will reside in the java/external/samples.
The class names will follow a naming convention which indicates the purpose of each class.
The prefix of the name will be one of the following:

Basic:  	This is a minimally functional OpMode used to illustrate the skeleton/structure
            of a particular style of OpMode.  These are bare bones examples.

Sensor:    	This is a Sample OpMode that shows how to use a specific sensor.
            It is not intended to drive a functioning robot, it is simply showing the minimal code
            required to read and display the sensor values.

Robot:	    This is a Sample OpMode that assumes a simple two-motor (differential) drive base.
            It may be used to provide a common baseline driving OpMode, or
            to demonstrate how a particular sensor or concept can be used to navigate.

Concept:	This is a sample OpMode that illustrates performing a specific function or concept.
            These may be complex, but their operation should be explained clearly in the comments,
            or the comments should reference an external doc, guide or tutorial.
            Each OpMode should try to only demonstrate a single concept so they are easy to
            locate based on their name.  These OpModes may not produce a drivable robot.

After the prefix, other conventions will apply:

* Sensor class names are constructed as:    Sensor - Company - Type
* Robot class names are constructed as:     Robot - Mode - Action - OpModetype
* Concept class names are constructed as:   Concept - Topic - OpModetype

Once you are familiar with the range of samples available, you can choose one to be the
basis for your own robot.  In all cases, the desired sample(s) needs to be copied into
your TeamCode module to be used.

This is done inside Android Studio directly, using the following steps:

 1) Locate the desired sample class in the Project/Android tree.

 2) Right click on the sample class and select "Copy"

 3) Expand the  TeamCode/java folder

 4) Right click on the org.firstinspires.ftc.teamcode folder and select "Paste"

 5) You will be prompted for a class name for the copy.
    Choose something meaningful based on the purpose of this class.
    Start with a capital letter, and remember that there may be more similar classes later.

Once your copy has been created, you should prepare it for use on your robot.
This is done by adjusting the OpMode's name, and enabling it to be displayed on the
Driver Station's OpMode list.

Each OpMode sample class begins with several lines of code like the ones shown below:

```
 @TeleOp(name="Template: Linear OpMode", group="Linear Opmode")
 @Disabled
```

The name that will appear on the driver station's "opmode list" is defined by the code:
 ``name="Template: Linear OpMode"``
You can change what appears between the quotes to better describe your opmode.
The "group=" portion of the code can be used to help organize your list of OpModes.

As shown, the current OpMode will NOT appear on the driver station's OpMode list because of the
  ``@Disabled`` annotation which has been included.
This line can simply be deleted , or commented out, to make the OpMode visible.



## ADVANCED Multi-Team App management:  Cloning the TeamCode Module

In some situations, you have multiple teams in your club and you want them to all share
a common code organization, with each being able to *see* the others code but each having
their own team module with their own code that they maintain themselves.

In this situation, you might wish to clone the TeamCode module, once for each of these teams.
Each of the clones would then appear along side each other in the Android Studio module list,
together with the FtcRobotController module (and the original TeamCode module).

Selective Team phones can then be programmed by selecting the desired Module from the pulldown list
prior to clicking to the green Run arrow.

Warning:  This is not for the inexperienced Software developer.
You will need to be comfortable with File manipulations and managing Android Studio Modules.
These changes are performed OUTSIDE of Android Studios, so close Android Studios before you do this.
 
Also.. Make a full project backup before you start this :)

To clone TeamCode, do the following:

Note: Some names start with "Team" and others start with "team".  This is intentional.

1)  Using your operating system file management tools, copy the whole "TeamCode"
    folder to a sibling folder with a corresponding new name, eg: "Team0417".

2)  In the new Team0417 folder, delete the TeamCode.iml file.

3)  the new Team0417 folder, rename the "src/main/java/org/firstinspires/ftc/teamcode" folder
    to a matching name with a lowercase 'team' eg:  "team0417".

4)  In the new Team0417/src/main folder, edit the "AndroidManifest.xml" file, change the line that contains
         package="org.firstinspires.ftc.teamcode"
    to be
         package="org.firstinspires.ftc.team0417"

5)  Add:    include ':Team0417' to the "/settings.gradle" file.
    
6)  Open up Android Studios and clean out any old files by using the menu to "Build/Clean Project""

Autonomous uses Zenith's Ivy runtime and Pedro v3. Author routines in canonical `autos/` through Zenith, then run the team `npm run zenith:deploy` workflow. Each normal source routine generates one full-robot OpMode in **Generated**; legacy red/blue Route Required wrappers are disabled. `PollenAuto` retains the sole Test-group collection entry and isolated hardware profile. See `doc/ZenithGuide.md`, `doc/ZenithIntegrationAudit.md`, and `doc/Autonomous.md` at the repository root for command coverage, evidence and calibration requirements.

## Desktop verification

Optional major-change SimLoop checks and human keyboard review run from the repository root. See
[usage and replay](../../../../../../../../simloop/README.md) and
[audit / model limits](../../../../../../../../doc/SimLoopIntegrationAudit.md).
The simulations exercise actual test and competition OpModes; physical calibration remains separate.


November 5 competition gate update: Both final Red/Blue TeleOps start CONTINUOUS: once a feed is authorized, the gate-open command and the transfer command (both linked transfer motors; 0.7 default power for automatic shots, full power for manual feed, since 2026-12-17) occur together, without a gate delay. Automatic readiness and GP2 LT inhibit still apply; manual feed bypasses readiness. STAGGERED opens the gate, starts stage 1 at 0.15 s, and closes the gate after the shared 0.20 s feed (0.35 s total open window). Stage 1 keeps running while the gate is closed through the recovery and any subsequent readiness wait. At the next opening the transfer stops, then repeats the shared 0.15 s delay. Release, inhibit, invalid automatic solution, tracking loss or STOP cancels transfer feeding; tracking-loss recovery does not continue closed-gate feed. Mode changes reset the sequence. Autonomous and diagnostic defaults are unchanged.
