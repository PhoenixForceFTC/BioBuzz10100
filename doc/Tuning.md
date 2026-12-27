# Tuning and calibration

How each number on the robot was found, so it can be checked or redone. Current values live in Java; this page says which class.

## Robot checks before a match day

Run these from the Driver Station's **Test** group, in order. Each starts only what it needs.

| Test | Pass |
| --- | --- |
| **Test: Pinpoint Odometry Only** | Push forward: +X. Push left: +Y. Spin counter-clockwise: heading rises |
| **Test: Drivetrain Only** | Forward, strafe and turn all go the right way |
| **Test: Intake Only**, **Test: Transfer Only**, **Test: Gate Only**, **Test: Depollinator Only**, **Test: Linear Slide** | Each moves freely in the right direction |
| **Test: Turret** | Homes, both servos move together, full range without catching wires |
| **Test: Limelight AprilTags Only** and **Test: Limelight Goal State 3D** | Tags appear, heights read about 1.27 m |
| **Test: Auto Aim** (push by hand) | The turret stays on the goal as the robot moves |
| **Test: Intake + Index + Shooter** | Loads four, fires, flywheel recovers |
| **Test: Status Lights** | All three lights show the chosen colour |

`Calibrate: DISCONNECTED Servo RAW` is only for a servo that is **not attached** to anything.

## Status

| Item | State |
| --- | --- |
| Gate, slide, turret, flywheel, hood, Pinpoint | Marked as expected by the team, 2026-12-17 |
| Status light wiring | Confirmed 2026-12-18 |
| Shot table and feed timing | Accepted by the team; no further work required |
| Pedro dynamics and gains | Measured 2026-11-19 |
| Pedro hold, line, curve and turn checks | **Never recorded**, although `TUNING_VERIFIED` is `true` |
| Automatic firing in full competition TeleOp, and a full loaded match rehearsal | **No result recorded** |
| Turret aim lead (0.025 s), feed-to-exit time (0.12 s), robot height, camera pose accuracy | Never measured |

## Pedro path following

Values are in `PedroConfiguration`, with a copy in `autos/robot.json`. `PedroAdapterTest` fails if they differ.

| Value | Forward | Strafe |
| --- | --- | --- |
| Top speed | 75.18 in/s | 58.25 in/s |
| Natural deceleration | 75.93 in/s² | 112.01 in/s² |
| Linear brake | 0.1129 s | 0.0525 s |
| Quadratic brake | 0.001457 s²/in | 0.002229 s²/in |
| Position gain within 2.5 in | 0.1443 | 0.2165 |
| Position gain beyond 2.5 in | 0.3906 | 0.5860 |

Heading gain is 6.081 per rad. Path end tolerances are 0.5 in, 3° and 1 in/s.

**Never add a wheel-power cap.** Braking was measured at full power, so a cap also weakens braking and the robot overshoots. Slow a path with `speedFraction`.

### Re-tune

Needed only if weight, wheels or gearing change. Join the robot's Wi-Fi and open `http://192.168.43.1:10158`.

1. **Mecanum Tuner**, wheels off the floor: motor directions.
2. **Pinpoint Tuner**, by hand: push forward, push left, spin 180° counter-clockwise.
3. **Foresight Tuner**: needs a lot of clear floor and drives at full power.
4. **Tests**: hold, line, curve, odometry, driving.

Put the results in `PedroConfiguration.java` **and** `autos/robot.json`, run `npm run zenith:deploy`, then the unit tests.

### Verify

Clear 8 × 8 ft, note the battery voltage and keep someone on STOP.

| Check | Expect |
| --- | --- |
| **Test: Pedro Drive**, A | Drives 12 in forward and stops |
| **Test: Pedro Drive**, B | Turns 90° counter-clockwise. X or any stick cancels |
| Web tuner Hold | Returns when pushed from all four sides, without shaking |
| Web tuner Line and Curve | Ends within 0.5 in and 3°, with no drive-back |

If these fail, set `TUNING_VERIFIED` to `false`; every Pedro auto then refuses to start.

## Flywheel

Values are in `ShooterVelocityTuning`, tuned on 2026-12-17 with four balls at 0.7 transfer power.

| Setting | Value |
| --- | --- |
| kS | 0.06 |
| kV | 0.00034500184133738 |
| kP | 0.00325 |
| Bang-bang threshold | 45 motor ticks/s (about 69 flywheel RPM) |

Outside the threshold the motor runs at full power or coasts. Inside it, power is `(kS + kV × target + kP × error) × 12 / battery volts`. It never brakes. One encoder step is about 31 RPM, so readings flicker by that much.

To re-tune, open **Test: Intake + Index + Shooter** and Panels at `http://192.168.43.1:8001` (values are under `IntakeShooterTestOpMode` in Configurables):

1. Set kP to 0. Adjust kV until an unloaded mid-range speed holds steady.
2. Check a low and a high speed. Adjust kS if the error differs between them.
3. Raise kP in small steps while feeding four balls, watching the dip and recovery.
4. Change one value at a time, at a similar battery voltage each time.
5. Copy the results into `ShooterVelocityTuning`. Panels values are lost on restart.

Bench controls on GP1: hold RT to spin, add LT to feed when ready, B feeds manually, Y / A change speed by 100 RPM, D-pad Right / Left by 10, Back stops. GP2 X resets the gains.

## Shot table

`ShootingConfiguration.MEASURED_SHOT_TABLE_IN_RPM_HOOD_DEG`:

| Distance (in) | Flywheel RPM | Hood travel | Launch angle | Source |
| --- | --- | --- | --- | --- |
| 12 | 2650 | 11.5° | 3.5° | Calculated from the 24-36 in line |
| 24 | 2770 | 8° | 7° | Measured |
| 36 | 2890 | 4.5° | 10.5° | Measured |
| 48 | 3040 | 2° | 13° | Measured |
| 60 | 3234 | 0° | 15° | Measured at 3190, raised 2026-12-19 |

Distance is horizontal, from the turret's rotation axis to the centre of the hive opening. Values between rows are interpolated.

To re-measure, run **Calibrate: Hive Shot Table** (all on GP1):

1. Let the turret home. Place the robot, set the distance with D-pad Left / Right, press A.
2. Load **one** ball. Aim with the right stick, set RPM with D-pad Left / Right and the hood with Up / Down.
3. Hold RB to spin, then hold X to feed.
4. Release X, then press A for a hit, B for a miss or X to discard.
5. Get at least three hits, then press Y for the next distance.
6. Press Back to review. **Write the averages down before STOP; nothing is saved.**
7. Test halfway between rows, and add a row where it misses.

If shots miss in TeleOp, first compare *Odometry target range* in **Test: Auto Aim** with a tape measure. A steady difference is a position problem, so don't change the table to hide it.

## Limelight

- If the mount moves, update `ShootingConfiguration` (height, pitch, distance behind the pivot), then check in **Test: Limelight Goal State 3D** that tag heights and left-to-right order match the [field reference](FieldReference.md).
- *Camera delay* splits into hub, capture and processing time. If processing is slow, lower the resolution. If capture is slow, shorten the exposure. 960 × 720 worked; 1280 × 960 was too slow at 8 frames a second.
