# Lessons for the next robot

What cost time on Daisy, and what is worth carrying over.

## Worth reusing

- **One subsystem class per mechanism, one test OpMode per mechanism.** Most faults were found in a small test, not in TeleOp.
- **Autos call the same code as TeleOp** (`CompetitionShotPipeline`), so a shooting fix reaches both.
- **`RobotLoop`:** one place clears the Lynx cache and times the loop.
- **`PedroDrive`, `PinpointOdometry` and the web tuner procedures** in `pedro/`.
- **`AutoPoseHandoff`:** TeleOp starts with the auto's final position.
- **The Zenith scripts, deploy script and simulation.** They know the robot through `robot.json`, `PedroConfiguration` and the simulated hardware.

## Things that went wrong

| Problem | Cause | Lesson |
| --- | --- | --- |
| Robot ran away from its path in one direction | Pedro's `Controller.piecewise` receives the error without its sign | Use `PedroConfiguration.translational`, and test corrections from both sides |
| Overshot path ends and drove back | A wheel-power cap also capped braking | Tune and run at the same power; slow paths with `speedFraction` |
| Auto aim turned away from the goal | An odometry pod direction was reversed | Push the robot by hand and check signs first |
| Tags appeared on the wrong side | The Limelight is upside down, and its 3D poses stay that way whatever the stream shows | Convert once, at the camera boundary |
| Turret jerked, then drifted | Every camera frame nudged the position, even while turning | Let odometry own the position; correct only confirmed drift while still |
| Position could jump to the origin | A failed Pinpoint read returns zeros | Never publish a bad read; keep the last good one |
| Two balls, a pause, two more | Several causes look the same: no ball ready, flywheel recovery, weak transfer | Check ball supply first; don't widen the RPM tolerance |
| Transfer motor overheated | It ran against backed-up balls | Add stall detection from the start |
| Turret could wrap its wires | A relative encoder can't tell which turn it is on | Use an absolute sensor or a hard stop |
| Slide needs to start fully down | Its analog sensor repeats every turn | Add a limit switch |
| Generated files looked stale on one laptop | Windows line endings changed file hashes | Pin line endings in `.gitattributes` |

## Aiming tolerance

From 1.2 m, a ball clears the opening with a yaw error of about ±10.3° head-on, ±9.0° at 30° to the side and ±5.2° at 60°. Daisy's 3° ready limit leaves margin everywhere in that range.

## Do these early

1. Measure the footprint, turret pivot, camera position and height once the robot is built, and write down how.
2. Put servo programmer settings in the hardware doc. They are not in the code.
3. Record test results when they happen. Daisy's Pedro checks were never written down.
4. Keep one doc per topic and update it in place, instead of adding dated notes.
