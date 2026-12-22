# Code map

```
teamcode/
  *.java              mechanisms, aiming, shooting, positioning, autonomous runtime
  opmodes/teleop      competition TeleOp (shared base, Red, Blue)
  opmodes/autonomous  blue mirrors, raw forward, pollen test
  opmodes/test        one test OpMode per mechanism, plus calibration
  pedro/              Pedro's web tuner procedures
  zenith/generated/   red autos, written by npm run zenith:deploy; don't edit
```

## Main classes

| Area | Classes |
| --- | --- |
| Loop and shutdown | `RobotLoop`, `RobotShutdown` |
| Driving | `MecanumDrivetrain`, `PinpointOdometry`, `PedroDrive`, `PedroConfiguration`, `PedroForesight` |
| Collecting | `IntakeSubsystem`, `TransferSubsystem`, `TransferController`, `GateSubsystem`, `BallCounter` |
| Turret, hood, flywheel | `TurretSubsystem`, `TurretControl`, `PairedServos`, `ShooterSpeed`, `ShooterVelocityTuning` |
| Other mechanisms | `DepollinatorSubsystem`, `LinearSlideSubsystem`, `LinearSlideController` |
| Position | `ShotCoordinator`, `PoseHistory`, `LimelightObservation`, `FieldGeometry`, `HiveTagGeometry`, `AutoPoseHandoff` |
| Shooting | `ShootingConfiguration`, `ShotPlanner`, `ShotProfile`, `CompetitionShotPipeline`, `CompetitionFeedController`, `FiringCoordinator` |
| Driver feedback | `RobotStatusLights`, `DriverRumble`, `MatchClockRumble` |
| Autonomous | `BioBuzzRobot`, `AutonomousCommands`, `BioBuzzAutoFromFile`, `PlannerRobot`, `PlannerVolley` |
| Pollen experiment | `Pollen*` |

TeleOp and autonomous both shoot through `CompetitionShotPipeline`, so change shooting there. Mechanism classes never wait or sleep; the OpMode owns the loop.

Wiring and device names are in [Hardware](../../../../../../../../doc/Hardware.md).
