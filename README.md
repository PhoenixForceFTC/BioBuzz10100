# BioBuzz 10100: Daisy V2

Robot code for **Daisy**, FTC team 10100's robot for the 2026-27 BIOBUZZ season. It is a fork of the [FTC Robot Controller SDK](https://github.com/FIRST-Tech-Challenge/FtcRobotController) 12.0; the team's code is in `TeamCode`. This branch, `V1`, is the reference copy for Daisy. A new robot is being built, so start there from [Lessons for the next robot](doc/LessonsLearned.md).

Daisy drives on mecanum wheels, collects up to four balls, and shoots them from a turret that aims itself using odometry and AprilTags.

## Documentation

| Document | Read it for |
| --- | --- |
| [Hardware](doc/Hardware.md) | Wiring, device names, servo settings, gear ratios, dimensions |
| [TeleOp](doc/TeleOp.md) | Driver controls, shooting, lights, rumble, position resets |
| [Autonomous](doc/Autonomous.md) | Current autos, building and deploying one, every action |
| [Tuning](doc/Tuning.md) | Pre-match checks, Pedro, flywheel, shot table, what was verified |
| [Field reference](doc/FieldReference.md) | Hive and AprilTag positions |
| [Simulation](simloop/README.md) | Running TeleOp on a laptop |
| [Lessons for the next robot](doc/LessonsLearned.md) | What to reuse and what to avoid |
| [Code map](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/readme.md) | Which class does what |
| [AGENTS.md](AGENTS.md) | Rules for changing the code, for people and AI tools |

## Build

You need Android Studio (or JDK 17 or 21 with the Android SDK), and Node.js 22+ for autos.

```powershell
.\gradlew.bat :TeamCode:testDebugUnitTest :TeamCode:assembleDebug
```

`.\tools\verify-teleop.ps1` runs the unit tests, APK build and lint together. Add `-FullSim` for the simulation tests.

## Put code on the robot

Connect to the robot's Wi-Fi, `10100-RC`, once by hand so Windows remembers it. After that the script switches networks and switches back. The same tasks are in Android Studio's run menu under **Robot**.

| Command | Use it for |
| --- | --- |
| `.\tools\deploy.ps1 -Full` | Autos, new OpModes, libraries, build files, or the first install |
| `.\tools\deploy.ps1` | Quick reload of existing Java files |
| `.\tools\deploy.ps1 -Stay` | The same, staying on the robot's Wi-Fi |
| `.\tools\deploy.ps1 -Return` | Going back to your own Wi-Fi |

- Make sure the robot is clear first; a full install restarts its app.
- Set `BIOBUZZ_ROBOT_WIFI` for a different robot. `-NoWifiSwitch` leaves Wi-Fi alone.
- Quick reload crashes if OnBotJava files or External Libraries are on the hub. Delete them on the Program & Manage page.
- In Claude Code, `/update-robot` runs the checks and the install.

## Folders

| Folder | Contents |
| --- | --- |
| `TeamCode/` | Robot code and its tests |
| `autos/` | Autonomous routines (the source files) |
| `doc/` | Documentation |
| `simloop/` | Laptop simulation setup |
| `scripts/`, `tools/` | Auto deployment, robot deployment, checks, path planner |
| `FtcRobotController/` | FIRST's code; leave it alone |
