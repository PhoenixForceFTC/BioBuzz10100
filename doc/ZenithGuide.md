# Zenith autonomous: the complete guide

The one guide for building, testing and running autonomous routines on BioBuzz 10100 (`V1` branch) with Zenith. It explains what the robot can do, how Zenith turns a drawn route into a Driver Station OpMode, every action and condition, and how to get from an empty file to a match-ready auto.

Written 2026-11-23. It replaces six earlier guides (beginner's guide, create-and-test guide, authoring guide, full-robot guide, test routines, autos and competition day); their old text is in [`doc/archive/`](archive/). Audits and verification records are still separate; see [section 17](#17-related-records).

**Status in one paragraph.** Everything here is checked by software: catalog validation, unit tests, APK packaging, and the 2026-11-23 [parity audit](ZenithParityAudit.md), which compared every action with the Java and the editor's preview. **Nothing added on 2026-11-23 has run on the robot yet**, and the Pedro tuning checks were never recorded. Treat every Zenith auto as unverified until it has passed the [test ladder](#11-test-ladder-desk-to-match) on the real robot.

---

## Contents

1. [The robot and what it can do](#1-the-robot-and-what-it-can-do)
2. [How Zenith works](#2-how-zenith-works)
3. [One-time setup](#3-one-time-setup)
4. [Field coordinates and alliances](#4-field-coordinates-and-alliances)
5. [Build a routine](#5-build-a-routine)
6. [Action reference](#6-action-reference)
7. [Conditions, branches and outcomes](#7-conditions-branches-and-outcomes)
8. [The volley](#8-the-volley)
9. [Recipes and a complete example](#9-recipes-and-a-complete-example)
10. [Check, deploy and install](#10-check-deploy-and-install)
11. [Test ladder: desk to match](#11-test-ladder-desk-to-match)
12. [Telemetry and status lights](#12-telemetry-and-status-lights)
13. [Competition day](#13-competition-day)
14. [Troubleshooting](#14-troubleshooting)
15. [Pedro tuning](#15-pedro-tuning)
16. [Changing the robot side (Java)](#16-changing-the-robot-side-java)
17. [Related records](#17-related-records)

---

## 1. The robot and what it can do

### Hardware

| Mechanism | What it is | Numbers an author needs |
| --- | --- | --- |
| **Drivetrain** | Mecanum, goBILDA 5000 bare motors, 20:80 gears and 30:91 belts to 104 mm wheels (12.13 motor rev per wheel rev). BRAKE at zero power. | Measured top speed 75.2 in/s forward, 58.3 in/s strafe. |
| **Odometry** | goBILDA Pinpoint with two pods and an IMU. Read once per loop. | Must be still during INIT while it calibrates. |
| **Footprint** | 436.877 × 320.700 mm overall (17.200 × 12.626 in), offset fore/aft about the Pinpoint centre: front 251.702 mm up / 357.283 mm deployed, rear 185.175 mm; left and right 160.35 mm each (symmetric since 2026-11-30; the 74.50 mm linear-slide blocker is no longer modelled). Front/rear/left measured 2026-11-29. | The editor checks the depollinator-up envelope; the deployed front is 105.581 mm further out. |
| **Intake + queue** | Intake roller, then a two-motor stage-1 transfer that loads a queue. A sensor confirms "full". | Holds **4** pieces. The robot cannot count; it only knows full / not full. |
| **Gate + feed** | Gate opens and both transfer motors run together (continuous feed, no gate delay), like TeleOp. | A 2.5 s feed empties a full queue (assumed, unmeasured). |
| **Turret** | Yaw turret with encoder, homed at INIT. Carries the Limelight. | −194.4139° to +194.4139° (388.8279° travel from the 108:20 compound 25:122 drive); every bearing is reachable and there is no dead zone. |
| **Hood** | Servo hood, no position sensor (tracking is estimated). | 0–30° of downward travel. |
| **Flywheel** | goBILDA 5203 Yellow Jacket (6000 RPM catalog motor) with 20T:28T belt (0.7142857 flywheel rev per motor rev); reported installed maximum 4700 flywheel RPM at 14.05 V = 6580 motor RPM. Bang-bang + feedforward control with turret correction, same as TeleOp. | 0–4700 output RPM; idle 3000 RPM. |
| **Shot table** | Team-measured 2026-12-17 (24–60 in; the 12 in row is calculated from the 24–36 in line): hood and RPM by range to the hive opening. | Valid from **12 to 60 in**. Outside it the values are extrapolated. |

The exact top-down geometry is carried in `autos/robot.json` under the custom `shooter.robotGeometry` block: the front/rear/left measured extents, the symmetric right extent and deployed front, centre of rotation, both Pinpoint pod positions and `setOffsets`, the turret pivot and home yaw, and the Limelight's pivot-relative mount, height and pitch. `footprint.startIn` and `footprint.centreOfRotationIn` are the fields Zenith itself reads, so its one static box is now the real envelope even though the editor draws a rectangle. Zenith v0.1.2 does not draw the custom block; the in-repo path planner overlays it on the start robot, draws the measured footprint with its dimensions at every path point (a move's end or a route joint) you hover or drag while placing it, and prints it in generated auto headers. That path-point box follows the depollinator: from a deploy step until the next home step it runs out to the measured deployed front (357.283 mm instead of 251.702 mm), so the longer nose is drawn only where the arm is actually out. The planner's separate X/Y *pod settings* are a box-centre-to-tracked-point correction (normally **0**), not the sensor positions. `ZenithPlannerModelTest` and `scripts/zenith-project.test.cjs` keep the block, planner and Java constants in sync.
| **Depollinator** | Servo arm for the flowers. | Home 30°, deployed 135° CW. ~1 s settle (estimate, no sensor). |
| **Linear slide** | Fixed shot blocker, analog feedback. | Must be fully down at INIT. Needs `slide_servo` + `slide_encoder` configured. |
| **Limelight** | Reads raised hive AprilTags to refine the field pose. Mounted upside down (handled in code). | Used at INIT (start-pose refinement, when `BioBuzzRobot.TAG_RELOCALIZATION_ENABLED=true`) and by `relocalize`; periodic checked corrections during the route use the same tags. |
| **Pollen camera** | Camera for the pollen-collection experiment only. | Used by the pollen test routine. |
| **Status lights** | Three lights: intake, shooter, reference. | Same rules in autos as in TeleOp. |

The shot table, for checking a volley's targets on the bench (range measured from the turret pivot, about 51 mm ahead of the chassis centre, to the hive opening; values in between are interpolated):

| Range (in) | 12 | 24 | 36 | 48 | 60 |
| --- | --- | --- | --- | --- | --- |
| RPM | 2650 | 2770 | 2890 | 3040 | 3234 |
| Hood travel (°) | 11.5 | 8 | 4.5 | 2 | 0 |
| Launch angle above horizontal (°) | 3.5 | 7 | 10.5 | 13 | 15 |

### TeleOp controls and their Zenith actions

Every function of the competition TeleOp (`Mecanum TeleOp - Red` / `- Blue`) has an autonomous action, and the actions run TeleOp's own code (`CompetitionShotPipeline`): the same shot table, flywheel control, feed policy and intake rules.

| TeleOp control | What it does | Zenith action(s) |
| --- | --- | --- |
| GP1 sticks | Drive | `path` steps; `driveHold`, `driveStop` |
| GP1 RT (hold) | Auto-aim yaw at your cell on the robot's half (hood/RPM follow automatically with or without RT) | `aim` with `side: NEAREST`; `AUDIENCE` / `FAR` pick a fixed cell |
| GP1 RT + LT | Fire when ready | `volley` (wait for ready, feed, then `after`); `shoot` (feed when ready, no timeout) |
| GP1 A / GP2 RT | Feed now, readiness bypassed | `feedManual`; `volley` with `onTimeout: FIRE` does it after its ready timeout |
| GP2 LT | Gate closed, transfer stopped, collection paused; beats firing | `feedInhibit` / `feedResume` |
| GP1/GP2 RB | Intake **and** stage 1 forward, past a full queue | `intakeForce` |
| GP1/GP2 LB | Reverse intake | `intakeReverse` |
| (automatic) | Intake runs while the queue has room; stage 1 loads until full | `intakeOn` + `loadOn`, or `loadUntilFull` |
| GP1 left / right stick click | Depollinator home / deploy | `depollinatorDeploy` / `depollinatorHome` |
| GP1 B / X or GP2 right / left stick click | Slide (shot blocker) up / down | `slideRaise` / `slideLower`, then `waitSlideSettled` |
| GP2 right stick X | Manual turret yaw | `turretSetYaw`, `turretAdjustYaw`, `turretHold` |
| GP2 D-pad Up / Down | Bounded automatic hood trim (0.5° steps, D-pad Right clears) | `hoodSet`, `hoodAdjust`; trim: `aimTrim` or the volley's `hoodTrimDeg` |
| GP2 B (hold) + D-pad Up / Down | Shot transfer power ±0.1 (0.7 at START, 0.3 to 1.0) | None: autos feed ready shots at the 0.7 default, and load and force-feed (`feedManual`, or a volley fed before READY) at full power |
| GP2 Y / A | Bounded automatic RPM trim (50 RPM steps, D-pad Right clears) | `flywheelSetRpm`, `flywheelSpinUp`; trim: `aimTrim` or `rpmTrim` |
| GP2 D-pad Right | Clear trims | `aimTrim` with all zeros, or `aimOff` |
| GP2 X | Re-home turret (clears trims) | `turretHome`, then `waitTurretReady` |
| GP2 D-pad Left | Corner pose, then Limelight refinement | `setFieldPose` (known pose) and `relocalize` (refine mid-route) |
| Flywheel idle when no calibrated solution | 3000 RPM | `flywheelIdle`, or a volley's `after: IDLE` |
| Status lights | Intake, shooter, reference; red blink on a new fault | Automatic in every auto; `lightsShow` overrides for a while |

**Done automatically by every full-robot auto (no step needed):** flywheel control with TeleOp's controller; start-pose refinement from hive tags during INIT (with `BioBuzzRobot.TAG_RELOCALIZATION_ENABLED=true`; a large disagreement shows **CHECK PLACEMENT** as a warning and keeps the placed start pose); turret homing from INIT; slide zeroing (slide must be down); saving the final pose for the next TeleOp of the same alliance (valid 60 s); stopping every output at the 29 s deadline, on localization loss, STOP or an exception; and homing the turret and depollinator at the end (after the last step or the 29 s deadline the wheels and feed stop, then the OpMode stays alive up to 1 s, never past 29.75 s, while both servos travel home; STOP or a fault skips this).

**Not in autos, on purpose:** rumble, the diagnostics toggle (GP2 Back), and the drive's reversal rate limit. Two deliberate differences from TeleOp: loading is a step you choose (TeleOp always loads), and the flywheel starts off.

### What is on the Driver Station today

Every other autonomous was deleted on 2026-11-23 (recoverable from commit `9394a02`). What is left:

| Driver Station name | Group | What it is |
| --- | --- | --- |
| **00 Raw Forward 13 in (no Pedro)** | Test | `RawForwardAutonomous`: drives straight forward slowly until the pods read 13 in (6 s safety stop). No Pedro, no Zenith; not gated by tuning. |
| **Test: Pollen Navigation (Pedro + Ivy)** | Test (hidden, `@Disabled`) | Camera-guided collection experiment, route archived at `autos/old/pollen-navigation-test.auto.json`, isolated `POLLEN_TEST` profile, local (non-field) coordinates. |
| **Red Upside** | Generated | `autos/red-upside.auto.json`: audience-wall start, preload volley at the own audience cell, then two collections with FAR volleys. |
| **Red Downside** | Generated | `autos/red-downside.auto.json`: far-side start, 3 s wait, preload volley, then one collection with a FAR volley. |
| **Blue Upside** | Generated | `BlueUpsideAutonomous`: runs `red-upside` point-mirrored for blue. |
| **Blue Downside** | Generated | `BlueDownsideAutonomous`: runs `red-downside` point-mirrored for blue. |
| **Red 2.5 Tip** | Generated | `autos/red-2-5-tip.auto.json`: audience-wall start, preload volley, garden collection, far volley, flower1 collection and far volley, flower0 collection and audience volley. |
| **Blue 2.5 Tip** | Generated | `Blue2Point5TipAutonomous`: runs `red-2-5-tip` point-mirrored for blue. |
| **Red 3 Tip** | Generated | `autos/red-3-tip.auto.json`: based on Red 2.5 Tip, with an extra collection run and a final audience volley after it (2026-12-19). |
| **Blue 3 Tip** | Generated | `Blue3TipAutonomous`: runs `red-3-tip` point-mirrored for blue. |
| **Red 2 Stable Tip** | Generated | `autos/red-2-stable-tip.auto.json`: based on Red 2.5 Tip, but the flower0 collection returns to the far side for a final far volley (2026-12-19). |
| **Blue 2 Stable Tip** | Generated | `Blue2StableTipAutonomous`: runs `red-2-stable-tip` point-mirrored for blue. |
| **Red 2 Triple** | Generated | `autos/red2-triple.auto.json`: based on Red 2.5 Tip, with the last volley fired at the far side (2026-12-19). |
| **Blue 2 Triple** | Generated | `Blue2TripleAutonomous`: runs `red2-triple` point-mirrored for blue. |

The blue entries have no route file of their own: edit the red file and both alliances change. Every `volley`, `aim` or `selectTarget` in the red files must use `frame: AUTHORED` (a new step defaults to `FIELD`, which would aim blue at the wrong cell). Earlier routines are archived in `autos/old/` and are not deployed. None of the blue mirrors has been run on the robot.

---

## 2. How Zenith works

An auto on this robot is **not** hand-written Java. It is a JSON file in `autos/` that you draw in the **Zenith** editor:

```
Zenith editor ──save──► autos/my-auto.auto.json ──npm run zenith:deploy──► generated OpMode + APK assets
                                                                                   │
Driver Station ◄──select & run── Robot Controller app ◄──build & full install─────┘
```

| Piece | Role |
| --- | --- |
| **Zenith editor** | Draw start pose and paths, add actions in order, preview timing and game pieces. |
| **Pedro Pathing** | Follows the paths using Pinpoint odometry and the measured Foresight tuning. |
| **Ivy** | Command scheduler: runs steps in sequence, in parallel, with branches and waits. |
| **`AutonomousCommands.java`** | Defines every action; each one calls the same subsystem code TeleOp uses. |
| **`BioBuzzRobot.java`** | Connects Zenith's runtime to the robot's hardware. |
| **`autos/robot.json`** | The catalog the editor shows: action names, parameters, units, limits, plus the robot's size and drive numbers. |

### Files

| Path | What it is | Edit it? |
| --- | --- | --- |
| `zenith.json` | Project link: tells the editor where everything is. | No |
| `autos/*.auto.json` | Your routines. **The only source of truth.** | Yes, through the editor |
| `autos/robot.json` | Command catalog and robot model. | Only with a matching Java change (section 16) |
| `autos/field/biobuzz.field.json` | BIOBUZZ field model (from Zenith v0.1.2, MIT). | No |
| `autos/waypoints.json` | Named waypoints. | Through the editor |
| `TeamCode/src/main/assets/autos/` | Copies inside the APK, written by `zenith:deploy`. | **Never by hand** |
| `TeamCode/.../zenith/generated/` | One OpMode stub per routine, written by `zenith:deploy`. | **Never by hand** |

### Pinned versions

Runtime Zenith `v0.1.2`, CLI `0.1.2` (npm, locked), Ivy `1.1.1`, Pedro `3.0.0-20260828.185437-17`. This is Zenith's own tested set. Never bump one alone.

---

## 3. One-time setup

1. **Git** with access to `PhoenixForceFTC/BioBuzz10100`, **Android Studio** (Narwhal 3 Feature Drop or newer, with the SDK it asks for), JDK 17, and **Node.js 22+**.
2. Clone and install:

   ```powershell
   git clone https://github.com/PhoenixForceFTC/BioBuzz10100.git
   ```

   ```powershell
   cd BioBuzz10100; git checkout V1; npm ci --ignore-scripts
   ```

3. **The editor.** Windows: the **Zenith v0.1.2** desktop app from the [release page](https://github.com/Horizon-36596/zenith/releases/tag/v0.1.2) (`Zenith-Setup-0.1.2.exe` or the portable one). Use v0.1.2 exactly. Mac/Linux: the web editor at <https://zenith.horizon36596.org> in **Chrome or Edge** (needed to open a local folder); it has no deploy, high-fidelity sim or commit buttons, so use the terminal for those.
4. Open the repo folder in Android Studio and let Gradle sync.
5. Check everything works **before** you change anything:

   ```powershell
   npm run zenith:validate
   ```

   ```powershell
   .\gradlew.bat :TeamCode:testDebugUnitTest
   ```

6. Join the robot's Wi-Fi (`10100-RC`) once by hand so Windows remembers it. The deploy script switches networks for you after that.
7. In the editor, **Open folder** → the repo root (the folder with `zenith.json`). The catalog should list **52 commands and 28 conditions**. Fewer means an old catalog: reopen the project. Reopen it any time `autos/robot.json` changes.
8. **The measured robot is already integrated (updated 2026-11-30).** The editor reads one `footprint.startIn` and one `centreOfRotationIn` from `autos/robot.json`; together they encode the real envelope — asymmetric fore/aft, symmetric left/right since 2026-11-30 — so every start and path check in the GUI is measured against the current robot even though the editor draws one rectangle. When you author a routine, place the **Pinpoint point**, not the middle of the box: against the audience wall facing +Y use y = −64.71 (rear 7.290 in), and against either side wall use 6.313 in (left and right are equal). Reopen the project after a geometry change. The deployed depollinator's extra 4.157 in is planner-only; see section 6.

---

## 4. Field coordinates and alliances

- **Inches, from the centre of the field.** The field runs about −72 to +72 in both directions.
- **+X** points to the audience's right (toward the blue wall); **+Y** points away from the audience.
- **Headings** are radians, counter-clockwise from +X: 0 faces audience-right, π/2 (1.571) faces away from the audience, π (3.142) faces audience-left, −π/2 faces the audience.
- Turret yaw, hood travel and RPM are robot-local and never mirror.

**Author routines for Red.** BIOBUZZ is point-symmetric: a Blue version runs the same file mirrored, every point (x, y) → (−x, −y) and heading + 180°. A Blue version is a small hand-written wrapper that runs the red file with `BioBuzzRobot(TurretSubsystem.Alliance.BLUE)`; at most one mirror wrapper per routine (team validation refuses a second, or a same-alliance one).

For shooting on both alliances from one file, use `frame: AUTHORED` on `aim`, `volley` and `selectTarget`: `AUDIENCE` and `FAR` then swap on Blue so the robot shoots at the cell you meant when you drew it. `side: NEAREST` (TeleOp RT's rule) ignores the frame.

**Start poses must be legal:** the robot must touch a wall, and the editor checks that with the measured box. A robot facing +Y with its back on the audience wall has its **Pinpoint centre at y = −64.71** (−72 + 7.290 in rear extent). Against either side wall, the centre is 6.313 in from it (left and right extents are equal since 2026-11-30); the old −64.2 came from the retired centred 15.591 in box. Measure start poses on a real field and write how in the pose's `provenance` note; unmeasured poses show "SET FROM EDITOR", which is fine for drafts.

---

## 5. Build a routine

### Editor layout

Field in the middle, step list and timeline on the left, the inspector (every setting of the selected step) on the right, **Problems** under the field. Tools: **V** select, **P** add path, **M** marker, **H** heading, **U** measure, **S** snap, **C** add command. **Insert** adds a step after the selected one. **Space** plays the routine.

### Create, name, rename

1. **New auto**, then **Ctrl+S**. It is saved as `autos/new-auto.auto.json`.
2. Rename it: the file name is lowercase kebab-case and the JSON `name` must equal the file stem (`red-practice-volley.auto.json` → `"name": "red-practice-volley"`). `title` is what the Driver Station shows. The editor has no rename button: change the file, `name` and `title` together, then reopen.
3. Set `alliance` (RED) and the start pose. A new file uses the full-robot hardware profile.
4. To delete a routine, delete its file in `autos/` and run `npm run zenith:deploy`; deployment removes its generated OpMode and assets.

### Anatomy

Every routine has `name`, `title`, `alliance`, a `start` pose (with `holds`, for example `{"pollen": 4}` preloaded) and a list of `steps` that run top to bottom:

| Step kind | Use it for |
| --- | --- |
| **path** | Drive a line or Bézier curve. Heading mode `tangent`, `tangentReversed`, `constant`, `linear` or `facePoint`. `speedFraction` (default 1.0) and a `timeoutS`. Can carry **markers** that fire an action partway along. |
| **command** | Run one action (section 6). |
| **wait** | Wait for seconds, or `until` a named condition (with a `timeoutS`, required). |
| **parallel** | Run steps at the same time. Mode `all` (wait for all), `race` (first to finish) or `deadline`. |
| **sequence** | Group steps in order, usually inside a parallel or branch. |
| **branch** | Do `then` or `else` depending on a condition. |
| **transfer** | Planner-only bookkeeping for the preview (moves pieces in the ledger); never commands hardware. |

### The rules that prevent most problems

1. **Every `path`, blocking `command` and `wait` gets a `timeoutS`.** Groups (`sequence`, `parallel`, `branch`) cannot have one; bound the steps inside. Give actions headroom: an outer timeout shorter than an action's own bound reports `CANCELLED`, not `TIMEOUT`.
2. **One writer per channel.** Channels: `drive`, `intake`, `transfer`, `gate`, `depollinator`, `turretYaw`, `hood`, `flywheel`, `pollenCamera`, `limelight`, `slide`, `lights`. Never put two steps that use the same channel in one parallel group (for example `volley` with `flywheelSetRpm`). Never put a drive-owning action (`driveHold`, `setFieldPose`, `relocalize`) on a path marker.
3. **29 s total.** The routine, wheels and feed stop at 29 s; only the turret and depollinator keep moving, to home, until 29.75 s at the latest. Read the `TIME_BUDGET` line and count waits and volleys at their full timeouts.
4. **End with `stopAll`.** It does **not** end the routine: later steps can turn outputs back on, so put remaining scoring work inside a success branch.
5. **Read `commandFailed` right after the action it describes** (section 7).
6. **Shoot from 12–60 in** from the hive opening. `AutoVolleyRangeTest` fails the build for a `volley` or `shoot` outside that range, unless the title contains **DRAFT** or **EXAMPLE**. Remove that word once the route is measured.
7. **Keep 2 in or more off a wall before turning in place**, or the robot's corner swings into it (`PERIMETER`). A path driven mostly sideways triggers `STRAFE_FRACTION`; drive it nose- or tail-first with `tangent` / `tangentReversed`.

---

## 6. Action reference

Parameters, defaults and limits are also shown in the editor's inspector. "Latched" means the action finishes instantly but its effect stays until replaced. Durations are positive seconds up to 28.

### Intake and loading

| Action | Parameters | Behavior |
| --- | --- | --- |
| `intakeOn` | | Latched. TeleOp's automatic collection: stops at a confirmed full queue, restarts when not full, pauses while a feed runs or inhibit is on. |
| `intakeOff` | | Latched stop. |
| `intakeReverse` | | Latched. TeleOp LB: reverse the intake only, pause stage-1 loading (allowed on a full queue). |
| `intakeSet` | `power` | Latched. Positive = automatic collection at that power; negative = reverse. |
| `intakeRun` | `power`, `seconds` | Bounded run, stops at the end. |
| `intakeForce` | | TeleOp RB: intake and stage 1 forward **past** a full queue. Stays on until the next intake step or `stopAll`, so always follow it with one. |
| `loadOn` / `loadOff` | | Stage-1 loading on/off. Loads only with room; pauses during a feed, gate-only opening, reverse or inhibit. |
| `transferStop` | | Stops the transfer and turns loading off until the next `loadOn`. |
| `loadUntilFull` | `seconds` | Owns intake and transfer until the queue is confirmed full (sensor HIGH for 0.5 s) or time runs out, then stops both. |

### Feeding and gate

| Action | Parameters | Behavior |
| --- | --- | --- |
| `feedManual` | `seconds` | TeleOp GP1 A: gate and transfer start together and feed for `seconds`, **readiness bypassed**. Inhibit still wins. |
| `feedStop` | | Stop feeding, keep aim and spin. Loading off until `loadOn`. |
| `gateOpen` | `seconds` | Gate only, transfer stays stopped. Does not authorize firing. |
| `gateClose` | | Close; clears feed requests. Loading off until `loadOn`. |
| `feedInhibit` | | TeleOp GP2 LT, latched: gate closed, transfer stopped, collection paused (`intakeForce` still runs the intake). |
| `feedResume` | | Clears inhibit without feeding. Stage-1 loading stays off until `loadOn` (unlike releasing LT). |

### Aiming and shooting

| Action | Parameters | Behavior |
| --- | --- | --- |
| `aim` | `side` (AUDIENCE), `frame` (FIELD), `spin` (true) | Latch the target cell and turn on automatic yaw, hood and RPM. Instant; use it before a path to pre-aim. Aims from odometry (no tag needed). Without a calibrated solution the flywheel holds the last manual RPM, or 3000. `spin: false` aims without spinning. |
| `selectTarget` | `side`, `frame` | Change the target cell; readiness re-qualifies. |
| `aimOff` | | Hold yaw and hood, stop feed and spin, clear trims. |
| `aimTrim` | `yawTrimDeg` ±10, `hoodTrimDeg` ±5, `rpmTrim` ±500 | TeleOp's GP2 trims for `aim` / `shoot`. All zeros = GP2 D-pad Right. |
| `volley` | see [section 8](#8-the-volley) | The full TeleOp RT + LT shot, with ready timeout and fallback. **Use this for shooting.** |
| `shoot` | `seconds` | Feed when ready, for `seconds`. No ready timeout and no fallback; keeps aim afterward. |
| `prepareShotPreset` / `shootPreset` | `preset`, `seconds` | Fixed setpoints. Only `diagnostic-example` exists and it is unmeasured: it never feeds automatically. |

`side` is `AUDIENCE`, `FAR` or `NEAREST` (your cell on the robot's half, re-chosen as the robot crosses the midline). `frame` is `FIELD` or `AUTHORED` (section 4).

### Turret, hood and flywheel (manual)

| Action | Parameters | Behavior |
| --- | --- | --- |
| `turretHome` | `timeoutSeconds` (5) | TeleOp GP2 X: re-home; clears trims. Success, timeout or fault. |
| `turretSetYaw` / `turretAdjustYaw` | `yawDeg` / `deltaDeg` | Set or nudge yaw (−194.4139° to +194.4139°, CCW from right-facing home). |
| `turretHold` | | Hold the measured yaw. |
| `waitTurretReady` | `timeoutSeconds` (5) | Wait until homed and within 3°. |
| `hoodSet` / `hoodAdjust` / `hoodHome` | `travelDeg` / `deltaDeg` | Hood setpoint (0–30° of travel). |
| `waitHoodReady` | `timeoutSeconds` (5) | Wait for estimated hood travel. |
| `flywheelSetRpm` | `rpm` | Set RPM (0–4700 flywheel output RPM; 6580 motor RPM at 14.05 V), instant. |
| `flywheelSpinUp` | `rpm`, `timeoutSeconds` (5) | Set and wait for speed. Timeout stops it. Never feeds. |
| `flywheelIdle` | | TeleOp's 3000 RPM idle. |
| `flywheelStop` | | Stop the flywheel (a stop persists while aim keeps tracking). |

Manual yaw, hood or RPM replaces automatic control for that channel only.

### Drive and pose

| Action | Parameters | Behavior |
| --- | --- | --- |
| `driveHold` | `xIn`, `yIn`, `headingRad`, `seconds` | Pedro holds a pose for `seconds`. |
| `driveStop` | | Stop the drive now. |
| `setFieldPose` | `xIn`, `yIn`, `headingRad` | Write a known pose (for example squared against a wall). Stops following and feeding; readiness must re-qualify. |
| `relocalize` | `timeoutSeconds` (3) | Mid-route refinement: stops the drive, the turret points the Limelight at the raised cell on the robot's half, and 5 consistent tag frames correct the pose once (`SUCCESS`, up to 6 in). Otherwise `TIMEOUT` and the pose is kept. Robot must be still: never on a marker. The next `aim` / `volley` re-latches aiming. |

### Other mechanisms

| Action | Parameters | Behavior |
| --- | --- | --- |
| `depollinatorDeploy` / `depollinatorHome` | | Command posture. Settle ~1 s (estimate); wait on `depollinatorSettledEstimated`. |
| `slideRaise` / `slideLower` | | Slide fully up / down. |
| `waitSlideSettled` | `timeoutSeconds` (5) | `SUCCESS` at the end, `FAULT` on a stall or wrong-way move, `TIMEOUT` otherwise. A new slide step retries. |
| `lightsShow` | `color`, `seconds` | One color on all three lights, then TeleOp's light rules return. Good for checkpoints during testing. |
| `limelightSetPipeline` | `pipeline` (0) | Only pipeline 0 is configured. |
| `collectPollen` | `seconds` (28) | Camera-guided search and pickup (pollen experiment). |
| `pollenVisionEnable` / `pollenVisionDisable` | | Turn the pollen camera's processing on/off. |
| `stopAll` | | Stop every output; keeps turret home and posture. Resumable. |

Invalid arguments, unknown names and actions the hardware profile does not have all fail at **INIT**, even inside branches that would not run. A routine using the slide or `relocalize` is refused at INIT if the slide or Limelight is not configured.

---

## 7. Conditions, branches and outcomes

Use these in `wait` (`until`) and `branch` (`condition`). They are cached named booleans.

| Group | Conditions | Notes |
| --- | --- | --- |
| Queue | `queueFull`, `queueSensorHigh`, `loadingActive`, `feedingActive` | `queueFull` = sensor HIGH for 0.5 s. Nothing counts balls. |
| Gate | `gateFeedDelayElapsed`, `feedInhibited` | The gate delay does not authorize shooting. |
| Drive | `localizationReady`, `driveIdle` | `driveIdle` is Pedro IDLE; holding an endpoint is not idle, so it is not "path arrived". |
| Shooting | `turretHomed`, `turretAtTarget`, `hoodTrackingEstimated`, `flywheelAtSpeed`, `aimReady`, `shotReady` | `shotReady` = all of yaw, hood and RPM ready with valid calibration. |
| Cameras | `pollenVisible`, `pollenCameraReady`, `limelightFresh`, `selectedGoalTagVisible` | A visible tag alone never authorizes feeding. |
| Depollinator | `depollinatorDeployedCommanded`, `depollinatorHomeCommanded`, `depollinatorSettledEstimated` | Commanded posture and elapsed time, not sensors. |
| Slide / pose | `slideUp`, `slideDown`, `slideFault`, `relocalized` | `relocalized` = a tag refinement wrote the pose (INIT or `relocalize`). |
| Flow | `commandFailed`, `commandSucceeded`, `matchTimeLow` | `matchTimeLow` turns true with 5 s left. |

**Outcomes.** Every bounded action ends with one of `SUCCESS`, `TIMEOUT`, `INHIBITED`, `FAULT` or `CANCELLED`, shown on the Driver Station as *Last bounded action*. `commandFailed` is true for anything but `SUCCESS`; `commandSucceeded` is its opposite (false before any result). The result survives later instant steps and plain waits, but the next bounded action replaces it, so branch right after the action you care about. In a parallel group it is the *last* result to finish, not a summary; check specific conditions after parallel preparation. Native paths do not set it.

**Preview tip:** the editor cannot read most conditions, so it always shows a branch's **then** side. Put the path you expect to happen in `then`, which usually means branching on `commandSucceeded` rather than `commandFailed`.

---

## 8. The volley

`volley` is the autonomous version of TeleOp's **RT + LT** with the **GP1 A** fallback, and the same procedure as the path planner's Volley step:

1. Latch the target cell and turn on automatic yaw, hood and RPM from the shot table. If `aim` already latched the same side, that pre-aim is kept.
2. Wait up to `readyTimeoutSeconds` for turret, hood and RPM to be ready and stable for 0.05 s.
3. Feed continuously for `seconds` (gate and both transfer motors together).
4. If not ready in time: `FIRE` feeds anyway **only if the turret is homed**; `SKIP` feeds nothing.
5. Apply `after`, then end.

| Parameter | Default | Range | Meaning |
| --- | --- | --- | --- |
| `side` | `AUDIENCE` | `AUDIENCE`, `FAR`, `NEAREST` | Cell to shoot at. |
| `frame` | `FIELD` | `FIELD`, `AUTHORED` | `AUTHORED` mirrors the side on Blue. Use it in match routines. |
| `seconds` | 2.5 | 0.001–28 | Feed time once feeding starts. Time, never a ball count. |
| `readyTimeoutSeconds` | 3 | 0–28 | Longest wait for readiness. |
| `onTimeout` | `FIRE` | `FIRE`, `SKIP` | `FIRE` in matches; `SKIP` while testing aim or where an unready shot is worse than none. |
| `after` | `KEEP` | `KEEP`, `IDLE`, `OFF` | Keep aim + spin; idle at 3000 RPM with yaw held; or stop the flywheel. |
| `yawTrimDeg` / `hoodTrimDeg` / `rpmTrim` | 0 | ±10° / ±5° / ±500 | TeleOp's GP2 trims, held until the next volley or `aimOff`. |
| `latestStartS` | 0 (auto) | 0–29 | Match second after which the gate will not open. 0 = 29 − `seconds`, so a late volley is skipped instead of cut off mid-feed. A feed already running is never cut. |

Set the step's `timeoutS` to at least `readyTimeoutSeconds + seconds` plus a margin (for example 5.6 for 3 + 2.5); the editor's `TIMEOUT_TIGHT` warning catches this.

| Outcome (reason) | Meaning |
| --- | --- |
| `SUCCESS` ("Volley fed N s") | Became ready by itself and fed. |
| `TIMEOUT` ("Fed before READY ... readiness bypassed") | `FIRE` fed after the ready timeout. Balls left, unready. |
| `TIMEOUT` ("SKIPPED: not ready in time" / "turret not homed") | Nothing fed: `SKIP`, or `FIRE` with an un-homed turret. |
| `TIMEOUT` ("SKIPPED: too late") | The `latestStartS` guard. Nothing fed. |
| `INHIBITED` | `feedInhibit` was on. Inhibit always wins, even over `FIRE`. |
| `CANCELLED` | Interrupted by an outer timeout, a race group or STOP. |

---

## 9. Recipes and a complete example

**Shoot like TeleOp.** Pre-aim before the path so the turret and flywheel are ready on arrival, then volley:

```json
{ "id": "preAim", "kind": "command", "name": "aim", "args": { "side": "NEAREST", "spin": true } },
{ "id": "toShot", "kind": "path", "timeoutS": 3, "...": "segments, heading" },
{ "id": "volley1", "kind": "command", "name": "volley", "timeoutS": 5,
  "args": { "side": "NEAREST", "seconds": 2.5, "readyTimeoutSeconds": 2, "onTimeout": "FIRE", "after": "IDLE" } }
```

**Trim a shot.** Only after the start pose and odometry are right: `{ "name": "aimTrim", "args": { "yawTrimDeg": 2, "hoodTrimDeg": -1, "rpmTrim": 50 } }` before `aim` / `shoot`, or the same three numbers on a `volley`.

**Collect while driving, then top off.** `loadUntilFull` beside the path in a `parallel` (mode `all`), then a short `intakeForce` to push the last piece past full, then `intakeOff`:

```json
{ "id": "collect", "kind": "parallel", "mode": "all", "steps": [
  { "id": "load", "kind": "command", "name": "loadUntilFull", "args": { "seconds": 5 }, "timeoutS": 5.5 },
  { "id": "toPollen", "kind": "path", "timeoutS": 5, "...": "segments, heading",
    "expect": { "collectFrom": "gardenRed", "count": 3 } } ] },
{ "id": "topOff", "kind": "command", "name": "intakeForce" },
{ "id": "topOffTime", "kind": "wait", "seconds": 0.5 },
{ "id": "collectOff", "kind": "command", "name": "intakeOff" }
```

Simpler alternative: `intakeOn` + `loadOn` before the path, optionally end the path on `queueFull`, then `intakeOff`. A marker may switch the intake or depollinator partway along a path.

**Shot blocker (slide).**

```json
{ "id": "blockerUp", "kind": "command", "name": "slideRaise" },
{ "id": "waitBlockerUp", "kind": "command", "name": "waitSlideSettled", "args": { "timeoutSeconds": 2 }, "timeoutS": 2.5 },
{ "id": "blockerCheck", "kind": "branch", "condition": "commandFailed",
  "then": [ { "id": "blockerProblem", "kind": "command", "name": "lightsShow", "args": { "color": "RED", "seconds": 2 } } ],
  "else": [] }
```

**Fix the pose mid-route.** Stop where a raised hive cell is in view: `{ "id": "fixPose", "kind": "command", "name": "relocalize", "args": { "timeoutSeconds": 1.5 }, "timeoutS": 2 }`. If you know the exact pose (squared against a wall), `setFieldPose` first.

**Manual shot (no auto-aim).** `turretHome` → branch on `commandFailed` (`stopAll` in `then`) → `turretSetYaw`, `hoodSet`, `flywheelSpinUp` → `feedManual`.

**Depollinator.** `depollinatorDeploy`, then a `wait` until `depollinatorSettledEstimated` (with `timeoutS`), then `depollinatorHome` after. The deployed arm reaches 357.283 mm ahead of the Pinpoint centre (542.458 mm / 21.357 in overall), 105.581 mm beyond the editor's depollinator-up box. Deploy only after leaving the wall, and keep that extra front clearance from walls and flower feet; the in-repo path planner draws it as a dashed overlay.

**Safe failure path.** After a bounded action, branch: success → carry on scoring; failure → `stopAll` and park.

### A complete example

This red routine uses every function family. **Its poses are placeholders.** Save it as `autos/full-robot-example.auto.json`, open it, drag every pose to where the robot really goes, then rename the file, `name` and `title` together. Keep **DRAFT** in the title until the poses are measured. It validates with 0 errors, is estimated at 21.9 s (26.4 s if both bounded waits run their full timeouts), and its preview reads: 4 preloaded pollen launched by `volley1`, 3 collected in the garden, 3 launched by `volley2` from the north side.

```json
{
  "$schema": "https://libraries.horizon36596.org/zenith/schema/v1/auto.json",
  "formatVersion": 4,
  "name": "full-robot-example",
  "title": "DRAFT Full Robot Example",
  "description": "Every TeleOp function in one red routine. Poses are placeholders, not a measured match route.",
  "robot": "autos/robot.json",
  "field": "autos/field/biobuzz.field.json",
  "alliance": "RED",
  "start": {
    "pose": { "xIn": -13, "yIn": -64.2, "headingRad": 1.5708,
              "provenance": "SET FROM EDITOR: placeholder, back against the audience wall" },
    "holds": { "pollen": 4 }
  },
  "steps": [
    { "id": "readyLight", "kind": "command", "name": "lightsShow", "args": { "color": "WHITE", "seconds": 0.5 } },
    { "id": "preAim", "kind": "command", "name": "aim", "args": { "side": "NEAREST", "spin": true } },
    { "id": "toShot1", "kind": "path", "timeoutS": 3, "speedFraction": 0.6,
      "segments": [ { "kind": "line", "from": "current", "to": { "xIn": -12, "yIn": -40 } } ],
      "heading": { "mode": "constant", "headingRad": 1.5708 } },
    { "id": "volley1", "kind": "command", "name": "volley", "timeoutS": 5,
      "args": { "side": "NEAREST", "seconds": 2.5, "readyTimeoutSeconds": 2, "onTimeout": "FIRE", "after": "IDLE" } },
    { "id": "volley1Result", "kind": "branch", "condition": "commandSucceeded",
      "then": [ { "id": "volley1Ok", "kind": "command", "name": "lightsShow", "args": { "color": "GREEN", "seconds": 1 } } ],
      "else": [ { "id": "volley1Late", "kind": "command", "name": "lightsShow", "args": { "color": "ORANGE", "seconds": 1 } } ] },
    { "id": "collect", "kind": "parallel", "mode": "all", "steps": [
      { "id": "loadUntilFull1", "kind": "command", "name": "loadUntilFull", "args": { "seconds": 5 }, "timeoutS": 5.5 },
      { "id": "toGarden", "kind": "path", "timeoutS": 5, "speedFraction": 0.5,
        "segments": [
          { "kind": "line", "from": "current", "to": { "xIn": -40, "yIn": -60 } },
          { "kind": "line", "from": { "xIn": -40, "yIn": -60 }, "to": { "xIn": -56, "yIn": -60 } } ],
        "heading": { "mode": "constant", "headingRad": 3.1416 },
        "expect": { "collectFrom": "gardenRed", "count": 3 } } ] },
    { "id": "topOff", "kind": "command", "name": "intakeForce" },
    { "id": "topOffTime", "kind": "wait", "seconds": 0.5 },
    { "id": "collectOff", "kind": "command", "name": "intakeOff" },
    { "id": "toShot2", "kind": "path", "timeoutS": 7, "speedFraction": 0.6,
      "segments": [
        { "kind": "line", "from": "current", "to": { "xIn": -44, "yIn": -36 } },
        { "kind": "line", "from": { "xIn": -44, "yIn": -36 }, "to": { "xIn": -44, "yIn": 30 } },
        { "kind": "line", "from": { "xIn": -44, "yIn": 30 }, "to": { "xIn": -12, "yIn": 40 } } ],
      "heading": { "mode": "tangent" } },
    { "id": "fixPose", "kind": "command", "name": "relocalize", "args": { "timeoutSeconds": 1.5 }, "timeoutS": 2 },
    { "id": "volley2", "kind": "command", "name": "volley", "timeoutS": 5,
      "args": { "side": "NEAREST", "seconds": 2.5, "readyTimeoutSeconds": 2, "onTimeout": "FIRE", "after": "OFF" },
      "expect": { "count": 3 } },
    { "id": "blockerUp", "kind": "command", "name": "slideRaise" },
    { "id": "waitBlockerUp", "kind": "command", "name": "waitSlideSettled", "args": { "timeoutSeconds": 2 }, "timeoutS": 2.5 },
    { "id": "end", "kind": "command", "name": "stopAll" }
  ]
}
```

### What the editor's preview counts

The editor's ledger (pieces held, launched, scored, hive tips) and its CAPACITY, EMPTY_SHOT, LEGAL_APPROACH and TURRET_RANGE checks run on a model, because the robot cannot count balls. The robot ignores every `expect`.

| Robot action | The preview assumes | Override on the step |
| --- | --- | --- |
| `volley`, `shoot`, `feedManual` | Launches what the robot holds (up to 4) into your raised cell; always the success path. | `"expect": {"count": N}`; `{"count": 0}` for a shot that cannot score |
| `shootPreset`, `gateOpen` | Launch nothing. | as above |
| Intake actions, `loadUntilFull`, `collectPollen` | Collect nothing. | `"expect": {"collectFrom": "gardenRed", "count": N}` (or `flower1`, ...), capped at 4 |
| Reverse intake | Ejects nothing. | a planner-only `transfer` step to the floor |
| Hive tips | Only from launched pollen (3 tip the staged cell). | `expect.tip` |
| `branch` on `queueFull` / `queueSensorHigh` | True when the ledger holds 4. | |
| `branch` on anything else | The **then** side. A condition `wait` the sim cannot read runs to its `timeoutS`. | put the expected path in `then` |

Print the ledger without the editor: `npm run zenith:ledger`. Validation warns `BRANCH_ASSUMED` and `COLLECT_UNDECLARED` (intake runs but no `expect` says what it collects). The turret now covers the full circle, so there is no blind-spot warning.

---

## 10. Check, deploy and install

Saving in the editor changes nothing on the robot. The chain is **save → validate → deploy → build → full install**. From the repo root:

```powershell
npm run zenith:validate
```

```powershell
npm run zenith:deploy -- --dry-run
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

| Command | What it checks | Pass |
| --- | --- | --- |
| `zenith:validate` | Every action name, argument, range, enum, channel, hardware profile, file stem and step ID, against `AutonomousCommands.java`. | `0 Zenith error(s)`. The `REGISTRY` info lines (one per command) and the pollen field's "names no season plugin" notice are known noise. |
| `zenith:deploy` | Writes APK assets and one OpMode per routine; removes outputs of deleted routines. Keeps the pollen test's hand-written wrapper. | Check the dry-run list first. |
| `zenith:check` | Everything generated is fresh. | 0 writes, 0 removals. |
| Gradle | Unit tests (including the shot-range and Pedro-parity tests) and the APK. | BUILD SUCCESSFUL. |
| `check-zenith-apk.ps1` | Packaged assets match `deployment-manifest.json`. | No mismatch. |

**Waivers.** If the team deliberately keeps a finding (for example a routine that ends with a 1 s wait but is still over the time budget), list it in `autos/routines.json` under `waivers` as routine name, then finding code, then a reason string. `npm run zenith:validate` and `npm run zenith:deploy` print the finding as waived and do not count it as an error. The pinned Zenith CLI and the editor still show the original finding. Current waivers: `TIME_BUDGET` on `red-2-5-tip` and `red-3-tip`; `LEGAL_APPROACH` and `TIME_BUDGET` on `red-2-stable-tip` and `red2-triple`.

**Do not use the editor's own Deploy button.** It runs a different generator and can create a duplicate pollen wrapper that `zenith:check` rejects.

**Install.** Auto files are APK assets, so they always need a **full install**; Sloth hot reload is Java-only. On Windows, join nothing by hand, just run:

```powershell
.\tools\deploy.ps1 -Full
```

or the **Robot - Full Install** run configuration in Android Studio. It builds, joins `10100-RC`, installs, launches the app and rejoins your network. In Claude Code, `/update-robot` runs the whole preflight and install. On a Mac (untested on a real Control Hub): join the Hub's Wi-Fi, `adb connect 192.168.43.1:5555`, `./gradlew :TeamCode:installDebug`, then start the Robot Controller app.

The routine appears in the Driver Station's **Generated** group under its `title`. **Commit the `.auto.json` together with everything `zenith:deploy` changed.** CI (`.github/workflows/ci.yml`) runs the three Zenith commands, the unit tests and the APK build on every pull request.

---

## 11. Test ladder: desk to match

Move up one rung at a time. If a rung fails, go back down. A pass on one rung says nothing about the next.

**Rung 0: robot prerequisites.** `PedroConfiguration.TUNING_VERIFIED` must be `true` or every Pedro/Zenith auto refuses to START (it has been `true` since 2026-11-21, on the team's instruction, without recorded checks; section 15). Run the Test OpModes for each mechanism the routine uses: **Test: Pedro Drive**, **Test: Pinpoint Odometry Only**, **Test: Turret**, **Test: Auto Aim**, **Test: Intake + Index + Shooter**, **Test: Gate Only**, **Test: Depollinator Only**. Measure start poses and shooting spots on a real field.

**Rung 1: in the editor.** No errors in **Problems**; decide on purpose about each warning (`TIMEOUT_TIGHT`, `STRAFE_FRACTION`, `TIME_BUDGET`, `START_ILLEGAL`, `PERIMETER`). Play it: **Ideal** follows the plan, **Instant sim** shows overshoot from a follower model. Times are estimates: acceleration (40 in/s²) and turn speed (3 rad/s) in `robot.json` are unmeasured. The high-fidelity sim is not configured for this repo. Does the total fit 29 s with every wait at its full timeout?

**Rung 2: validate and unit-test.** `npm run zenith:validate` and the unit tests pass. For a new routine, it is worth running the real command code against fake hardware:

1. Copy the routine into `TeamCode/src/test/resources/zenith/` (never `autos/`, so it is not deployed).
2. In `AutonomousIntegrationTest.java`, copy `teleOpFunctionRoutineRunsThroughNativeBuilderAndStops` (or the volley one, `actualVolleyRoutineRunsThroughNativeBuilderBranchesOnItsOutcomeAndStops`), change the file name and the assertions.
3. Run:

   ```powershell
   .\gradlew.bat :TeamCode:testDebugUnitTest --tests "org.firstinspires.ftc.teamcode.AutonomousIntegrationTest"
   ```

Fixtures there to copy from: `teleop-functions-check.auto.json` (lights, forced intake, slide, trims, NEAREST aim, idle), `volley-check.auto.json`, `curves-and-actions.auto.json`. Fake hardware has no chassis physics, flywheel dynamics, ball flow or Limelight, so a routine with `relocalize` fails at INIT there: test that one on the robot.

**Rung 3: INIT only.** Select the auto, INIT, do not START. Robot still. Check: *Routine / profile* `FULL_ROBOT`; Pinpoint READY; turret homing; *Start relocalization* (REFINED is best; **CHECK PLACEMENT** means the robot is not where the file says, so re-place it); the slide line (*NOT CONFIGURED* means slide steps were refused); Pedro tuning VERIFIED. The third light turns GREEN with a homed turret and a fresh pose (start pose or tag refinement), ORANGE without a fresh field pose.

**Rung 4: wheels off the floor.** Robot on blocks, START, watch each mechanism: intake, turret aim, flywheel spin-up, gate and transfer during a volley, depollinator, slide. Paths do not move the robot and end on their timeouts. Use `onTimeout: SKIP` and no balls if you don't want anything launched.

**Rung 5: on the floor, slow.** Cleared area (mind the deployed depollinator), every `speedFraction` around 0.3, someone holding STOP. Check the shape and the stopping points. Raise speeds step by step once the route is right.

**Rung 6: real speed, real pieces.** Check shots land. If they are consistently off, fix the start pose or odometry first; only then trim.

**Rung 7: match rehearsal.** From the real start, with a timer, several times in a row. Press STOP mid-run: everything must stop and the gate close. Then start the matching TeleOp right away: it should receive the auto's final pose.

### Testing the volley in layers

1. **Software:** the volley unit tests (hold fire until ready, fire anyway with a homed turret, never fire un-homed or on `SKIP`, inhibit wins, cancel stops outputs, after-states, bounds, time guard) and `AutoVolleyRangeTest`.
2. **Bench, no balls:** `aim`, a path, `volley` with `SKIP`, branch on the outcome. The authored start pose decides where the turret thinks the hive is, so the robot can sit on blocks anywhere. Check *Output modes* read AUTO / AUTO / AUTO, *Targets* match the shot table for the range, transfer shows FEEDING SHOT with gate and both motors together, and after the step the gate is closed and the transfer stopped.
3. **Negative tests, no balls:** un-homed turret with `FIRE` must not feed; `feedInhibit` first must give `INHIBITED`; a small `latestStartS` must skip; STOP mid-volley stops everything.
4. **Live balls:** mark spots at three or more ranges inside 12–60 in. At each, record hits, RPM, hood, battery voltage and outcome. From the same spot, hold RT + LT in TeleOp: the hood and RPM must match the volley (a difference means the auto's pose is off). Time how long AIMING lasts and set `readyTimeoutSeconds` with margin.
5. **Inside the full auto:** range from the preceding path's end is in the table, pre-aim makes it ready sooner, and the routine fits 29 s with the volley's worst case counted.

### First robot checks for the 2026-11-23 additions

These passed in software only:

| Check | How | Pass |
| --- | --- | --- |
| Flywheel controller | `flywheelIdle`, wait 3 s, `aim` + `volley` | RPM reaches and holds the target like TeleOp. |
| Slide | `slideRaise`, `waitSlideSettled`, `slideLower`, `waitSlideSettled` | Both `SUCCESS`, no FAULT. |
| `intakeForce` | Full queue, `intakeForce` 0.5 s, `intakeOff` | Runs briefly past full, then stops. |
| `NEAREST` | `aim NEAREST` on each half | Aims at your cell on the robot's half. |
| `relocalize` | Still, tag in view | `SUCCESS`; pose moves a few inches at most. |
| Lights | Any routine | TeleOp colors; `lightsShow` overrides then returns. |
| Intake/loading rules | `loadOn`, `intakeOn`, `feedManual 1`; then `feedInhibit`; then `intakeReverse` | Intake pauses during the feed; inhibit stops intake and transfer; reverse stops stage 1. |
| Manual-RPM fallback | `aim` from outside the shot table | Flywheel at 3000 RPM, not 0. |
| Queue and ball timing | Load one at a time; time a 2.5 s volley | `queueFull` at 4; 2.5 s empties 4. |

The full measuring list is in the [parity audit §12](ZenithParityAudit.md#12-still-to-measure-or-test-on-the-robot-in-order). Report problems with the step id and the *Last bounded action* line.

---

## 12. Telemetry and status lights

| Telemetry line | Meaning |
| --- | --- |
| Autonomous step / remaining (s) | Which step is running and seconds left. |
| Last bounded action | Step, outcome, reason and time of the last action that can succeed or fail. |
| Output modes yaw / hood / flywheel | AUTO = aiming in control; MANUAL = a fixed value you set. |
| Targets yaw / hood / flywheel | What the turret, hood and flywheel are told. |
| Feed inhibited | Whether `feedInhibit` is latched. |
| Slide | Position, fault, or NOT CONFIGURED. |

| Light | Colors |
| --- | --- |
| 1 Intake | Estimated balls in the robot: 0 WHITE, 1 RED, 2 ORANGE, 3 YELLOW, 4 GREEN (confirmed full is 4); blinks WHITE while a shot feeds |
| 2 Shooter | YELLOW spinning or preparing, GREEN ready, VIOLET feeding (blinking = manual feed), RED inhibited or fault |
| 3 Reference | RED turret missing or faulted, YELLOW not homed, ORANGE homed but no fresh field pose, GREEN ready to aim |
| All three blink RED | A new fault: turret homing, slide, Pinpoint or firing |

A `lightsShow` color replaces all three for its `seconds`.

**After a test routine in local coordinates,** do not start TeleOp within 60 s: the saved pose would be wrong. Wait, restart the Robot Controller app, or press GP2 D-pad Left (corner rehome) in TeleOp INIT. (The pollen test is never saved, so it is safe.)

---

## 13. Competition day

- **Baseline first.** Tag the known-good commit and keep its APK. Change one thing at a time, re-test, revert if worse. Keep a short log of each run: outcome, battery voltage, *Last bounded action*.
- **Before the first match:** full battery; a short drive test (see the [tuning checklist](TuningVerificationChecklist.md)); spot-check the shot table at two or three distances; INIT shows Pinpoint READY and turret HOMED.
- **Re-check the start pose on the real field.** Start touching the wall for repeatability, and watch for CHECK PLACEMENT.
- **Do not retune Pedro in the pit.** The Foresight tuner needs lots of clear floor at full power.
- **Low-risk live knobs:** shot trims (GP2 in TeleOp, or the volley's trims) and flywheel gains in Dashboard (`192.168.43.1:8080/dash`). Dashboard values do not persist: write final numbers into code.
- **Java tweaks:** Sloth hot reload (`.\tools\deploy.ps1`). **Auto changes:** full install, in the pit, with time to re-verify.
- Check the event's wireless rules before tuning near the field.
- **Keep a fallback.** If Pedro autos are ever blocked, **00 Raw Forward 13 in (no Pedro)** still runs.

---

## 14. Troubleshooting

| You see | Cause and fix |
| --- | --- |
| START: *Measure and verify PedroConfiguration before running autonomous* | `TUNING_VERIFIED` is false (old build, or the flag was set back). |
| START: *Pinpoint has no READY, fresh autonomous start pose* | The Pinpoint did not recover during the 1.5 s that START re-reads it. The parentheses name the reason. *does not read back* means pose writes are being lost on the I2C bus: check the Pinpoint cable. Otherwise keep the robot still in INIT until the *Start pose* line disappears. |
| INIT: *... requires the linear slide (slide_servo + slide_encoder) configured* | Add the slide to the configuration, or remove slide steps. |
| INIT: *relocalize requires a configured Limelight* | No Limelight in the configuration. |
| A routine works in the editor but fails at INIT | The robot has an older APK. Full install. |
| My auto is not on the Driver Station | Not deployed, or installed with hot reload instead of a full install. |
| The editor shows fewer than 52 commands | Old catalog: reopen the project. |
| `zenith:validate`: *condition waits require timeoutS* | Add `timeoutS` to that wait. |
| `zenith:validate`: *Java/robot.json registry names disagree* | A command exists in only one of the two (or its Java registration was split across lines; section 16). |
| `zenith:check`: *Zenith outputs are stale/duplicated* | Run `npm run zenith:deploy` (and don't use the editor's Deploy button). |
| Editor `TIMEOUT_TIGHT` | A `timeoutS` is shorter than the estimate. Raise it, or accept a cut-off on a slow run. |
| The robot drives off the path sideways, often into a wall, while the Pinpoint pose is correct | Builds before 2026-12-18 corrected sideways error in one direction only ([Autonomous.md](Autonomous.md), Path correction sign). Install a current build with a full install. |
| Outcome `FAULT`: *Pinpoint localization unavailable or stale (status …)* | A Pinpoint dropout outlasted the 0.25 s grace with at least 2 failed reads in a row. The parentheses name the failing check (device status, pose age, missing field reference). Check the I2C cable, power and both pod connectors. A single discarded read is absorbed: the wheels brake, then the routine and its path resume on the next READY sample, and *Localization gaps* counts it in telemetry. |
| Outcome `TIMEOUT`: *Global autonomous deadline* | Hit 29 s. Shorten waits and volley timeouts. |
| Volley `TIMEOUT` "Fed before READY" | Not ready in time: flywheel slow, robot still moving, pose off, or range outside 12–60 in. Pre-aim during the drive; raise `readyTimeoutSeconds`. |
| Volley `TIMEOUT` "SKIPPED: turret not homed" | Turret never homed; check its encoder and INIT telemetry. |
| Nothing feeds, outcome `INHIBITED` | `feedInhibit` ran and `feedResume` has not. |
| Shoots at the wrong cell on Blue | Use `frame: AUTHORED`. |
| Two steps fight, or one is cancelled | Same channel in one parallel group. |
| Intake keeps running after collecting | `intakeForce` is latched: follow it with `intakeOff`. |
| `waitSlideSettled` ends `FAULT` | Stalled, wrong way or timed out. Was it fully down at INIT? A new slide step retries. |
| `relocalize` ends `TIMEOUT` | No raised hive tag in view, or turret not homed. Pose kept. Stop closer, facing the hive. |
| Robot overshoots path ends and drives back | Someone added a wheel-power cap. Keep `MAX_WHEEL_POWER` at 1.0; slow paths with `speedFraction` (section 15). |
| An auto seems to intake backwards | TeleOp's intake direction is correct (team decision 2026-11-18). Look for another cause; a real fix goes in `IntakeSubsystem` for every OpMode. |

---

## 15. Pedro tuning

Zenith plans and estimates with the same Pedro Foresight tuning the robot drives with: V1's second web-tuner run (2026-11-19, full wheel power). Three copies must agree, and `PedroAdapterTest` fails the build if they do not:

| Where | Role |
| --- | --- |
| `PedroConfiguration.java` | What the robot drives with. |
| `autos/robot.json` → `kinematics` | What the editor and CLI plan with. |
| `TeamCode/src/main/assets/autos/robot.json` | APK copy, written by `zenith:deploy`. |

| Value | Number |
| --- | --- |
| Max velocity forward / strafe | 75.18 / 58.25 in/s |
| Natural deceleration forward / strafe | 75.93 / 112.01 in/s² |
| Linear brake forward / strafe | 0.1129 / 0.0525 s |
| Quadratic brake forward / strafe | 0.001457 / 0.002229 s²/in |
| Heading brake linear / quadratic | 0.0586 s / 0.00584 s²/rad |
| Translational gain within 2.5 in, forward / strafe | 0.1443 / 0.2165 per in |
| Translational gain beyond 2.5 in (robot only) | 0.3906 / 0.5860 per in |
| Heading gain | 6.081 per rad |
| Coast / brake feedforward | 0.01281 / 0.01089 per in/s |
| End tolerances: heading / position / velocity | 3° / 0.5 in / 1 in/s |
| Default path speed, wheel power cap | 1.0, 1.0 (no cap) |

`accelInPerS2` (40) and `maxAngularVelRadPerS` (3) are unmeasured and only change editor time estimates. **Never add a wheel-power cap:** Foresight plans every stop from braking measured at full power, so a cap makes the robot overshoot and drive back. Slow a path with its `speedFraction`.

**Verification.** `TUNING_VERIFIED` is `true` (since 2026-11-21) but the hold, line, curve and turn checks in [TuningVerificationChecklist.md](TuningVerificationChecklist.md) were not recorded. Fill that checklist in. **Test: Pedro Drive** initializes only the drive and Pinpoint: sticks at most 0.2 power, A = 12 in forward, B = 90° CCW hold, X = cancel; it runs even while the flag is false.

**Re-tuning** (not in the pit). Join the robot Wi-Fi, open **http://192.168.43.1:10158** and run in order: Mecanum Tuner (wheels off the floor) → Pinpoint Tuner (push forward, push left, spin 180° CCW by hand) → Foresight Tuner (lots of clear floor, full power) → Tests. Paste the new numbers into `PedroConfiguration.java` **and** `autos/robot.json` (same keys as the table), run `npm run zenith:deploy` and the unit tests; the parity test tells you if you missed one. Details: [Autonomous.md](Autonomous.md#pedro-web-tuner).

---

## 16. Changing the robot side (Java)

Most routines need no Java. You need it to add a mechanism, a new kind of action, a measured shot preset, or calibration. A new action needs all of these together:

1. A factory in `AutonomousCommands.register()`. **Keep the registration on one line** (`command("name", "resources", "params", (a,c) -> {`): the Node parity check reads that exact shape.
2. A catalog entry in `autos/robot.json`: typed params with defaults, ranges and units, the channels it `requires`, and an `estimateS`. If it feeds the shooter it needs a launch count; an intake command must not have one.
3. Tests in `AutonomousIntegrationTest` (bad arguments rejected at INIT, behavior, cleanup). The registry-parity test runs every catalog entry through the real factory.
4. `npm run zenith:validate`, `zenith:deploy`, `zenith:check`, a full build, then reopen the editor.

Do not regenerate `robot.json` from Java: the typed parameters and limits cannot be reconstructed from the indirect factories. Per the repo rules in `AGENTS.md`, a change to a shared robot function goes in the subsystem or `CompetitionShotPipeline` so TeleOp and autos stay identical.

The separate HTML **path planner** (`tools/path-planner/biobuzz-path-planner-v4.html`) uses the same field frame and the same volley procedure, but generates Java directly rather than Zenith routines.

---

## 17. Related records

These are records and audits, not how-to guides:

| Document | What it holds |
| --- | --- |
| [ZenithParityAudit.md](ZenithParityAudit.md) | 2026-11-23 check of every action against the Java and the preview; the on-robot measuring list (§12). |
| [ZenithVerification.md](ZenithVerification.md) | What was run, when, with results. |
| [ZenithFunctionCoverage.md](ZenithFunctionCoverage.md) | Every robot function and its autonomous coverage. |
| [ZenithIntegrationAudit.md](ZenithIntegrationAudit.md) | Integration compared with the plan and official Zenith sources. |
| [ZenithUiAcceptance.md](ZenithUiAcceptance.md) | The editor round-trip acceptance (Windows desktop app). |
| [ZenithAutonomousImplementationPlan.md](ZenithAutonomousImplementationPlan.md) | The original acceptance specification. |
| [Autonomous.md](Autonomous.md) | Pedro / Ivy / Zenith architecture, web tuner, pose handoff, raw forward auto. |
| [TuningVerificationChecklist.md](TuningVerificationChecklist.md) | Pedro checks to record, footprint measurements. |
| [CompetitionTeleOp.md](CompetitionTeleOp.md) | The drivers' controls, which Zenith's actions copy. |
| [MatchAutonomousPlan.md](MatchAutonomousPlan.md), [MatchAutonomousPlanCycle.md](MatchAutonomousPlanCycle.md) | Draft match strategies behind the deleted `red-*` routes. |
| [PollenAuto.md](PollenAuto.md) | The pollen-collection experiment. |
| [archive/](archive/) | The six guides this one replaced. |

### What is verified and what is not (2026-11-23)

- **Verified in software:** `zenith:validate` 0 errors; Node deployment tests; unit tests including the volley, the new actions and the Pedro parity check (all 19 Foresight values, APK copy byte-identical); the debug APK builds and its assets match the manifest; the example above and the `teleop-functions-check` fixture validate. SimLoop's Competition TeleOp scenario passed 16 of 17 (the flywheel steady-state failure is pre-existing). SimLoop has no autonomous scenario.
- **Not verified:** anything on the robot; the Pedro tuning checks; `relocalize` beyond its INIT checks; the editor showing the newest actions; the preview's piece counts (assumptions); ball timing and the volley's `FIRE` fallback on real hardware; robot height and the depollinator-down length in `robot.json`; the Mac workflow.
