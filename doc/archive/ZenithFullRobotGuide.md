> **Archived 2026-11-23.** Superseded by [ZenithGuide.md](../ZenithGuide.md). Kept for history; links below may be out of date.

# Zenith autos with every robot function

How to build and test a Zenith autonomous for BioBuzz 10100 (`V1`) that uses the Pedro drive tuning and every function the competition TeleOp has. Written 2026-11-23, when the last TeleOp functions were added to Zenith.

This guide is the "what can I use and how do I test it" page. For the editor itself see [ZenithAutoGuide.md](ZenithAutoGuide.md) (step-by-step, test ladder, troubleshooting); for every action's exact rules see [ZenithAuthoringGuide.md](ZenithAuthoringGuide.md).

**Status:** everything below is checked by software (catalog validation, unit tests, APK packaging; the [parity audit](ZenithParityAudit.md) of 2026-11-23 checked every action against the Java and the editor's preview). **None of the 2026-11-23 additions or audit fixes has run on the robot yet.** Section 6 lists what to check on the robot first.

---

## 1. What Zenith now knows about the robot

### Pedro drive tuning

Zenith plans paths and estimates time with the same Pedro Foresight tuning the robot drives with: V1's second web-tuner run (2026-11-19, full wheel power). The values live in three places that must agree:

| Where | Role |
| --- | --- |
| `TeamCode/.../PedroConfiguration.java` | What the robot actually drives with. |
| `autos/robot.json` → `kinematics` | What the Zenith editor and CLI plan and estimate with. |
| `TeamCode/src/main/assets/autos/robot.json` | The copy inside the APK (written by `npm run zenith:deploy`, never by hand). |

`PedroAdapterTest.plannerDriveNumbersAgreeWithTheInstalledRobotConfiguration` fails the build if any of these disagree.

| Value | Java constant | Number |
| --- | --- | --- |
| Max velocity forward / strafe | `MAX_FORWARD/STRAFE_VELOCITY_IN_PER_SEC` | 75.18 / 58.25 in/s |
| Natural deceleration forward / strafe | `FORWARD/STRAFE_DECELERATION_IN_PER_SEC_SQUARED` | 75.93 / 112.01 in/s² |
| Linear brake forward / strafe | `FORWARD/STRAFE_LINEAR_BRAKE_SECONDS` | 0.1129 / 0.0525 s |
| Quadratic brake forward / strafe | `FORWARD/STRAFE_QUADRATIC_BRAKE_SEC_SQUARED_PER_IN` | 0.001457 / 0.002229 s²/in |
| Heading brake linear / quadratic | `HEADING_LINEAR/QUADRATIC_BRAKE_...` | 0.0586 s / 0.00584 s²/rad |
| Translational gain forward / strafe, within 2.5 in of the path | `*_TRANSLATIONAL_SECONDARY_POWER_PER_IN` | 0.1443 / 0.2165 per in |
| Translational gain beyond 2.5 in (robot only; Zenith models one gain) | `*_TRANSLATIONAL_PRIMARY_POWER_PER_IN` | 0.3906 / 0.5860 per in (secondary × 2.7066) |
| Heading gain | `HEADING_POWER_PER_RAD` | 6.081 per rad |
| Coast / brake feedforward | `COAST/BRAKE_FEEDFORWARD_POWER_PER_IN_PER_SEC` | 0.01281 / 0.01089 per in/s |
| End tolerances: heading / position / velocity | `END_*_TOLERANCE_*` | 3° / 0.5 in / 1 in/s |
| Default path speed, wheel power cap | `DEFAULT_PATH_SPEED_FRACTION`, `MAX_WHEEL_POWER` | 1.0, 1.0 (no cap) |

Two numbers in `robot.json` are **not** from the tuner: `accelInPerS2` (40) and `maxAngularVelRadPerS` (3). They are marked UNMEASURED and only change the editor's time estimates, never how the robot drives. To slow a path, lower its `speedFraction`. Do not add a wheel-power cap: Foresight plans every stop from braking measured at full power, so a cap makes the robot overshoot path ends and drive back.

`TUNING_VERIFIED` is `true` (set 2026-11-21 on the team's instruction), so autos are allowed to START. The hold/line/curve/turn checks in [TuningVerificationChecklist.md](TuningVerificationChecklist.md) were not recorded, so run **Test: Pedro Drive** before trusting a fast route.

**If you re-tune:** paste the new numbers into `PedroConfiguration.java` *and* `autos/robot.json` (same keys as the table), then run `npm run zenith:deploy` and the unit tests. The parity test tells you if you missed one.

### TeleOp control → Zenith action

Every competition TeleOp function (both `Mecanum TeleOp - Red` and `- Blue`) has an autonomous equivalent. Actions marked **new** were added on 2026-11-23. Since the [parity audit](ZenithParityAudit.md), intake, loading, gate and inhibit requests run through TeleOp's own arbitration (`CompetitionShotPipeline.feed`): `intakeOn` pauses while a feed runs or inhibit is on, and `intakeReverse` pauses stage-1 loading, exactly as in TeleOp. Automatic aim without a calibrated solution holds the manual RPM (3000 by default) like RT. The differences kept on purpose (loading is a step choice, the flywheel starts off) are listed in the audit.

| TeleOp control | What it does | Zenith action(s) |
| --- | --- | --- |
| GP1 sticks | Drive | `path` steps (Pedro, using the tuning above); `driveHold`, `driveStop` |
| GP1 RT (hold) | Auto-aim yaw, hood and RPM at your cell on the robot's half | `aim` with `side: NEAREST` (**new** option); `AUDIENCE`/`FAR` pick a fixed cell |
| GP1 RT + LT | Fire when ready | `volley` (wait for ready, feed, then `after`); `shoot` (feed only when ready, no timeout) |
| GP1 A / GP2 RT | Feed now, readiness bypassed | `feedManual`; `volley` with `onTimeout: FIRE` does this automatically after its ready timeout |
| GP2 LT | Gate closed, transfer stopped, collection paused, overrides firing | `feedInhibit` / `feedResume` (stage-1 loading stays off after `feedResume` until `loadOn`) |
| GP1/GP2 RB | Intake **and** stage 1 forward, past a full queue | `intakeForce` (**new**) |
| GP1/GP2 LB | Reverse intake | `intakeReverse` |
| (automatic) | Intake runs while the queue has room; stage 1 loads until full | `intakeOn` + `loadOn`, or `loadUntilFull` (stops at full) |
| GP1 right / left stick click | Depollinator deploy / home | `depollinatorDeploy` / `depollinatorHome` |
| GP2 right / left stick click | Linear slide (shot blocker) up / down | `slideRaise` / `slideLower`, `waitSlideSettled` (**new**) |
| GP2 right stick X | Manual turret yaw | `turretSetYaw`, `turretAdjustYaw`, `turretHold` |
| GP2 D-pad Up / Down | Hood (or hood trim while auto-aiming) | `hoodSet`, `hoodAdjust`; trim: `aimTrim` (**new**) or the volley's `hoodTrimDeg` |
| GP2 Y / A | RPM (or RPM trim while auto-aiming) | `flywheelSetRpm`, `flywheelSpinUp`; trim: `aimTrim` (**new**) or `rpmTrim` |
| GP2 D-pad Right | Clear trims | `aimTrim` with all zeros, or `aimOff` |
| GP2 X | Re-home turret (clears the trims) | `turretHome` (also clears the trims), then `waitTurretReady` |
| GP2 D-pad Left | Corner pose, then Limelight refinement | `setFieldPose` (known pose) and `relocalize` (**new**, refinement mid-route) |
| Flywheel idle from START | 3000 RPM | `flywheelIdle` (**new**), or a volley's `after: IDLE` |
| Status lights | Intake, shooter, reference colors; red blink on a new fault | Automatic in every full-robot auto (**new**); `lightsShow` (**new**) overrides them for a while |

Done automatically by every full-robot Zenith auto, no step needed:

- **Flywheel control** is TeleOp's bang-bang + feedforward fusion, with turret encoder correction (**new**: autos used the subsystem's PIDF default before).
- **Start pose refinement** from hive tags during INIT (`relocalized` becomes true when it succeeds).
- **Turret homing** starts at INIT.
- **Slide zeroing:** the slide must be fully down at INIT, like TeleOp.
- **Pose handoff to TeleOp:** the last pose is saved for the next TeleOp of the same alliance.
- **Stops:** the 29 s deadline, localization loss, STOP and exceptions stop every output.

Not in autos, on purpose: rumble, the diagnostics toggle (GP2 Back) and the drive's reversal rate limit.

New conditions you can `wait` or `branch` on: `slideUp`, `slideDown`, `slideFault`, `relocalized`, and `commandSucceeded` (audit addition: the success side of `commandFailed`). The full list is in the authoring guide.

### What the editor's preview counts

The robot cannot count balls, so the editor's ledger runs on stated assumptions ([details](ZenithAuthoringGuide.md#what-the-preview-counts)): `volley`, `shoot` and `feedManual` launch what the robot holds (up to 4, the queue capacity) into your raised cell; collection counts only where a step says `"expect": {"collectFrom": ..., "count": N}`; a branch on a condition the ledger cannot read (everything except `queueFull` / `queueSensorHigh`) takes its **then** side. Check any routine without the editor:

```powershell
npm run zenith:ledger
```

---

## 2. One-time setup

1. In the repo root: `npm ci --ignore-scripts` (Node 22+).
2. Install the Zenith **v0.1.2** desktop app (Windows) from the [releases page](https://github.com/Horizon-36596/zenith/releases/tag/v0.1.2). On a Mac, use the web editor in Chrome or Edge (see [ZenithAutoGuide.md §0](ZenithAutoGuide.md#0-before-you-start)).
3. Open the repository folder (the one with `zenith.json`). If the editor was already open before this update, **reopen the project**: the catalog now has 52 commands and 28 conditions. If you still see 44, it is the old catalog.
4. **Install the new APK on the robot once** (section 5, stage 4). The new actions only exist on the robot after a full install. Routines that use them fail at INIT on an older build.

---

## 3. Build a routine

Follow [ZenithAutoGuide.md §2–3](ZenithAutoGuide.md#2-create-a-routine) for creating the file, naming it, the start pose and drawing paths. The rules that matter most:

- Every `path`, blocking `command` and `wait` gets a `timeoutS`.
- One writer per channel: don't run two steps that use the same channel at the same time. The channels are `drive`, `intake`, `transfer`, `gate`, `depollinator`, `turretYaw`, `hood`, `flywheel`, `pollenCamera`, `limelight`, `slide`, `lights`.
- Stay under 29 s. The CLI's `TIME_BUDGET` line counts timeouts for steps whose time is unknown.
- End with `stopAll`.

### Recipes, one per robot function

**Shoot like TeleOp (RT, then RT + LT).** Pre-aim before the path so the turret and flywheel are ready on arrival, then volley:

```json
{ "id": "preAim", "kind": "command", "name": "aim", "args": { "side": "NEAREST", "spin": true } },
{ "id": "toShot", "kind": "path", "timeoutS": 3, "...": "segments, heading" },
{ "id": "volley1", "kind": "command", "name": "volley", "timeoutS": 5,
  "args": { "side": "NEAREST", "seconds": 2.5, "readyTimeoutSeconds": 2, "onTimeout": "FIRE", "after": "IDLE" } }
```

`NEAREST` aims at your alliance's cell on the robot's half of the field, exactly as RT does, and switches if the robot crosses the midline. Shoot from 12–60 in from the opening (the measured shot table). `AutoVolleyRangeTest` fails the build for a shot outside that range, unless the routine's title contains DRAFT or EXAMPLE.

**Trim a shot (GP2 trims).** `{ "name": "aimTrim", "args": { "yawTrimDeg": 2, "hoodTrimDeg": -1, "rpmTrim": 50 } }` before `aim`/`shoot`; a `volley` takes the same three numbers as its own arguments.

**Collect (automatic intake) and top off (RB).** Run `loadUntilFull` alongside the path in a `parallel` (mode `all`). It stops at a confirmed full queue. Then `intakeForce` for a moment to push the last piece in past full, and `intakeOff`:

```json
{ "id": "collect", "kind": "parallel", "mode": "all", "steps": [
  { "id": "load", "kind": "command", "name": "loadUntilFull", "args": { "seconds": 5 }, "timeoutS": 5.5 },
  { "id": "toPollen", "kind": "path", "timeoutS": 5, "...": "segments, heading",
    "expect": { "collectFrom": "gardenRed", "count": 3 } } ] },
{ "id": "topOff", "kind": "command", "name": "intakeForce" },
{ "id": "topOffTime", "kind": "wait", "seconds": 0.5 },
{ "id": "collectOff", "kind": "command", "name": "intakeOff" }
```

The `expect` line is for the editor only (the robot ignores it): it tells the preview how many pieces you plan to pick up, which the robot cannot count. `intakeForce` stays on until the next intake step (`intakeOn`, `intakeOff`, `intakeReverse`, `intakeSet`, `intakeRun`, `loadUntilFull`) or `stopAll`, so always follow it with one.

**Shot blocker (linear slide).** Raise it, then wait until it really is up:

```json
{ "id": "blockerUp", "kind": "command", "name": "slideRaise" },
{ "id": "waitBlockerUp", "kind": "command", "name": "waitSlideSettled", "args": { "timeoutSeconds": 2 }, "timeoutS": 2.5 },
{ "id": "blockerCheck", "kind": "branch", "condition": "commandFailed",
  "then": [ { "id": "blockerProblem", "kind": "command", "name": "lightsShow", "args": { "color": "RED", "seconds": 2 } } ],
  "else": [] }
```

`waitSlideSettled` ends `SUCCESS` at the end, `FAULT` if the slide stalls or moves the wrong way, or `TIMEOUT`. A routine that uses the slide is refused at INIT if `slide_servo` / `slide_encoder` are not in the robot configuration.

**Fix the pose mid-route (GP2 D-pad Left).** After contact or a long route, stop where a raised hive cell is in view and refine:

```json
{ "id": "fixPose", "kind": "command", "name": "relocalize", "args": { "timeoutSeconds": 1.5 }, "timeoutS": 2 }
```

It stops the drive, points the turret's Limelight at the raised cell on the robot's half, and writes the corrected pose into Pinpoint (`SUCCESS`, at most 6 in of correction), or keeps the pose (`TIMEOUT`). Never put it on a path marker; the robot must be still. If you know the exact pose (for example the robot is squared against a wall), use `setFieldPose` first, like the corner rehome.

**Signals while testing.** `lightsShow` with a color and a time marks checkpoints you can see from across the field, for example GREEN after a good volley and ORANGE after a late one (see the example). The normal TeleOp colors come back afterwards.

**Manual shot (no auto-aim).** `turretHome` → branch on `commandFailed` → `turretSetYaw`, `hoodSet`, `flywheelSpinUp` → `feedManual`. See the [authoring guide recipe](ZenithAuthoringGuide.md#common-recipes).

### A complete example

This red routine uses every function family. **Its poses are placeholders, not a measured route.** Copy it as a starting point, then move every pose in the editor to where the robot really goes. After the 2026-11-23 [parity audit](ZenithParityAudit.md) it validates with 0 errors (`zenith validate`), is estimated at 21.9 s, or 26.4 s if both bounded waits run their full timeouts, and its preview reads: 4 preloaded pollen launched by `volley1` (the red hive tips, so its north cell comes up), 3 collected in the garden, 3 launched by `volley2` from the north side. Before the audit the preview launched nothing, which hid that the old second shot, from the south, aimed at the cell the first volley had lowered:

```json
{
  "$schema": "https://libraries.horizon36596.org/zenith/schema/v1/auto.json",
  "formatVersion": 4,
  "name": "full-robot-example",
  "title": "DRAFT Full Robot Example",
  "description": "Guide example: every TeleOp function in one red routine. Poses are placeholders, not a measured match route.",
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

The `expect` lines are for the editor only (the robot ignores them): `collectFrom` says what the garden pass picks up, and `count: 3` makes `volley2`'s row exact, since the robot then holds 3, not 4. `volley1Result` branches on `commandSucceeded` so the preview, which takes the **then** side of a condition it cannot read, follows the success path.

To use it: save it as `autos/full-robot-example.auto.json` (the file name must equal `name`), open it in the editor, drag the poses, and rename the file, `name` and `title` together. Keep **DRAFT** in the title until the poses are measured.

Things the editor flagged while this example was being made, and how they were fixed:

- **START_ILLEGAL**: the robot must touch a wall at the start. With the 15.591 in chassis length, a robot facing +Y against the audience wall has its center at y = −64.2.
- **PERIMETER** on a path that turns in place right next to a wall: the robot's corner swings out. Keep 2 in or more off the wall before a turn, or drive straight off it first.
- **STRAFE_FRACTION**: a path driven mostly sideways. `tangentReversed` (or `tangent`) drives it nose- or tail-first.

---

## 4. Test it (no robot)

Run these from the repo root in PowerShell. Each stage catches different mistakes.

**Stage 1, editor:** the Problems panel must show no errors. Play the routine to see the path and timing. Times are estimates from `robot.json`.

**Stage 2, validate against the real robot code:**

```powershell
npm run zenith:validate
```

Expect `0 Zenith error(s)`. This checks every action name, argument, range, enum value, channel and hardware profile against `AutonomousCommands.java`. Two known warnings always appear: one `REGISTRY` line per command (the scanner cannot read the team's factories) and the pollen test field's "names no season plugin" notice.

**Stage 3, run the real command code in a unit test (optional, recommended for a new routine):**

1. Copy the routine into `TeamCode/src/test/resources/zenith/` (not `autos/`, so it is never deployed).
2. In `AutonomousIntegrationTest.java`, copy `teleOpFunctionRoutineRunsThroughNativeBuilderAndStops`, change the file name, and assert what should happen.
3. Run:

```powershell
.\gradlew.bat :TeamCode:testDebugUnitTest --tests "org.firstinspires.ftc.teamcode.AutonomousIntegrationTest"
```

The fixture `teleop-functions-check.auto.json` in that folder is a working example of the new actions (lights, forced intake, slide up/down with waits, trims, NEAREST aim, idle flywheel). The unit-test robot has fake motors and a modeled slide but no chassis physics or Limelight, so a routine with `relocalize` fails at INIT there. Test that one on the robot.

---

## 5. Put it on the robot

**Stage 4, deploy and build:**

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

`zenith:check` must report 0 writes and 0 removals. Do not use the editor's own Deploy button.

**Install:** autos are APK assets, so they always need a **full install**, never Sloth hot reload. Join the robot Wi-Fi and run:

```powershell
.\tools\deploy.ps1 -Full
```

In Claude Code, `/update-robot` runs the whole preflight-and-install sequence for you.

**Stage 5, on the robot.** The routine is in the Driver Station's **Generated** group under its `title`.

1. **INIT, robot still.** The slide must be fully down. Check the telemetry for: *Routine / profile* `FULL_ROBOT`, Pinpoint READY, turret homing, *Start relocalization* (REFINED is best; **CHECK PLACEMENT** means re-place the robot), and the slide line (*NOT CONFIGURED* means slide steps were refused). The status light (third) goes GREEN with a homed turret and a fresh field pose.
2. **Wheels off the floor first.** START and watch each mechanism step. Paths won't move the robot and end on their timeouts.
3. **Then on the field**, in a cleared area, with every `speedFraction` at about 0.3 and someone on STOP. Raise the speeds once the route is right.
4. **During the run, read:** *Autonomous step / remaining (s)*, *Last bounded action* (step, outcome, reason), *Output modes yaw / hood / flywheel*, *Feed inhibited*, and the slide line.

What the lights mean during an auto (the same as TeleOp):

| Light | Colors |
| --- | --- |
| 1 Intake | BLUE forward (including `intakeForce`), ORANGE reverse, GREEN queue full, OFF stopped |
| 2 Shooter | YELLOW spinning or preparing, GREEN ready, VIOLET feeding (blinking for a manual feed), YELLOW recovering, RED inhibited or fault |
| 3 Reference | RED turret missing or faulted, YELLOW not homed, ORANGE homed but no fresh field pose, GREEN ready to aim |
| All three blink RED | A new fault: turret homing, slide, Pinpoint or firing |

A `lightsShow` color replaces all three for its `seconds`.

---

## 6. First robot checks for the 2026-11-23 additions

These passed in software only. Check them on the robot before a match:

| Check | How | Pass |
| --- | --- | --- |
| Flywheel with the fusion controller | Bench routine: `flywheelIdle`, `wait 3 s`, `aim` + `volley` | RPM telemetry reaches the target and holds like TeleOp. This changes autonomous shooting behavior. |
| Slide | `slideRaise`, `waitSlideSettled`, `slideLower`, `waitSlideSettled` | Both waits end `SUCCESS`; the slide reaches its ends; no FAULT |
| `intakeForce` | Full queue, then `intakeForce` for 0.5 s, then `intakeOff` | Intake and stage 1 run briefly past full, then stop |
| `NEAREST` | `aim NEAREST` on each half of the field | The turret aims at your cell on the half the robot is on |
| `relocalize` | Robot still, tag in view, `relocalize` | `SUCCESS`, and the telemetry pose moves by no more than a few inches |
| Lights | Any routine | Same colors as TeleOp; `lightsShow` overrides, then returns |
| Intake/loading rules (audit fix) | `loadOn`, `intakeOn`, `feedManual 1`; then `feedInhibit`; then `intakeReverse` | Intake stops during the feed and restarts after; inhibit stops intake and transfer; reverse stops stage 1 |
| Manual-RPM fallback (audit fix) | `aim` from a spot outside the shot table | Flywheel at 3000 RPM, not 0 |
| Queue capacity and ball timing | Load balls one at a time; time a 2.5 s volley | `queueFull` at 4 balls; 2.5 s empties 4 (the preview assumes both) |

The full measuring list, in order, is in the [parity audit §12](ZenithParityAudit.md#12-still-to-measure-or-test-on-the-robot-in-order).

Report anything wrong with the step id and the *Last bounded action* line from the Driver Station.

---

## 7. Quick troubleshooting for the new actions

| You see | Cause and fix |
| --- | --- |
| INIT error *"... requires the linear slide (slide_servo + slide_encoder) configured"* | The robot configuration lacks the slide. Add it, or remove the slide steps. |
| INIT error *"relocalize requires a configured Limelight"* | No Limelight in the configuration. |
| `waitSlideSettled` ends `FAULT` | The slide stalled, moved the wrong way or timed out. Check it was fully down at INIT; a new `slideRaise`/`slideLower` retries. |
| `relocalize` ends `TIMEOUT` | No raised hive tag in view, or the turret was not homed yet. The pose was kept. Stop closer to the hive, facing it. |
| Intake keeps running after collecting | `intakeForce` is latched; add `intakeOff` (or any intake step) after it. |
| The editor shows 44 commands | It still has the old catalog loaded; reopen the project. |
| A routine works in the editor but fails at INIT | The robot has an older APK. Do a full install. |

---

## 8. What was verified (2026-11-23)

- **Pedro tuning:** `autos/robot.json` already matched `PedroConfiguration.java`; no value changed. The parity test now checks all 19 Foresight values Zenith stores (it checked 12) and that the APK copy is byte-identical.
- **Software:** `npm run zenith:validate` 0 errors; Node deployment tests 13/13; unit tests 356/356 (10 new for these functions); debug APK built; packaged assets match the manifest. The guide's example routine and the `teleop-functions-check` fixture validate with 0 errors.
- **Simulation:** the Competition TeleOp scenario ran 16/17. The one failure (flywheel steady-state speed, 1281 vs 1400 expected) is pre-existing: it fails identically with the original TeleOp code and was already recorded on 2026-11-21. SimLoop has no autonomous scenario.
- **Not verified:** anything on the robot; `relocalize` beyond its INIT checks (needs a real Limelight); the Zenith editor showing the new actions (the catalog loads the same way as before, but it was not opened in the editor).

Details: [ZenithVerification.md](ZenithVerification.md#update-2026-11-23-every-teleop-function-in-zenith-pedro-tuning-parity), [ZenithFunctionCoverage.md](ZenithFunctionCoverage.md). The later same-day parity audit and its checks: [ZenithParityAudit.md](ZenithParityAudit.md), [ZenithVerification.md](ZenithVerification.md#update-2026-11-23-zenith-parity-audit).
