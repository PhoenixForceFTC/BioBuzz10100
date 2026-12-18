# Pedro tuning verification checklist

> **Status 2026-11-21:** `TUNING_VERIFIED` was set to `true` on the team's instruction without these checks being recorded here. The tables below are still blank. Fill them in as the checks are run; they remain the way to confirm the tune, and the flag can be set back to `false` at any time.

Use this to earn the right to set `PedroConfiguration.TUNING_VERIFIED = true`. Until it is true, every Zenith routine refuses to START (`BioBuzzRobot.onStart` throws *"Measure and verify PedroConfiguration before running autonomous"*). Copy this file into the pull request that flips the flag and fill it in. The background is in [Autonomous.md](Autonomous.md#before-robot-motion).

The drivetrain dynamics, braking and gains were already measured on this robot on 2026-11-19 (Foresight tuner, second run). This checklist verifies them; it does not re-measure them. Re-run the Foresight Tuner only if the robot's mass, wheels or drivetrain changed since then.

| | |
| --- | --- |
| Tester / date | |
| Build installed (commit) | |
| Battery voltage at start / end | | 
| Floor surface | |
| Area cleared (about 8 ft by 8 ft, 6 ft ahead of the robot), someone holding STOP | ☐ |

Record the battery voltage: the dynamics depend on it, so a low battery can make a good tune look bad.

## 1. Sign checks

| Check | Expected | Result |
| --- | --- | --- |
| **Test: Pinpoint Odometry Only**, GP1 A zeroes, then push forward | +X | ☐ |
| Push left | +Y | ☐ |
| Spin counterclockwise by hand | +heading, X and Y stay within a few cm | ☐ |
| **Test: Pedro Drive**, press A (12 in forward) | Robot drives forward and stops; odometry reads about +12 in X | ☐ |
| Press B (90° CCW hold) | Robot turns counterclockwise; odometry heading about +90° | ☐ |
| Press X, or move a stick while it runs | The robot stops at once | ☐ |
| INIT telemetry line "Pedro v3 ... tuning" | Reads VERIFIED while the flag is `true` (REQUIRED if it is set back) | ☐ |

## 2. Pedro web tuner Tests

Connect to the robot Wi-Fi and open `http://192.168.43.1:10158`. Run the **Tests** procedures; they use the installed follower at `MAX_WHEEL_POWER` (1, no cap), like match routines. Watch for overshoot and for the robot driving back after a stop.

The repo does not define an acceptable miss, so the team sets the limits below before running. A natural choice is the follower's own end tolerances: **0.5 in**, **3°**, **1 in/s** (`PedroConfiguration`).

| Test | What to look for | Limit set by the team | Measured (stop error in, heading error deg, overshoot in) | Pass |
| --- | --- | --- | --- | --- |
| Hold | Returns to position when pushed lightly forward, back, left **and** right; no oscillation | | | ☐ |
| Line | Stops on the target; no overshoot and no drive-back | | | ☐ |
| Curve | Follows the curve and ends on the target | | | ☐ |
| Odometry | Pose stays consistent after the moves above | | | ☐ |
| Driving | Smooth start, stop and turn | | | ☐ |

## 3. Footprint and height

| Item | Value | Status |
| --- | --- | --- |
| Front, depollinator up | 251.702 mm (9.910 in) ahead of the Pinpoint centre | Measured 2026-11-29; drives `startIn`/`expandedIn` through the box length |
| Front, depollinator deployed | 357.283 mm (14.066 in) ahead of the Pinpoint centre | Measured 2026-11-29; 105.581 mm more than the up front. Recorded in `shooter.robotGeometry.footprintIn.deployedFrontIn`; **not** in Zenith's static box (section 5) |
| Rear | 185.175 mm (7.290 in) behind the Pinpoint centre | Measured 2026-11-29 |
| Left | 160.35 mm (6.313 in) to the left | Measured 2026-11-29 |
| Right | 160.35 mm (6.313 in) to the right | Set symmetric with the left on 2026-11-30; the 74.50 mm linear-slide blocker is no longer modelled |
| Overall length / width | 436.877 x 320.700 mm (17.200 x 12.626 in) | Sums of the extents; the old 396 x 374 mm box and the 385.200 mm-wide asymmetric box are superseded |
| Box centre from the Pinpoint point | 33.2635 mm ahead, 0 mm lateral (so `centreOfRotationIn` = x -1.310 in, y 0) | Derived 2026-11-29 fore/aft; y set to 0 on 2026-11-30 when the left/right extents were made equal |
| Deployed overall length | 542.458 mm (21.357 in) = rear + deployed front | Derived 2026-11-29 |
| Robot height | Unknown; `robot.json` still has the 18 in placeholder | ☐ Measure |
| Pinpoint tracking point is the chassis-square centre | Confirmed 2026-11-29: every extent above was measured from it | ✓ |
| Corner placement (`TeleOpFieldReference`) | rear 185.175 mm, left 160.35 mm | Updated 2026-11-29; both competition TeleOps' rehome poses move with it |

**Zenith's Settings → Robot tab.** The tab reads the `footprint` box and rotation centre, `heightIn`, the `kinematics` speeds / acceleration / braking / turn rate / default speed / settle time, `capacity` and `shooter.settleS` (the 19 follower gains stay in the file for the sim; the tab does not render them). It counts a number as a placeholder or needing measurement only when its `provenance` starts with one of Zenith's labels (`MEASURED`, `SET BY HAND`, `SPEC`, `NEEDS MEASUREMENT`, `CARRIED OVER`, `PLACEHOLDER`, `APPROX`, `SET FROM SIM`, `SET FROM EDITOR`, `CALIBRATED FROM SIM`, `CALIBRATED FROM ROBOT`). Put that label first and keep the team note after it; a bare `FROM JAVA` is read as needing measurement. With the measured footprint and centre of rotation, the measured speeds and follower gains, the 1 in clearance set by hand, capacity and shooter settle in `autos/robot.json`, the tab flags exactly three values as still to measure: **height**, **acceleration** and **top turning speed**. The optional follower settle time, drivetrain track width / wheel base / wheel response and intake-mouth geometry stay unset until they are measured; the tab derives a stand-in for the drivetrain from the footprint and kinematics.

**Depollinator-deployed front.** Zenith's editor validates one static box, the depollinator-up envelope, at every step. The arm only changes the front extent (251.702 mm up, 357.283 mm deployed), so the in-repo planner follows the step order instead: from a `depollinatorDeploy` step until the next `depollinatorHome` step, the footprint drawn at every path point runs out to the deployed front and the point is checked against a loading zone with that longer nose. The measured deployed front is carried in `shooter.robotGeometry.footprintIn.deployedFrontIn`.

## 4. Flipping the flag

Only after sections 1-3 are filled in and every row passes.

1. In `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PedroConfiguration.java`, change `TUNING_VERIFIED = false` to `true`. Make this its own commit, in a PR that includes this filled-in checklist.
2. Run `npm run zenith:validate`, `npm run zenith:deploy`, `npm run zenith:check`, then `./gradlew :TeamCode:testDebugUnitTest :TeamCode:assembleDebug`. No test pins the flag, so nothing should change.
3. Install the build. INIT must now show "tuning VERIFIED". Run **Test: Pedro Drive** once more from this build.
4. Run one low-speed Zenith routine in a cleared area (the `test-line` routine from `doc/archive/ZenithTestRoutines.md` was deleted on 2026-11-23; recover it from commit `9394a02` or author a new one), with someone holding STOP.
5. Rollback: set the flag back to `false` and redeploy. Do this immediately if any later run drives back, overshoots or loses localization.

| Sign-off | |
| --- | --- |
| Verified by / date | Declared verified on the team's instruction, 2026-11-21. **No test measurements are recorded in this file;** the tables above were not filled in. |
| Reviewed by / date | |

## 5. The depollinator-deployed envelope

The deployed depollinator extends the **front only**: 357.283 mm ahead of the Pinpoint centre, 542.458 mm (21.357 in) overall, which is 105.581 mm (4.157 in) more than the measured up envelope. The old 537 mm figure and the open "which end" question are superseded by the 2026-11-29 measurement.

Zenith v0.1.2 has one static box and reads `footprint.startIn` plus `centreOfRotationIn`. `expandedIn` therefore stays the depollinator-up envelope: putting 21.357 in into it would over-check every wall start by 4.157 in. The deployed front is carried in `shooter.robotGeometry.footprintIn.deployedFrontIn`; the in-repo planner draws it as a dashed overlay on the start robot and prints it in generated auto headers.

Process for a routine that deploys the depollinator: start and drive away from the wall with the arm up (the editor then validates the real up envelope), deploy only after the box has cleared the wall, and reserve the extra 105.581 mm ahead of the front whenever the route turns near a wall or a flower foot. If a route cannot give that clearance, shorten the path rather than editing the measured values.
