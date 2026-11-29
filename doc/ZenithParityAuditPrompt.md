# Prompt: Zenith ↔ robot ↔ TeleOp parity audit and fix

Paste everything below the line into a new Claude Code session opened at the repository root (`V1` branch).

---

## Goal

The team builds autonomous routines visually in the Zenith Horizon editor. Every routine built there must:

1. **Run on the physical robot**: each step does on the robot what the editor says it does.
2. **Reach every competition TeleOp function**: anything a driver can do in `MecanumTeleOp` (both alliance wrappers) has a Zenith action that uses the same subsystem logic and constants.
3. **Preview truthfully**: the editor's path, timing, collision and capacity checks, branch/wait readings and ledger (pieces held, launched, scored, tips) match what the robot will physically do. Where the robot cannot know something, such as a ball count, the preview must say what it assumes, not silently show nothing.

Points 1 and 2 were the 2026-11-23 "every TeleOp function" work (52 commands, 27 conditions; see `doc/ZenithFullRobotGuide.md`, now archived). Point 3 was never finished. Audit all three layers, fix every gap you can fix in this repository, and report the rest.

## The bug that started this

In `autos/new-auto.auto.json`, a `volley` step fired from a legal spot with 4 preloaded pollen. The editor's ledger showed **0 launched** and the robot still holding 4 for the whole routine. Cause: the planner counts a launch only when **(a)** the step has `expect: { "launchesInto": "<target>", "count": N }`, or **(b)** the command's entry in `autos/robot.json` has a `ledger.launches` hint (a number or one of the command's own parameter names). `volley` has neither. Robot-side `volley` is a timed feed with no piece count (`PlannerVolley`, `FiringCoordinator`), so it was left unmodelled. Running the planner's own ledger on a copy with `expect: { "launchesInto": "hiveRedUpCell", "count": 4 }` launched all 4 and tipped the red hive. Treat this as one example of a class of gaps, not the only one.

## Ground rules (read first)

- Read `AGENTS.md` and follow it, including the scope rule: shared behavior goes in the subsystem or shared helper, and every affected OpMode, test, config file, simulation model and doc is updated with it.
- The working tree has large **uncommitted** changes (the 2026-11-23 work and route deletions). Build on them. Never revert, stash, reset or check out over them. Do not commit or push unless the user asks.
- The Zenith desktop app is the user's live editor and may have an auto open. Never reload it, drive it or put test state into it. If you change a file it has open, tell the user to reload it. Do scratch work on copies in a temporary directory.
- Never make up a measurement. Every number you add to `robot.json` or the field file gets a provenance label: `MEASURED (who, date)`, `FROM JAVA (Class.CONSTANT)`, `SET BY HAND: reason`, or `UNMEASURED: what to measure`. Never change calibration, tuning, tag axes or Pedro constants to get a green check. Pedro tuning lives in `PedroConfiguration.java` and `PedroAdapterTest` keeps it in sync with `robot.json`; leave those values alone.
- The TeleOp intake direction is correct (team decision 2026-11-18). Autos must not flip the intake.
- Do not edit `node_modules/@horizon36596/*` (upstream Zenith). If a gap can only be fixed upstream, write it down with the file and function that causes it.
- `TeamCode/src/main/assets/autos/*` is written only by `npm run zenith:deploy`, never by hand.

## Where things live

| Layer | Files |
| --- | --- |
| TeleOp (source of truth for robot functions) | `MecanumTeleOp.java`, `RedMecanumTeleOp`/`BlueMecanumTeleOp` wrappers, `CompetitionShotPipeline.java`, `ShootingConfiguration.java`, the subsystem classes, `doc/CompetitionTeleOp.md` |
| Robot-side Zenith runtime | `AutonomousCommands.java` (command registry and argument parsing), `AutonomousOutputCoordinator.java`, `PlannerRobot.java`, `PlannerVolley.java`, `FiringCoordinator.java`, `BioBuzzRobot.java`, `BioBuzzAutoFromFile`, `AutonomousProfile.java` |
| Planner model | `autos/robot.json` (commands, conditions, kinematics, footprint, shooter), `autos/field/biobuzz.field.json` (containers, targets, zones, start rules, `rules` for the `season-biobuzz` plugin), `autos/waypoints.json`, `zenith.json` |
| Planner engine (read only) | `node_modules/@horizon36596/zenith-core/dist/`: `ledger.js` (`launchCount`, `tipHint`, `expect` handling), `ledgerConditions.js` (condition `ledger` readings, `capacity.max`), `sim/simulate.js`, `estimate.js`, `checks/season.js` (capacity, turret range), `checks/intake.js` and `checks/motion.js` (intake `mouths`). Season rules: `zenith-season-biobuzz/dist/rules.js` (`onLaunch` takes at most what the robot holds, `onCollect` stops at capacity, the legal launch area). Schema: `zenith-schema/dist/robot.d.ts`, `auto.d.ts`. |
| Team tooling and tests | `scripts/validate-autos.cjs` (checks `robot.json` against `AutonomousCommands.java`), `scripts/deploy-autos.cjs`, `scripts/zenith-project.test.cjs`, `scripts/check-zenith-apk.ps1`, `TeamCode/src/test/...` (`AutonomousIntegrationTest`, `CompetitionAutonomousTest`, `PedroAdapterTest`, `AutoVolleyRangeTest`) |
| Docs to keep true | `doc/ZenithGuide.md` (replaced the four separate guides on 2026-11-23), `ZenithFunctionCoverage.md`, `ZenithIntegrationAudit.md`, `ZenithVerification.md`, `autos/README.md` |

Confirm every claim about how the planner behaves by reading the engine code or running it. Do not guess from field names.

## Phase 1: Inventory (read only)

Build one matrix covering all three layers. Save it as `doc/ZenithParityAudit.md`.

1. **TeleOp → auto.** List every gamepad control (GP1 and GP2: buttons, triggers, sticks, stick clicks, D-pad, combinations) and every automatic TeleOp behavior: auto-aim, NEAREST cell selection, idle RPM, queue-full handling, feed inhibit, slide, lights, rumble cues, relocalization, safety stops. For each, record the Zenith action that reproduces it, whether that action calls the same subsystem method and constants (or a copy), and any behavior that differs.
2. **Each `robot.json` command against Java.** For all 52 commands, check:
   - name, parameter names, types, min/max, defaults and enum values against what `AutonomousCommands.java` actually parses (`number(a, ..., min, max)`, `argEnum`, `bool`);
   - `requires` against the resources the Java command actually leases;
   - `estimateS` against how long the Java command actually runs;
   - `stationary` and `movesRobot` against whether it drives or needs the robot to be still;
   - the `summary` text against what the code does;
   - **game-piece effects**: does it launch, collect, tip a hive or move pieces? If so, does the planner model it (`ledger.launches`, `ledger.tip`, or a documented `expect` pattern)? Commands to check include `volley`, `shoot`, `shootPreset`, `feedManual`, `gateOpen`, `intakeOn`, `intakeForce`, `loadUntilFull`, `collectPollen` and any depollinator command.
3. **Each `robot.json` condition.** Confirm its Java `BooleanSupplier` exists and matches the summary. Check whether the planner can read it (`ledger: "full" | "empty" | { quantity, min, max }`). For example, `queueFull` should map to the robot holding `capacity.max`. If it has no reading, a `branch` or `wait` on it takes the `then` side in the preview. List each such case.
4. **Robot model fields the planner uses but `robot.json` leaves out or marks unmeasured:** `capacity` (`max`, `elementKind`), `mouths` (intake geometry), `shooter.turretRangeRad`, `shooter.settleS`, `heightIn`, `kinematics.accelInPerS2`, `kinematics.maxAngularVelRadPerS`, and the footprint with the depollinator deployed. For each, find the source of truth: a Java constant, a team measurement, or none yet.
5. **Field and season model.** Check that preload holds, capacity 4, hive cell targets, legal launch areas, loading zones and start rules match the competition manual references already cited in the field file. Also check that the season plugin's ideas of launch, collect and tip match what this robot does physically.
6. **The preview against the robot, end to end.** For every auto in `autos/` and every test fixture under `TeamCode/src/test/resources/zenith/`, run the planner's ledger headlessly and compare it with what the Java runtime would do on the same file. Use `zenith-cli/dist/autoLoad.js` `loadAutoAndPlan(path, project)`, `zenith-seasons` `resolveSeason(field).rules`, and `zenith-core` `runLedger(plan, field, season)`; `project` comes from `zenith-cli/dist/project.js` `loadProject(repoRoot)`. Note every step where pieces held, launched or collected, the timing, or a branch outcome would differ.

## Phase 2: Classify every gap

- **A. The robot cannot do what the editor offers:** a command, parameter, enum value, range or resource in `robot.json` is missing, wrong or behaves differently in Java. This is a bug.
- **B. A TeleOp function has no auto equivalent,** or the auto copy drifted from TeleOp (its own constants or logic).
- **C. The robot does it, but the preview is wrong or blank:** ledger, capacity, collection, launch, tip, condition reading, timing, footprint or turret range.
- **D. A doc or summary claims more than is true,** including any "fully integrated" or "verified" claim that was never physically tested.

## Phase 3: Fix

Fix A, B and C in this repository wherever the robot's real behavior or a Java constant supports it. Then fix D.

- **A/B:** fix the Java or the `robot.json` contract. Put shared logic in the subsystem or shared helper, never a second copy. Add focused JUnit tests for each fixed behavior.
- **C (launch counts):** choose and record one consistent rule for every feeding command. Options:
  - a `ledger.launches` hint equal to capacity, relying on `onLaunch` taking at most what is held (assumes a full-length feed empties the queue; label it `SET BY HAND`, ball timing unmeasured);
  - a hint that names a parameter;
  - requiring a per-step `expect` and adding a team validation error or warning when a feeding step has none.

  Pick by what the robot really does and what keeps the editor honest. Note that `ledger.js` reports the hint number as `launched` even when fewer balls are held. If the per-step `expect` route wins, make `new-auto` and every existing auto comply.
- **C (other fields):** fill `capacity`, `shooter.turretRangeRad` and condition `ledger` readings from Java constants where they exist. Leave `mouths` and anything else unmeasured marked `UNMEASURED` and list them for the team to measure. Do not guess intake geometry.
- **Guard against this class of gap.** Add a contract check that fails when a command that feeds the shooter, runs the intake or tips a hive has no planner model, or when a condition that could have a ledger reading has none. Put it in `scripts/validate-autos.cjs` with a test in `scripts/zenith-project.test.cjs`, or in JUnit, whichever fits the existing contract checks. Consider adding the headless ledger run from Phase 1 step 6 as a team script (for example `npm run zenith:ledger <auto>`) so anyone can check a preview without the desktop app.
- After `robot.json` changes, run `npm run zenith:deploy` so the APK copy matches.
- Update every doc in the table above that the fixes touch. Correct any claim of full integration or verification that does not hold.

## Verification and report

These are shared-behavior changes across subsystems, so run the broader checks:

- `npm run zenith:validate`, `npm run zenith:test`, `npm run zenith:deploy`, `npm run zenith:check`
- `.\gradlew.bat :TeamCode:testDebugUnitTest` and `.\gradlew.bat :TeamCode:assembleDebug`, then `.\scripts\check-zenith-apk.ps1`
- `.\tools\verify-teleop.ps1` if any TeleOp-shared code changed. Decide whether simulation is needed and record the decision as `AGENTS.md` requires: the scenarios run (for example `-Sim -Scenario Mechanisms` or `Competition`), or why simulation was left out.
- Rerun the headless ledger on every auto and show the before/after launched and held counts.

End with a report in `doc/ZenithParityAudit.md` and a short chat summary covering:

- the matrix, with each gap's class and status (fixed, fixed but unmeasured, upstream limitation, needs a team decision);
- every value added, with its provenance;
- what still needs measuring or physical testing on the robot, in the order to test it (see `doc/ZenithGuide.md` §11);
- which checks ran and their results, and which were skipped. Never claim a check passed that did not run, and never claim robot behavior that was not physically tested.

Do not commit. Leave the changes for the team to review.
