# BioBuzz Zenith project

Open the repository folder containing `zenith.json` in Zenith. `autos/` is the authoritative source for routines, the command catalog, fields, waypoints and routine profiles. Edit these files through the editor; APK assets and generated Java are deployment outputs.

- `old/`: archived routines. They are not deployed and do not appear on the Driver Station; move one back to `autos/` and deploy to restore it.
- `old/pollen-navigation-test.auto.json` (archived, `PollenAuto` is `@Disabled`; remove that when restoring it): separate camera-guided collection experiment. When restored, team deployment retains its sole **Test: Pollen Navigation (Pedro + Ivy)** entry with the isolated `POLLEN_TEST` profile.
- New routines: full robot profile, one generated Driver Station entry in **Generated**.
- Team waivers live in `routines.json` under `waivers` (routine name, then finding code, then a reason string). `zenith:validate` and `zenith:deploy` print a waived finding and do not count it as an error; the editor still shows the original finding.
- `robot.json` also carries a custom `shooter.robotGeometry` block: the footprint (front 251.702 mm up / 357.283 mm deployed, rear 185.175 mm, left and right 160.35 mm each; right set symmetric 2026-11-30, so the 74.50 mm linear-slide blocker is not modelled), Pinpoint pod positions and setOffsets, turret pivot/home and Limelight mount/height/pitch. `footprint.startIn` plus `centreOfRotationIn` are what Zenith reads, so the official box carries the fore/aft offset too. Zenith v0.1.2 accepts the extension but does not draw it; the in-repo pather (`tools/path-planner/biobuzz-path-planner-v4.html`) draws those numbers on the start robot, at every path point (a move's end or a route joint) you hover or drag while placing it, with the box size, and in the generated auto header. A path point drawn after a Depollinator deploy step runs out to the deployed front until a home step, so the longer nose shows only where the arm is out. `ZenithPlannerModelTest` and `scripts/zenith-project.test.cjs` keep the block, the planner and the Java constants in sync. Change the Java constants first, then this block and the planner; do not enter the Pinpoint pod positions into the planner's separate X/Y *box-centre-to-tracked-point* settings (normally zero).

**2026-11-23:** every other routine (`integration-example`, `forward-5`, the `red-*` match routes, the `test-*` routines) and every hand-written auto wrapper were deleted; they can be recovered from git history (last present in commit `9394a02`). `autos/` now holds the red full-robot routines `red-upside`, `red-downside`, `red-2-5-tip`, `red-2-stable-tip`, `red2-triple` and `red-3-tip` (one generated **Generated** entry each). `BlueUpsideAutonomous`, `BlueDownsideAutonomous`, `Blue2Point5TipAutonomous`, `Blue2StableTipAutonomous`, `Blue2TripleAutonomous` and `Blue3TipAutonomous` run the same files mirrored for blue, so keep `frame: AUTHORED` on their aiming steps. The other Driver Station auto is the hand-written **00 Raw Forward 13 in (no Pedro)** (`RawForwardAutonomous.java`), which uses no Zenith route.

Use **UI edit/save → team deployment → APK build/install**:

```powershell
npm ci --ignore-scripts
npm run zenith:validate
npm run zenith:deploy -- --dry-run
npm run zenith:deploy
npm run zenith:check
.\gradlew.bat :TeamCode:testDebugUnitTest :TeamCode:assembleDebug
.\scripts\check-zenith-apk.ps1
```

The native editor Deploy button does not replace team deployment, which preserves the pollen profile and removes stale managed outputs after source renames/deletions. Source names must match lowercase kebab-case filenames. Saving source alone does not update the Control Hub.

Everything about the robot's features, building, testing and deploying a routine, every action and condition, and a full example routine is in the [Zenith guide](../doc/ZenithGuide.md). Print any routine's preview ledger with `npm run zenith:ledger`. Records: [parity audit](../doc/ZenithParityAudit.md), [integration audit](../doc/ZenithIntegrationAudit.md), [verification record](../doc/ZenithVerification.md). Pedro tuning blocks START until verified. Camera/shooting calibration and maximum deployed envelope remain unverified; editor preview does not prove those properties.
