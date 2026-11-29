# BioBuzz Zenith project

Open the repository folder containing `zenith.json` in Zenith. `autos/` is the authoritative source for routines, the command catalog, fields, waypoints and routine profiles. Edit these files through the editor; APK assets and generated Java are deployment outputs.

- `pollen-navigation-test.auto.json`: separate camera-guided collection experiment. Team deployment retains its sole **Test: Pollen Navigation (Pedro + Ivy)** entry with the isolated `POLLEN_TEST` profile.
- New routines: full robot profile, one generated Driver Station entry in **Generated**.

**2026-11-23:** every other routine (`integration-example`, `forward-5`, the `red-*` match routes, the `test-*` routines) and every hand-written auto wrapper were deleted; they can be recovered from git history (last present in commit `9394a02`). The only autos left are `pollen-navigation-test` here and the hand-written **00 Raw Forward 13 in (no Pedro)** (`RawForwardAutonomous.java`), which uses no Zenith route.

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
