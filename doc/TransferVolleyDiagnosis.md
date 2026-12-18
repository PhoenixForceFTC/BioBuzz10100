# Transfer "two balls, pause, two balls" diagnosis (2026-12-06)

> **Update 2026-12-17:** the values below are from 2026-12-06. Current values are a 160 RPM keep-feeding limit, a
> 45 ticks/s bang-bang threshold (about 69 flywheel RPM) and 0.7 transfer power. See
> [the loaded 4-ball tune](ShooterVelocityTuning.md#december-17-2026-loaded-4-ball-tune).

Symptom reported: in **Test: Intake + Index + Shooter**, a held rapid-fire (continuous) volley
fires two balls, pauses, then fires another two; on a fresh battery the same volley fires at
random intervals with no rhythm. Both transfer motors were checked and turn the correct way.
The behaviour is new since about 2026-11-20, and a held rapid fire in **Mecanum TeleOp - Blue**
currently runs continuously.

**Most likely reading of the evidence:** the volley is being *starved*, not broken. Since the
2026-11-18/19 single-stage change both transfer motors drive one linkage with no separate back
rollers, and while a shot is authorized the intake is deliberately stopped, so the queued balls
leave only as fast as the launch wheels can reach them — in bursts of two. The flywheel's
keep-feeding window adds a short repeatable pause after each loaded burst; that gate got *faster*
on 11-20, so it is not the new behaviour. Battery-dependent randomness points at the open-loop
transfer and the current it draws - either how the balls arrive (item 1) or the hub's limit
(item 3) - not at the firing logic. The tests in section 6 confirm or reject this in about a
minute. **No behaviour was changed.**

## 1. The transfer never stops itself during a continuous feed

While `FiringCoordinator.feeding()` is true, `TransferController.update` sets

```java
stage1 = feed ? (feedStage1 ? power : 0) : (!pause && (...)) ? power : 0;
```

and `TransferSubsystem` writes that one value to **both** linked motors. Nothing in
`TransferController`, `TransferSubsystem` or `IntakeQueueController` contains a timer, a stall limit
(removed 2026-11-19), a jam detector or a feed window that could interrupt a continuous feed. A
pause while the button is held therefore comes from one of exactly four places:

| Stop condition | Where | Applies to |
| --- | --- | --- |
| **Shot gate**: leaves `FEEDING` because the keep-feeding check dropped (`!looseTracking`), or never enters it because the solution is invalid (`!hardValid`) or the flywheel is stopped (`flywheelStop`) | `FiringCoordinator.update` | automatic feed only; manual bypasses every readiness check |
| **Operator**: inhibit (GP2 LT), request released, or the bench disarming | `CompetitionShotPipeline.feed`, `IntakeShooterTestController.update` | both |
| **Feed ended**: `feeding()` false and `pauseLoading` keeps stage 1 off until the next feed | `CompetitionShotPipeline.feed` | both |
| **Hardware**: a jam, a sagging pack, or the hub's own motor-driver limit | hardware | both |

The two shot-gate exits read differently, which is what makes the telemetry diagnostic: loose
tracking loss enters `RECOVERY` ("Tracking / RPM dropped; committed ball may still exit"), an
invalid solution enters `INHIBITED: <reason>`.

The intake is also deliberately stopped during any shot:
`IntakeQueueController.update(..., pauseAutomatic = inhibit || shootingBusy || !intakeAutomatic)`
returns 0, and `full` returns `FULL_QUEUE_INTAKE_POWER = 0`. The RB bumper overrides that
(`if (forwardBumper || reverseBumper) return ...`), which is the only way to keep collecting
during a held shot.

### Which control was the "force shoot"?

It decides the branch. On the bench, GP1 B and GP2 RT are `manualFeed`, and `FiringCoordinator`
skips every readiness check for a manual feed (`if (!manual && ...)`). On those two controls the
shot gate cannot pause the feed, so a pause there is supply, power or a released/disarmed state —
go straight to section 6 steps 1-2. GP1 RT + LT is `automaticFeed` and is the only bench path the
shot gate can cut.

### Why Blue may be continuous for free

In `MecanumTeleOp` a rapid fire on **GP1 A** or **GP2 RT** is also `manualFeed`
(`manualFeedHeld = gamepad1.a || gamepad2.right_trigger > TRIGGER_DEADBAND`), so a held A in Blue
is continuous *by construction* — it never consults the flywheel, the turret or the solution. If
Blue's rapid fire is A, its working volley says nothing about the bench and both reports fit one
cause: only the bench RT + LT automatic feed can be cut. If Blue's rapid fire is RT + LT and still
continuous, the difference is in the solution/pose path (ranked item 4 below), not in the transfer.

## 2. The keep-feeding window explains a pause, but only a short one

- `TurretSubsystem.SHOOTER_LOOSE_READY_TOLERANCE_RPM = 133.3` keeps a feed alive.
- `TurretSubsystem.SHOOTER_READY_TOLERANCE_RPM = 100.0` restarts it, held for
  `READY_STABLE_SECONDS = 0.15`.
- `ShooterVelocityTuning.FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND = 80` ticks/s is **171.4 RPM** at
  28 ticks/rev.

`ShotCoordinator` compares the absolute RPM error:

```java
boolean loose = angleReady && turret.isHoodTracking()
        && Math.abs(turret.getShooterCurrentRpm() - solution.rpm) <= SHOOTER_LOOSE_READY_TOLERANCE_RPM;
```

Whenever a gulp drags the wheel below target − 133, the feed stops for the whole dip plus 0.15 s at
±100. That is a real, repeatable pause, but bounded: `ShooterVelocityTuning.fusionPower`
applies full power beyond 171 RPM of error and, at the window edge, already commands less duty than
holding 3000 RPM needs. At 12 V the hold duty under that fit is about 0.574 and the law commands 0.447 at 133 RPM
fast (0.510 vs 0.397 at 13.5 V), so the wheel is **decelerating back into** the window, not
coasting out of it. With the 6100 RPM-at-14 V fit the code carried at that time, the law's equilibrium
sits about 4 RPM below target (about 72 RPM slow under the older 5400 RPM fit) - inside the
keep-feeding window either way, and independent of pack voltage.
Recovery is therefore a few hundred milliseconds, and a fresh pack gives *more* torque, i.e. a
shorter recovery - the opposite of the reported battery effect.

So the shot gate is worth checking (it is the only thing that can close the gate mid-volley), but
on its own it does not explain a long pause or battery-dependent randomness. Something else has to
supply the balls, and that is what changed:

## 3. What changed around 2026-11-20

The transfer/feed code itself is **unchanged since 2026-11-19** (`git diff 4562b00..HEAD` on
`TransferController.java` and `FiringCoordinator.java` is empty; `TransferSubsystem` only gained
comments and `QUEUE_CAPACITY_BALLS`). Everything that changed the *feel* of a volley landed in the
days before the report:

| Date | Commit | Change | Effect on a held volley |
| --- | --- | --- | --- |
| 2026-11-18 (hardware) / 11-19 (commit) | 2fea707 | Single-stage transfer: `transfer_motor_2` moved from the back rollers (stage 2) onto the stage-1 linkage; back rollers removed; motor 2 `REVERSE` → `FORWARD` | The dedicated "pull from the intake / launch the top ball" rollers are gone. The same wheels must now drag balls in from the intake **and** fling them out. |
| 2026-11-19 | 2fea707 / 4562b00 | Competition became CONTINUOUS-only (staggered mode and its GP2 B toggle removed); transfer stall guard removed | Removed the closed-gate stage-1 run (`closedGateStage1`) that used to keep the queue advancing through a readiness wait in staggered mode. No stall cut-off protects the motors now. |
| 2026-11-20 | 91041b3 | Flywheel fusion retuned (`kS` 0.05→0.04, `kV` refit from 5400→6100 RPM at 14 V, `kP` 0.001→0.0021); bench gained the open-loop-max toggle | `kP` doubled and the steady-state error stays inside the keep-feeding window under either free-speed fit (~47 RPM slow with the 5400 RPM fit, ~4 RPM with the 6100 RPM fit), so dip recovery got *faster*. This retune argues against the shot gate being the new behaviour. |
| 2026-11-21 | a9d7354 | The bench switched to the competition coordinator (`CompetitionFeedController.firing()`, immediate continuous feed, 3° yaw check) | The bench now pauses exactly like competition. |

**Build identity:** with the sources unchanged, a stale build is also a candidate. Confirm the hub
is running a full install of this commit (`tools/deploy.ps1 -Full`), not a Sloth hot reload from
before 11-20: `AGENTS.md` notes hot reload is for existing Java and is not verified to register new
OpModes, so a mixed reload reproduces "new behaviour with unchanged code" exactly.

## 4. The old code had a second stage

`git show ff922cb:...TransferController.java` (2026-11-17) still had two stages, and stage 2 was
driven **only during a feed** —

```java
stage2 = feed ? power : 0;
```

— while stage 1 could be held off with `feedStage1`. A shot therefore had a dedicated launch
burst. That is the piece of hardware the single-stage change removed, and it is the most direct
explanation for balls arriving in twos with a gap: with the intake intentionally stopped during a
shot, the last balls of the queue are pulled only by the wheels that are simultaneously trying to
launch the first ones.

Related, older and smaller: since 2026-10-27 `IntakeQueueController` returns
`full ? fullQueuePower : 1` (it used to reverse the intake when the queue became full), and
`FULL_QUEUE_INTAKE_POWER` has been 0 (stop, never reverse) since 2026-11-12. A ball parked in the
sensor beam now has nothing to nudge it out, and `full` stays latched until the sensor reads LOW.

## 5. Ranked conclusions

The grouping and the pause are separate questions, so they are ranked separately.

1. **The grouping (two, then two) — supply and linkage.** Since 11-18 there are no back rollers,
   and since 11-19 there is no closed-gate stage-1 run; during a shot the intake is also stopped.
   The four queued balls leave in what the launch wheels can reach, then the rest have to be dragged
   in, and nothing follows until the operator releases or holds RB. Battery dependence fits this
   path: the transfer is open loop at 1.0, so a fresh pack runs it faster and harder, which changes
   how the balls arrive and how much current the hub sees. *Confirms if:* `Feed state` stays
   `FEEDING` for the whole pause and the transfer current stays high while `S1` is 1.00 (motors
   loaded, not commanded off).
2. **The pause after each burst — the flywheel shot gate (bounded).** `Lowest flywheel RPM in
   last/current feed` drops below `selected − 133`, `Feed state` goes `RECOVERY` → `PREPARING`, and
   `Feed starts (shot attempts)` increments more than once per held volley. *Confirms if:*
   `FEED STATUS` flips to "Tracking / RPM dropped; committed ball may still exit" during the pause,
   or `Shot` reads `INHIBITED` because the solution went invalid. Expect a few hundred
   milliseconds, not seconds.
3. **Power/thermal — the other half of the battery clue.** Two linked 5203 motors at 1.0
   into a jam draw about 9 A each; the stall guard was removed on 11-19 and the transfer overheated
   on 11-16. A fresh pack raises those currents and the transfer's speed. *Confirms if:* `Transfer
   current (A)` for both motors collapses while `Transfer STATUS` still shows `S1 1.00`, the battery
   line sags on each burst, or the Driver Station/hub log shows an over-current or missed-connection
   message.
4. **Stale pose (competition automatic feed only).** `ShotPlanner.MAX_SAMPLE_AGE_SECONDS = 0.1` and
   `solution.valid` false → `INHIBITED` → gate and transfer stop. Any loop hiccup over 100 ms
   (Dashboard at 20 Hz, Limelight, I2C) drops an automatic shot for 0.15 s+. *Confirms if:* the
   `Loop (Hz)`/period line spikes and `Shot` reads `INHIBITED`. Checked and ruled out: the hive-side
   hysteresis in `TeleOpFieldReference.nearestSide` prevents the target from flip-flopping at the
   field centre.

The bench cannot hit 4 (it has no `ShotCoordinator`), so a bench pause is 1, 2 or 3.

## 6. The tests that separate them

0. **Ten-second check:** stop the volley, press **GP1 LS** (open-loop max), release every trigger
   and bumper so the bench re-arms, then hold RT + LT again. Open-loop max clamps
   `readinessRpm = min(measured, selected)`, so once the full-voltage flywheel is above the selected
   RPM both `atSpeed` and `feedReady` stay true and the RPM part of the shot gate cannot cut the
   feed (yaw and hood still can).
   - Volley becomes continuous → the RPM window was the pause.
   - Volley still groups → supply or power. The flywheel also runs harder here, so treat this as a
     quick first cut, not a controlled experiment.
1. **Test: Transfer Only** (`TransferTestOpMode`), four balls, hold RB: repeated timed gate-open
   feeds with the flywheel never initialised and readiness forced valid.
   - Smooth rhythm → the transfer and gate are healthy; the pause is the shot gate.
   - Two-and-pause rhythm again → mechanical/electrical; watch `Transfer current` and the motor
     connection info while it stalls.
2. **In Test: Intake + Index + Shooter**, hold the volley for ten seconds and read `FEED STATUS`,
   `Feed state | reason`, `Feed starts (shot attempts)`, `Feed flywheel actual / selected` and
   `Lowest flywheel RPM in last/current feed`. Then repeat holding **RB as well**.
   - With RB held the volley runs continuously even though `Feed state` still dips to `RECOVERY`
     between pairs → the gate was not the blocker; supply was.
   - RB changes nothing and the state never leaves `FEEDING` → power/mechanical.
3. Repeat on a partly discharged pack. If the grouping tightens, the open-loop transfer's speed or
   current is involved (ranked 1 or 3), not the flywheel gate.

## 7. Candidate fixes (team decision, not applied)

- **Restore supply during a shot:** allow the intake to keep running (or pulse) while
  `shootingBusy`. Operator workaround today: hold RB during the volley.
- **Keep the queue loaded through a readiness wait in continuous mode** (the `closedGateStage1`
  behaviour staggered had), so the next pair is at the gate when readiness returns.
- **Re-examine the 11-18 linkage:** if the two-motor single stage cannot pull balls in while it is
  also launching, that is a mechanical fix (restore a pull roller, or give the intake a short feed
  pulse during a shot), not a software one.
- **Do not** widen `SHOOTER_LOOSE_READY_TOLERANCE_RPM`; `doc/ShooterVelocityTuning.md` explicitly
  rules that out ("A low battery or continuous ball load can reduce achievable speed. Do not widen
  readiness tolerance to hide that."). Do not narrow the fusion bang-bang band either: it would
  slow dip recovery and lengthen the pause.

If the motors are physically stalling while commanded 1.00, that is the hub's current limit or the
11-18 linkage, not the firing logic: no path in the current code sends them two different commands,
a direction error, a feed window, or a stall cut-off.
