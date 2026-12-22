# Competition TeleOp

`Mecanum TeleOp - Red` and `Mecanum TeleOp - Blue` (group **Competition**) share all their code in `MecanumTeleOp`; the two classes only set the alliance and its corner pose. A printable picture of the controls is in [controller-map.png](controller-map.png) (it does not show the later GP2 left-stick slide jog).

## Before START

1. Slide fully down, turret within about 120° of robot-right, robot still.
2. Wait for the turret to show **HOMED** and the Pinpoint to be ready.
3. Give the robot a field position, in one of three ways:
   - **After an auto:** wait for *Auto pose handoff: APPLIED* (same alliance, at most 60 s old).
   - **Corner:** press GP2 D-pad Left with the robot in its corner (below).
   - **Camera:** point the Limelight at a raised hive cell until *Field localization* reads LOCALIZED.

## Controls

### Gamepad 1: driver

| Control | Action |
| --- | --- |
| Left stick / right stick X | Drive / turn (robot-centric, full speed even while aiming) |
| **RT** (hold) | Aim the turret at the nearest cell of your hive |
| **RT + LT** (hold) | Shoot as soon as the shot is ready. LT alone does nothing |
| **A** (hold) | Manual feed: fires now, skips every readiness check |
| RB / LB (hold) | Force intake and loading in / reverse the intake only |
| RB + LB (hold) | Purge: intake and transfer both reverse at full power |
| B / X | Slide (shot blocker) up / down |
| Left / right stick click | Depollinator home (up) / deploy (down) |

### Gamepad 2: operator

| Control | Action |
| --- | --- |
| **LT** (hold) | Block shooting: gate closed, transfer stopped. Beats every feed and the purge |
| RT (hold) | Manual feed, same as GP1 A |
| RB / LB (hold) | Same as GP1 |
| Right stick X | Turn the turret by hand. While GP1 RT is held, trims yaw instead (±10°) |
| D-pad Up / Down | Hood trim, 0.5° steps (±5°) |
| Y / A | Flywheel trim, ±50 RPM steps (±500) |
| **B** (hold) + D-pad Up / Down | Transfer power for automatic shots, 0.1 steps (0.3-1.0, starts at 0.7) |
| D-pad Right | Clear all three trims |
| D-pad Left | Set the field position from the corner |
| X | Re-home the turret (also clears trims) |
| Left stick Y | Slide fine control, up to 30% power. Letting go holds the slide |
| Right / left stick click | Slide up / down |
| Back | Show or hide full diagnostics |

When two people press opposite things: slide down beats up, depollinator home beats deploy, and opposite bumpers stop collection (except the GP1 purge).

## How shooting works

- **Target.** The nearest cell of your own hive, chosen from field position. It switches 5 cm past the midline so it doesn't flicker. The robot does not know which cell is raised: **drivers decide when to shoot.**
- **Hood and flywheel** follow the shot table for the current distance all the time, not only while RT is held. Without a position they use the 3000 RPM idle.
- **Ready** means homed, positioned, yaw within 3°, hood settled and flywheel within 100 RPM, all steady for 0.05 s. Once feeding, the flywheel may dip up to 160 RPM before the feed pauses.
- **Feeding is continuous.** The gate opens and the transfer starts in the same loop, and both run until a trigger is released or readiness is lost. A ball already moving may still leave.
- Moving does not block a shot. There is no lead for robot motion, so shooting on the move is the driver's risk.
- Collection keeps running while aiming and pauses while feeding.

The table covers 12-60 in from the turret pivot to the opening and is extended in a straight line beyond that. Values are in [Tuning](Tuning.md#shot-table).

## Field position

The Pinpoint tracks position; the Limelight only corrects it. Camera corrections use raised hive tags from either alliance, seen while the robot and turret are nearly still.

| Situation | What happens |
| --- | --- |
| No position yet | 3 agreeing frames set it |
| Camera and odometry differ by less than 4 cm and 1.5° | Nothing |
| Differ by more, for 5 frames | Drift is blended out over 0.4 s |
| Differ by more than 0.5 m or 8° | *Camera pose check* appears. 10 agreeing frames over 0.5 s with 2 or more tags re-set the position |
| Camera sees nothing | Odometry carries on. Shooting is not blocked |

### Corner reset (GP2 D-pad Left)

Put the robot in the corner **opposite your pollen depot**, rear and left side against the walls, front pointing in along the end wall.

| Alliance | Corner | Heading | Pose (m) |
| --- | --- | --- | --- |
| Blue | Audience right | 180° | (1.643625, -1.668450) |
| Red | Far left | 0° | (-1.643625, 1.668450) |

Hold still. The turret looks for tags for up to 3 s, then telemetry shows **VISION REFINED** or **CORNER ONLY**. CORNER ONLY is normal: from the corner the tags sit just below the camera's view. The press is refused if the Pinpoint is not settled; press again.

If aiming is off mid-match, do a corner reset or show the camera two raised tags. GP2 X only re-homes the turret.

## Lights

| Light | Colours |
| --- | --- |
| 1 Intake | Estimated balls: 0 white, 1 red, 2 orange, 3 yellow, 4 green. Blinks white while feeding |
| 2 Shooter | Yellow spinning up, green ready, violet feeding (blinking = manual), red blocked or fault |
| 3 Position | Red turret fault, yellow not homed, orange no field position, green ready to aim |
| All three blink red for 2 s | New fault: turret homing, slide, Pinpoint or firing |

The ball count is a driver aid from sensor blips and intake current. No shot decision uses it.

## Rumble

| Pad | Feel | Meaning |
| --- | --- | --- |
| GP1 | Two strong pulses | Queue just became full |
| GP1 | Steady light rumble while RT is held | Not ready yet. **When it stops, press LT** |
| Both | Two short blips | 20 s left |
| Both | One long rumble | 5 s left |

The clock starts at TeleOp START. Logitech F310 pads cannot rumble.

## If something is wrong

| You see | Do this |
| --- | --- |
| *Shot* line says WAITING FOR AIM / HOOD / RPM | That check is not met yet. A low battery often shows as RPM |
| BLOCKED | GP2 LT is held |
| Flywheel stays at 3000 | No field position. Use a corner reset or show the camera a tag |
| Slide FAULT | It stalled, moved the wrong way or timed out. Press up or down to retry. Was it fully down at INIT? |
| Two balls, a pause, then two more | Hold RB during the volley to keep balls coming, then check battery and transfer current. Don't widen the RPM tolerance |
| Turret turns away from the goal | Check pod directions with **Test: Pinpoint Odometry Only** |
