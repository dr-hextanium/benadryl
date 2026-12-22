# Driver controls (Teleop Red / Teleop Blue)

One driver on gamepad1 (PS4). gamepad2 is fallbacks and manual overrides only. Code:
`opmode/teleop/DriverControls.kt` (mapping, unit tested) and `DriverControlled.kt` (wiring).
Tunables: `TeleopConfig` (keys `teleop.*`).

## gamepad1 (driver)

```
          L2 intake (hold)                         R2 SHOOT (hold)
          L1 outtake / unjam (hold)                R1 slow mode (hold)
   share --+-- options    (both held 1 s = automation off/on)
 dpad                                                  triangle  arm stow/deploy
   up    rpm trim +                                    square    aim AIM > FIXED > MANUAL
   left  turret trim CCW +        right turret trim CW         circle    -
   down  rpm trim -                                    cross     POLLEN assist (hold)
 left stick: drive (field-centric)          right stick X: rotate
 L3 (hold): relocalize at LOADING ZONE      R3 (hold): heading reset
```

| Input | Action |
| --- | --- |
| Left stick | Translate, field-centric. Forward = away from your ALLIANCE AREA (red +x, blue -x) |
| Right stick X | Rotate |
| L2 hold | Intake |
| L1 hold | Outtake (unjam). Wins over L2 |
| R2 hold | SHOOT: turret aims at the up CELL, flywheel spins for the distance, the gate feeds only when the wheel is at speed (and in AIM, when the aim is valid and the turret is on target). Release: gate closes, flywheel back to idle |
| R1 hold | Slow / precision drive |
| R3 hold | Heading reset (hold `teleop.resetHoldSec`, 0.3 s; fires once per hold): the way the robot faces becomes "forward" |
| L3 hold | Relocalize (hold `teleop.resetHoldSec`, 0.3 s; fires once per hold): robot back flat on your side wall, centered on your LOADING ZONE, facing the field |
| Triangle | Depollinator stow / deploy |
| Square | Aim fallback: AIM (auto) -> FIXED (turret straight) -> MANUAL (gamepad2 right stick) -> AIM |
| Dpad left / right | Turret trim +/- 1 deg (AIM only), max +/- 10. Kept for the whole match |
| Dpad up / down | Flywheel trim +/- 50 rpm, max +/- 400. Kept for the whole match |
| Cross hold | POLLEN assist: the robot turns toward the nearest POLLEN the Limelight sees while the left stick translates; the right stick past 0.2 takes the turn back. Needs `vision.pollenEnabled` (off by default: the CAD camera pitch cannot see the floor, docs/LIMELIGHT.md). Tag tracking and vision relocalization pause while held |
| Options + Share held 1 s | Automation off; again to turn it back on. Amber triple rumble |

The turret tracks the up CELL in AIM even while R2 is released (`teleop.preAim`), so the shot
starts as soon as the wheel is ready.

"Aim valid" is debounced so a distance on the edge of the shot envelope does not chatter the gate
or the flywheel: in range after `teleop.rangeEnterMs` (100 ms), out after `teleop.rangeExitMs`
(250 ms), never flipping faster than `teleop.rangeMinToggleMs` (400 ms). While briefly out, the
flywheel holds the last valid distance speed. A lost or implausible pose drops it at once. The
distance speed uses the off-axis shot window (approach angle), not only the distance.

Automation off means: AIM runs as FIXED, flywheel uses the gamepad2 preset, intake jam
auto-reverse off, vision relocalization, HIVE tag tracking and POLLEN assist stopped. Driving, manual controls
and the never-feed-below-speed interlock keep working.

## gamepad2 (operator, fallbacks only)

| Input | Action |
| --- | --- |
| Right stick X | Manual turret (when aim mode is MANUAL or turret forced manual) |
| Left stick Y | Manual Depollinator (when forced manual) |
| L2 hold | Spin the flywheel at the preset (shoot without gamepad1) |
| R2 hold | Manual feed: gate opens once the wheel spins, at speed or not. Works only after a spin-up timeout (wheel not ready for `shooter.spinUpTimeoutMs` since it last lost readiness), with the shooter DEGRADED (open loop), or with the FEEDER override on |
| Dpad up / down | Preset FAR / NEAR (used when AIM is off or invalid). Presets are distances (`shooter.nearDistanceIn` 50 in, `shooter.farDistanceIn` 90 in); the rpm comes from the shot model (`shot.*`) |
| Triangle | HIVE: flip which CELL is up (when tracking is wrong) |
| Share | Clear faults (shooter cutoff, intake jam give-up) |
| Options | Debug telemetry on / off |
| L1 held + button | Toggle FORCE MANUAL on that subsystem |
| R1 held + button | Toggle OFF on that subsystem (R1 wins if both held) |

Override buttons (with L1 or R1 held):

| Button | Subsystem | Forced manual means |
| --- | --- | --- |
| Cross | Intake | raw power, no jam logic |
| Circle | Shooter | open loop |
| Square | Turret | MANUAL stick |
| Triangle | Feeder | feed when spinning, not only at speed |
| Dpad up | Depollinator | left stick moves it |
| Dpad down | Drive | robot-centric |
| Dpad left | Vision | no relocalization |

## Feedback (rumble and gamepad lightbar; the robot has no LEDs)

| Event | When |
| --- | --- |
| SHOT_READY | R2 held and the wheel just reached speed (once per arrival) |
| SHOT_FIRED | Each counted shot |
| INTAKE_JAM | Jam auto-reverse gave up |
| TURRET_JAM | Turret feedback says it stopped short of its command (holds, then retries) |
| FALLBACK_ENGAGED | A subsystem fell back (including turret feedback lost, once), or automation toggled |
| TIME_60 / TIME_20 | 60 s and 20 s of teleop left |
| LOW_BATTERY | Battery sagged low (once per match; flywheel idle off, intake power scaled) |
| HEADING_RESET / LOCALIZATION_RESET | R3 / L3 confirm (automatic vision corrections are silent) |
| HIVE_TIPPED (tap then buzz, purple) | The Limelight saw our HIVE TIP, the aim switched CELLS. Once per TIP; manual toggles and shot counting never fire it |
| FALLBACK_ENGAGED | Also: the Limelight dropped out (disconnected, no data, hung). Vision features stop until it is back |

Every event has a cooldown and priority (`feedback/`), so nothing spams.

## Telemetry

Match: five lines (mode, shot state with trims, HIVE up CELL and confidence, faults, loop rate),
every 250 ms. Init: start pose source plus a three-line control hint. Full subsystem detail:
gamepad2 options or `teleop.debugTelemetry`.

## Bad heading or pose (direct drive)

If the localizer reports a NaN, off-field or teleported pose, the wheels stop for one loop, then
the robot drives robot-centric on its own mecanum mix (Pedro bypassed), shown as `DIRECT DRIVE`
with one amber triple rumble. It returns to field-centric after `drive.resumeLoops` good loops.
A heading teleport needs R3: point the robot away from you (your forward) and hold R3 to
re-seed the heading.

## Start pose

The auto handoff pose (saved at auto stop) and HIVE state are used when valid and younger than
`teleop.handoffMaxAgeSec`. Otherwise the robot assumes the audience-wall start and init shows
"FALLBACK, hold L3 at LOADING ZONE".
