# Lessons from jimmy-2 (DECODE CRI robot)

Source: ~/StudioProjects/jimmy-2 (master, paths below are under
`TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`), its git history (189 commits, the first ~90 are FTC SDK and template history),
BUGS.md, TODO.md, PLAN_turret_encoder_filtering.md, ~/dev/ref/napoleon, ~/dev/ref/cookbook.
Robot-specific numbers (gains, presets, offsets, poses, servo ranges, gear ratios) are NOT carried over. Every one is a "tune again" item.
Where this file conflicts with docs/ARCHITECTURE.md, ARCHITECTURE.md wins (jimmy-2's "always commit" and "Panels in matches" habits are not ours).

## 0. Meta-lessons

- Manual presets plus static aim won. The owner built a kinematic ShooterModel, a distance ShotTable, shoot-on-the-move (SOTM) and yaw-rate feedforward. In the final teleop, shots are 3 hand-tuned (power, hood) presets, the turret locks statically on the goal, SOTM is off (`SOTM_ENABLED`, 694e9ed) and yaw FF is off (`ANGULAR_FF_ENABLED`, 99e6f94). Physics models cost weeks and shipped disabled.
- Docs drift from shipped code unless something enforces them. As of the last commit:
  - `Launcher.BANG_BANG_ENABLED = true` and `SPINUP_CURRENT_LIMIT_A = 12.0`, but TODO.md says both are OFF.
  - `Globals.DEBUG_TELEMETRY = true`, but TODO.md says "leave OFF in matches".
  - Intake gate is `1.0 / 0.795` in code, `0.700 / 0.445` in TODO.md.
  - TODO.md lists hood `0.25 / 0.905`, code has `0.845 / 0.465`.
  Rule: match-critical flags live in code and get a test or a startup telemetry banner. Tuned values live in `tuning.json` (ARCHITECTURE.md), never in prose.
- "Competition-tested but subtly wrong" code (double `scheduler.run()`, BUGS.md B1) is expensive to fix because tuning absorbs the defect. Build the loop correctly on day one.
- Hardware is not available until January. The JVM test suite (hand-rolled fakes, `src/test/`, ~285 tests) caught most logic bugs. It cannot catch sign errors built from the same convention as the code (BUGS.md B3).

## 1. Bugs and the rules they imply

### Library traps
1. Pedro `Vector(a, b)` is POLAR (magnitude, theta). `Vector(72.0, 72.0)` is not field center (be6bdc0). Use `Vector(Pose(x, y))` for cartesian. Wrap field-point construction in one helper and ban the raw ctor.
2. Pedro `Pose` is immutable. `pose.heading = x` compiles and does nothing (BUGS.md "non-issues", the dead line in the old reset binding). Relocalize with `follower.pose = Pose(...)`.
3. Heading is radians everywhere. `Math.toDegrees(deg)` stored ~2119 rad for the reset heading (0770aec). Name variables `headingRad`, `headingDeg`. Keep a unit test asserting every constant pose has `|heading| <= 2*PI`. (jimmy-2 `BaseTemplate.face()` still has radian values in locals named "degrees".)
4. FTCLib `ParallelCommandGroup` throws at construction if two members share a requirement. jimmy-2 "solved" it by declaring NO requirements on any command (`command/CommandTemplate.kt`). That removes interruption and default commands. napoleon's `Command` (`requirements`, `perpetual`, `busy()`, `end(interrupted)`) is the better cure: if BIOBUZZ keeps FTCLib, declare requirements and never put two same-subsystem commands in one parallel group. If using napoleon-style, real requirements plus `end(interrupted)` fix the stuck-actuator class below.
5. `DcMotorEx.getCurrent()` is not in the bulk read. Each call is its own blocking I2C transaction. jimmy-2 reads it only if the current limiter is enabled (`hardware/subsystem/Launcher.kt` `read()`).
6. `stop()` called from inside a command does not end the OpMode (BUGS.md B7). The final jimmy-2 fix was `AutoBuilder.stopOpMode()` routing to the template's `stop()`, which saves the pose. Call `requestOpModeStop()` or zero actuators explicitly.

### Loop and lifecycle
7. Exactly one `scheduler.run()` and one `follower.update()` per loop (BUGS.md B1; the double tick made `follower.update()` fire 4x per auto loop, and auto timings were tuned against that). See `opmode/template/BaseTemplate.kt` `loop()` and `hardware/Robot.kt` `read()/update()`.
8. `reset()` must seed every WRITE target, not just the hardware (BUGS.md A1, 18e66f8). `Launcher.reset()` parked the hood at `HOOD_HIGH` but `targetHoodPosition` defaulted to 0.0, so the next `write()` slammed the servo into a stop at TeleOp start. Rule: `reset()` sets target fields, then a test does `reset(); write()` and asserts the output.
9. Never read `Globals.isRed` (or any nullable global set in `init`) in a field initializer (cd06c0c). Blue silently ran Red targets because the global was null at construction. Pass alliance as a constructor param. Never `?: true` an unknown alliance (0dc0f12). Fail safe by holding position, do not guess, do not throw mid-match.
10. Auto start pose must equal the path's first point (TODO.md section 10: `RedPrism6(Pose(109,160,270deg))` vs original `Pose()` = (0,0,0)). Derive the start pose FROM the first path point in code, not by copy.
11. Same-class OpMode `@Autonomous` names are a match-day hazard: `RedClose12Old` showed up as plain "Red Close 12" (BUGS.md B5). Old autos get deleted or `@Disabled`. Names follow `<Alliance> <Plan>` with a test that asserts uniqueness.
12. Auto to TeleOp pose handoff was dead code (`AUTO_RECOVERY_POSITION` never written, B4) until 8759f10. Write the pose in `stop()` of every OpMode, persist in `Globals`, and keep a robot-centric escape hatch (see section 3).

### Autos
13. Orphaned commands. Inside the `auto { }` DSL a bare `OpenGate()` or `StopIntake()` constructs and discards the command (48dd0dd fixed RedPrism6 and RedFar6). It is STILL present on master: `opmode/auto/prism/RedPrism6.kt` has a bare `StopIntake()` after `follow(paths.SecondChain)`. A comment is not a fix. Make commands constructible only through builder methods, or add a Kotlin `@CheckResult`-style test/lint, or have the builder track unadded commands and throw at init.
14. Instant start commands never stop the actuator. `FeedLauncherArtifacts` (IntakeIn + OpenGate) sets power once and `isFinished` immediately, so `deadlineWith(WaitCommand)` does not stop it (a914f5d). Every feed/intake step in an auto needs an explicit stop, or use a timed command that ends in `end()`.
15. `AutoBuilder`'s DSL marker (`command/auto/AutoBuilder.kt` `@AutoDsl`) is good: it blocks a nested `follow()` from resolving to the outer builder. Keep it.
16. Never reuse a command instance in two places (FTCLib throws or misbehaves). Always construct fresh inside the DSL.

### Turret (relevant if BIOBUZZ has one)
17. Wrong sign or gear-mesh convention is runaway-class (BUGS.md B3). Tests cannot catch it. Bring-up step: low power, confirm +power increases the reported angle BEFORE any closed loop.
18. Soft-stop guard on the estimated angle (4539a7e): the turret slammed its stops at first lock because of an extreme target. Clamp target, soft-stop drive, and hold at the nearest limit when the goal is behind the robot instead of unwinding the long way (cee298f).
19. `kStatic * sign(error)` bang-bangs across the setpoint every loop and buzzes (6c47b18). Lowering kP does not help. Fix: smooth kStatic ramp near zero, hold deadband that cuts power when settled, tiny anti-windup kI that only accumulates at a settled setpoint (cee298f). The real root was mechanical (~0.30 breakaway from a too-tight idler mesh). Check mechanics first.
20. `isAtTarget()` tighter than the hold deadband never becomes true and hangs any sequence waiting on it (ef49269). Effective tolerance = `max(tolerance, deadband)`.
21. Two-encoder vernier/CRT decode amplified noise ~13x and flipped revolutions by 31.5 degrees (PLAN_turret_encoder_filtering.md). The shipped fix was NOT the planned filter, it was dead-reckoning on the motor encoder with a slow absolute correction (cee298f). If BIOBUZZ has only one absolute encoder, use the same shape: motor ticks predict, absolute reading corrects slowly, one-time cold-start decode.
22. Turret PID runs during auto `init_loop` (BUGS.md B6). With bad offsets that drives into a stop before START. Gate turret output on a `started` flag or a calibrated flag.
23. Turret trim must be zeroed when localization is reset (0a7b783): the trim compensated for the OLD pose error.
24. Do not run the turret toward a heading from a stale pose under follower decimation. `PINPOINT_DECIMATION_N = 2` (36137bd) reduced loop time, but SOTM needed a self-computed velocity (e4cb2fd, 78a858e) to stay correct. Do not decimate unless loop time forces it, and not at all if you drop SOTM.

### Flywheel
25. Bang-bang flywheel needs FLOAT zero-power and a hysteresis band (d0e485b). With BRAKE it brake-pulses every above-target loop. Without hysteresis it chatters at the boundary. Also: non-finite TPS or target must fail to "coast", and never write NaN to a motor (same commit).
26. Flywheel at-speed cue must be hysteretic (a0b08e5): enter at 5%, re-arm only after leaving 10%, otherwise rumble machine-guns. Rumble is a short ~160 ms single pulse.
27. Auto-tuner sweep bug (7910423): the per-level timeout was measured from phase entry, not level entry, so after a few seconds every remaining level timed out and the top levels (which set MAX_TPS) were skipped. Settle detection on raw TPS latched a still-climbing value. Rule: timers reset per level, settle = filtered value inside a tight band for a long dwell AND a minimum climb time, record best estimate on timeout instead of dropping the point.
28. Flywheel start power and displayed scalar disagreed (BUGS.md B8: 0.71 vs 0.64), so the first dpad trim stepped DOWN. One source of truth for the selected shot, and the HUD reads that source.

### Tooling
29. Debug OpModes must be dead-man and zero on release (64a96dc: MotorDirectionDebugger latched at full power). Debug OpMode that borrows teleop drive must command zero explicitly (2d60289: tuner could self-drive off a stale vector).
30. Hardware names in one file only (fe3c451 moved drivetrain names to `hardware/Names.kt` after debug OpModes hardcoded them). BIOBUZZ already has `core/HardwareNames.kt`.
31. Build-breaking typo (`PointTow    ards`, 0dc0f12) shipped because the changes were not compiled. Compile before commit. Gradle was unreachable in one sandbox session (TODO.md section 9: "NOT compiled or unit-tested"), so a whole optimization pass shipped unverified. Do not accept unverified passes into `main`.

## 2. Patterns that worked (reuse, with source)

- `hardware/ISubsystem.kt`: reset/read/update/write with strict phases. read latches only, update is pure (can be JVM-tested with injectable `TimeSource`), write does I/O. Matches ARCHITECTURE.md `core/ISubsystem`.
- `control/` pure math with JVM tests: `TrapezoidalProfile.kt` (WPILib port, setpoint governor), `PolePlacement.kt` + `FeedforwardFit.kt` (SysId-style), `CurrentLimiter.kt` (multiplicative backoff governor, anti-windup by construction), `KneeFinder.kt`, `ComplementaryFilter.kt`, `ChassisVelocityEstimator.kt`, `TimeSource.kt`. Port only what BIOBUZZ's mechanisms need.
- `wrapper/CachedMotor.kt`, `wrapper/CachedServo.kt`: write suppression with percent-difference or absolute epsilon, `invalidate()` after `reset()`. A commanded stop (0.0) is never suppressed (TODO.md section 9). Cookbook `improving_loop_times` confirms the approach: manual bulk caching plus cache-and-compare writes.
- Bulk caching MANUAL, clear once at loop top (`BaseTemplate.loop()`), per-phase loop meters (avg and worst-case ms) shown always on driver station, richer breakdown only when debug is on. Realistic ceiling was ~120 Hz (2 hubs plus Pinpoint I2C).
- Feedforward-first flywheel loop: `kS + kV*target + kP*error`, clamped [0,1] (`hardware/subsystem/Launcher.kt`). A mistuned kP cannot leave the wheel unable to reach speed. Bang-bang was added later as opt-in and the owner ended up enabling it. Keep both behind one flag and compare on the real wheel.
- Launcher current-limited spin-up (`SPINUP_CURRENT_LIMIT_A`, `CurrentLimiter`): applied as `min(FF+P, cap)`, so it only bites during spin-up. The limit must sit above the steady-state hold current or it stalls shots.
- Commands as thin instant operations (`command/launcher/ManualHood`, `ManuallyLaunch`, `command/intake/*`) used by both TeleOp bindings and autos.
- `command/auto/AutoBuilder.kt` DSL: `follow`, `pause`, `add`, `parallel`, `sequence`, `instant`, `stopOpMode`. One command per call, no hidden scheduling. BIOBUZZ's driver-station builder should compile down to the same shape.
- `opmode/template/AutoTemplate.kt`: takes alliance in the constructor, sets and clears `Globals.isRed`, saves pose in `stop()`.
- `Globals.goalPose(isRed, target)` as the single selector for aim targets (1698d65), with a mirror test (`GlobalsTest`). Aim at the DEEP corner of the goal, not the front face (694e9ed: aiming at the tag pointed shots at the near lip). For HIVES: aim at the CELL opening, measured, not the visual center.
- Hold-to-run, hard-guarded auto-tuners: `opmode/debug/TurretAutoTune.kt` (hold RB to run, B aborts, Y pushes live, hard tick limit, per-direction kStatic exposes mechanical bind, R2 and min battery diagnostics) and `opmode/debug/LauncherAutoTune.kt` (overspeed abort at 1.3x MAX_TPS, current guard, `@Configurable` settle knobs).
- Bring-up debug OpModes (`opmode/debug/`): MotorMapper, MotorDirectionDebugger, ServoDebugger (multi-servo endpoint finder), RPMTest (open-loop), TurretEncoderDebug, IntakeDebug, ShotPresetTuner, RobotStatusDebug (calls `Robot.init`, proves names resolve). All are dead-man and zero on exit. TODO.md ordering was right: names, then directions, then measurements, then calibration, then tuning.
- TODO.md as ordered bring-up checklist with file:line refs and the OpMode that produces each value. Replace with `tuning.json` persistence per ARCHITECTURE.md so numbers are not hand-copied.
- Shot Preset Tuner (`opmode/debug/ShotPresetTuner.kt`): turret auto-aims, power and hood fully manual, CAPTURE prints paste-ready `ShotPreset(power = X, hood = Y)` plus the tuned distance. For BIOBUZZ, make CAPTURE write to `tuning.json` directly.

## 3. Driver control lessons

Where the owner ended up (DriverControlled.kt at 0a7b783):

| Input | Action |
| --- | --- |
| gp1 left stick | translation, field-centric |
| gp1 right stick X | rotation (overridden by GATE lock until stick > 0.3) |
| gp1 LT (0.3) / RT (0.5) | intake in, stop on release / open gate, close on release (feed) |
| gp1 dpad down | intake out while held |
| gp1 L/R bumper | toggle turret aim PRISM / CLASSIFIER, mutually exclusive, same bumper turns off |
| gp1 SQUARE | flywheel on/off toggle, always the NEAR preset |
| gp1 CROSS | chassis heading-lock to alliance goal, auto-drops on stick override |
| gp1 RSB / LSB | heading reset / full relocalize at base zone (and zero turret trim) |
| gp2 CROSS/CIRCLE/TRIANGLE | NEAR / MID / FAR preset |
| gp2 dpad | power and hood trim (held, 0.01 / 0.005 per loop) |
| gp2 bumpers | fine turret trim +/-2 degrees per press, equal and opposite |
| gp2 SQUARE | flywheel on/off |
| gp2 LB+RB+BACK | robot-centric failsafe toggle, rumble both, always-on banner |

Evolution and why:
- Flywheel on/off is an explicit state commanded EVERY loop (1698d65, `cycle()`), so a stray trim can never spin it up while off. Presets SELECT a shot but never spin the wheel unexpectedly. Rule for BIOBUZZ: on/off is a boolean, target derived each loop.
- gp1 shot presets were removed (c87e183). gp1 became "one button on/off at NEAR"; gp2 holds everything else. Driver wanted fewer decisions. Matches ARCHITECTURE.md: one driver on gp1, gp2 is fallback/manual only. For BIOBUZZ, drop presets from the default path unless playtest demands them, and make gp1 aim, spin, and feed a minimal set.
- Auto-aim toggles are mutually exclusive and the same button toggles off. Turret goes back to 0 on off (`StopAimingAtGoal` + `PointTowards(0.0)`).
- Dry-aim (aim without flywheel) was added (bcf5c43), then deleted when the controls were reworked (1698d65). Decoupling aim and spin made it redundant.
- Chassis heading-lock auto-disengages on stick push past 0.3 in the same loop (7e5be54). Reason: a lock that requires a second press to release traps the driver mid-match. Rule: every automation yields to the stick instantly, with an always-on `!! ` banner while engaged. `GATE_LOCK_KP = 1.5` was never validated on the robot (TODO.md section 11), so tune it first.
- Relocalize split into two intents: RSB zeroes only heading offset, LSB snaps the full pose to the base zone (18e66f8). Single combined reset was ambiguous. BIOBUZZ: field-centric drive, one heading reset, one relocalize (ARCHITECTURE.md).
- Robot-centric failsafe chord (8759f10) exists because the handed-off heading could be wrong. Chord uses BACK so it cannot fire accidentally. Gp2 bumper trims overlap the chord by design and cancel to net 0. Fragile coupling: if BIOBUZZ copies this, test the cancellation.
- Haptics: one short pulse on rising edge of at-speed, re-armed by hysteresis (a0b08e5, 8dfa949). Drivers do not watch telemetry.
- Fallback ladder the owner wants (ARCHITECTURE.md): auto-aim, then fixed turret, then manual turret. jimmy-2 only had manual trim as a fallback and no way to disable turret closed loop mid-match. Add that.
- Robot-centric rewrite (525f62a: custom mixer, direct motor writes, bypass Pedro) was reverted 4 commits later (6bd2762), because on-robot tuning flipped stick signs and Pedro's field-centric was needed anyway. Use `follower.setTeleOpDrive(-ly, -lx, -rx, robotCentric, headingOffset)`.
- Teleop `Robot.follower.startTeleopDrive()` must be called at `start()` (BaseTemplate), else Pedro ignores teleop vectors. Debug OpModes that reuse it must zero the drive vector (2d60289).

## 4. Tuning workflow lessons

- Order: directions and names, then measurements, then calibration, then gains. Wrong direction was "the #1 cause of runs away on enable" (TODO.md section 1).
- Auto-tune with SysId-style fits instead of hand-tuning (`opmode/debug/*AutoTune.kt`): steady-state power sweep for kS/kV, from-rest step for tau (kA = tau*kV), place gains with pole placement. Run on a fresh-ish battery, always hold-to-run.
- What took long (judging by commit churn and TODO.md rewrites):
  - Turret: many commits from 5dadb85 to cee298f to remove the buzz. Fusion, filtering, kStatic, deadband, integrator, all before the mechanical stiction (idler mesh too tight) was named as the root cause. Check mechanics first.
  - Turret estimation: absolute-encoder filtering plan (7da056e, 356-line PLAN doc) was superseded by motor fusion within days (cee298f). Deleted `FadingMemoryFilter` usage and the `USE_MOTOR_FUSION` toggle.
  - Aim point: placeholder goal poses caused "turret points well off the goal" until deep-corner coordinates (694e9ed). With no vision, odometry plus the aim point are the only references. Aim-point error beats gain tuning.
  - Flywheel: kS/kV/kP re-fit twice (a246d9d), MAX_TPS comes from the measured top steady-state point, not extrapolation.
  - Shot presets: A/B/Y values were re-tuned wholesale (`CLOSE_NEAR` 0.45/1.0 became 0.740/0.585 in c87e183). Preset tuning is ongoing work, plan time for it with the real field.
  - Pedro: PIDF, mass, predictive-braking coefficients, secondary heading PIDF, path constraints. Plan a half day with the real chassis.
  - `SLIP_EFFICIENCY` for the ball exit speed model: one knob folding all losses. Never converged across distances (TODO.md section 3).
- Panels `@Configurable` edits are lost on restart. jimmy-2 hand-copied numbers (Y "push live" then paste into source). BIOBUZZ's `tuning.json` loaded at init is the fix. Tuner "apply" must write the file.
- Debug telemetry has a cost (20 ms transmit, Dashboard sink). Match flags default off and verified by a startup banner, since jimmy-2 drifted to DEBUG on (section 0).
- REV hub firmware versions were never recorded (TODO.md section 9 left blanks). Record them on day one.
- On-field verification list was always longer than bench list. Blue alliance had never been field-tested (TODO.md section 10). Test both alliances before the event, mirror tests in JVM first.

## 5. Things to drop

- Kinematic `ShooterModel.kt` and `ProjectileSolver.kt` as the shot path. They became "turret lead time-of-flight only", then SOTM was disabled. For a short-range POLLEN into a CELL, start with a table of (distance to power, hood) captured by a tuner and a presets fallback. If any model returns, require 3-distance calibration first.
- `ShotTable` (9efe307 added, 4ad5d4b removed at the owner's request: "no regression or distance model anywhere"). Not on master, it lives only in `.claude/worktrees/shooter-sotm`. Decide up front: presets or table, not both.
- SOTM, yaw-rate feedforward, chassis velocity estimator, follower decimation. All shipped OFF. Skip until static shots land consistently.
- `FadingMemoryFilter` (and its use on turret angle) and the dual-encoder vernier (CRT) decode, if BIOBUZZ has a simpler absolute reference. Keep the pure primitive only if a sensor is noisy.
- Dead code left on master: `pedroPathing/ArtifactPlanning.kt` (all-zero Jacobian, only reason for the hipparchus dependency), `hardware/Zones.kt` (zero references, wrong field coords), `BaseTemplate.initialHeading` and `goalLock`/`controller`/`face()` leftovers, `utility/InterpLUT.kt` (test-only), `opmode/auto/old/*` (5 stale autos, one with a colliding name). BIOBUZZ should not import any of this.
- Mixed tabs and spaces. Use an `.editorconfig` and ktlint/format-on-save from day one so reformatting never blocks diffs.
- The `Old` auto convention (leave stale files, say "do not delete"). Use git history.
- Hand-maintained TODO.md values (see section 0). Replace with `tuning.json` plus a short checklist of procedures only.
- Declaring no requirements on commands (item 4). Pick a command model with real requirements.
- jimmy-2 CLAUDE.md "always commit when tests pass" rule: not applicable, BIOBUZZ rules override.

## 6. "Tune again" list for BIOBUZZ (no values carried over)

Motor and servo directions, Pinpoint pod offsets and directions, Pedro mass and PIDF, `xVelocity/yVelocity`, flywheel kS/kV/kP/MAX_TPS, hood endpoint positions, turret offsets/limits/kP/kI/kStatic (if a turret exists), gate/feeder servo positions, goal/CELL aim points, base and start poses, at-speed tolerances, all presets.
