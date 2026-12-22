# Architecture contract (read before writing code)

Robot: Benadryl. FTC 2026-27 BIOBUZZ. Competition 2027-01-16. Robot is built in January, so all code must work before hardware exists and be tuned by a teammate.

## Owner rules (override any reference repo's CLAUDE.md)
- Reliable over cool. Every automatic behavior has a simpler fallback (auto-aim -> fixed turret -> manual turret).
- One driver on gamepad1 (PS4). gamepad2 is fallbacks and manual overrides only.
- Driver does as little cognitively as possible. Field-centric drive, heading reset, relocalize.
- Very clean, semantic, idiomatic Kotlin. No em-dashes in comments or docs.
- Loop time is king (see docs/LOOP_TIME.md): bulk caching MANUAL, cache-and-compare writes (skip a write if the value did not change beyond a threshold, but resend velocity and servo targets every 250 ms), getCurrent() throttled and staggered (1.5-2 ms each, not in bulk data), Pinpoint bulk read scope narrowed, Match telemetry at 250 ms or slower, no allocation in the hot loop, telemetry throttled, Panels/Dashboard only in tuning opmodes.
- Lots of tunable constants, all in one place per subsystem, `@Configurable` (Panels) objects with `@JvmField var`.
- Robot interacts only with POLLEN. Never write code for FLOWERS or NECTAR.
- Scoring plan: tip HIVES by launching POLLEN into the up-facing CELL. Also LEAVE and PARK.

## Failsafes (owner: as many as possible)
- Every device optional at init: a missing or failed device (hardwareMap lookup throws, I2C dead, Limelight absent) logs a warning, disables that subsystem or feature, and the robot still drives. Never crash an opmode on a missing device.
- Sensor sanity: reject NaN, out-of-range, frozen (unchanged for N loops while commanded), and implausible jumps (pose teleports, velocity spikes). On rejection, fall back to the next simpler mode and signal FALLBACK_ENGAGED once.
- Localization watchdog: Pinpoint status not READY, NaN pose, or pose jump beyond threshold -> freeze auto-aim to FIXED turret, keep drive working robot-centric if heading is lost.
- Shooter: overspeed, power-relative jam (low rpm and current near stall current x commanded power, auto-retry with a limit), overcurrent hard cap, and stall (commanded but not spinning) cutoffs; never feed unless at speed; timeout on spin-up -> allow manual feed on gamepad2.
- Intake: jam detection with auto reverse, retry limit, then stop and signal.
- Servos: soft limits on every positional servo, slew limit, clamp every command.
- Auto: per-step timeouts, global 30 s watchdog that parks, path-follow stuck detection (no progress for N ms -> skip step), never cross to opponent side (G402).
- Period rules: no actuator motion in INIT (G403/G404), motion only after start.
- Battery: low-voltage detection scales nonessential loads and signals LOW_BATTERY.
- Loop watchdog: worst-case loop time tracked, telemetry warns, nonessential work (vision, current reads) shed when loops get slow.
- Driver overrides: gamepad2 can force any subsystem to manual/off at any time; gamepad1 options+share held = disable all automation.
- Pose persistence: auto end pose saved to Globals and to file, with a validity flag; teleop falls back to a known pose if invalid.

## Stack
- FTC SDK 12.0, Kotlin, FTCLib 2.1.1 command scheduler, Pedro Pathing (latest 2.x), Panels (bylazar fullpanels).
- Reference code (read, do not copy blindly): ~/StudioProjects/jimmy-2 (newest DECODE CRI bot), ~/dev/ref/jimmy, ~/dev/ref/napoleon.

## Package layout (root `org.firstinspires.ftc.teamcode`)
- `core/` ISubsystem (reset/read/update/write), Robot singleton, Globals (alliance, pose handoff auto->teleop), LoopTimer, OpModeBase template, Tunables persistence.
- `core/io/` cached hardware wrappers: CachedMotor, CachedServo (skip redundant writes).
- `input/` PS4 gamepad layer: named buttons, edge detection, trigger thresholds, hold timers.
- `feedback/` gamepad lightbar + rumble feedback bus (no robot LEDs): debounced, priority-based, never spams.
- `control/` pure, hardware-free math (ported from jimmy-2), unit-testable.
- `subsystem/` Drive, Intake, Launcher, Turret, etc. (after CAD is known).
- `command/<subsystem>/` FTCLib commands.
- `pedroPathing/` Constants, tuning.
- `auto/builder/` driver-station auto builder (model, presets, telemetry UI, persistence).
- `auto/` routines and paths.
- `opmode/teleop/`, `opmode/auto/`, `opmode/tune/` (self-tuners, utility opmodes).

## Shared conventions
- Hardware names live only in `core/HardwareNames.kt`.
- Field frame: Pedro coordinates, inches, origin and axes defined in docs/GAME.md.
- Tuned values persistence: tuners write `/sdcard/FIRST/benadryl/tuning.json`; `Tunables` loads it at init over the Kotlin defaults. No copying numbers by hand.
- OpMode groups: "Match" for competition opmodes, "Tune" for tuners, "Util" for utilities.
