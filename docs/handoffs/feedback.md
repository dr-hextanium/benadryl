# Handoff: PS4 input layer and feedback bus

## Done
- Input package main sources written, not compiled (gradle not run, no SDK jar in repo, so Gamepad field names are from memory).
- `input/Clock.kt`: `fun interface Clock { fun seconds(): Double; companion SYSTEM }`. Feedback reuses this, since no core TimeSource exists in this repo.
- `input/PadSource.kt`: `PadSnapshot` (mutable PS4-named raw state, sticks positive up), `fun interface PadSource`, `GamepadSource(gamepad)` (SDK adapter, flips Y).
- `input/PadInput.kt`: `abstract PadInput` (isDown, pressed, released, doubleTap, heldSeconds, heldFor(s), onPress/onRelease/whileDown/onDoubleTap/onHeld(s){}), `Button`, `AnalogTrigger(pressAt, releaseAt, window)` with hysteresis and `whileAbove(t){}`. Advance is internal.
- `input/Stick.kt`: `StickShape(deadband, expo, slewPerSec)`, top-level `shapeAxis(raw, shape)`, `Axis`, `Stick`.
- `input/Pad.kt`: `PadTuning`, `Pad(source, clock, tuning)` and secondary `Pad(gamepad, clock, tuning)`. `read()` samples, updates all inputs, and dispatches bindings. Buttons: cross, circle, square, triangle, l1, r1, l3, r3, share, options, ps, touchpad, dpadUp/Down/Left/Right. Analog: l2, r2. Sticks: leftStick, rightStick.
- `input/FtcLibAdapters.kt`: `PadInput.asTrigger()` and `AnalogTrigger.asTrigger(threshold)` (FTCLib `Trigger()` with `get()` override, same pattern as jimmy-2 GamepadTrigger).

## Left
- Feedback package (`TeamCode/src/main/java/org/firstinspires/ftc/teamcode/feedback/`), none written yet:
  - `FeedbackEvent.kt`: enum(priority, oncePerMatch). INTAKE_JAM 90, AUTO_END 85 (once), FALLBACK_ENGAGED 80, LOW_BATTERY 75, LOCALIZATION_RESET 70, TIME_20 65 (once), HEADING_RESET 60, SHOT_READY 50, HOLDING_FULL 50, TIME_60 40 (once).
  - `FeedbackCues.kt`: `Blip(strength, durationMs)`, `Cue(rgb, blips)` with `durationSec`, `interface FeedbackProfile` (cue, cooldownSec, pendingTtlSec, time60Sec, time20Sec), `object ConfiguredFeedbackProfile` (reads FeedbackConfig), private `taps(count)` helper that interleaves 0.0-strength gaps.
  - `FeedbackConfig.kt`: `@Configurable object` (import com.bylazar.configurables.annotations.Configurable) with @JvmField vars: strength, blipMs, gapMs, longBuzzMs, pendingTtlSec, time60Sec, time20Sec, per-event `<name>Rgb` and `<name>CooldownSec`, and indicator positions blinkinOff/Red/Amber/Green/Blue/White and gobildaOff/... (blinkin defaults from REV table: 0.99, 0.61, 0.67, 0.77, 0.87, 0.93; goBILDA defaults are guesses, calibrate on hardware).
  - `FeedbackEngine.kt`: pure, `class FeedbackEngine(clock: Clock, profile: FeedbackProfile)`. API: `signal(event)`, `report(event, active)` (edge), `matchTime(remainingSec)`, `resetMatch()`, `var steadyRgb: Int`, `update(): Int` (rgb to show, advances time), `takeStarted(): Cue?`, `current: FeedbackEvent?`. Rules: per-event cooldown from last play, strict priority preemption, one pending slot with TTL (higher priority kept), dedupe of playing or queued event, oncePerMatch set when played.
  - `IndicatorLight.kt`: `interface IndicatorLight { fun show(rgb: Int) }`, `object IndicatorPalette` (OFF, RED, AMBER, GREEN, BLUE, WHITE index constants, `nearest(rgb): Int`), `ServoIndicatorLight(servo, positions: DoubleArray)` (caches last index), `object IndicatorLights { blinkin(servo), goBilda(servo) }`.
  - `Feedback.kt`: `object Feedback` with `attach(gamepad: Gamepad, indicator: IndicatorLight? = null)`, `signal`, `report`, `setSteady(rgb)`, `matchTime`, `resetMatch`, `write()`. write() calls engine.update(), runs `takeStarted()` as `Gamepad.RumbleEffect.Builder().addStep(s, s, ms)`, and calls `setLedColor(r, g, b, Gamepad.LED_DURATION_CONTINUOUS)` only when the rgb changed.
- Tests (JUnit 4):
  - `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/input/FakeClock.kt`: `class FakeClock(var now: Double = 0.0) : Clock`. Not written yet.
  - Input tests: edges, double tap (triple-tap resets), hold once per press, hysteresis, whileAbove, shapeAxis (deadband, expo 0 and 1, sign), slew with dt, Pad via lambda `PadSource { s -> ... }`.
  - Feedback tests: `feedback/FeedbackEngineTest.kt` (fake profile: cue durations 0.5 s, cooldown, preempt, queue and TTL expiry, edge report, once per match with resetMatch, steady color, dedupe) and `feedback/IndicatorPaletteTest.kt`.
- Not run: gradle (the task forbids it), so nothing has compiled.

## Next
1. Write feedback/FeedbackConfig.kt, FeedbackCues.kt, FeedbackEngine.kt, IndicatorLight.kt, Feedback.kt in that order (engine depends on profile and cues).
2. Write the test files listed above, with FakeClock first.
3. Check that no em-dashes or en-dashes appear in any new file (grep for the Unicode dash characters).
4. Report to the orchestrator in under 150 words with the public API signatures. Flag these for a second look: Gamepad field names `share`, `options`, `ps`, `touchpad`, and `LED_DURATION_CONTINUOUS`; `RumbleEffect.Builder.addStep` signature; FTCLib `Trigger()` no-arg constructor; Blinkin and goBILDA position values; and the `Clock` location (input package, shared with feedback).
5. Do not commit. Do not touch other directories. Do not create HANDOFF.md.

## Files touched
- Created: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/input/Clock.kt`
- Created: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/input/PadSource.kt`
- Created: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/input/PadInput.kt`
- Created: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/input/Stick.kt`
- Created: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/input/Pad.kt`
- Created: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/input/FtcLibAdapters.kt`
- Created (empty dirs): `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/feedback/`, `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/input/`, `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/feedback/`
- Created: `/Users/hextanium/dev/biobuzz/.foreman-handoff.md`
