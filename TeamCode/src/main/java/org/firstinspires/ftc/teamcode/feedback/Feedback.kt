package org.firstinspires.ftc.teamcode.feedback

import com.qualcomm.robotcore.hardware.Gamepad
import org.firstinspires.ftc.teamcode.input.Clock

/**
 * The robot's one feedback bus. Subsystems call [signal] or [report]; the opmode calls [write]
 * once per loop in the write phase. Rumble goes to the driver pad; the LED color is mirrored to
 * every attached pad's lightbar, and to the robot light if one is configured (Benadryl has none,
 * see [FeedbackConfig.robotLightEnabled]).
 *
 * ```
 * Feedback.attach(gamepad1, IndicatorLights.fromConfig(hardwareMap), gamepad2)
 * Feedback.report(FeedbackEvent.INTAKE_JAM, intake.isJammed)
 * Feedback.write()
 * ```
 */
object Feedback {
    val engine = FeedbackEngine(Clock.SYSTEM, ConfiguredFeedbackProfile)

    private var driver: Gamepad? = null
    private var mirror: Gamepad? = null
    private var indicator: IndicatorLight? = null
    private var shownRgb = -1

    /** Binds outputs for this opmode and resets match state. [mirror] gets the LED only. */
    fun attach(driver: Gamepad, indicator: IndicatorLight? = null, mirror: Gamepad? = null) {
        this.driver = driver
        this.mirror = mirror
        this.indicator = indicator
        resetMatch()
    }

    fun signal(event: FeedbackEvent) = engine.signal(event)

    fun report(event: FeedbackEvent, active: Boolean) = engine.report(event, active)

    fun matchTime(remainingSec: Double) = engine.matchTime(remainingSec)

    /** Sets the between-cues color (for example alliance color or a mode indicator). */
    fun setSteady(rgb: Int) {
        engine.steadyRgb = rgb
        engine.steadyLight = IndicatorPalette.nearest(rgb)
    }

    fun resetMatch() {
        engine.resetMatch()
        shownRgb = -1
    }

    /** Pushes the current state to hardware. Writes the LED only when the color changes. */
    fun write() {
        val rgb = engine.update()
        engine.takeStarted()?.let { cue -> driver?.runRumbleEffect(rumbleOf(cue)) }
        if (rgb != shownRgb) {
            shownRgb = rgb
            driver?.let { setLed(it, rgb) }
            mirror?.let { setLed(it, rgb) }
        }
        indicator?.show(engine.light)
    }

    private fun rumbleOf(cue: Cue): Gamepad.RumbleEffect {
        val builder = Gamepad.RumbleEffect.Builder()
        for (blip in cue.blips) builder.addStep(blip.strength, blip.strength, blip.durationMs)
        return builder.build()
    }

    private fun setLed(pad: Gamepad, rgb: Int) {
        pad.setLedColor(
            (rgb shr 16 and 0xFF) / 255.0,
            (rgb shr 8 and 0xFF) / 255.0,
            (rgb and 0xFF) / 255.0,
            Gamepad.LED_DURATION_CONTINUOUS,
        )
    }
}
