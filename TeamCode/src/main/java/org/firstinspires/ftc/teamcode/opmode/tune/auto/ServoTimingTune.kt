package org.firstinspires.ftc.teamcode.opmode.tune.auto

import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.AnalogInput
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.AutoTuneOpMode
import org.firstinspires.ftc.teamcode.opmode.tune.common.TelemetryMenu
import kotlin.math.abs
import kotlin.math.max

/**
 * Measures how long a servo takes to travel between two positions, so commands can time out on
 * a measured number instead of a guess. Saves `<key>.travelSec` (worst case over every trial in
 * both directions) plus `<key>.travelSecAB` and `<key>.travelSecBA`. The key defaults to the
 * servo's config name.
 *
 * - ANALOG mode (an Axon feedback wire on an analog port is picked): after each command, the time
 *   until the feedback voltage has moved and then held still within a small band for a dwell.
 *   The dwell itself is not counted.
 * - MANUAL mode (no feedback picked): cross commands the move and starts the stopwatch, cross
 *   again when the servo stops. Includes the operator's reaction time (~0.2 s), so it reads long,
 *   which is the safe side for a timeout.
 *
 * Hold-to-run: no servo command is sent unless RIGHT BUMPER is held.
 */
@TeleOp(name = "Servo Timing Tune", group = "Tune")
class ServoTimingTune : AutoTuneOpMode("Servo Timing Tune") {
    private enum class Phase { PARK, WAIT_COMMAND, MOVING }

    /** Init-time settings, created in [buildForm] in display order. */
    private inner class Settings {
        val servo = form.device("Servo", hardwareMap, Servo::class.java)
        val feedback = form.device("Analog feedback", hardwareMap, AnalogInput::class.java, optional = true)
        val key = form.choice("Key prefix", KEY_OPTIONS)
        val positionA = form.number("Position A", 0.2, 0.01, 0.0, 1.0)
        val positionB = form.number("Position B", 0.8, 0.01, 0.0, 1.0)
        val trials = form.number("Trials per direction", 5.0, 1.0, 1.0, 20.0, "%.0f")
    }

    override val setupHints = listOf(
        "Pick the analog port wired to the servo's feedback, or (none) for stopwatch mode.",
        "Make sure the mechanism can travel the full A to B range freely.",
    )

    private lateinit var settings: Settings
    private lateinit var servo: Servo
    private var feedback: AnalogInput? = null
    private lateinit var key: String
    private var phase = Phase.PARK

    private var volts = 0.0
    private var moveStart = 0.0
    private var startVolts = 0.0
    private var referenceVolts = 0.0
    private var referenceTime = 0.0
    private var towardB = true
    private val timesAB = ArrayList<Double>()
    private val timesBA = ArrayList<Double>()

    private val manual: Boolean get() = feedback == null
    private val target: Double get() = if (towardB) settings.positionB.value else settings.positionA.value

    override fun buildForm() {
        settings = Settings()
    }

    override fun configure(): String? {
        val named = settings.servo.selected ?: return "pick a servo."
        if (abs(settings.positionA.value - settings.positionB.value) < 0.02) return "positions A and B are the same."
        servo = named.device
        feedback = settings.feedback.selected?.device
        key = settings.key.selected.takeUnless { it == SERVO_NAME_OPTION } ?: named.name.substringBefore('/')
        return null
    }

    override fun sense() {
        volts = feedback?.voltage ?: 0.0
    }

    // Servos keep their last command; a paused trial is simply redone from park.
    override fun zeroOutputs() = Unit

    override fun onPause() {
        note = "PAUSED. Hold RIGHT BUMPER to continue."
    }

    override fun onResume() {
        enterPark()
    }

    override fun step() {
        when (phase) {
            Phase.PARK -> stepPark()
            Phase.WAIT_COMMAND -> if (pad.cross.pressed) startMove()
            Phase.MOVING -> if (manual) stepManualMove() else stepAnalogMove()
        }
    }

    /** Parks at the start of the next trial and waits long enough for any servo to arrive. */
    private fun enterPark() {
        phase = Phase.PARK
        servo.position = if (towardB) settings.positionA.value else settings.positionB.value
        moveStart = now
        note = "Parking at the start position..."
    }

    private fun stepPark() {
        if (now - moveStart < PARK_SEC) return
        if (manual) {
            phase = Phase.WAIT_COMMAND
            note = "Cross: move to %s and start the stopwatch.".format(if (towardB) "B" else "A")
        } else {
            startMove()
        }
    }

    private fun startMove() {
        servo.position = target
        phase = Phase.MOVING
        moveStart = now
        startVolts = volts
        referenceVolts = volts
        referenceTime = now
        note = if (manual) "Cross the moment the servo stops." else "Moving, watching feedback..."
    }

    private fun stepManualMove() {
        if (pad.cross.pressed) record(now - moveStart)
    }

    private fun stepAnalogMove() {
        if (abs(volts - referenceVolts) > STILL_BAND_VOLTS) {
            referenceVolts = volts
            referenceTime = now
        }
        val moved = abs(volts - startVolts) > MIN_MOVE_VOLTS
        when {
            moved && now - referenceTime >= DWELL_SEC -> record(referenceTime - moveStart)
            now - moveStart > TIMEOUT_SEC -> {
                note = "No settled feedback within %.1f s; recorded the timeout.".format(TIMEOUT_SEC)
                record(TIMEOUT_SEC)
            }
        }
    }

    private fun record(seconds: Double) {
        (if (towardB) timesAB else timesBA).add(seconds)
        towardB = !towardB
        val trials = settings.trials.intValue
        if (timesAB.size >= trials && timesBA.size >= trials) finishRun() else enterPark()
    }

    private fun finishRun() {
        val worstAB = timesAB.max()
        val worstBA = timesBA.max()
        results.put("$key.travelSecAB", worstAB)
        results.put("$key.travelSecBA", worstBA)
        results.put("$key.travelSec", max(worstAB, worstBA))
        finish(if (manual) "Done (stopwatch: includes reaction time). Cross saves." else "Done. Cross saves.")
    }

    override fun TelemetryMenu.body() {
        value("Mode", if (manual) "stopwatch (no feedback)" else "analog feedback")
        value("Phase", phase)
        value("Command", "%.2f".format(if (phase == Phase.MOVING) target else servo.position))
        if (!manual) value("Feedback V", "%.3f".format(volts))
        value("Trials A->B", timesAB.joinToString { "%.2f".format(it) })
        value("Trials B->A", timesBA.joinToString { "%.2f".format(it) })
    }

    companion object {
        const val SERVO_NAME_OPTION = "(servo name)"
        val KEY_OPTIONS = listOf(SERVO_NAME_OPTION, "hood", "gate", "kicker", "claw", "wrist", "pusher")

        const val PARK_SEC = 1.5
        const val STILL_BAND_VOLTS = 0.02
        const val MIN_MOVE_VOLTS = 0.05
        const val DWELL_SEC = 0.15
        const val TIMEOUT_SEC = 3.0
    }
}
