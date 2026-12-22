package org.firstinspires.ftc.teamcode.opmode.tune.auto

import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.AnalogInput
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.teamcode.core.Tunables
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.AutoTuneOpMode
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.TunerKeys
import org.firstinspires.ftc.teamcode.opmode.tune.common.ServoGang
import org.firstinspires.ftc.teamcode.opmode.tune.common.TurretPair
import org.firstinspires.ftc.teamcode.opmode.tune.common.TelemetryMenu
import org.firstinspires.ftc.teamcode.subsystem.TurretConfig
import kotlin.math.abs
import kotlin.math.max

/**
 * Measures how long a servo takes to travel between two positions, so code waits on a measured
 * number instead of a guess. The worst case over every trial in both directions is saved for the
 * picked target ([TunerKeys.TimingTarget]): `feeder.travelSec` (gate reports open/closed),
 * `depollinator.travelSec` (SetArm finishes), or for the turret `turret.estimatedSpeedDegPerSec`
 * = |B - A| in turret degrees over that time (the Turret's open-loop angle estimate). Set A and B
 * to the mechanism's real positions (gate closed/open, arm stow/deploy). Per-direction times are
 * shown only.
 *
 * - ANALOG mode (an Axon feedback wire on an analog port is picked): after each command, the time
 *   until the feedback voltage has moved and then held still within a small band for a dwell.
 *   The dwell itself is not counted.
 * - MANUAL mode (no feedback picked): cross commands the move and starts the stopwatch, cross
 *   again when the servo stops. Includes the operator's reaction time (~0.2 s), so it reads long,
 *   which is the safe side for a timeout.
 *
 * Hold-to-run: no servo command is sent unless RIGHT BUMPER is held, and none in INIT. Every other
 * servo is PWM-disabled from START, and the tested servo (or pair) is released on deadman release,
 * abort, finish and stop, so a ganged partner never fights it. Pick a "Paired servo" to drive the
 * two turret servos together (the partner gets 1 - p if mirrored, then the trim).
 */
@TeleOp(name = "Servo Timing Tune", group = "Tune")
class ServoTimingTune : AutoTuneOpMode("Servo Timing Tune") {
    private enum class Phase { PARK, WAIT_COMMAND, MOVING }

    /** Init-time settings, created in [buildForm] in display order. */
    private inner class Settings {
        val servo = form.device("Servo", hardwareMap, Servo::class.java)
        val feedback = form.device("Analog feedback", hardwareMap, AnalogInput::class.java, optional = true)
        val target = form.choice("Save for", TunerKeys.TimingTarget.entries.map { it.label })
        val positionA = form.number("Position A", 0.2, 0.01, 0.0, 1.0)
        val positionB = form.number("Position B", 0.8, 0.01, 0.0, 1.0)
        val trials = form.number("Trials per direction", 5.0, 1.0, 1.0, 20.0, "%.0f")
        val paired = form.device("Paired servo (moves with it)", hardwareMap, Servo::class.java, optional = true)
        val mirrored = form.toggle("Paired: mirrored (1 - p)", TurretConfig.mirrored)
        val trim = form.number("Paired: trim", TurretConfig.rightTrim, TurretPair.TRIM_STEP, -TurretPair.MAX_TRIM, TurretPair.MAX_TRIM, "%+.3f")
    }

    override val setupHints = listOf(
        "Pick the analog port wired to the servo's feedback, or (none) for stopwatch mode.",
        "Make sure the mechanism can travel the full A to B range freely.",
    )

    private lateinit var settings: Settings
    private lateinit var servo: Servo
    private lateinit var gang: ServoGang
    private var feedback: AnalogInput? = null
    private lateinit var timingTarget: TunerKeys.TimingTarget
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
        Tunables.load().error?.let { note = "tuning.json: $it" } // paired defaults: the Turret's saved mirror and trim
        settings = Settings()
    }

    override fun configure(): String? {
        val named = settings.servo.selected ?: return "pick a servo."
        if (abs(settings.positionA.value - settings.positionB.value) < 0.02) return "positions A and B are the same."
        servo = named.device
        val partner = settings.paired.selected?.device
        if (partner === servo) return "the paired servo is the servo under test."
        gang = ServoGang(hardwareMap.getAll(Servo::class.java))
        if (partner != null) {
            gang.selectPair(servo, partner, settings.mirrored.value, settings.trim.value)
        } else {
            gang.select(servo)
        }
        gang.arm()
        feedback = settings.feedback.selected?.device
        timingTarget = TunerKeys.TimingTarget.entries.first { it.label == settings.target.selected }
        return null
    }

    override fun sense() {
        volts = feedback?.voltage ?: 0.0
    }

    // Release (PWM off) on deadman release, abort, finish and stop; a paused trial is redone from park.
    override fun zeroOutputs() {
        if (::gang.isInitialized) gang.releaseAll()
    }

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
        gang.write(if (towardB) settings.positionA.value else settings.positionB.value)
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
        gang.write(target)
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
        val worst = max(worstAB, worstBA)
        results.measured("travel s A->B", worstAB)
        results.measured("travel s B->A", worstBA)
        when (timingTarget) {
            TunerKeys.TimingTarget.TURRET -> {
                val spanDeg = abs(settings.positionB.value - settings.positionA.value) * TurretConfig.ratio * TurretConfig.servoRangeDeg
                results.measured("travel s", worst)
                if (worst > 0.0) results.put(timingTarget.key, spanDeg / worst)
            }
            else -> results.put(timingTarget.key, worst)
        }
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
        const val PARK_SEC = 1.5
        const val STILL_BAND_VOLTS = 0.02
        const val MIN_MOVE_VOLTS = 0.05
        const val DWELL_SEC = 0.15
        const val TIMEOUT_SEC = 3.0
    }
}
