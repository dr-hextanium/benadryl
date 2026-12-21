package org.firstinspires.ftc.teamcode.opmode.tune.auto

import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior
import com.qualcomm.robotcore.hardware.DcMotorEx
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.AutoTuneOpMode
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.EncoderSource
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.LowPass
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.MotorGroup
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.Stats
import org.firstinspires.ftc.teamcode.opmode.tune.common.TelemetryMenu
import kotlin.math.max

/**
 * Finds a jam threshold for a roller motor (intake, transfer) from measured current. Three runs at
 * the chosen power, current low-passed the way a subsystem would:
 *
 * 1. FREE: empty rollers. Also records the start-up inrush, which a jam detector must ignore.
 * 2. LOADED: the operator feeds POLLEN through continuously, then presses cross.
 * 3. STALL: the operator wedges the rollers (with POLLEN, hands clear), presses cross; the motor is
 *    powered into the stall for at most [STALL_MAX_SEC].
 *
 * Saves under `<prefix>.`: `jamCurrentA` (midway between the loaded 95th percentile and the stall
 * 10th percentile), `jamTimeSec` (longer than any loaded excursion above the threshold, and longer
 * than the stall detection latency), `startupIgnoreSec`, and the measured `freeCurrentA`,
 * `loadedCurrentA`, `stallCurrentA`.
 */
@TeleOp(name = "Intake Jam Tune", group = "Tune")
class IntakeJamTune : AutoTuneOpMode("Intake Jam Tune") {
    private enum class Phase { FREE, LOADED, STALL_READY, STALL }

    private class Sample(val t: Double, val amps: Double)

    /** Init-time settings, created in [buildForm] in display order. */
    private inner class Settings {
        val motor = form.device("Motor", hardwareMap, DcMotorEx::class.java)
        val reverse = form.toggle("Reverse", false)
        val power = form.number("Run power", 1.0, 0.05, -1.0, 1.0)
        val prefix = form.choice("Key prefix", PREFIXES)
        val freeSec = form.number("Free run (s)", 3.0, 0.5, 1.0, 10.0, "%.1f")
        val abortCurrent = form.number("Abort current A", 20.0, 1.0, 3.0, 30.0, "%.0f")
    }

    override val setupHints = listOf(
        "Rollers WILL spin. Keep fingers out; use POLLEN to load and to jam.",
    )

    private lateinit var settings: Settings
    private lateinit var group: MotorGroup
    private lateinit var prefix: String
    private var phase = Phase.FREE

    private val current = LowPass(CURRENT_FILTER_SEC)
    private var phaseStart = 0.0
    private val startup = ArrayList<Sample>()
    private val free = ArrayList<Double>()
    private val loaded = ArrayList<Sample>()
    private val stall = ArrayList<Sample>()

    override fun buildForm() {
        settings = Settings()
    }

    override fun configure(): String? {
        val motor = settings.motor.selected?.device ?: return "pick a motor."
        group = MotorGroup(motor, null, settings.reverse.value, false, EncoderSource.PRIMARY)
        register(group)
        group.configure(ZeroPowerBehavior.BRAKE)
        prefix = settings.prefix.selected
        safety.maxCurrentAmps = settings.abortCurrent.value
        return null
    }

    override fun sense() {
        current.update(group.maxCurrentAmps(), dt)
    }

    override fun safetyFault(): String? = safety.check(0.0, current.value)

    override fun onPause() {
        note = "PAUSED. Hold RIGHT BUMPER to continue."
    }

    override fun onResume() {
        phaseStart = now
        when (phase) {
            Phase.FREE -> {
                startup.clear()
                free.clear()
                note = "Free run: rollers empty."
            }
            Phase.LOADED -> note = "Feed POLLEN through continuously. Cross when done."
            Phase.STALL_READY, Phase.STALL -> enterStallReady()
        }
    }

    override fun step() {
        val t = now - phaseStart
        when (phase) {
            Phase.FREE -> {
                group.setPower(settings.power.value)
                if (t < STARTUP_WINDOW_SEC) startup.add(Sample(t, current.value))
                if (t > SPINUP_BLANK_SEC) free.add(current.value)
                if (t >= settings.freeSec.value) {
                    phase = Phase.LOADED
                    phaseStart = now
                    note = "Feed POLLEN through continuously. Cross when done."
                }
            }
            Phase.LOADED -> {
                group.setPower(settings.power.value)
                if (t > SPINUP_BLANK_SEC) loaded.add(Sample(now, current.value))
                if (pad.cross.pressed) {
                    if (loaded.size < MIN_LOADED_SAMPLES) note = "Keep feeding a little longer, then cross."
                    else enterStallReady()
                }
            }
            Phase.STALL_READY -> {
                group.setPower(0.0)
                if (pad.cross.pressed) {
                    phase = Phase.STALL
                    phaseStart = now
                    stall.clear()
                    note = "Stalling..."
                }
            }
            Phase.STALL -> {
                group.setPower(settings.power.value)
                stall.add(Sample(t, current.value))
                if (t >= STALL_MAX_SEC) {
                    group.setPower(0.0)
                    finishRun()
                }
            }
        }
    }

    private fun enterStallReady() {
        phase = Phase.STALL_READY
        note = "Wedge the rollers with POLLEN, hands clear, then cross (stall <= %.1f s).".format(STALL_MAX_SEC)
    }

    private fun finishRun() {
        val loadedAmps = loaded.map { it.amps }
        val stallAmps = stall.filter { it.t > STALL_SETTLE_SEC }.map { it.amps }
        val loadedHigh = Stats.percentile(loadedAmps, 0.95)
        val stallLow = Stats.percentile(stallAmps, 0.10)
        val separable = stallLow > loadedHigh
        val threshold = if (separable) (loadedHigh + stallLow) / 2.0 else loadedHigh * NO_SEPARATION_FACTOR

        val detectLatency = stall.firstOrNull { it.amps >= threshold }?.t ?: STALL_MAX_SEC
        val startupIgnore = (startup.lastOrNull { it.amps >= threshold }?.t ?: 0.0) + STARTUP_PAD_SEC
        val jamTime = maxOf(longestRunAbove(loaded, threshold) * LOADED_RUN_MARGIN, detectLatency + LATENCY_PAD_SEC, MIN_JAM_SEC)

        results.put("$prefix.jamCurrentA", threshold)
        results.put("$prefix.jamTimeSec", jamTime)
        results.put("$prefix.startupIgnoreSec", startupIgnore)
        results.put("$prefix.freeCurrentA", Stats.median(free))
        results.put("$prefix.loadedCurrentA", Stats.median(loadedAmps))
        results.put("$prefix.stallCurrentA", Stats.median(stallAmps))
        finish(
            if (separable) "Done. Cross saves."
            else "WARNING: stall current overlaps loaded current; threshold is a guess. Check mechanics.",
        )
    }

    /** Longest stretch, in seconds, that loaded current stayed at or above [threshold]. */
    private fun longestRunAbove(samples: List<Sample>, threshold: Double): Double {
        var longest = 0.0
        var runStart = Double.NaN
        var previous = Double.NaN
        for (sample in samples) {
            val gap = !previous.isNaN() && sample.t - previous > MAX_SAMPLE_GAP_SEC
            if (sample.amps < threshold || gap) runStart = Double.NaN
            if (sample.amps >= threshold) {
                if (runStart.isNaN()) runStart = sample.t
                longest = max(longest, sample.t - runStart)
            }
            previous = sample.t
        }
        return longest
    }

    override fun TelemetryMenu.body() {
        value("Phase", phase)
        value("Current A (filtered)", "%.2f".format(current.value))
        value("Samples free / loaded / stall", "${free.size} / ${loaded.size} / ${stall.size}")
        if (free.isNotEmpty()) value("Free median A", "%.2f".format(Stats.median(free)))
        if (loaded.isNotEmpty()) value("Loaded p95 A", "%.2f".format(Stats.percentile(loaded.map { it.amps }, 0.95)))
    }

    companion object {
        val PREFIXES = listOf("intake", "transfer", "indexer")

        const val CURRENT_FILTER_SEC = 0.05
        const val SPINUP_BLANK_SEC = 0.5
        const val STARTUP_WINDOW_SEC = 1.0
        const val MIN_LOADED_SAMPLES = 100
        const val STALL_MAX_SEC = 1.5
        const val STALL_SETTLE_SEC = 0.2
        const val NO_SEPARATION_FACTOR = 1.1
        const val STARTUP_PAD_SEC = 0.05
        const val LOADED_RUN_MARGIN = 1.5
        const val LATENCY_PAD_SEC = 0.1
        const val MIN_JAM_SEC = 0.15
        const val MAX_SAMPLE_GAP_SEC = 0.2
    }
}
