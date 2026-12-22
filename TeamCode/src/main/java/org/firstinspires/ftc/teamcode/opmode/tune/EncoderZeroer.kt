package org.firstinspires.ftc.teamcode.opmode.tune

import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.AnalogInput
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.TunerKeys
import org.firstinspires.ftc.teamcode.opmode.tune.common.TuningStore
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin

/**
 * Captures the zero of an analog absolute encoder (Axon, REV through-bore absolute, and similar).
 * Saves only for an encoder some code reads ([TunerKeys.encoderKeys]; today the turret's Axon
 * feedback, `turretEncoder`), in that code's convention:
 * - zero (cross, with the turret at CENTER) -> `turret.analogZeroServoDeg`: the angle the Turret
 *   computes (volts / maxVolts x 360, negated when inverted) at that spot
 * - direction (circle) -> `turret.analogInverted`, and the saved zero flipped to match
 * - range (square after a sweep) -> `turret.analogMaxVoltage` (the Turret assumes 0 V at the bottom)
 * Other encoders are shown for checking but nothing is saved for them.
 */
@TeleOp(name = "Encoder Zeroer", group = "Util")
class EncoderZeroer : OpMode() {
    private class Encoder(val name: String, val input: AnalogInput) {
        val keys = TunerKeys.encoderKeys(name)
        var zeroDeg = 0.0
        /** The reading consumer's zero ([consumerAngleDeg] at the captured spot), once captured. */
        var consumerZeroDeg: Double? = null
        var reversed = false
        var minVolts = 0.0
        var maxVolts = input.maxVoltage
    }

    private lateinit var hubs: List<LynxModule>
    private lateinit var encoders: List<Encoder>
    private var selected = 0
    private var status = ""

    private var captureLeft = 0
    private var sumSin = 0.0
    private var sumCos = 0.0
    private var consumerSin = 0.0
    private var consumerCos = 0.0

    private var sweeping = false
    private var sweepMin = Double.MAX_VALUE
    private var sweepMax = -Double.MAX_VALUE

    private var prevLeft = false
    private var prevRight = false
    private var prevCross = false
    private var prevCircle = false
    private var prevTriangle = false
    private var prevSquare = false

    override fun init() {
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE)
        hubs = hardwareMap.getAll(LynxModule::class.java)
        hubs.forEach { it.bulkCachingMode = LynxModule.BulkCachingMode.MANUAL }

        val saved = TuningStore.load()
        if (saved == null) status = "Tuning file is corrupt: the first save moves it aside and restores the backup."
        encoders = hardwareMap.getAll(AnalogInput::class.java)
            .distinctBy { System.identityHashCode(it) }
            .map { Encoder(hardwareMap.getNamesOf(it).firstOrNull() ?: it.deviceName, it) }
            .sortedBy { it.name }
        encoders.forEach { encoder ->
            val keys = encoder.keys ?: return@forEach
            (saved?.get(keys.zeroDeg) as? Double)?.let { encoder.consumerZeroDeg = it }
            (saved?.get(keys.inverted) as? Boolean)?.let { encoder.reversed = it }
            (saved?.get(keys.maxVoltage) as? Double)?.let { encoder.maxVolts = it }
        }
    }

    override fun init_loop() = loop()

    override fun loop() {
        hubs.forEach { it.clearBulkCache() }
        val encoder = encoders.getOrNull(selected)
        if (encoder == null) {
            telemetry.addLine("No analog inputs in the active configuration.")
            telemetry.update()
            return
        }

        val volts = encoder.input.voltage
        val rawDeg = rawDegrees(encoder, volts)
        handleInput(encoder)
        updateCapture(encoder, rawDeg, consumerAngleDeg(volts, encoder.maxVolts, encoder.reversed))
        if (sweeping) {
            sweepMin = minOf(sweepMin, volts)
            sweepMax = maxOf(sweepMax, volts)
        }

        telemetry.addLine("Encoder ${selected + 1}/${encoders.size}: ${encoder.name}")
        if (encoder.keys == null) telemetry.addLine("No code reads this encoder: nothing is saved for it.")
        telemetry.addLine("dpad L/R select | cross zero here | circle flip direction")
        telemetry.addLine("triangle start/stop range sweep | square save range")
        telemetry.addLine()
        telemetry.addLine("volts    %.3f  (range %.3f to %.3f)".format(volts, encoder.minVolts, encoder.maxVolts))
        telemetry.addLine("raw      %7.2f deg".format(rawDeg))
        telemetry.addLine("zero     %7.2f deg  reversed %s".format(encoder.zeroDeg, encoder.reversed))
        telemetry.addLine("angle    %7.2f deg".format(calibrated(encoder, rawDeg)))
        if (captureLeft > 0) telemetry.addLine("Capturing zero, hold still... $captureLeft")
        if (sweeping) {
            telemetry.addLine("Sweeping: turn a full revolution slowly")
            telemetry.addLine("seen     %.3f to %.3f V".format(sweepMin, sweepMax))
        }
        if (status.isNotEmpty()) telemetry.addLine(status)
        telemetry.update()
    }

    private fun handleInput(encoder: Encoder) {
        val pad = gamepad1
        if (pad.dpad_left && !prevLeft) select(selected - 1)
        if (pad.dpad_right && !prevRight) select(selected + 1)
        if (pad.cross && !prevCross && captureLeft == 0) {
            captureLeft = CAPTURE_SAMPLES
            sumSin = 0.0
            sumCos = 0.0
            consumerSin = 0.0
            consumerCos = 0.0
        }
        if (pad.circle && !prevCircle) {
            encoder.reversed = !encoder.reversed
            // Inverting negates the consumer's angle, so its saved zero flips with it.
            encoder.consumerZeroDeg = encoder.consumerZeroDeg?.let { wrap360(-it) }
            val keys = encoder.keys
            if (keys != null) {
                val values = LinkedHashMap<String, Any>()
                values[keys.inverted] = encoder.reversed
                encoder.consumerZeroDeg?.let { values[keys.zeroDeg] = it }
                report(TuningStore.putAll(values))
            }
        }
        if (pad.triangle && !prevTriangle) {
            sweeping = !sweeping
            if (sweeping) {
                sweepMin = Double.MAX_VALUE
                sweepMax = -Double.MAX_VALUE
            }
        }
        if (pad.square && !prevSquare) saveRange(encoder)
        prevLeft = pad.dpad_left
        prevRight = pad.dpad_right
        prevCross = pad.cross
        prevCircle = pad.circle
        prevTriangle = pad.triangle
        prevSquare = pad.square
    }

    private fun select(index: Int) {
        selected = (index + encoders.size) % encoders.size
        captureLeft = 0
        sweeping = false
        status = ""
    }

    /** Averages on the circle so a zero near the 0/360 wrap does not average to 180. */
    private fun updateCapture(encoder: Encoder, rawDeg: Double, consumerDeg: Double) {
        if (captureLeft == 0) return
        val rad = Math.toRadians(rawDeg)
        sumSin += sin(rad)
        sumCos += cos(rad)
        consumerSin += sin(Math.toRadians(consumerDeg))
        consumerCos += cos(Math.toRadians(consumerDeg))
        captureLeft--
        if (captureLeft == 0) {
            encoder.zeroDeg = wrap360(Math.toDegrees(atan2(sumSin, sumCos)))
            val zero = wrap360(Math.toDegrees(atan2(consumerSin, consumerCos)))
            encoder.consumerZeroDeg = zero
            val keys = encoder.keys
            status = if (keys == null) "Zero shown only: no code reads ${encoder.name}." else ""
            if (keys != null) report(TuningStore.put(keys.zeroDeg, zero))
        }
    }

    private fun saveRange(encoder: Encoder) {
        if (sweepMax - sweepMin < MIN_SWEEP_SPAN_VOLTS) {
            status = "Range not saved: sweep a full turn first (triangle)."
            return
        }
        sweeping = false
        encoder.minVolts = sweepMin
        encoder.maxVolts = sweepMax
        val keys = encoder.keys
        if (keys == null) {
            status = "Range shown only: no code reads ${encoder.name}."
            return
        }
        report(TuningStore.put(keys.maxVoltage, sweepMax))
        if (sweepMin > MIN_VOLTS_WARN) status += " (bottom %.2f V: the turret assumes 0 V)".format(sweepMin)
    }

    private fun report(result: TuningStore.SaveResult) {
        status = result.message
    }

    private fun rawDegrees(encoder: Encoder, volts: Double): Double {
        val span = (encoder.maxVolts - encoder.minVolts).takeIf { it > 0.0 } ?: encoder.input.maxVoltage
        return wrap360((volts - encoder.minVolts) / span * 360.0)
    }

    private fun calibrated(encoder: Encoder, rawDeg: Double): Double {
        val delta = wrap360(rawDeg - encoder.zeroDeg)
        return if (encoder.reversed) wrap360(-delta) else delta
    }

    companion object {
        private const val CAPTURE_SAMPLES = 50
        private const val MIN_SWEEP_SPAN_VOLTS = 1.0
        private const val MIN_VOLTS_WARN = 0.1

        /**
         * The angle the reading code computes (core.io.AnalogEncoder with no offset): volts over
         * [maxVolts] as a turn, negated when [inverted], in [0, 360).
         */
        fun consumerAngleDeg(volts: Double, maxVolts: Double, inverted: Boolean): Double {
            if (!volts.isFinite() || maxVolts <= 0.0) return 0.0
            val raw = (volts / maxVolts).coerceIn(0.0, 1.0) * 360.0
            return wrap360(if (inverted) -raw else raw)
        }

        fun wrap360(deg: Double): Double = ((deg % 360.0) + 360.0) % 360.0
    }
}
