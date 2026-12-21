package org.firstinspires.ftc.teamcode.opmode.tune

import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.AnalogInput
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.opmode.tune.common.TuningStore
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin

/**
 * Captures the zero of an analog absolute encoder (Axon, REV through-bore absolute, and similar).
 * Saves to the tuning file, per encoder name:
 * - `<name>.zeroDeg`   raw angle that reads as 0
 * - `<name>.reversed`  true when positive motion should count down
 * - `<name>.minVolts`, `<name>.maxVolts`  output range seen during a full-turn sweep
 */
@TeleOp(name = "Encoder Zeroer", group = "Util")
class EncoderZeroer : OpMode() {
    private class Encoder(val name: String, val input: AnalogInput) {
        var zeroDeg = 0.0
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
        if (saved == null) status = "Tuning file is unreadable. Saves are refused until it is fixed."
        encoders = hardwareMap.getAll(AnalogInput::class.java)
            .distinctBy { System.identityHashCode(it) }
            .map { Encoder(hardwareMap.getNamesOf(it).firstOrNull() ?: it.deviceName, it) }
            .sortedBy { it.name }
        encoders.forEach { encoder ->
            (saved?.get("${encoder.name}.zeroDeg") as? Double)?.let { encoder.zeroDeg = it }
            (saved?.get("${encoder.name}.reversed") as? Boolean)?.let { encoder.reversed = it }
            (saved?.get("${encoder.name}.minVolts") as? Double)?.let { encoder.minVolts = it }
            (saved?.get("${encoder.name}.maxVolts") as? Double)?.let { encoder.maxVolts = it }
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
        updateCapture(encoder, rawDeg)
        if (sweeping) {
            sweepMin = minOf(sweepMin, volts)
            sweepMax = maxOf(sweepMax, volts)
        }

        telemetry.addLine("Encoder ${selected + 1}/${encoders.size}: ${encoder.name}")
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
        }
        if (pad.circle && !prevCircle) {
            encoder.reversed = !encoder.reversed
            report(TuningStore.put("${encoder.name}.reversed", encoder.reversed))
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
    private fun updateCapture(encoder: Encoder, rawDeg: Double) {
        if (captureLeft == 0) return
        val rad = Math.toRadians(rawDeg)
        sumSin += sin(rad)
        sumCos += cos(rad)
        captureLeft--
        if (captureLeft == 0) {
            encoder.zeroDeg = wrap360(Math.toDegrees(atan2(sumSin, sumCos)))
            report(TuningStore.put("${encoder.name}.zeroDeg", encoder.zeroDeg))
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
        report(
            TuningStore.putAll(
                mapOf("${encoder.name}.minVolts" to sweepMin, "${encoder.name}.maxVolts" to sweepMax),
            ),
        )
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

    private fun wrap360(deg: Double): Double = ((deg % 360.0) + 360.0) % 360.0

    private companion object {
        const val CAPTURE_SAMPLES = 50
        const val MIN_SWEEP_SPAN_VOLTS = 1.0
    }
}
