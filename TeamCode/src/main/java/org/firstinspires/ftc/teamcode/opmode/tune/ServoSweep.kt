package org.firstinspires.ftc.teamcode.opmode.tune

import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.Servo
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.teamcode.opmode.tune.common.DevicePicker
import org.firstinspires.ftc.teamcode.opmode.tune.common.MenuSelector
import org.firstinspires.ftc.teamcode.opmode.tune.common.PadEdges
import org.firstinspires.ftc.teamcode.opmode.tune.common.TelemetryMenu
import kotlin.math.abs

/**
 * Sweeps one servo between two endpoints at constant speed (triangle wave) to check travel,
 * binding and speed. Nothing moves until cross starts the sweep.
 */
@TeleOp(name = "Servo Sweep", group = "Tune")
class ServoSweep : OpMode() {
    private lateinit var servos: DevicePicker<Servo>
    private lateinit var pad: PadEdges
    private lateinit var menu: TelemetryMenu
    private val periodSelector = MenuSelector(PERIODS.size).apply { move(2) }
    private val clock = ElapsedTime()
    private var min = 0.2
    private var max = 0.8
    private var running = false
    private var lastWritten = Double.NaN

    override fun init() {
        servos = DevicePicker(hardwareMap, Servo::class.java)
        pad = PadEdges(gamepad1)
        menu = TelemetryMenu(telemetry, "Servo Sweep", CONTROLS)
        if (servos.isEmpty) menu.flash("No servos in the active config")
    }

    override fun init_loop() = loop()

    override fun loop() {
        pad.update()
        val selected = servos.current
        if (selected == null) {
            menu.render { line("No servos found. Check the Robot Configuration.") }
            return
        }

        if (pad.leftStickLeft.pressed) changeServo { servos.previous() }
        if (pad.leftStickRight.pressed) changeServo { servos.next() }
        if (pad.dpadUp.pressed) max = (max + ENDPOINT_STEP).coerceIn(min, 1.0)
        if (pad.dpadDown.pressed) max = (max - ENDPOINT_STEP).coerceIn(min, 1.0)
        if (pad.dpadRight.pressed) min = (min + ENDPOINT_STEP).coerceIn(0.0, max)
        if (pad.dpadLeft.pressed) min = (min - ENDPOINT_STEP).coerceIn(0.0, max)
        if (pad.leftBumper.pressed) periodSelector.previous()
        if (pad.rightBumper.pressed) periodSelector.next()
        if (pad.cross.pressed) {
            running = !running
            clock.reset()
        }

        val period = PERIODS[periodSelector.index]
        val position = if (running) triangle(clock.seconds(), period) else null
        if (position != null && (lastWritten.isNaN() || abs(position - lastWritten) > WRITE_EPSILON)) {
            selected.device.position = position
            lastWritten = position
        }

        menu.render {
            value("Servo", "${selected.name}  (${servos.position()})")
            value("State", if (running) "SWEEPING" else "stopped")
            value("Min / max", "%.2f / %.2f".format(min, max))
            value("Period", "%.1f s (min to max and back)".format(period))
            value("Position", if (lastWritten.isNaN()) "not commanded" else "%.3f".format(lastWritten))
        }
    }

    private inline fun changeServo(change: () -> Unit) {
        running = false
        lastWritten = Double.NaN
        change()
    }

    /** Constant-speed position: min at t = 0, max at half a period, min again at a full period. */
    private fun triangle(t: Double, period: Double): Double {
        val phase = (t % period) / period
        val fraction = if (phase < 0.5) phase * 2.0 else (1.0 - phase) * 2.0
        return min + (max - min) * fraction
    }

    companion object {
        private const val ENDPOINT_STEP = 0.01
        private const val WRITE_EPSILON = 1e-4
        private val PERIODS = doubleArrayOf(0.5, 1.0, 2.0, 4.0, 8.0)

        private val CONTROLS = listOf(
            "L stick L/R: previous / next servo (stops sweep)",
            "dpad U/D: max +/-   dpad R/L: min +/-",
            "LB/RB: shorter / longer period",
            "cross: start / stop sweep",
        )
    }
}
