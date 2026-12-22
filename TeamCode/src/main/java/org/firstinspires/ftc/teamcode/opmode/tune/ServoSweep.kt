package org.firstinspires.ftc.teamcode.opmode.tune

import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.Servo
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.teamcode.core.Tunables
import org.firstinspires.ftc.teamcode.opmode.tune.common.DevicePicker
import org.firstinspires.ftc.teamcode.opmode.tune.common.MenuSelector
import org.firstinspires.ftc.teamcode.opmode.tune.common.PadEdges
import org.firstinspires.ftc.teamcode.opmode.tune.common.ServoGang
import org.firstinspires.ftc.teamcode.opmode.tune.common.TelemetryMenu
import org.firstinspires.ftc.teamcode.opmode.tune.common.TurretPair
import kotlin.math.abs

/**
 * Sweeps one servo (or the two turret servos together) between two endpoints at constant speed
 * (triangle wave) to check travel, binding and speed.
 *
 * Every servo that is not selected is PWM-disabled, so a ganged partner never fights the one
 * being swept. Nothing moves in INIT; after START, cross starts the sweep. Stop releases all.
 */
@TeleOp(name = "Servo Sweep", group = "Tune")
class ServoSweep : OpMode() {
    private lateinit var servos: DevicePicker<Servo>
    private lateinit var gang: ServoGang
    private var pair: TurretPair? = null
    private var paired = false
    private lateinit var pad: PadEdges
    private lateinit var menu: TelemetryMenu
    private val periodSelector = MenuSelector(PERIODS.size).apply { move(2) }
    private val clock = ElapsedTime()
    private var min = 0.2
    private var max = 0.8
    private var running = false
    private var lastWritten = Double.NaN

    override fun init() {
        val loadError = Tunables.load().error // the turret pair starts from the saved mirror and trim
        servos = DevicePicker(hardwareMap, Servo::class.java)
        gang = ServoGang(servos.devices.map { it.device })
        gang.releaseAll()
        pair = TurretPair.find(servos.devices)
        applySelection()
        pad = PadEdges(gamepad1)
        menu = TelemetryMenu(telemetry, "Servo Sweep", CONTROLS)
        menu.flash(loadError?.let { "tuning.json: $it" } ?: if (servos.isEmpty) "No servos in the active config" else "Nothing moves until START")
    }

    override fun init_loop() = update()

    override fun start() {
        gang.arm()
    }

    override fun loop() = update()

    override fun stop() {
        running = false
        gang.releaseAll()
    }

    private fun update() {
        pad.update()
        val selected = servos.current
        if (selected == null) {
            menu.render { line("No servos found. Check the Robot Configuration.") }
            return
        }

        if (pad.leftStickLeft.pressed) changeSelection { paired = false; servos.previous() }
        if (pad.leftStickRight.pressed) changeSelection { paired = false; servos.next() }
        val p = pair
        if (pad.touchpad.pressed) {
            if (p == null) menu.flash("Pair mode needs both turret servos in the config") else changeSelection { paired = !paired }
        }
        if (paired && p != null) {
            var mappingChanged = true
            when {
                pad.rightStickButton.pressed -> p.mirrored = !p.mirrored
                pad.leftTrigger.pressed -> p.nudgeTrim(-TurretPair.TRIM_STEP)
                pad.rightTrigger.pressed -> p.nudgeTrim(TurretPair.TRIM_STEP)
                else -> mappingChanged = false
            }
            if (mappingChanged) {
                gang.setPairMapping(p.mirrored, p.trim)
                lastWritten = Double.NaN // rewrite so the new mapping takes effect
            }
        }
        if (pad.dpadUp.pressed) max = (max + ENDPOINT_STEP).coerceIn(min, 1.0)
        if (pad.dpadDown.pressed) max = (max - ENDPOINT_STEP).coerceIn(min, 1.0)
        if (pad.dpadRight.pressed) min = (min + ENDPOINT_STEP).coerceIn(0.0, max)
        if (pad.dpadLeft.pressed) min = (min - ENDPOINT_STEP).coerceIn(0.0, max)
        if (pad.leftBumper.pressed) periodSelector.previous()
        if (pad.rightBumper.pressed) periodSelector.next()
        if (pad.cross.pressed) {
            if (!gang.armed) {
                menu.flash("Press START first: servos never move in INIT")
            } else {
                running = !running
                if (!running) gang.releaseAll()
                lastWritten = Double.NaN
                clock.reset()
            }
        }

        val period = PERIODS[periodSelector.index]
        val position = if (running) triangle(clock.seconds(), period) else null
        if (position != null && (lastWritten.isNaN() || abs(position - lastWritten) > WRITE_EPSILON)) {
            if (gang.write(position)) lastWritten = position
        }

        menu.render {
            value("Servo", if (paired && p != null) p.label else "${selected.name}  (${servos.position()})")
            if (paired && p != null) value("Mirrored / trim", "%s / %+.3f".format(if (p.mirrored) "yes" else "no", p.trim))
            value("State", if (!gang.armed) "INIT (no motion)" else if (running) "SWEEPING" else "stopped (released)")
            value("Min / max", "%.2f / %.2f".format(min, max))
            value("Period", "%.1f s (min to max and back)".format(period))
            value("Position", if (lastWritten.isNaN()) "not commanded" else "%.3f".format(lastWritten))
        }
    }

    private inline fun changeSelection(change: () -> Unit) {
        running = false
        lastWritten = Double.NaN
        change()
        applySelection()
    }

    private fun applySelection() {
        val p = pair
        if (paired && p != null) {
            gang.selectPair(p.left.device, p.right.device, p.mirrored, p.trim)
        } else {
            gang.select(servos.current?.device)
        }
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
            "touchpad: turret PAIR mode on/off (both turret servos together)",
            "pair: R stick press mirror on/off, LT/RT trim -/+",
            "dpad U/D: max +/-   dpad R/L: min +/-",
            "LB/RB: shorter / longer period",
            "cross: start / stop sweep (after START; stop releases the servo)",
        )
    }
}
