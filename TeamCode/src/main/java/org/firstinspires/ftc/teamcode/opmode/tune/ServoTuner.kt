package org.firstinspires.ftc.teamcode.opmode.tune

import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.PwmControl
import com.qualcomm.robotcore.hardware.Servo
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.teamcode.opmode.tune.common.DevicePicker
import org.firstinspires.ftc.teamcode.opmode.tune.common.MenuSelector
import org.firstinspires.ftc.teamcode.opmode.tune.common.PadEdges
import org.firstinspires.ftc.teamcode.opmode.tune.common.TelemetryMenu
import org.firstinspires.ftc.teamcode.opmode.tune.common.TuningStore
import kotlin.math.abs

/**
 * Finds servo positions by hand and saves them as `"<servo>.<slot>"` in the tuning file.
 *
 * A servo is never commanded until the dpad first moves it, so selecting one does not make it jump.
 * Captured MIN and MAX let the tuner flip between both ends to check travel before saving.
 */
@TeleOp(name = "Servo Tuner", group = "Tune")
class ServoTuner : OpMode() {
    private class ServoState {
        var target = START_POSITION
        var commanded: Double? = null
        var min: Double? = null
        var max: Double? = null
    }

    private lateinit var servos: DevicePicker<Servo>
    private lateinit var pad: PadEdges
    private lateinit var menu: TelemetryMenu
    private val states = HashMap<Servo, ServoState>()
    private val stepSelector = MenuSelector(FINE_STEPS.size).apply { move(1) }
    private val slotSelector = MenuSelector(SLOTS.size)
    private var flipping = false
    private var flipToMax = false
    private val flipTimer = ElapsedTime()

    override fun init() {
        servos = DevicePicker(hardwareMap, Servo::class.java)
        pad = PadEdges(gamepad1)
        menu = TelemetryMenu(telemetry, "Servo Tuner", CONTROLS)
        for (named in servos.devices) states[named.device] = ServoState()
        menu.flash(if (servos.isEmpty) "No servos in the active config" else "Servos stay still until the dpad moves them")
    }

    override fun init_loop() = loop()

    override fun loop() {
        pad.update()
        if (pad.leftStickLeft.pressed) select { servos.previous() }
        if (pad.leftStickRight.pressed) select { servos.next() }
        val selected = servos.current
        if (selected == null) {
            menu.render { line("No servos found. Check the Robot Configuration.") }
            return
        }
        val servo = selected.device
        val state = states.getValue(servo)

        if (pad.leftBumper.pressed) stepSelector.previous()
        if (pad.rightBumper.pressed) stepSelector.next()
        if (pad.circle.pressed) slotSelector.next()

        val fine = FINE_STEPS[stepSelector.index]
        val nudge = when {
            pad.dpadUp.pressed -> fine
            pad.dpadDown.pressed -> -fine
            pad.dpadRight.pressed -> fine * COARSE_FACTOR
            pad.dpadLeft.pressed -> -fine * COARSE_FACTOR
            else -> 0.0
        }
        if (nudge != 0.0) {
            flipping = false
            state.target = (state.target + nudge).coerceIn(0.0, 1.0)
        }

        if (pad.square.pressed) state.min = state.target.also { menu.flash("MIN captured: %.3f".format(it)) }
        if (pad.triangle.pressed) state.max = state.target.also { menu.flash("MAX captured: %.3f".format(it)) }
        if (pad.leftStickButton.pressed) toggleFlip(state)
        if (flipping) updateFlip(state)

        val pwm = servo as? PwmControl
        if (pad.options.pressed) togglePwm(pwm)
        if (pad.share.pressed) toggleRange(pwm)

        if (pad.cross.pressed) {
            val key = "${selected.key}.${SLOTS[slotSelector.index]}"
            menu.flash(TuningStore.put(key, state.target).message)
        }

        if (state.commanded != null || nudge != 0.0 || flipping) writeIfChanged(servo, state)

        menu.render {
            value("Servo", "${selected.name}  (${servos.position()})")
            value("Port", "${servo.portNumber} @ ${servo.controller.connectionInfo}")
            value("Target", "%.3f".format(state.target))
            value("Commanded", state.commanded?.let { "%.3f".format(it) } ?: "not yet (press dpad)")
            value("Fine / coarse step", "%.3f / %.3f".format(fine, fine * COARSE_FACTOR))
            value("Save slot", SLOTS[slotSelector.index])
            value("MIN / MAX", "${state.min?.let { "%.3f".format(it) } ?: "-"} / ${state.max?.let { "%.3f".format(it) } ?: "-"}")
            value("Flip MIN<->MAX", if (flipping) "ON" else "off")
            value("PWM", pwmLabel(pwm))
            if (pwm != null && isExtended(pwm)) line("WARNING: extended range, saved values assume 500-2500 us")
        }
    }

    /** Puts every servo back on the default range so the next opmode sees normal behavior. */
    override fun stop() {
        for (named in servos.devices) {
            val pwm = named.device as? PwmControl ?: continue
            pwm.pwmRange = PwmControl.PwmRange.defaultRange
            pwm.setPwmEnable()
        }
    }

    private inline fun select(change: () -> Unit) {
        flipping = false
        change()
    }

    private fun toggleFlip(state: ServoState) {
        if (flipping) {
            flipping = false
            return
        }
        if (state.min == null || state.max == null) {
            menu.flash("Capture MIN (square) and MAX (triangle) first")
            return
        }
        flipping = true
        flipToMax = true
        flipTimer.reset()
        state.target = state.max!!
    }

    private fun updateFlip(state: ServoState) {
        if (flipTimer.seconds() < FLIP_SECONDS) return
        flipTimer.reset()
        flipToMax = !flipToMax
        state.target = (if (flipToMax) state.max else state.min) ?: state.target
    }

    private fun writeIfChanged(servo: Servo, state: ServoState) {
        val last = state.commanded
        if (last != null && abs(last - state.target) < WRITE_EPSILON) return
        servo.position = state.target
        state.commanded = state.target
    }

    private fun togglePwm(pwm: PwmControl?) {
        if (pwm == null) {
            menu.flash("This servo does not expose PWM control")
            return
        }
        if (pwm.isPwmEnabled) pwm.setPwmDisable() else pwm.setPwmEnable()
    }

    private fun toggleRange(pwm: PwmControl?) {
        if (pwm == null) {
            menu.flash("This servo does not expose PWM control")
            return
        }
        pwm.pwmRange = if (isExtended(pwm)) PwmControl.PwmRange.defaultRange else EXTENDED_RANGE
    }

    private fun isExtended(pwm: PwmControl): Boolean = pwm.pwmRange.usPulseLower < EXTENDED_THRESHOLD_US

    private fun pwmLabel(pwm: PwmControl?): String {
        if (pwm == null) return "n/a"
        val range = pwm.pwmRange
        val power = if (pwm.isPwmEnabled) "enabled" else "DISABLED"
        return "$power, %.0f-%.0f us".format(range.usPulseLower, range.usPulseUpper)
    }

    companion object {
        private const val START_POSITION = 0.5
        private const val COARSE_FACTOR = 10.0
        private const val FLIP_SECONDS = 1.0
        private const val WRITE_EPSILON = 1e-4
        private val FINE_STEPS = doubleArrayOf(0.001, 0.005, 0.01, 0.02)
        private val SLOTS = listOf("open", "closed", "min", "max", "mid", "home")
        private val EXTENDED_RANGE = PwmControl.PwmRange(500.0, 2500.0)
        private const val EXTENDED_THRESHOLD_US = 550.0

        private val CONTROLS = listOf(
            "L stick L/R: previous / next servo",
            "dpad U/D: +/- fine   dpad R/L: +/- coarse",
            "LB/RB: smaller / larger step",
            "circle: next save slot   cross: SAVE to slot",
            "square: capture MIN   triangle: capture MAX",
            "L stick press: flip MIN<->MAX on/off",
            "options: PWM on/off   share: PWM 600-2400 / 500-2500",
        )
    }
}
