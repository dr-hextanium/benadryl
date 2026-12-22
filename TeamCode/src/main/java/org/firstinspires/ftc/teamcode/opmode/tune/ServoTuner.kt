package org.firstinspires.ftc.teamcode.opmode.tune

import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.PwmControl
import com.qualcomm.robotcore.hardware.Servo
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.teamcode.core.Tunables
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.TunerKeys
import org.firstinspires.ftc.teamcode.opmode.tune.common.DevicePicker
import org.firstinspires.ftc.teamcode.opmode.tune.common.MenuSelector
import org.firstinspires.ftc.teamcode.opmode.tune.common.PadEdges
import org.firstinspires.ftc.teamcode.opmode.tune.common.ServoGang
import org.firstinspires.ftc.teamcode.opmode.tune.common.TelemetryMenu
import org.firstinspires.ftc.teamcode.opmode.tune.common.TuningStore
import org.firstinspires.ftc.teamcode.opmode.tune.common.TurretPair
import org.firstinspires.ftc.teamcode.subsystem.TurretConfig
import org.firstinspires.ftc.teamcode.subsystem.TurretMapping
import kotlin.math.abs

/**
 * Finds servo positions by hand and saves them under the keys the subsystems read
 * ([TunerKeys.SERVO_SLOTS]): gate open/closed/min/max (`feeder.*`), left arm stow/deploy/mid/
 * min/max (`depollinator.*`), left turret center (`turret.centerPosition`) and limits
 * (`turret.softMinDeg`/`softMaxDeg`, converted to turret degrees through the Turret's mapping).
 * Other servos (the right arm and right turret follow the left) can be moved but not saved.
 *
 * A servo is never commanded until the dpad first moves it after START, so selecting one does not
 * make it jump, and nothing moves in INIT. Every servo that is not selected is PWM-disabled, so a
 * ganged partner (the two turret servos) never fights the one being tuned; stop releases all.
 * Captured MIN and MAX let the tuner flip between both ends to check travel before saving.
 *
 * Turret PAIR mode (touchpad, when both turret servos are configured) drives both together with
 * the Turret's mapping (mirror, then trim on the right servo). Its first slot, "mirror + trim",
 * saves `turret.mirrored` and `turret.rightTrim`; the left turret slots follow.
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
    private lateinit var gang: ServoGang
    private val configuredRanges = HashMap<Servo, PwmControl.PwmRange>()
    private var pair: TurretPair? = null
    private var paired = false
    private lateinit var pad: PadEdges
    private lateinit var menu: TelemetryMenu
    private val states = HashMap<Servo, ServoState>()
    private val stepSelector = MenuSelector(FINE_STEPS.size).apply { move(1) }
    private var slotIndex = 0
    private var flipping = false
    private var forceWrite = false
    private var flipToMax = false
    private val flipTimer = ElapsedTime()

    override fun init() {
        val loadError = Tunables.load().error // the turret pair starts from the saved mirror and trim
        servos = DevicePicker(hardwareMap, Servo::class.java)
        gang = ServoGang(servos.devices.map { it.device })
        gang.releaseAll()
        pair = TurretPair.find(servos.devices)
        gang.select(servos.current?.device)
        pad = PadEdges(gamepad1)
        menu = TelemetryMenu(telemetry, "Servo Tuner", CONTROLS)
        for (named in servos.devices) states[named.device] = ServoState()
        for (named in servos.devices) (named.device as? PwmControl)?.let { configuredRanges[named.device] = it.pwmRange }
        menu.flash(loadError?.let { "tuning.json: $it" } ?: if (servos.isEmpty) "No servos in the active config" else "Nothing moves until START, then the dpad")
    }

    override fun init_loop() = update()

    override fun start() {
        gang.arm()
    }

    override fun loop() = update()

    private fun update() {
        pad.update()
        if (pad.leftStickLeft.pressed) select { paired = false; servos.previous() }
        if (pad.leftStickRight.pressed) select { paired = false; servos.next() }
        val p = pair
        if (pad.touchpad.pressed) {
            if (p == null) menu.flash("Pair mode needs both turret servos in the config") else select { paired = !paired }
        }
        val selected = servos.current
        if (selected == null) {
            menu.render { line("No servos found. Check the Robot Configuration.") }
            return
        }
        val pairActive = paired && p != null
        val servo = if (pairActive) p.left.device else selected.device
        val state = states.getValue(servo)
        if (pairActive && updatePairMapping(p) && state.commanded != null) {
            state.commanded = null
            forceWrite = true // re-send so the new mirror or trim reaches the right servo
        }

        if (pad.leftBumper.pressed) stepSelector.previous()
        if (pad.rightBumper.pressed) stepSelector.next()
        val slots = slotsFor(if (pairActive) p.left.key else selected.key, pairActive)
        if (pad.circle.pressed) slotIndex++
        val slot = if (slots.isEmpty()) null else slots[slotIndex % slots.size]

        val fine = FINE_STEPS[stepSelector.index]
        val nudge = when {
            pad.dpadUp.pressed -> fine
            pad.dpadDown.pressed -> -fine
            pad.dpadRight.pressed -> fine * COARSE_FACTOR
            pad.dpadLeft.pressed -> -fine * COARSE_FACTOR
            else -> 0.0
        }
        if (nudge != 0.0) {
            if (!gang.armed) {
                menu.flash("Press START first: servos never move in INIT")
            } else {
                flipping = false
                state.target = (state.target + nudge).coerceIn(0.0, 1.0)
            }
        }

        if (pad.square.pressed) state.min = state.target.also { menu.flash("MIN captured: %.3f".format(it)) }
        if (pad.triangle.pressed) state.max = state.target.also { menu.flash("MAX captured: %.3f".format(it)) }
        if (pad.leftStickButton.pressed) {
            if (gang.armed) toggleFlip(state) else menu.flash("Press START first: servos never move in INIT")
        }
        if (flipping) updateFlip(state)

        val pwm = servo as? PwmControl
        if (pad.options.pressed) togglePwm(pwm, state)
        if (pad.share.pressed) toggleRange(pwm)

        if (pad.cross.pressed) {
            when {
                slot == null -> menu.flash("No code reads ${selected.key} positions: nothing to save")
                slot === PAIR_SLOT && p != null -> menu.flash(
                    TuningStore.putAll(mapOf(TunerKeys.TURRET_MIRRORED to p.mirrored, TunerKeys.TURRET_RIGHT_TRIM to p.trim)).message,
                )
                else -> menu.flash(TuningStore.put(slot.key, slotValue(slot, state.target)).message)
            }
        }

        if (state.commanded != null || nudge != 0.0 || flipping || forceWrite) writeIfChanged(state)
        forceWrite = false

        menu.render {
            if (pairActive) {
                value("Servo", p.label)
                value("Mirrored / right trim", "%s / %+.3f".format(if (p.mirrored) "yes" else "no", p.trim))
            } else {
                value("Servo", "${selected.name}  (${servos.position()})")
            }
            value("Motion", if (gang.armed) "armed" else "INIT: no motion until START")
            value("Port", "${servo.portNumber} @ ${servo.controller.connectionInfo}")
            value("Target", "%.3f".format(state.target))
            value("Commanded", state.commanded?.let { "%.3f".format(it) } ?: "not yet (press dpad)")
            value("Fine / coarse step", "%.3f / %.3f".format(fine, fine * COARSE_FACTOR))
            value("Save slot (circle)", slot?.let { "${it.label} -> ${it.key}" } ?: "none: no code reads this servo")
            if (slot != null && slot.key in TunerKeys.TURRET_DEGREE_KEYS) {
                value("As turret deg", "%.1f".format(slotValue(slot, state.target)))
            }
            value("MIN / MAX", "${state.min?.let { "%.3f".format(it) } ?: "-"} / ${state.max?.let { "%.3f".format(it) } ?: "-"}")
            value("Flip MIN<->MAX", if (flipping) "ON" else "off")
            value("PWM", pwmLabel(pwm))
            if (pwm != null && isExtended(pwm)) line("WARNING: extended range, saved values assume 500-2500 us")
        }
    }

    /** Save slots for the servo with config name [servoKey]; pair mode adds the mirror and trim. */
    private fun slotsFor(servoKey: String, pairActive: Boolean): List<TunerKeys.ServoSlot> {
        val own = TunerKeys.SERVO_SLOTS[servoKey].orEmpty()
        return if (pairActive) listOf(PAIR_SLOT) + own else own
    }

    /** The value saved for [slot]: the position, or for turret limits the turret angle it maps to. */
    private fun slotValue(slot: TunerKeys.ServoSlot, position: Double): Double {
        if (slot.key !in TunerKeys.TURRET_DEGREE_KEYS) return position
        val mapping = TurretMapping(
            TurretConfig.ratio, TurretConfig.servoRangeDeg, TurretConfig.centerPosition, TurretConfig.inverted,
        )
        return mapping.turretDegFor(position)
    }

    /**
     * Puts every servo back on the range its configuration gave it (the Axons are ServoFullRange;
     * the hardware map outlives this opmode, so a toggled range would leak into the next match),
     * then releases all (PWM off) so nothing fights.
     */
    override fun stop() {
        flipping = false
        for (named in servos.devices) {
            val pwm = named.device as? PwmControl ?: continue
            pwm.pwmRange = configuredRanges[named.device] ?: PwmControl.PwmRange.defaultRange
        }
        gang.releaseAll()
    }

    private inline fun select(change: () -> Unit) {
        flipping = false
        change()
        val p = pair
        if (paired && p != null) {
            gang.selectPair(p.left.device, p.right.device, p.mirrored, p.trim)
        } else {
            gang.select(servos.current?.device)
        }
        // The selection was limp (or is newly paired): nothing is commanded until the dpad moves it.
        for (state in states.values) state.commanded = null
    }

    /** Pair controls: R stick press toggles mirror, LT/RT trim. True when the mapping changed. */
    private fun updatePairMapping(p: TurretPair): Boolean {
        when {
            pad.rightStickButton.pressed -> p.mirrored = !p.mirrored
            pad.leftTrigger.pressed -> p.nudgeTrim(-TurretPair.TRIM_STEP)
            pad.rightTrigger.pressed -> p.nudgeTrim(TurretPair.TRIM_STEP)
            else -> return false
        }
        gang.setPairMapping(p.mirrored, p.trim)
        return true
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

    private fun writeIfChanged(state: ServoState) {
        val last = state.commanded
        if (last != null && abs(last - state.target) < WRITE_EPSILON) return
        if (gang.write(state.target)) state.commanded = state.target
    }

    /** Options: release the selection (PWM off). The next dpad move re-enables and commands it. */
    private fun togglePwm(pwm: PwmControl?, state: ServoState) {
        if (pwm == null) {
            menu.flash("This servo does not expose PWM control")
            return
        }
        if (state.commanded == null) {
            menu.flash("Already released: move the dpad to command it")
            return
        }
        flipping = false
        gang.releaseAll()
        state.commanded = null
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
        private val PAIR_SLOT = TunerKeys.ServoSlot("mirror + trim", "${TunerKeys.TURRET_MIRRORED} + ${TunerKeys.TURRET_RIGHT_TRIM}")
        private val EXTENDED_RANGE = PwmControl.PwmRange(500.0, 2500.0)
        private const val EXTENDED_THRESHOLD_US = 550.0

        private val CONTROLS = listOf(
            "L stick L/R: previous / next servo",
            "dpad U/D: +/- fine   dpad R/L: +/- coarse",
            "LB/RB: smaller / larger step",
            "circle: next save slot   cross: SAVE to slot",
            "square: capture MIN   triangle: capture MAX",
            "L stick press: flip MIN<->MAX on/off",
            "options: release (PWM off)   share: PWM 600-2400 / 500-2500",
            "touchpad: turret PAIR mode (both together)",
            "pair: R stick press mirror, LT/RT trim, slot \"mirror + trim\" saves both",
        )
    }
}
