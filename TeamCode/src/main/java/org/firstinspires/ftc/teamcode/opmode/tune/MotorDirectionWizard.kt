package org.firstinspires.ftc.teamcode.opmode.tune

import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.DcMotor.RunMode
import com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.TunerKeys
import org.firstinspires.ftc.teamcode.opmode.tune.common.DevicePicker
import org.firstinspires.ftc.teamcode.opmode.tune.common.PadEdges
import org.firstinspires.ftc.teamcode.opmode.tune.common.TelemetryMenu
import org.firstinspires.ftc.teamcode.opmode.tune.common.TuningStore

/**
 * Walks through every motor: gives it a short positive-power pulse, then asks whether it turned
 * the way the mechanism should for positive power (drive wheel forward, intake in, launcher out).
 * Each answer is saved right away under the motor's catalog key ([TunerKeys.motorReversedKey]:
 * `frontLeft.reversed`, `intake.reversed`, `shooter.leftReversed`, ...), so quitting halfway keeps
 * what was answered. A motor no code reads a direction for (the spare) is checked but not saved.
 */
@TeleOp(name = "Motor Direction Wizard", group = "Tune")
class MotorDirectionWizard : OpMode() {
    private enum class Answer(val label: String) { CORRECT("correct"), FLIPPED("reversed"), SKIPPED("skipped") }

    private lateinit var motors: DevicePicker<DcMotorEx>
    private lateinit var pad: PadEdges
    private lateinit var menu: TelemetryMenu
    private lateinit var answers: Array<Answer?>
    private var index = 0
    private val spinTimer = ElapsedTime()
    private var spinning = false

    override fun init() {
        motors = DevicePicker(hardwareMap, DcMotorEx::class.java)
        pad = PadEdges(gamepad1)
        menu = TelemetryMenu(telemetry, "Motor Direction Wizard", CONTROLS)
        answers = arrayOfNulls(motors.devices.size)
        for (named in motors.devices) {
            named.device.direction = Direction.FORWARD
            named.device.mode = RunMode.RUN_WITHOUT_ENCODER
            named.device.zeroPowerBehavior = ZeroPowerBehavior.BRAKE
            named.device.power = 0.0
        }
    }

    override fun init_loop() {
        menu.render {
            value("Motors found", motors.devices.size)
            line("Lift the robot so wheels spin freely, then press start.")
            line("Each motor gets a %.1f s pulse at %.2f power.".format(SPIN_SECONDS, SPIN_POWER))
        }
    }

    override fun start() {
        if (!motors.isEmpty) beginSpin()
    }

    override fun loop() {
        pad.update()
        if (motors.isEmpty) {
            menu.render { line("No motors found. Check the Robot Configuration.") }
            return
        }
        if (spinning && spinTimer.seconds() >= SPIN_SECONDS) stopSpin()

        val done = index >= motors.devices.size
        if (pad.share.pressed && index > 0) moveTo(index - 1)
        else if (!done && !spinning) handleAnswer()

        menu.render {
            if (index < motors.devices.size) {
                val name = motors.devices[index].name
                value("Motor", "$name  (${index + 1}/${motors.devices.size})")
                line(if (spinning) "Spinning, watch it..." else "Did it turn the right way for positive power?")
            } else {
                line("All motors answered. Saved to ${TuningStore.PATH}")
            }
            line()
            motors.devices.forEachIndexed { i, named ->
                row("${named.name}: ${answers[i]?.label ?: "-"}", i == index)
            }
        }
    }

    override fun stop() {
        for (named in motors.devices) named.device.power = 0.0
    }

    private fun handleAnswer() {
        when {
            pad.cross.pressed -> record(Answer.CORRECT)
            pad.circle.pressed -> record(Answer.FLIPPED)
            pad.square.pressed -> record(Answer.SKIPPED)
            pad.triangle.pressed -> beginSpin()
        }
    }

    private fun record(answer: Answer) {
        if (answer != Answer.SKIPPED) {
            val named = motors.devices[index]
            val key = TunerKeys.motorReversedKey(named.key)
            if (key == null) {
                menu.flash("${named.key}: no code reads its direction, not saved")
            } else {
                val result = TuningStore.put(key, answer == Answer.FLIPPED)
                menu.flash(result.message)
                if (!result.ok) return
            }
        }
        answers[index] = answer
        moveTo(index + 1)
    }

    private fun moveTo(target: Int) {
        stopSpin()
        index = target
        if (index < motors.devices.size) beginSpin()
    }

    private fun beginSpin() {
        motors.devices[index].device.power = SPIN_POWER
        spinning = true
        spinTimer.reset()
    }

    private fun stopSpin() {
        if (index < motors.devices.size) motors.devices[index].device.power = 0.0
        spinning = false
    }

    companion object {
        private const val SPIN_POWER = 0.3
        private const val SPIN_SECONDS = 0.5

        private val CONTROLS = listOf(
            "cross: turned correctly (saves reversed=false)",
            "circle: turned backwards (saves reversed=true)",
            "triangle: spin again   square: skip",
            "share: back to previous motor",
        )
    }
}
