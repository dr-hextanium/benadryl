package org.firstinspires.ftc.teamcode.opmode.tune

import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.Gamepad
import org.firstinspires.ftc.robotcore.external.Telemetry

/**
 * Shows every PS4 input on both gamepads, plus a rumble and LED test per pad.
 * Share runs the next feedback test on that pad, options repeats the current one.
 */
@TeleOp(name = "Gamepad Tester", group = "Util")
class GamepadTester : OpMode() {
    private enum class FeedbackTest(val label: String) {
        RUMBLE_LEFT("Rumble left motor"),
        RUMBLE_RIGHT("Rumble right motor"),
        RUMBLE_BOTH("Rumble both"),
        RUMBLE_BLIPS("Rumble 3 blips"),
        LED_RED("LED red"),
        LED_GREEN("LED green"),
        LED_BLUE("LED blue"),
        LED_CYCLE("LED cycle effect"),
        LED_OFF("LED off"),
    }

    /** Per-pad state for the feedback test buttons. */
    private class PadState {
        var test = -1
        var prevShare = false
        var prevOptions = false
    }

    private val states = arrayOf(PadState(), PadState())
    private val ledCycle: Gamepad.LedEffect = Gamepad.LedEffect.Builder()
        .addStep(1.0, 0.0, 0.0, CYCLE_STEP_MS)
        .addStep(0.0, 1.0, 0.0, CYCLE_STEP_MS)
        .addStep(0.0, 0.0, 1.0, CYCLE_STEP_MS)
        .setRepeating(true)
        .build()

    override fun init() {
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE)
    }

    override fun init_loop() = loop()

    override fun loop() {
        telemetry.addLine("share = next feedback test, options = repeat it")
        show("gamepad1", gamepad1, states[0])
        show("gamepad2", gamepad2, states[1])
        telemetry.update()
    }

    override fun stop() {
        listOf(gamepad1, gamepad2).forEach { it.stopRumble() }
    }

    private fun show(title: String, pad: Gamepad, state: PadState) {
        handleFeedback(pad, state)

        telemetry.addLine()
        telemetry.addLine("== $title (${pad.type})")
        telemetry.addLine(
            "L stick %+.2f %+.2f %s   R stick %+.2f %+.2f %s".format(
                pad.left_stick_x, pad.left_stick_y, mark(pad.left_stick_button, "L3"),
                pad.right_stick_x, pad.right_stick_y, mark(pad.right_stick_button, "R3"),
            ),
        )
        telemetry.addLine(
            "L2 %.2f %s  R2 %.2f %s  %s %s".format(
                pad.left_trigger, mark(pad.left_trigger_pressed, "pressed"),
                pad.right_trigger, mark(pad.right_trigger_pressed, "pressed"),
                mark(pad.left_bumper, "L1"), mark(pad.right_bumper, "R1"),
            ),
        )
        telemetry.addLine(
            "dpad %s %s %s %s".format(
                mark(pad.dpad_up, "up"), mark(pad.dpad_down, "down"),
                mark(pad.dpad_left, "left"), mark(pad.dpad_right, "right"),
            ),
        )
        telemetry.addLine(
            "face %s %s %s %s".format(
                mark(pad.cross, "cross"), mark(pad.circle, "circle"),
                mark(pad.square, "square"), mark(pad.triangle, "triangle"),
            ),
        )
        telemetry.addLine(
            "%s %s %s %s".format(
                mark(pad.share, "share"), mark(pad.options, "options"),
                mark(pad.ps, "ps"), mark(pad.touchpad, "touchpad"),
            ),
        )
        telemetry.addLine("finger1 ${finger(pad.touchpad_finger_1, pad.touchpad_finger_1_x, pad.touchpad_finger_1_y)}")
        telemetry.addLine("finger2 ${finger(pad.touchpad_finger_2, pad.touchpad_finger_2_x, pad.touchpad_finger_2_y)}")
        val test = FeedbackTest.entries.getOrNull(state.test)
        telemetry.addLine("feedback: ${test?.label ?: "none yet"}  rumbling ${pad.isRumbling}")
    }

    private fun handleFeedback(pad: Gamepad, state: PadState) {
        val tests = FeedbackTest.entries
        if (pad.share && !state.prevShare) {
            state.test = (state.test + 1) % tests.size
            runTest(pad, tests[state.test])
        }
        if (pad.options && !state.prevOptions && state.test >= 0) runTest(pad, tests[state.test])
        state.prevShare = pad.share
        state.prevOptions = pad.options
    }

    private fun runTest(pad: Gamepad, test: FeedbackTest) {
        when (test) {
            FeedbackTest.RUMBLE_LEFT -> pad.rumble(1.0, 0.0, RUMBLE_MS)
            FeedbackTest.RUMBLE_RIGHT -> pad.rumble(0.0, 1.0, RUMBLE_MS)
            FeedbackTest.RUMBLE_BOTH -> pad.rumble(1.0, 1.0, RUMBLE_MS)
            FeedbackTest.RUMBLE_BLIPS -> pad.rumbleBlips(3)
            FeedbackTest.LED_RED -> pad.setLedColor(1.0, 0.0, 0.0, Gamepad.LED_DURATION_CONTINUOUS)
            FeedbackTest.LED_GREEN -> pad.setLedColor(0.0, 1.0, 0.0, Gamepad.LED_DURATION_CONTINUOUS)
            FeedbackTest.LED_BLUE -> pad.setLedColor(0.0, 0.0, 1.0, Gamepad.LED_DURATION_CONTINUOUS)
            FeedbackTest.LED_CYCLE -> pad.runLedEffect(ledCycle)
            FeedbackTest.LED_OFF -> pad.setLedColor(0.0, 0.0, 0.0, Gamepad.LED_DURATION_CONTINUOUS)
        }
    }

    private fun mark(pressed: Boolean, name: String) = if (pressed) "[$name]" else " $name "

    private fun finger(down: Boolean, x: Float, y: Float) =
        if (down) "x %+.2f y %+.2f".format(x, y) else "up"

    private companion object {
        const val RUMBLE_MS = 500
        const val CYCLE_STEP_MS = 400
    }
}
