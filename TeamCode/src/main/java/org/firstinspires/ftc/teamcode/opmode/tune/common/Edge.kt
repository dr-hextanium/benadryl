package org.firstinspires.ftc.teamcode.opmode.tune.common

import com.qualcomm.robotcore.hardware.Gamepad

/** Rising-edge detector for one boolean input. Call [update] exactly once per loop. */
class Edge {
    /** True only on the loop the input went from up to down. */
    var pressed = false
        private set

    /** True while the input is down. */
    var held = false
        private set

    fun update(down: Boolean) {
        pressed = down && !held
        held = down
    }
}

/**
 * Edge-detected PS4 buttons for one gamepad, named the way they are printed on the controller.
 * Call [update] once at the top of each loop, then read `.pressed` or `.held` on any button.
 *
 * Sticks are exposed as digital edges past [STICK_THRESHOLD], for menu-style selection.
 */
class PadEdges(private val pad: Gamepad) {
    val cross = Edge()
    val circle = Edge()
    val square = Edge()
    val triangle = Edge()
    val options = Edge()
    val share = Edge()
    val ps = Edge()
    val touchpad = Edge()
    val leftBumper = Edge()
    val rightBumper = Edge()
    val leftStickButton = Edge()
    val rightStickButton = Edge()
    val dpadUp = Edge()
    val dpadDown = Edge()
    val dpadLeft = Edge()
    val dpadRight = Edge()
    val leftTrigger = Edge()
    val rightTrigger = Edge()

    /** Left stick pushed left or right past the threshold. */
    val leftStickLeft = Edge()
    val leftStickRight = Edge()

    fun update() {
        cross.update(pad.cross)
        circle.update(pad.circle)
        square.update(pad.square)
        triangle.update(pad.triangle)
        options.update(pad.options)
        share.update(pad.share)
        ps.update(pad.ps)
        touchpad.update(pad.touchpad)
        leftBumper.update(pad.left_bumper)
        rightBumper.update(pad.right_bumper)
        leftStickButton.update(pad.left_stick_button)
        rightStickButton.update(pad.right_stick_button)
        dpadUp.update(pad.dpad_up)
        dpadDown.update(pad.dpad_down)
        dpadLeft.update(pad.dpad_left)
        dpadRight.update(pad.dpad_right)
        leftTrigger.update(pad.left_trigger > TRIGGER_THRESHOLD)
        rightTrigger.update(pad.right_trigger > TRIGGER_THRESHOLD)
        leftStickLeft.update(pad.left_stick_x < -STICK_THRESHOLD)
        leftStickRight.update(pad.left_stick_x > STICK_THRESHOLD)
    }

    companion object {
        const val STICK_THRESHOLD = 0.5f
        const val TRIGGER_THRESHOLD = 0.3f
    }
}
