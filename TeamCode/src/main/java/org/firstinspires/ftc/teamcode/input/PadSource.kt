package org.firstinspires.ftc.teamcode.input

import com.qualcomm.robotcore.hardware.Gamepad

/**
 * Plain, mutable copy of one loop's gamepad state, named PS4-style. Sticks are positive up and
 * right, and triggers run 0 to 1.
 */
class PadSnapshot {
    var cross = false
    var circle = false
    var square = false
    var triangle = false
    var l1 = false
    var r1 = false
    var l3 = false
    var r3 = false
    var share = false
    var options = false
    var ps = false
    var touchpad = false
    var dpadUp = false
    var dpadDown = false
    var dpadLeft = false
    var dpadRight = false
    var l2 = 0.0
    var r2 = 0.0
    var leftX = 0.0
    var leftY = 0.0
    var rightX = 0.0
    var rightY = 0.0
}

/** Fills a [PadSnapshot] with the current state of a controller. */
fun interface PadSource {
    fun sample(into: PadSnapshot)
}

/** Reads the SDK [Gamepad] into a [PadSnapshot], flipping the stick Y axes to positive up. */
class GamepadSource(private val gamepad: Gamepad) : PadSource {
    override fun sample(into: PadSnapshot) {
        into.cross = gamepad.a
        into.circle = gamepad.b
        into.square = gamepad.x
        into.triangle = gamepad.y
        into.l1 = gamepad.left_bumper
        into.r1 = gamepad.right_bumper
        into.l3 = gamepad.left_stick_button
        into.r3 = gamepad.right_stick_button
        into.share = gamepad.share
        into.options = gamepad.options
        into.ps = gamepad.ps
        into.touchpad = gamepad.touchpad
        into.dpadUp = gamepad.dpad_up
        into.dpadDown = gamepad.dpad_down
        into.dpadLeft = gamepad.dpad_left
        into.dpadRight = gamepad.dpad_right
        into.l2 = gamepad.left_trigger.toDouble()
        into.r2 = gamepad.right_trigger.toDouble()
        into.leftX = gamepad.left_stick_x.toDouble()
        into.leftY = -gamepad.left_stick_y.toDouble()
        into.rightX = gamepad.right_stick_x.toDouble()
        into.rightY = -gamepad.right_stick_y.toDouble()
    }
}
