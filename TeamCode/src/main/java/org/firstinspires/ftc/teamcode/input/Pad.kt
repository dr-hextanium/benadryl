package org.firstinspires.ftc.teamcode.input

import com.qualcomm.robotcore.hardware.Gamepad

/** Tuning for one [Pad]. Every field has a default, so callers override only what they need. */
data class PadTuning(
    val leftStick: StickShape = StickShape(),
    val rightStick: StickShape = StickShape(),
    val triggerPressAt: Double = 0.3,
    val triggerReleaseAt: Double = 0.2,
    val doubleTapWindowSec: Double = 0.3,
)

/**
 * A PS4 controller. Call [read] exactly once per loop in the read phase. It snapshots the gamepad,
 * updates every input, and then runs the bindings registered on them. Reads never allocate.
 *
 * ```
 * pad.cross.onPress { intake.start() }
 * pad.l2.whileAbove(0.3) { intake.reverse() }
 * ```
 */
class Pad(
    private val source: PadSource,
    private val clock: Clock = Clock.SYSTEM,
    tuning: PadTuning = PadTuning(),
) {
    constructor(
        gamepad: Gamepad,
        clock: Clock = Clock.SYSTEM,
        tuning: PadTuning = PadTuning(),
    ) : this(GamepadSource(gamepad), clock, tuning)

    private val snapshot = PadSnapshot()
    private var lastReadAt = Double.NaN

    val cross = Button(tuning.doubleTapWindowSec)
    val circle = Button(tuning.doubleTapWindowSec)
    val square = Button(tuning.doubleTapWindowSec)
    val triangle = Button(tuning.doubleTapWindowSec)
    val l1 = Button(tuning.doubleTapWindowSec)
    val r1 = Button(tuning.doubleTapWindowSec)
    val l3 = Button(tuning.doubleTapWindowSec)
    val r3 = Button(tuning.doubleTapWindowSec)
    val share = Button(tuning.doubleTapWindowSec)
    val options = Button(tuning.doubleTapWindowSec)
    val ps = Button(tuning.doubleTapWindowSec)
    val touchpad = Button(tuning.doubleTapWindowSec)
    val dpadUp = Button(tuning.doubleTapWindowSec)
    val dpadDown = Button(tuning.doubleTapWindowSec)
    val dpadLeft = Button(tuning.doubleTapWindowSec)
    val dpadRight = Button(tuning.doubleTapWindowSec)

    val l2 = AnalogTrigger(tuning.triggerPressAt, tuning.triggerReleaseAt, tuning.doubleTapWindowSec)
    val r2 = AnalogTrigger(tuning.triggerPressAt, tuning.triggerReleaseAt, tuning.doubleTapWindowSec)

    val leftStick = Stick(tuning.leftStick)
    val rightStick = Stick(tuning.rightStick)

    /** Samples the controller, advances every input, and dispatches bindings. Call once per loop. */
    fun read() {
        val s = snapshot
        source.sample(s)
        val now = clock.seconds()
        val dt = if (lastReadAt.isNaN()) 0.0 else (now - lastReadAt).coerceAtLeast(0.0)
        lastReadAt = now

        cross.update(s.cross, now)
        circle.update(s.circle, now)
        square.update(s.square, now)
        triangle.update(s.triangle, now)
        l1.update(s.l1, now)
        r1.update(s.r1, now)
        l3.update(s.l3, now)
        r3.update(s.r3, now)
        share.update(s.share, now)
        options.update(s.options, now)
        ps.update(s.ps, now)
        touchpad.update(s.touchpad, now)
        dpadUp.update(s.dpadUp, now)
        dpadDown.update(s.dpadDown, now)
        dpadLeft.update(s.dpadLeft, now)
        dpadRight.update(s.dpadRight, now)
        l2.update(s.l2, now)
        r2.update(s.r2, now)
        leftStick.update(s.leftX, s.leftY, dt)
        rightStick.update(s.rightX, s.rightY, dt)
    }
}
