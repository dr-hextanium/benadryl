package org.firstinspires.ftc.teamcode.opmode.tune.common

import com.qualcomm.robotcore.hardware.PwmControl
import com.qualcomm.robotcore.hardware.Servo
import java.util.Collections
import java.util.IdentityHashMap

/**
 * Servo output guard for the tuners. Ganged servos (the two turret Axons on one gear) fight if one
 * is commanded and the other holds a stale position, so:
 * - Only the selection may move. Every other servo is PWM-disabled (limp) the moment the
 *   selection changes.
 * - Nothing moves until [arm] (START, or an explicit confirm): INIT never commands a servo.
 * - [releaseAll] PWM-disables every servo, for abort, stop and deadman release. The next [write]
 *   re-enables the selection.
 * - A pair selection drives both servos together: the second gets the first's position, mirrored
 *   (1 - p) if asked, plus a trim, the same mapping the Turret uses.
 */
class ServoGang(private val all: List<Servo>) {
    private var first: Servo? = null
    private var second: Servo? = null
    private var mirrored = false
    private var trim = 0.0

    /** PWM state this gang last set, so releasing or writing every loop costs no extra bus traffic. */
    private val released: MutableSet<Servo> = Collections.newSetFromMap(IdentityHashMap())
    private val enabled: MutableSet<Servo> = Collections.newSetFromMap(IdentityHashMap())

    var armed = false
        private set

    /** Allow motion from now on. */
    fun arm() {
        armed = true
    }

    /** Select one servo; every other servo is released. */
    fun select(servo: Servo?) {
        first = servo
        second = null
        releaseOthers()
    }

    /** Select a ganged pair driven together; every other servo is released. */
    fun selectPair(primary: Servo, paired: Servo, mirrored: Boolean, trim: Double) {
        first = primary
        second = paired
        setPairMapping(mirrored, trim)
        releaseOthers()
    }

    fun setPairMapping(mirrored: Boolean, trim: Double) {
        this.mirrored = mirrored
        this.trim = trim
    }

    /** Command the selection to [position]. False (nothing written) before [arm] or with no selection. */
    fun write(position: Double): Boolean {
        val a = first ?: return false
        if (!armed) return false
        val b = second
        enable(a)
        if (b != null) enable(b)
        a.position = position
        if (b != null) b.position = pairedPosition(position, mirrored, trim)
        return true
    }

    /** PWM-disable every servo (limp). */
    fun releaseAll() {
        for (servo in all) disable(servo)
    }

    private fun releaseOthers() {
        for (servo in all) if (servo !== first && servo !== second) disable(servo)
    }

    private fun enable(servo: Servo) {
        val pwm = servo as? PwmControl ?: return
        if (!enabled.add(servo)) return
        released.remove(servo)
        pwm.setPwmEnable()
    }

    private fun disable(servo: Servo) {
        val pwm = servo as? PwmControl ?: return
        if (!released.add(servo)) return
        enabled.remove(servo)
        pwm.setPwmDisable()
    }

    companion object {
        /** Second servo of a pair: mirrored -> 1 - p, then trim, clamped to 0..1. */
        fun pairedPosition(position: Double, mirrored: Boolean, trim: Double): Double =
            ((if (mirrored) 1.0 - position else position) + trim).coerceIn(0.0, 1.0)
    }
}
