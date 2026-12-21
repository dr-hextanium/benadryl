package org.firstinspires.ftc.teamcode.opmode.tune.auto.common

import kotlin.math.abs
import kotlin.math.sign

/**
 * Out-and-back travel bookkeeping for a ping-pong sweep, all relative to one fixed origin per level.
 * Pausing and resuming never moves the origin, so total travel stays within [lengthTicks] (plus
 * coasting) no matter how often the run is paused. Positions are in any consistent unit.
 */
class PingPongTraverse(var lengthTicks: Double) {
    var origin = 0.0
        private set
    var outbound = true
        private set
    private var outSign = 0.0

    /** New level: the current position becomes the origin, heading out. */
    fun startLevel(position: Double) {
        origin = position
        outbound = true
        outSign = 0.0
    }

    /** Outbound leg finished at [position]: head back to the origin. */
    fun turnBack(position: Double) {
        outSign = sign(position - origin)
        outbound = false
    }

    fun offset(position: Double): Double = position - origin

    /** True when the current leg is complete: [lengthTicks] out from the origin, or back at it. */
    fun done(position: Double): Boolean {
        val d = offset(position)
        return if (outbound) abs(d) >= lengthTicks else outSign == 0.0 || d * outSign <= 0.0
    }

    /** True when the robot is more than [factor] x [lengthTicks] from the origin either way. */
    fun tooFar(position: Double, factor: Double): Boolean = abs(offset(position)) > lengthTicks * factor
}
