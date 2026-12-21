package org.firstinspires.ftc.teamcode.opmode.tune.auto.common

import kotlin.math.abs

/**
 * Hard limits checked every loop, independent of the tuner's phase logic. A limit left at its
 * default (infinite) is off. [check] returns the reason for the first limit broken, or null.
 */
class SafetyMonitor {
    var maxSpeed = Double.POSITIVE_INFINITY
    var maxCurrentAmps = Double.POSITIVE_INFINITY
    var minPosition = Double.NEGATIVE_INFINITY
    var maxPosition = Double.POSITIVE_INFINITY

    fun check(speed: Double, currentAmps: Double = 0.0, position: Double = 0.0): String? = when {
        !speed.isFinite() || !position.isFinite() -> "Encoder reading is not a number."
        abs(speed) > maxSpeed -> "Overspeed %.0f > %.0f ticks/s.".format(abs(speed), maxSpeed)
        currentAmps > maxCurrentAmps -> "Overcurrent %.1f > %.1f A.".format(currentAmps, maxCurrentAmps)
        position < minPosition -> "Past the lower limit (%.0f < %.0f ticks).".format(position, minPosition)
        position > maxPosition -> "Past the upper limit (%.0f > %.0f ticks).".format(position, maxPosition)
        else -> null
    }
}
