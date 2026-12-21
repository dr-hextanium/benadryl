package org.firstinspires.ftc.teamcode.core.io

import kotlin.math.abs

/**
 * Cache-and-compare rule shared by every power-type output ([CachedMotor], [CachedCRServo]).
 * Each Lynx `setPower` is a blocking serial command (roughly 1 to 2 ms on an Expansion Hub over
 * RS485), so re-sending an unchanged power is pure loop time.
 *
 * - Non-finite input becomes 0.0; a NaN must never reach a motor.
 * - Input is clamped to [-1, 1] before comparing, so saturated commands are not re-sent.
 * - The first write after construction or [invalidate] always goes out.
 * - A change to exactly 0.0, or to exactly +/-1.0, always goes out: a stop must land even if the
 *   previous power was within [threshold] of zero, and full power must not stall just short.
 * - Otherwise a write goes out only when it differs from the last sent value by more than
 *   [threshold].
 */
internal class PowerGate(var threshold: Double) {
    /** Last value actually sent to hardware. */
    var lastSent: Double = 0.0
        private set

    private var hasSent = false

    /** Sanitized value to send, or NaN when the write should be skipped. */
    fun filter(requested: Double): Double {
        val value = if (requested.isFinite()) requested.coerceIn(-1.0, 1.0) else 0.0
        val send = !hasSent ||
            (value != lastSent && (value == 0.0 || abs(value) == 1.0)) ||
            abs(value - lastSent) > threshold
        if (!send) return Double.NaN
        lastSent = value
        hasSent = true
        return value
    }

    fun invalidate() {
        hasSent = false
    }
}
