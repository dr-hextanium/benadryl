package org.firstinspires.ftc.teamcode.core

/**
 * Sheds nonessential work while the loop watchdog says loops are slow. Staggered: on slow loops
 * vision processing and motor current reads are skipped on alternate loops, so each still runs
 * at half rate and the two never land on the same slow loop. Fast loops shed nothing.
 *
 * [Robot] calls [update] once per loop before the read phase; subsystems check the flags.
 */
class LoadShedder {
    var skipVision: Boolean = false
        private set
    var skipCurrent: Boolean = false
        private set
    private var slowLoops = 0L

    fun update(loopSlow: Boolean) {
        if (!loopSlow) {
            slowLoops = 0L
            skipVision = false
            skipCurrent = false
            return
        }
        skipVision = slowLoops % 2L == 0L
        skipCurrent = !skipVision
        slowLoops++
    }

    fun reset() = update(false)
}

/** Low-battery load scaling for nonessential actuators. */
object BatteryLoad {
    /** [power] times [scale] (clamped to [0, 1]) while [batteryLow], else unchanged. */
    fun scale(power: Double, batteryLow: Boolean, scale: Double): Double {
        if (!batteryLow) return power
        val s = if (scale.isFinite()) scale.coerceIn(0.0, 1.0) else 1.0
        return power * s
    }
}
