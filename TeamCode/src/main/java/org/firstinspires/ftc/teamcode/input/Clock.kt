package org.firstinspires.ftc.teamcode.input

/**
 * A monotonic clock in seconds.
 *
 * Input edges, double taps and feedback cooldowns all depend on "now". Taking time through this
 * interface lets JVM tests drive a hand-advanced clock instead of wall-clock time.
 */
fun interface Clock {
    /** The current time in seconds. Only differences between calls are meaningful. */
    fun seconds(): Double

    companion object {
        /** Real monotonic clock backed by [System.nanoTime]. */
        val SYSTEM = Clock { System.nanoTime() / 1e9 }
    }
}
