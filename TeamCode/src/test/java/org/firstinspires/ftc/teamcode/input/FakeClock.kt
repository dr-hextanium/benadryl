package org.firstinspires.ftc.teamcode.input

/** Hand-advanced clock for tests. */
class FakeClock(var now: Double = 0.0) : Clock {
    override fun seconds(): Double = now

    fun advance(seconds: Double) {
        now += seconds
    }
}
