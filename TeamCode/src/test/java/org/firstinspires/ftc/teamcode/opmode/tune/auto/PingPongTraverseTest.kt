package org.firstinspires.ftc.teamcode.opmode.tune.auto

import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.PingPongTraverse
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class PingPongTraverseTest {
    @Test
    fun outboundEndsAtLengthFromOriginEvenAfterPause() {
        val t = PingPongTraverse(1000.0)
        t.startLevel(200.0)
        assertFalse(t.done(800.0))
        // Paused at 800, coasted to 850, resumed: the far end is still 1200, not 850 + 1000.
        assertFalse(t.done(850.0))
        assertTrue(t.done(1200.0))
    }

    @Test
    fun returnEndsBackAtOriginInEitherDirection() {
        val t = PingPongTraverse(1000.0)
        t.startLevel(0.0)
        t.turnBack(-1010.0) // + power drove ticks negative: works on magnitude
        assertFalse(t.done(-500.0))
        assertTrue(t.done(0.0))
        assertTrue(t.done(30.0))
    }

    @Test
    fun hardLimitIsMeasuredFromOrigin() {
        val t = PingPongTraverse(1000.0)
        t.startLevel(0.0)
        assertFalse(t.tooFar(1400.0, 1.5))
        assertTrue(t.tooFar(1600.0, 1.5))
        assertTrue(t.tooFar(-1600.0, 1.5))
    }
}
