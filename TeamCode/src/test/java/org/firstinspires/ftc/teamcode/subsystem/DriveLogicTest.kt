package org.firstinspires.ftc.teamcode.subsystem

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI

class DriveLogicTest {
    @Test fun headingLockTurnsTowardTargetTheShortWay() {
        val lock = HeadingLock()
        lock.engage(0.1)
        assertTrue(lock.turn(-0.1, 0.0, 0.0, 1.0, 0.0, 1.0, 0.3) > 0.0)
        lock.engage(-PI + 0.1)
        // From +PI-0.1, the short way to -PI+0.1 is counter-clockwise.
        assertTrue(lock.turn(PI - 0.1, 0.0, 0.0, 1.0, 0.0, 1.0, 0.3) > 0.0)
    }

    @Test fun stickOverrideReleasesLockSameLoop() {
        val lock = HeadingLock()
        lock.engage(1.0)
        assertEquals(-0.5, lock.turn(0.0, 0.0, -0.5, 1.0, 0.0, 1.0, 0.3), 0.0)
        assertFalse(lock.engaged)
    }

    @Test fun headingLockClampsOutput() {
        val lock = HeadingLock()
        lock.engage(3.0)
        assertEquals(0.6, lock.turn(0.0, 0.0, 0.0, 5.0, 0.0, 0.6, 0.3), 1e-9)
    }

    private val limits = PoseLimits(jumpIn = 3.0, maxSpeedInPerSec = 100.0, headingJumpRad = 0.2, maxTurnRadPerSec = 10.0, recoverLoops = 3)

    @Test fun positionJumpDropsPoseValidThenRecovers() {
        val w = PoseWatchdog()
        assertTrue(w.update(10.0, 10.0, 0.0, 0.01, limits))
        assertTrue(w.update(11.0, 10.0, 0.0, 0.01, limits))
        assertFalse(w.update(40.0, 10.0, 0.0, 0.01, limits))
        assertTrue(w.headingValid)
        assertFalse(w.update(40.5, 10.0, 0.0, 0.01, limits))
        assertFalse(w.update(41.0, 10.0, 0.0, 0.01, limits))
        assertTrue(w.update(41.5, 10.0, 0.0, 0.01, limits))
        assertFalse(w.update(Double.NaN, 10.0, 0.0, 0.01, limits))
    }

    @Test fun longLoopAtSpeedIsNotATeleport() {
        val w = PoseWatchdog()
        w.update(10.0, 10.0, 0.0, 0.01, limits)
        // 150 ms stall at 90 in/s: 13.5 in, inside 3 + 100 * 0.15.
        assertTrue(w.update(23.5, 10.0, 0.0, 0.15, limits))
    }

    @Test fun headingLossLatchesUntilCleared() {
        val w = PoseWatchdog()
        w.update(10.0, 10.0, 0.0, 0.01, limits)
        assertFalse(w.update(10.0, 10.0, 1.5, 0.01, limits))
        assertFalse(w.headingValid)
        assertTrue(w.positionValid)
        repeat(50) { w.update(10.0, 10.0, 1.5, 0.01, limits) }
        assertFalse(w.headingValid)
        w.clearHeadingLoss()
        assertTrue(w.update(10.0, 10.0, 1.5, 0.01, limits))
        assertFalse(w.update(10.0, 10.0, Double.NaN, 0.01, limits))
        assertFalse(w.headingValid)
    }

    @Test fun watchdogExcusesRelocalize() {
        val w = PoseWatchdog()
        w.update(10.0, 10.0, 0.0, 0.01, limits)
        w.expectJump()
        assertTrue(w.update(100.0, 100.0, 2.0, 0.01, limits))
        assertFalse(w.update(150.0, 100.0, 2.0, 0.01, limits))
    }

    @Test fun visionGate() {
        fun gate(tags: Int = 2, speed: Double = 1.0, correction: Double = 3.0, latency: Double = 30.0) =
            VisionGate.accept(
                true, tags, 40.0, true, latency, 20.0, speed, 5.0, correction, 1.0,
                RelocalizeLimits(1, 48.0, 100.0, 80.0, 150.0, 4.0, 20.0, 24.0, 10.0),
            )
        assertTrue(gate())
        assertFalse(gate(tags = 0))
        assertFalse(gate(speed = 10.0))
        assertFalse(gate(correction = 50.0))
        assertFalse(gate(latency = Double.NaN))
    }
}
