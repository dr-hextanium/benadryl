package org.firstinspires.ftc.teamcode.subsystem

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class JamDetectorTest {
    private val p = JamDetector.Params(
        thresholdAmps = 6.0, stallSec = 0.3, blankingSec = 0.4, unjamPower = -0.8,
        unjamSec = 0.25, cooldownSec = 0.5, maxRetries = 2, retryWindowSec = 5.0,
    )

    @Test fun passesRequestThroughWhenHealthy() {
        val j = JamDetector()
        assertEquals(1.0, j.update(0.0, 1.0, Double.NaN, p), 0.0)
        assertEquals(1.0, j.update(1.0, 1.0, 3.0, p), 0.0)
        assertEquals(JamState.NORMAL, j.state)
    }

    @Test fun inrushInsideBlankingIsIgnored() {
        val j = JamDetector()
        j.update(0.0, 1.0, Double.NaN, p)
        assertEquals(1.0, j.update(0.1, 1.0, 20.0, p), 0.0)
        assertEquals(1.0, j.update(0.2, 1.0, 20.0, p), 0.0)
        assertEquals(1.0, j.update(0.35, 1.0, 20.0, p), 0.0)
        assertEquals(0, j.jamCount)
    }

    @Test fun sustainedOverCurrentTriggersReversePulse() {
        val j = JamDetector()
        j.update(0.0, 1.0, Double.NaN, p)
        assertEquals(1.0, j.update(0.5, 1.0, 8.0, p), 0.0)
        // Loops without a sample keep the stall timer running on sample timestamps.
        assertEquals(1.0, j.update(0.6, 1.0, Double.NaN, p), 0.0)
        assertEquals(-0.8, j.update(0.8, 1.0, 8.0, p), 0.0)
        assertTrue(j.jamDetected)
        assertEquals(JamState.UNJAMMING, j.state)
        assertEquals(-0.8, j.update(0.9, 1.0, Double.NaN, p), 0.0)
        // Pulse over: back to the request, cooldown ignores high current.
        assertEquals(1.0, j.update(1.06, 1.0, 30.0, p), 0.0)
        assertEquals(JamState.COOLDOWN, j.state)
        assertEquals(1.0, j.update(1.3, 1.0, 30.0, p), 0.0)
        assertEquals(1, j.jamCount)
    }

    @Test fun briefSpikeIsNotAJam() {
        val j = JamDetector()
        j.update(0.0, 1.0, Double.NaN, p)
        j.update(0.5, 1.0, 8.0, p)
        j.update(0.6, 1.0, 4.0, p)
        assertEquals(1.0, j.update(0.9, 1.0, 8.0, p), 0.0)
        assertEquals(0, j.jamCount)
    }

    @Test fun notDetectedWhileOuttaking() {
        val j = JamDetector()
        j.update(0.0, -0.8, Double.NaN, p)
        assertEquals(-0.8, j.update(1.0, -0.8, 20.0, p), 0.0)
        assertEquals(-0.8, j.update(2.0, -0.8, 20.0, p), 0.0)
        assertEquals(0, j.jamCount)
    }

    private fun jamAt(j: JamDetector, t: Double): Double {
        j.update(t, 1.0, 9.0, p)
        return j.update(t + 0.31, 1.0, 9.0, p)
    }

    @Test fun givesUpAfterRetryLimitUntilRequestDropped() {
        val j = JamDetector()
        j.update(0.0, 1.0, Double.NaN, p)
        assertEquals(-0.8, jamAt(j, 1.0), 0.0)
        // let pulse + cooldown elapse
        j.update(1.6, 1.0, Double.NaN, p)
        j.update(2.2, 1.0, Double.NaN, p)
        assertEquals(-0.8, jamAt(j, 2.3), 0.0)
        j.update(2.9, 1.0, Double.NaN, p)
        j.update(3.5, 1.0, Double.NaN, p)
        // Third jam inside the window exceeds maxRetries = 2.
        assertEquals(0.0, jamAt(j, 3.6), 0.0)
        assertTrue(j.gaveUp)
        assertEquals(0.0, j.update(4.5, 1.0, 1.0, p), 0.0)
        // Driver releases the intake: acknowledged, runs again.
        j.update(5.0, 0.0, Double.NaN, p)
        assertFalse(j.gaveUp)
        assertEquals(1.0, j.update(5.1, 1.0, Double.NaN, p), 0.0)
    }

    @Test fun retriesOutsideWindowDoNotAccumulate() {
        val j = JamDetector()
        j.update(0.0, 1.0, Double.NaN, p)
        var t = 1.0
        repeat(5) {
            assertEquals(-0.8, jamAt(j, t), 0.0)
            j.update(t + 0.6, 1.0, Double.NaN, p)
            j.update(t + 1.2, 1.0, Double.NaN, p)
            t += 6.0
        }
        assertFalse(j.gaveUp)
        assertEquals(5, j.jamCount)
    }

    @Test fun noOpPossessionIsNeverFull() {
        assertFalse(NoOpPossessionCounter.isFull)
        assertEquals(null, NoOpPossessionCounter.count)
    }
}
