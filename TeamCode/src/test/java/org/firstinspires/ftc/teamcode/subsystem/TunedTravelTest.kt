package org.firstinspires.ftc.teamcode.subsystem

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

/** Tuned keys that must change behavior: depollinator.travelSec and drive.strafeMultiplier. */
class TunedTravelTest {
    @Test fun arrivesOnlyAfterTheTunedTravelTimeOnTheGoal() {
        val t = TravelTracker()
        t.restart()
        assertFalse("a new target is not arrived before update", t.arrived)
        assertFalse(t.update(0.0, 0.10, 0.38, 0.5)) // slewing
        assertFalse(t.update(0.2, 0.38, 0.38, 0.5)) // reached the goal at 0.2
        assertFalse(t.update(0.6, 0.38, 0.38, 0.5))
        assertTrue(t.update(0.71, 0.38, 0.38, 0.5))
    }

    @Test fun restartOnTheSameGoalWaitsTheTravelTimeAgain() {
        val t = TravelTracker()
        t.update(0.0, 0.38, 0.38, 0.5)
        assertTrue(t.update(1.0, 0.38, 0.38, 0.5))
        t.restart()
        assertFalse(t.update(1.1, 0.38, 0.38, 0.5))
        assertTrue(t.update(1.6, 0.38, 0.38, 0.5))
    }

    @Test fun resetMeansNothingToWaitFor() {
        val t = TravelTracker()
        t.restart()
        t.reset()
        assertTrue(t.arrived)
    }

    @Test fun strafeMultiplierScalesAndIgnoresBadValues() {
        assertEquals(0.6, StrafeScale.apply(0.5, 1.2), 1e-12)
        assertEquals(0.5, StrafeScale.apply(0.5, 1.0), 1e-12)
        assertEquals("out of range counts as 1", 0.5, StrafeScale.apply(0.5, -1.0), 1e-12)
        assertEquals(0.5, StrafeScale.apply(0.5, Double.NaN), 1e-12)
        assertEquals(0.5, StrafeScale.apply(0.5, 5.0), 1e-12)
    }
}
