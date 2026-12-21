package org.firstinspires.ftc.teamcode.core

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class LoopTimerTest {
    private var now = 0L
    private fun timer(window: Int, slowMs: Double = 25.0) = LoopTimer(window, slowMs) { now }
    private fun LoopTimer.tickAfterMs(ms: Double) {
        now += (ms * 1e6).toLong()
        tick()
    }

    @Test
    fun firstTickOnlySetsReference() {
        val t = timer(4)
        t.tickAfterMs(5.0)
        assertEquals(0L, t.count)
        assertEquals(0.0, t.averageMs, 0.0)
        assertEquals(0.0, t.hz, 0.0)
    }

    @Test
    fun averagesAndWorstOverWindow() {
        val t = timer(4)
        t.tick()
        t.tickAfterMs(10.0)
        t.tickAfterMs(20.0)
        assertEquals(15.0, t.averageMs, 1e-9)
        assertEquals(20.0, t.worstMs, 1e-9)
        assertEquals(1000.0 / 15.0, t.hz, 1e-9)
        assertEquals(20.0, t.lastMs, 1e-9)
    }

    @Test
    fun windowRollsOffOldSamplesButLifetimeWorstStays() {
        val t = timer(2)
        t.tick()
        t.tickAfterMs(50.0)
        t.tickAfterMs(10.0)
        t.tickAfterMs(10.0)
        assertEquals(10.0, t.averageMs, 1e-9)
        assertEquals(10.0, t.worstMs, 1e-9)
        assertEquals(50.0, t.lifetimeWorstMs, 1e-9)
        assertEquals(3L, t.count)
    }

    @Test
    fun resetForgetsEverything() {
        val t = timer(3)
        t.tick()
        t.tickAfterMs(30.0)
        t.reset()
        t.tickAfterMs(5.0) // reference only
        t.tickAfterMs(8.0)
        assertEquals(8.0, t.averageMs, 1e-9)
        assertEquals(8.0, t.lifetimeWorstMs, 1e-9)
        assertEquals(1L, t.count)
    }

    @Test
    fun watchdogTripsOnSlowWindowAndRecoversWithHysteresis() {
        val t = timer(2, slowMs = 20.0)
        t.tick()
        t.tickAfterMs(50.0)
        assertFalse(t.isSlow) // window not full yet
        t.tickAfterMs(30.0)
        assertTrue(t.isSlow) // avg 40
        t.tickAfterMs(17.0)
        t.tickAfterMs(17.0)
        assertTrue(t.isSlow) // avg 17, above 0.8 * 20
        t.tickAfterMs(15.0)
        t.tickAfterMs(15.0)
        assertFalse(t.isSlow)
        t.tickAfterMs(60.0)
        t.reset()
        assertFalse(t.isSlow)
    }
}
