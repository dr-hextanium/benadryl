package org.firstinspires.ftc.teamcode.core

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class BatteryMonitorTest {
    @Test
    fun entersLowOnceAndRecoversWithHysteresis() {
        val b = BatteryMonitor(lowVolts = 11.0, recoverVolts = 11.6)
        assertFalse(b.update(12.5))
        assertTrue(b.update(10.8)) // edge reported once
        assertFalse(b.update(10.7))
        assertTrue(b.isLow)
        b.update(11.4) // above low, below recover
        assertTrue(b.isLow)
        b.update(11.8)
        assertFalse(b.isLow)
    }

    @Test
    fun badSamplesAreIgnored() {
        val b = BatteryMonitor()
        b.update(12.0)
        b.update(Double.NaN)
        b.update(0.0)
        assertEquals(12.0, b.volts, 0.0)
        assertFalse(b.isLow)
        b.reset()
        assertTrue(b.volts.isNaN())
    }
}
