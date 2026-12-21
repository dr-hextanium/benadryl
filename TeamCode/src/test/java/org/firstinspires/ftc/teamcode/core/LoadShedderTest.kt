package org.firstinspires.ftc.teamcode.core

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class LoadShedderTest {
    @Test fun fastLoopsShedNothing() {
        val s = LoadShedder()
        repeat(4) {
            s.update(loopSlow = false)
            assertFalse(s.skipVision)
            assertFalse(s.skipCurrent)
        }
    }

    @Test fun slowLoopsShedVisionAndCurrentOnAlternateLoops() {
        val s = LoadShedder()
        var visionSkips = 0
        var currentSkips = 0
        repeat(6) {
            s.update(loopSlow = true)
            assertTrue("exactly one shed per slow loop", s.skipVision != s.skipCurrent)
            if (s.skipVision) visionSkips++
            if (s.skipCurrent) currentSkips++
        }
        assertEquals(3, visionSkips)
        assertEquals(3, currentSkips)
    }

    @Test fun lowBatteryScalesPower() {
        assertEquals(1.0, BatteryLoad.scale(1.0, batteryLow = false, scale = 0.7), 0.0)
        assertEquals(0.7, BatteryLoad.scale(1.0, batteryLow = true, scale = 0.7), 1e-12)
        assertEquals(-0.35, BatteryLoad.scale(-0.5, batteryLow = true, scale = 0.7), 1e-12)
        assertEquals(1.0, BatteryLoad.scale(1.0, batteryLow = true, scale = 3.0), 0.0)
    }
}
