package org.firstinspires.ftc.teamcode.input

import org.junit.Assert.assertEquals
import org.junit.Test

class StickTest {
    @Test
    fun insideDeadbandIsZero() {
        val shape = StickShape(deadband = 0.1, expo = 0.0)
        assertEquals(0.0, shapeAxis(0.1, shape), 0.0)
        assertEquals(0.0, shapeAxis(-0.05, shape), 0.0)
    }

    @Test
    fun linearRescalesPastDeadband() {
        val shape = StickShape(deadband = 0.2, expo = 0.0)
        assertEquals(0.5, shapeAxis(0.6, shape), 1e-9)
        assertEquals(1.0, shapeAxis(1.0, shape), 1e-9)
    }

    @Test
    fun fullExpoIsCubic() {
        val shape = StickShape(deadband = 0.0, expo = 1.0)
        assertEquals(0.125, shapeAxis(0.5, shape), 1e-9)
        assertEquals(1.0, shapeAxis(1.0, shape), 1e-9)
    }

    @Test
    fun signIsKeptAndInputClamped() {
        val shape = StickShape(deadband = 0.0, expo = 0.5)
        assertEquals(-shapeAxis(0.7, shape), shapeAxis(-0.7, shape), 1e-9)
        assertEquals(-1.0, shapeAxis(-1.5, shape), 1e-9)
    }

    @Test
    fun slewLimitsChangePerSecond() {
        val clock = FakeClock()
        var raw = 0.0
        val pad = Pad(
            PadSource { it.leftX = raw },
            clock,
            PadTuning(leftStick = StickShape(deadband = 0.0, expo = 0.0, slewPerSec = 2.0)),
        )
        pad.read()
        raw = 1.0
        clock.advance(0.1)
        pad.read()
        assertEquals(0.2, pad.leftStick.x.value, 1e-9)
        clock.advance(1.0)
        pad.read()
        assertEquals(1.0, pad.leftStick.x.value, 1e-9)
    }
}
