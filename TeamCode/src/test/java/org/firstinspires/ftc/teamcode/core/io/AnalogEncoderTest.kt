package org.firstinspires.ftc.teamcode.core.io

import org.firstinspires.ftc.teamcode.testfakes.FakeAnalogInput
import org.junit.Assert.assertEquals
import org.junit.Test
import kotlin.math.PI

class AnalogEncoderTest {
    private val input = FakeAnalogInput()

    @Test
    fun voltageMapsToAngle() {
        val e = AnalogEncoder(input, maxVoltage = 3.3)
        input.fakeVoltage = 1.65
        e.read()
        assertEquals(PI, e.angleRad, 1e-9)
        assertEquals(180.0, e.angleDeg, 1e-9)
        assertEquals(1.65, e.voltage, 0.0)
    }

    @Test
    fun offsetAndInversionWrapIntoRange() {
        val e = AnalogEncoder(input, maxVoltage = 3.3, offsetRad = PI / 2, inverted = true)
        input.fakeVoltage = 3.3 / 4 // raw pi/2, inverted -pi/2, minus offset -pi -> pi
        e.read()
        assertEquals(PI, e.angleRad, 1e-9)
    }

    @Test
    fun continuousAngleCountsTurnsAcrossTheSeam() {
        val e = AnalogEncoder(input, maxVoltage = 1.0)
        val steps = listOf(0.8, 0.95, 0.05, 0.2, 0.95, 0.8)
        val expected = listOf(0.8, 0.95, 1.05, 1.2, 0.95, 0.8)
        for ((v, turns) in steps.zip(expected)) {
            input.fakeVoltage = v
            e.read()
            assertEquals(turns * 2 * PI, e.continuousRad, 1e-9)
        }
    }

    @Test
    fun resetReseedsFromAbsolute() {
        val e = AnalogEncoder(input, maxVoltage = 1.0)
        for (v in listOf(0.9, 0.1)) {
            input.fakeVoltage = v
            e.read()
        }
        assertEquals(1.1 * 2 * PI, e.continuousRad, 1e-9)
        e.reset()
        e.read()
        assertEquals(0.1 * 2 * PI, e.continuousRad, 1e-9)
    }

    @Test
    fun nonFiniteVoltageHoldsLastAngle() {
        val e = AnalogEncoder(input, maxVoltage = 1.0)
        input.fakeVoltage = 0.25
        e.read()
        input.fakeVoltage = Double.NaN
        e.read()
        assertEquals(PI / 2, e.angleRad, 1e-9)
    }
}
