package org.firstinspires.ftc.teamcode.control

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI
import kotlin.math.atan
import kotlin.math.tan

class ShotModelTest {
    private val m = ShotModel()

    @Test fun defaultsAreTheMeasuredRobotAndTheUpCell() {
        assertEquals(58.0, m.launchAngleDeg, 0.0)
        assertEquals(13.8, m.exitHeightIn, 0.0)
        assertEquals(59.5, m.targetHeightIn, 0.0)
        assertEquals(0.5, m.slipEfficiency, 0.0)
    }

    @Test fun exitSpeedMatchesProjectileSolver() {
        val d = 100.0
        val v = ProjectileSolver.solveExitSpeed(d * M, (59.5 - 13.8) * M, Math.toRadians(58.0)) / M
        assertEquals(v, m.exitSpeedInPerSec(d), 1e-9)
    }

    @Test fun rpmIsBallSpeedOverSlipTimesWheelCircumference() {
        val d = 100.0
        val v = m.exitSpeedInPerSec(d) * M
        val rpm = v / (0.5 * PI * 0.072) * 60.0
        assertEquals(rpm, m.flywheelRpm(d), 1e-6)
        m.slipEfficiency = 0.25
        assertEquals(2.0 * rpm, m.flywheelRpm(d), 1e-6)
    }

    @Test fun entryAngleIsClosedFormDescent() {
        // Slope at the target is 2h/d - tan(theta); descent is its negative.
        val d = 100.0
        val h = 59.5 - 13.8
        val expected = Math.toDegrees(atan(tan(Math.toRadians(58.0)) - 2.0 * h / d))
        assertEquals(expected, m.entryDescentDeg(d), 1e-9)
    }

    @Test fun closeShotsArriveRisingAndAreIllegal() {
        assertTrue(m.entryDescentDeg(31.0) < 0.0)
        assertFalse(m.isLegal(31.0))
    }

    @Test fun envelopeIsWhereEntryIs20To45DegreesDescendingAndRpmFits() {
        val lo = m.minRangeIn
        val hi = m.maxRangeIn
        assertEquals(20.0, m.entryDescentDeg(lo), 1e-6)
        assertEquals(73.9, lo, 0.2)
        assertTrue(hi > lo)
        assertTrue(hi <= 152.3 + 1e-6)
        assertTrue(m.flywheelRpm(hi) <= m.maxRpm + 1e-6)
        assertTrue(m.isLegal((lo + hi) / 2.0))
        assertFalse(m.isLegal(lo - 1.0))
        assertFalse(m.isLegal(hi + 1.0))
    }

    @Test fun slowerBallShrinksTheEnvelopeByRpm() {
        val full = m.maxRangeIn
        m.slipEfficiency = 0.45
        assertTrue(m.maxRangeIn < full)
        assertTrue(m.flywheelRpm(m.maxRangeIn) <= m.maxRpm + 1e-6)
    }

    @Test fun noEnvelopeWhenNothingFits() {
        m.slipEfficiency = 0.05
        assertTrue(m.minRangeIn.isNaN())
        assertTrue(m.maxRangeIn.isNaN())
        assertFalse(m.isLegal(100.0))
    }

    @Test fun seedPointsSpanTheEnvelope() {
        val d = DoubleArray(6)
        val r = DoubleArray(6)
        assertEquals(6, m.seed(d, r))
        assertEquals(m.minRangeIn, d[0], 1e-9)
        assertEquals(m.maxRangeIn, d[5], 1e-9)
        for (i in 1 until 6) {
            assertTrue(d[i] > d[i - 1])
            assertTrue(r[i] > r[i - 1])
            assertEquals(m.flywheelRpm(d[i]), r[i], 1e-9)
        }
    }

    private companion object {
        const val M = 0.0254
    }
}
