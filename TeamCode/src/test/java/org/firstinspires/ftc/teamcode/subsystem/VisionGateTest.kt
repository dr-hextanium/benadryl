package org.firstinspires.ftc.teamcode.subsystem

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class VisionGateTest {
    @Test fun smallCorrectionsAreSkipped() {
        assertFalse(VisionGate.worthApplying(0.5, 1.0, minCorrectionIn = 1.0, minCorrectionDeg = 2.0))
        assertTrue(VisionGate.worthApplying(1.5, 0.0, minCorrectionIn = 1.0, minCorrectionDeg = 2.0))
        assertTrue(VisionGate.worthApplying(0.2, 3.0, minCorrectionIn = 1.0, minCorrectionDeg = 2.0))
        assertTrue(VisionGate.worthApplying(0.2, -3.0, minCorrectionIn = 1.0, minCorrectionDeg = 2.0))
        assertFalse(VisionGate.worthApplying(Double.NaN, Double.NaN, minCorrectionIn = 1.0, minCorrectionDeg = 2.0))
    }

    @Test fun headingErrorWrapsAcrossPi() {
        assertEquals(-2.0, VisionGate.headingErrorDeg(Math.toRadians(179.0), Math.toRadians(-179.0)), 1e-9)
        assertEquals(2.0, VisionGate.headingErrorDeg(Math.toRadians(-179.0), Math.toRadians(179.0)), 1e-9)
    }
}
