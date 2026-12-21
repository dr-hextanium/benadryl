package org.firstinspires.ftc.teamcode.field

import org.firstinspires.ftc.teamcode.core.Alliance
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI

class SideGuardTest {
    private val red = SideGuard(Alliance.RED) // 24 x 18 footprint, 2 in margin
    private val blue = SideGuard(Alliance.BLUE)

    @Test
    fun footprintExtentDependsOnHeading() {
        assertEquals(12.0, red.xExtent(0.0), 1e-9)
        assertEquals(9.0, red.xExtent(PI / 2), 1e-9)
        assertEquals(15.0, red.maxExtent, 1e-9)
    }

    @Test
    fun poseNearCenterLine() {
        assertTrue(red.isPoseSafe(72.0 - 14.0, 50.0, 0.0)) // needs 12 + 2
        assertFalse(red.isPoseSafe(72.0 - 13.9, 50.0, 0.0))
        assertTrue(red.isPoseSafe(72.0 - 11.1, 50.0, PI / 2)) // sideways: needs 9 + 2
        assertFalse(red.isPoseSafe(80.0, 50.0, 0.0))
        assertFalse(red.isPoseSafe(Double.NaN, 50.0, 0.0))
    }

    @Test
    fun blueIsTheRotation() {
        assertTrue(blue.isPoseSafe(72.0 + 14.1, 50.0, PI))
        assertFalse(blue.isPoseSafe(72.0 + 13.0, 50.0, PI))
        assertFalse(blue.isPoseSafe(40.0, 50.0, 0.0))
        val p = FieldPose(50.0, 30.0, 0.3)
        assertEquals(red.isPoseSafe(p), blue.isPoseSafe(p.rotated()))
    }

    @Test
    fun segmentsUseWorstCaseHeading() {
        assertTrue(red.isSegmentSafe(10.0, 10.0, 55.0, 100.0)) // 72 - 17 = 55
        assertFalse(red.isSegmentSafe(10.0, 10.0, 56.0, 100.0))
        assertFalse(red.isSegmentSafe(80.0, 10.0, 10.0, 10.0))
        assertFalse(red.isSegmentSafe(10.0, Double.NaN, 10.0, 10.0))
    }

    @Test
    fun curvesCheckEveryControlPoint() {
        assertTrue(red.isCurveSafe(doubleArrayOf(10.0, 50.0, 20.0), doubleArrayOf(10.0, 60.0, 100.0)))
        assertFalse(red.isCurveSafe(doubleArrayOf(10.0, 60.0, 20.0), doubleArrayOf(10.0, 60.0, 100.0)))
        assertFalse(red.isCurveSafe(doubleArrayOf(), doubleArrayOf()))
        assertFalse(red.isCurveSafe(doubleArrayOf(1.0), doubleArrayOf(1.0, 2.0)))
    }

    @Test
    fun clampX() {
        assertEquals(55.0, red.clampX(70.0), 1e-9)
        assertEquals(30.0, red.clampX(30.0), 1e-9)
        assertEquals(89.0, blue.clampX(75.0), 1e-9)
    }

    @Test
    fun startPosesPassTheGuardWithTheStartFootprint() {
        for (a in Alliance.values()) {
            val g = SideGuard(a, halfLengthIn = 9.0, halfWidthIn = 9.0, marginIn = 0.0)
            for (s in StartSpot.values()) assertTrue("$a $s", g.isPoseSafe(FieldMap.start(a, s)))
        }
    }
}
