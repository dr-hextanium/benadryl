package org.firstinspires.ftc.teamcode.subsystem

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class TurretMappingTest {
    private val eps = 1e-9

    @Test fun cadRatioIsGearTrain() {
        assertEquals(1.1478, TurretMapping.CAD_RATIO, 1e-4)
    }

    @Test fun centerPositionIsTurretZero() {
        val m = TurretMapping(centerPosition = 0.5)
        assertEquals(0.5, m.positionFor(0.0), eps)
        assertEquals(0.0, m.turretDegFor(0.5), eps)
    }

    @Test fun positionAndAngleRoundTrip() {
        for (range in doubleArrayOf(180.0, 355.0)) {
            for (inverted in booleanArrayOf(false, true)) {
                val m = TurretMapping(servoRangeDeg = range, centerPosition = 0.47, inverted = inverted)
                for (deg in doubleArrayOf(-90.0, -12.5, 0.0, 33.0, 90.0)) {
                    assertEquals(deg, m.turretDegFor(m.positionFor(deg)), 1e-9)
                }
            }
        }
    }

    @Test fun oneServoDegreeMovesTurretByRatio() {
        val m = TurretMapping(servoRangeDeg = 180.0)
        val oneServoDeg = 1.0 / 180.0
        assertEquals(TurretMapping.CAD_RATIO, m.turretDegFor(0.5 + oneServoDeg), 1e-9)
    }

    @Test fun invertedFlipsDirection() {
        val m = TurretMapping(inverted = true)
        assertTrue(m.positionFor(30.0) < 0.5)
    }

    @Test fun limitsAreTighterOfSoftAndServoTravel() {
        // 180 deg servo: full travel is about +/-103 turret degrees, tighter than +/-150.
        val m = TurretMapping(servoRangeDeg = 180.0, softMinDeg = -150.0, softMaxDeg = 150.0)
        assertEquals(-90.0 * TurretMapping.CAD_RATIO, m.minDeg, 1e-9)
        assertEquals(90.0 * TurretMapping.CAD_RATIO, m.maxDeg, 1e-9)
        // 355 deg servo: soft limits win.
        val wide = TurretMapping(servoRangeDeg = 355.0, softMinDeg = -150.0, softMaxDeg = 150.0)
        assertEquals(-150.0, wide.minDeg, eps)
        assertEquals(150.0, wide.maxDeg, eps)
    }

    @Test fun clampKeepsCommandInsideLimits() {
        val m = TurretMapping(softMinDeg = -100.0, softMaxDeg = 120.0)
        assertEquals(120.0, m.clamp(500.0), eps)
        assertEquals(-100.0, m.clamp(-500.0), eps)
        assertEquals(10.0, m.clamp(10.0), eps)
        assertTrue(m.clamp(Double.NaN).isNaN())
    }

    @Test fun positionsNeverLeaveUnitRangeAtLimits() {
        val m = TurretMapping(servoRangeDeg = 180.0, centerPosition = 0.3)
        assertTrue(m.positionFor(m.minDeg) >= -1e-12)
        assertTrue(m.positionFor(m.maxDeg) <= 1.0 + 1e-12)
    }

    @Test fun resolveWrapsIntoRange() {
        val m = TurretMapping(softMinDeg = -150.0, softMaxDeg = 150.0)
        assertEquals(-90.0, m.resolve(270.0, 0.0), eps)
        assertEquals(10.0, m.resolve(370.0, 0.0), eps)
    }

    @Test fun resolvePicksEquivalentClosestToCurrent() {
        // Wide range: both 170 and -190 are reachable; take the one nearer the current angle.
        val m = TurretMapping(servoRangeDeg = 355.0, softMinDeg = -200.0, softMaxDeg = 200.0)
        assertEquals(170.0, m.resolve(170.0, 150.0), eps)
        assertEquals(-190.0, m.resolve(170.0, -150.0), eps)
    }

    @Test fun targetBehindHoldsNearestLimit() {
        val m = TurretMapping(softMinDeg = -150.0, softMaxDeg = 150.0)
        assertEquals(150.0, m.resolve(170.0, 0.0), eps)
        assertEquals(-150.0, m.resolve(-170.0, 0.0), eps)
        assertEquals(150.0, m.resolve(179.0, -140.0), eps)
    }

    @Test fun nonFiniteTargetHoldsCurrent() {
        val m = TurretMapping()
        assertEquals(20.0, m.resolve(Double.NaN, 20.0), eps)
    }

    @Test fun wrap180() {
        assertEquals(180.0, TurretMapping.wrap180(-180.0), eps)
        assertEquals(-170.0, TurretMapping.wrap180(190.0), eps)
        assertEquals(0.0, TurretMapping.wrap180(720.0), eps)
    }

    // Owner, Dec 21: 355 deg Axon, only 350 servo degrees used, ratio ~1.148, no cable limit.

    @Test fun defaultTravelIsUsableServoRangeTimesRatio() {
        val m = TurretMapping()
        assertEquals(-200.9, m.minDeg, 0.1)
        assertEquals(200.9, m.maxDeg, 0.1)
        assertEquals(175.0 * TurretMapping.CAD_RATIO, m.maxDeg, 1e-9)
    }

    @Test fun defaultTravelNeverCommandsTheServoEnds() {
        val m = TurretMapping()
        val margin = 2.5 / 355.0
        assertEquals(margin, m.positionFor(m.minDeg), 1e-9)
        assertEquals(1.0 - margin, m.positionFor(m.maxDeg), 1e-9)
        assertEquals(1.0 - margin, m.positionFor(m.clamp(1000.0)), 1e-9)
    }

    @Test fun offCenterZeroShiftsTheTravelNotTheServoEnds() {
        val m = TurretMapping(centerPosition = 0.45)
        assertEquals(2.5 / 355.0, m.positionFor(m.minDeg), 1e-9)
        assertEquals(1.0 - 2.5 / 355.0, m.positionFor(m.maxDeg), 1e-9)
        assertTrue(m.maxDeg > -m.minDeg)
    }

    @Test fun usableRangeIsCappedAtTheProgrammedRange() {
        val m = TurretMapping(servoRangeDeg = 180.0, usableServoDeg = 350.0)
        assertEquals(0.0, m.endMargin, 0.0)
        assertEquals(90.0 * TurretMapping.CAD_RATIO, m.maxDeg, 1e-9)
    }

    @Test fun softLimitsStillTightenWhenTuned() {
        val m = TurretMapping(softMinDeg = -120.0, softMaxDeg = 130.0)
        assertEquals(-120.0, m.minDeg, eps)
        assertEquals(130.0, m.maxDeg, eps)
    }

    @Test fun everyDirectionIsReachableWithDefaultTravel() {
        val m = TurretMapping()
        var deg = -180.0
        while (deg <= 180.0) {
            assertTrue("$deg", m.reachable(deg))
            val r = m.resolve(deg, 0.0)
            assertEquals(0.0, TurretMapping.wrap180(r - deg), 1e-9)
            assertTrue(r >= m.minDeg && r <= m.maxDeg)
            deg += 7.5
        }
        assertFalse(m.reachable(Double.NaN))
    }

    @Test fun resolvePicksTheEquivalentNearestCurrentWithDefaultTravel() {
        val m = TurretMapping()
        // Target directly behind: +180 and -180 are both reachable; stay on the current side.
        assertEquals(180.0, m.resolve(180.0, 120.0), eps)
        assertEquals(-180.0, m.resolve(180.0, -120.0), eps)
        // 190 deg (== -170): from +150 go on to 190 instead of unwinding to -170.
        assertEquals(190.0, m.resolve(-170.0, 150.0), eps)
        assertEquals(-170.0, m.resolve(190.0, -150.0), eps)
        // Beyond travel on the current side: take the in-range equivalent.
        assertEquals(-150.0, m.resolve(210.0, 190.0), eps)
    }

    @Test fun reachableHonorsTunedSoftLimits() {
        val m = TurretMapping(softMinDeg = -150.0, softMaxDeg = 150.0)
        assertFalse(m.reachable(180.0))
        assertTrue(m.reachable(-150.0))
        assertTrue(m.reachable(210.0))
    }
}
