package org.firstinspires.ftc.teamcode.field

import org.firstinspires.ftc.teamcode.control.ShotModel
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.subsystem.TurretConfig
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI
import kotlin.math.hypot

class AimSolverTest {
    private val solver = AimSolver()
    private val redUp = FieldMap.cellOpening(Alliance.RED, CellRole.START_UP) // (59.26, 56.2), faces audience
    private val out = AimSolution()

    @Test
    fun straightAheadFromAudienceSide() {
        val s = solver.solve(59.26, 10.0, PI / 2, redUp, out)
        assertSame(out, s)
        assertEquals(AimSolver.Status.OK, s.status)
        assertTrue(s.valid)
        assertEquals(PI / 2, s.fieldRad, 1e-9)
        assertEquals(0.0, s.turretDeg, 1e-9)
        assertEquals(56.2 - 10.6, s.distanceIn, 1e-9) // measured from the pivot, 0.6 in forward
        assertEquals(0.0, s.approachDeg, 1e-6)
    }

    @Test
    fun approachAngleIsReportedForTheRpmLookup() {
        // 30 in to the side of the opening's axis, 40 in out: approach = atan(30 / 40).
        val s = solver.solve(59.26 + 30.0 - 0.6, 56.2 - 40.0, 0.0, redUp, out)
        assertEquals(Math.toDegrees(Math.atan2(30.0, 40.0)), s.approachDeg, 1e-6)
    }

    @Test
    fun turretAngleIsRobotRelativeCcwPositive() {
        assertEquals(90.0, solver.solve(59.26, 20.0, 0.0, redUp, out).turretDeg, 1.0) // pivot offset skews ~1 deg
        assertEquals(-90.0, solver.solve(59.26, 20.0, PI, redUp, out).turretDeg, 1.0)
        assertTrue(out.valid)
    }

    @Test
    fun pivotOffsetRotatesWithHeading() {
        val s = solver.solve(40.0, 20.0, 0.0, redUp, out)
        assertEquals(hypot(59.26 - 40.6, 56.2 - 20.0), s.distanceIn, 1e-9)
    }

    @Test
    fun behindTheRobotIsReachableWithFullTurretTravel() {
        // 350 usable servo deg x 1.148 = about +/-200.9 turret deg: every direction is reachable.
        val s = solver.solve(59.26, 20.0, 3 * PI / 2, redUp, out)
        assertEquals(180.0, Math.abs(s.turretDeg), 1e-9)
        assertTrue(s.withinTurretLimits)
        assertEquals(AimSolver.Status.OK, s.status)
        assertTrue(solver.reachable(195.0))
        assertFalse(solver.reachable(Double.NaN))
    }

    @Test
    fun behindTheRobotIsOutsideTunedSoftLimits() {
        val savedMin = TurretConfig.softMinDeg
        val savedMax = TurretConfig.softMaxDeg
        try {
            TurretConfig.softMinDeg = -150.0
            TurretConfig.softMaxDeg = 150.0
            val s = solver.solve(59.26, 20.0, 3 * PI / 2, redUp, out)
            assertFalse(s.withinTurretLimits)
            assertEquals(AimSolver.Status.OUTSIDE_TURRET_LIMITS, s.status)
            assertTrue(solver.reachable(-150.0))
            assertTrue(solver.reachable(210.0 - 360.0))
        } finally {
            TurretConfig.softMinDeg = savedMin
            TurretConfig.softMaxDeg = savedMax
        }
    }

    @Test
    fun wrongSideOfHiveIsInvalid() {
        val s = solver.solve(59.26, 120.0, 3 * PI / 2, redUp, out)
        assertFalse(s.onOpeningSide)
        assertEquals(AimSolver.Status.WRONG_SIDE, s.status)
    }

    @Test
    fun steepSideApproachIsInvalid() {
        // Level with the opening, off to the side: approach about 90 deg from the normal.
        val s = solver.solve(20.0, 56.0, 0.0, redUp, out)
        assertEquals(AimSolver.Status.WRONG_SIDE, s.status)
    }

    @Test
    fun rangeEnvelope() {
        assertEquals(AimSolver.Status.OUT_OF_RANGE, solver.solve(59.26, 45.0, PI / 2, redUp, out).status)
        // A wheel too slow to reach the CELL: no distance is in range.
        val slow = AimSolver(AimSolver.Config().apply { model = ShotModel().apply { slipEfficiency = 0.3 } })
        assertEquals(AimSolver.Status.OUT_OF_RANGE, slow.solve(59.26, 10.0, PI / 2, redUp, out).status)
        assertFalse(out.inRange)
    }

    @Test
    fun implausiblePoses() {
        for (p in listOf(
            Triple(Double.NaN, 20.0, 0.0),
            Triple(0.0, 0.0, 0.0),
            Triple(200.0, 20.0, 0.0),
            Triple(20.0, -10.0, 0.0),
            Triple(20.0, 20.0, Double.POSITIVE_INFINITY),
        )) {
            val s = solver.solve(p.first, p.second, p.third, redUp, out)
            assertEquals(AimSolver.Status.POSE_IMPLAUSIBLE, s.status)
            assertFalse(s.posePlausible)
            assertTrue(s.turretDeg.isNaN())
        }
    }

    @Test
    fun blueIsTheRotationOfRed() {
        val red = solver.solve(FieldPose(40.0, 15.0, 1.0), redUp)
        val bluePose = FieldMap.forAlliance(Alliance.BLUE, FieldPose(40.0, 15.0, 1.0))
        val blue = solver.solve(bluePose, FieldMap.cellOpening(Alliance.BLUE, CellRole.START_UP))
        assertTrue(red.valid && blue.valid)
        assertEquals(red.turretDeg, blue.turretDeg, 1e-6)
        assertEquals(red.distanceIn, blue.distanceIn, 1e-6)
    }

    @Test
    fun leadIsIgnoredWhenOff() {
        val still = solver.solve(40.0, 20.0, PI / 2, redUp, AimSolution()).turretDeg
        val moving = solver.solve(40.0, 20.0, PI / 2, redUp, out, velX = 40.0, velY = 0.0).turretDeg
        assertEquals(still, moving, 0.0)
    }

    @Test
    fun leadAimsAgainstRobotVelocityAndIsCapped() {
        val lead = AimSolver(AimSolver.Config().apply { leadEnabled = true })
        val still = lead.solve(59.26, 20.0, PI / 2, redUp, AimSolution()).turretDeg
        val s = lead.solve(59.26, 20.0, PI / 2, redUp, out, velX = 40.0, velY = 0.0)
        assertEquals(0.0, still, 1e-9)
        // Moving +x: aim point shifts -x, which is to the robot's left (CCW positive).
        assertTrue(s.turretDeg > 0.5)
        val huge = lead.solve(59.26, 20.0, PI / 2, redUp, out, velX = 1e6, velY = 0.0)
        val capDeg = Math.toDegrees(Math.atan2(lead.config.maxLeadIn, 56.2 - 20.6))
        assertTrue(huge.turretDeg <= capDeg + 1e-6)
    }

    @Test
    fun headingRangeDoesNotMatterPedro3NormalizesTo0To2Pi() {
        // 2.1.2 poses carried Pinpoint headings in (-pi, pi]; 3.x Pose normalizes to [0, 2pi).
        for (h in listOf(-1.0, -3.0, 0.4)) {
            val a = solver.solve(59.26, 20.0, h, redUp, AimSolution()).turretDeg
            val b = solver.solve(59.26, 20.0, h + 2 * PI, redUp, AimSolution()).turretDeg
            assertEquals(a, b, 1e-9)
        }
    }
}
