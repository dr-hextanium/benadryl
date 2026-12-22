package org.firstinspires.ftc.teamcode.control

import org.firstinspires.ftc.teamcode.control.ShotModel.Outcome
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI

class ShotModelTest {
    private val m = ShotModel()

    @Test fun defaultsAreTheMeasuredRobotAndTheUpCell() {
        assertEquals(58.0, m.launchAngleDeg, 0.0)
        assertEquals(13.8, m.exitHeightIn, 0.0)
        assertEquals(0.5, m.slipEfficiency, 0.0)
        assertEquals(1.4, m.ballRadiusIn, 0.0)
        assertEquals(53.5, m.openingBottomIn, 0.0)
        assertEquals(60.0, m.openingTiltDeg, 0.0)
        assertEquals(12.0, m.cellDepthIn, 0.0)
        assertEquals(0.0, m.dragPerIn, 0.0)
    }

    @Test fun rpmIsBallSpeedOverSlipTimesWheelCircumference() {
        val circumferenceIn = PI * 72.0 / 25.4
        assertEquals(0.5 * circumferenceIn * 3000.0 / 60.0, m.exitSpeedInPerSec(3000.0), 1e-9)
        assertEquals(3000.0, m.rpmForSpeed(m.exitSpeedInPerSec(3000.0)), 1e-9)
    }

    @Test fun aRisingBallScoresFromOurHalf() {
        // The old descent rule said nothing under 74 in could enter. A ball still rising at
        // under 60 deg enters the up-CELL opening, which faces 30 deg above horizontal.
        val rpm = m.flywheelRpm(50.0)
        assertTrue(rpm.isFinite())
        assertEquals(Outcome.SCORES, m.simulate(50.0, rpm))
        assertTrue(m.isLegal(50.0))
        assertTrue(m.minRangeIn < 50.0)
    }

    @Test fun tooSlowFallsShortTooFastSailsOver() {
        val lo = m.windowLowRpm(60.0)
        val hi = m.windowHighRpm(60.0)
        assertEquals(Outcome.SHORT, m.simulate(60.0, lo - 400.0))
        val over = m.simulate(60.0, hi + 400.0)
        assertTrue("$over", over == Outcome.LONG || over == Outcome.LIP)
    }

    @Test fun windowEdgesMatchTheExactSolverAndBracketTheCenter() {
        val out = DoubleArray(2)
        for (d in doubleArrayOf(44.0, 60.0, 100.0)) {
            m.solveSpeedWindow(d, 0.0, out)
            assertEquals(m.rpmForSpeed(out[0]), m.windowLowRpm(d), 1.0)
            assertEquals(m.rpmForSpeed(out[1]), m.windowHighRpm(d), 1.0)
            assertTrue(m.scores(d, m.flywheelRpm(d)))
            assertFalse(m.scores(d, m.rpmForSpeed(out[0]) - 30.0))
        }
    }

    @Test fun clipsTheLipJustBelowTheWindow() {
        val out = DoubleArray(2)
        m.solveSpeedWindow(50.0, 0.0, out)
        // Just under the lowest scoring speed the ball center still crosses above the lip but
        // the ball touches it, or the center crosses below it.
        val o = m.simulate(50.0, m.rpmForSpeed(out[0] - 2.0))
        assertTrue("$o", o == Outcome.LIP || o == Outcome.SHORT)
    }

    @Test fun nothingScoresFromUnderTheOpening() {
        // From 20 in the launch point is behind the opening plane's downward extension (26 in out
        // at launch height): the ball can only meet the plane moving outward, which never enters.
        var rpm = 500.0
        while (rpm <= 3800.0) {
            assertFalse(m.scores(20.0, rpm))
            rpm += 10.0
        }
    }

    @Test fun aHardBackWallBounceComesBackOut() {
        m.wallRestitution = 1.0
        var bouncedOut = false
        var rpm = 2000.0
        while (rpm <= 3800.0) {
            if (m.simulate(60.0, rpm) == Outcome.BOUNCED_OUT) bouncedOut = true
            rpm += 10.0
        }
        assertTrue(bouncedOut)
    }

    @Test fun slipOnlyRescalesTheRpmWindow() {
        val lo = m.windowLowRpm(60.0)
        m.slipEfficiency = 0.6
        assertEquals(lo * 0.5 / 0.6, m.windowLowRpm(60.0), 1e-6)
    }

    @Test fun envelopeShrinksWithLowSlipAndVanishesWhenTheWheelCannotReach() {
        val full = m.maxRangeIn
        m.slipEfficiency = 0.42
        assertTrue(m.maxRangeIn < full)
        m.slipEfficiency = 0.35
        assertTrue(m.minRangeIn.isNaN())
        assertTrue(m.maxRangeIn.isNaN())
        assertFalse(m.isLegal(60.0))
    }

    @Test fun aWiderRobustMarginShrinksTheEnvelope() {
        val lo = m.minRangeIn
        val hi = m.maxRangeIn
        m.minWindowRpm = 300.0
        assertTrue(m.maxRangeIn < hi)
        assertTrue(m.minRangeIn >= lo)
    }

    @Test fun offAxisShotsAreCheckedAgainstTheSidesToo() {
        assertTrue(m.isLegal(60.0, 45.0))
        assertFalse(m.isLegal(60.0, 80.0)) // past the tabulated approach limit
        m.openingWidthIn = 2.5 // narrower than the ball: nothing fits
        assertFalse(m.isLegal(60.0, 0.0))
    }

    @Test fun dragNeedsMoreSpeed() {
        val lo = m.windowLowRpm(80.0)
        m.dragPerIn = 0.0005
        assertTrue(m.windowLowRpm(80.0) > lo)
    }

    @Test fun qualityIsZeroOutsideHalfAtTheMarginAndOneWellInside() {
        assertEquals(0.0, m.quality(20.0), 0.0)
        val q = m.quality(50.0)
        assertTrue(q > 0.5 && q <= 1.0)
        m.minWindowRpm = m.windowWidthRpm(50.0)
        assertEquals(0.5, m.quality(50.0), 1e-9)
    }

    @Test fun seedSpansTheEnvelopeAtWindowCenters() {
        val d = DoubleArray(6)
        val r = DoubleArray(6)
        assertEquals(6, m.seed(d, r))
        assertEquals(m.minRangeIn, d[0], 1e-9)
        assertEquals(m.maxRangeIn, d[5], 1e-9)
        for (i in 0 until 6) assertEquals(m.flywheelRpm(d[i]), r[i], 1e-9)
    }

    @Test fun segmentDistance() {
        assertEquals(1.0, ShotModel.segSeg(0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, -1.0, 0.0, 1.0, 1.0), 1e-12)
        assertEquals(Math.sqrt(2.0), ShotModel.segSeg(0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 2.0, 1.0, 0.0, 3.0, 1.0, 0.0), 1e-12)
    }
}
