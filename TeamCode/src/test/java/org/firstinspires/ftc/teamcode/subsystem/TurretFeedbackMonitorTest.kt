package org.firstinspires.ftc.teamcode.subsystem

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class TurretFeedbackMonitorTest {
    private val ratio = TurretMapping.CAD_RATIO
    private val zero = 180.0
    private val m = TurretFeedbackMonitor()
    private var t = 0.0
    private var noise = 0.0

    /** Healthy Axon voltage for a turret angle, with a little ADC noise so it is never bit-frozen. */
    private fun volts(turretDeg: Double): Double {
        noise = if (noise > 0.0) -0.004 else 0.004
        return TurretFeedbackMonitor.expectedVolts(turretDeg, zero, ratio, false, false, 3.3) + noise
    }

    private fun measured(v: Double, commandDeg: Double): Double =
        TurretFeedbackMonitor.measuredTurretDeg(v / 3.3 * 360.0, zero, ratio, false, commandDeg)

    /** Run [sec] of 20 ms loops with the turret physically at [actualDeg]. */
    private fun run(sec: Double, commandDeg: Double, actualDeg: Double, estimateDeg: Double = commandDeg, v: (() -> Double)? = null) {
        val end = t + sec
        while (t < end - 1e-9) {
            t += 0.02
            val reading = v?.invoke() ?: volts(actualDeg)
            val expected = TurretFeedbackMonitor.expectedVolts(commandDeg, zero, ratio, false, false, 3.3)
            m.update(t, reading, expected, measured(reading, commandDeg), commandDeg, estimateDeg)
        }
    }

    @Test fun measuredAngleRoundTripsAcrossFullTravel() {
        for (deg in doubleArrayOf(-200.0, -120.0, 0.0, 45.0, 199.0)) {
            val v = TurretFeedbackMonitor.expectedVolts(deg, zero, ratio, false, false, 3.3)
            assertEquals(deg, measured(v, deg), 1e-6)
        }
    }

    @Test fun readingNearServoEndDoesNotAliasToOtherSide() {
        // Zero calibrated 6 deg off: at +200 turret the raw reading wraps past 360.
        val v = TurretFeedbackMonitor.expectedVolts(200.0, 186.0, ratio, false, false, 3.3)
        assertEquals(200.0, TurretFeedbackMonitor.measuredTurretDeg(v / 3.3 * 360.0, 186.0, ratio, false, 195.0), 1e-6)
    }

    @Test fun healthySensorStaysTrustedAndTracks() {
        run(1.0, 30.0, 30.0)
        assertFalse(m.rejected)
        assertTrue(m.tracked)
        assertFalse(m.jammed)
    }

    @Test fun noDeviceRejects() {
        m.markNoDevice()
        assertEquals(TurretFeedbackFault.NO_DEVICE, m.fault)
    }

    @Test fun nanRejectsAfterWindowNotOnOneGlitch() {
        run(0.04, 0.0, 0.0, v = { Double.NaN })
        assertFalse(m.rejected)
        run(1.0, 0.0, 0.0)
        assertFalse(m.rejected)
        run(0.4, 0.0, 0.0, v = { Double.NaN })
        assertEquals(TurretFeedbackFault.NOT_FINITE, m.fault)
    }

    @Test fun stuckAtZeroVoltsRejects() {
        run(0.5, 30.0, 30.0, v = { 0.0 })
        assertEquals(TurretFeedbackFault.STUCK_AT_RAIL, m.fault)
    }

    @Test fun stuckAtRailRejects() {
        run(0.5, -30.0, -30.0, v = { 3.3 })
        assertEquals(TurretFeedbackFault.STUCK_AT_RAIL, m.fault)
    }

    @Test fun nearRailIsFineWhenTheCommandIsAtThatEnd() {
        run(1.0, -200.0, -200.0, v = { 0.02 })
        assertFalse(m.fault == TurretFeedbackFault.STUCK_AT_RAIL)
    }

    @Test fun frozenWhileCommandMovesRejects() {
        var cmd = 0.0
        val end = t + 1.0
        while (t < end) {
            t += 0.02
            cmd += 4.0
            m.update(t, 1.65, 1.65, 0.0, cmd, cmd - 3.0)
        }
        assertEquals(TurretFeedbackFault.FROZEN, m.fault)
    }

    @Test fun steadyReadingWhileHoldingStillIsNotFrozen() {
        run(2.0, 10.0, 10.0, v = { TurretFeedbackMonitor.expectedVolts(10.0, zero, ratio, false, false, 3.3) })
        assertFalse(m.rejected)
    }

    @Test fun neverTrackingTheCommandIsImplausible() {
        run(1.0, 0.0, 40.0)
        assertEquals(TurretFeedbackFault.IMPLAUSIBLE, m.fault)
    }

    @Test fun movingTurretIsNotJudgedUntilSettled() {
        run(1.0, 90.0, 20.0, estimateDeg = 20.0)
        assertFalse(m.rejected)
        assertFalse(m.jammed)
    }

    @Test fun blockedAfterTrackingIsAJamThatHoldsThenRetries() {
        run(0.5, 0.0, 0.0)
        assertTrue(m.tracked)
        run(0.4, 60.0, 30.0)
        assertTrue(m.jammed)
        assertFalse(m.rejected)
        // While jammed the Turret holds the measured angle; the jam clears after the hold.
        run(1.0, 30.0, 30.0)
        assertFalse(m.jammed)
        run(0.4, 60.0, 30.0)
        assertTrue(m.jammed)
    }

    @Test fun resetClearsRejection() {
        m.markNoDevice()
        m.reset()
        assertFalse(m.rejected)
    }

    @Test fun steadyOffsetAfterTrackingFallsBackInsteadOfBlockingForever() {
        run(0.5, 0.0, 0.0)
        assertTrue(m.tracked)
        // From here the reading sits 6 deg short of every command (offset just past tolerance).
        run(6.0, 6.0, 0.0)
        assertEquals(TurretFeedbackFault.IMPLAUSIBLE, m.fault)
        assertFalse(m.jammed)
    }

    @Test fun steadyOffsetFromTheStartFallsBack() {
        run(1.0, 0.0, 6.0)
        assertEquals(TurretFeedbackFault.IMPLAUSIBLE, m.fault)
    }

    @Test fun offsetInsideToleranceIsTrusted() {
        run(3.0, 0.0, 4.0)
        assertFalse(m.rejected)
        assertFalse(m.jammed)
    }

    @Test fun blockedTurretWithNoiseFreeReadingIsAJamNotFrozen() {
        run(0.5, 0.0, 0.0)
        val stuck = TurretFeedbackMonitor.expectedVolts(0.0, zero, ratio, false, false, 3.3)
        var cmd = 0.0
        var est = 0.0
        var sawJam = false
        val end = t + 1.5
        while (t < end) {
            t += 0.02
            if (!m.jammed) cmd = minOf(60.0, cmd + 7.2) else cmd = 0.0
            est = if (m.jammed) 0.0 else minOf(cmd, est + 8.0)
            m.update(t, stuck, 0.0, measured(stuck, cmd), cmd, est)
            sawJam = sawJam || m.jammed
        }
        assertTrue(sawJam)
        assertFalse(m.fault == TurretFeedbackFault.FROZEN)
    }

    @Test fun repeatedRealJamsEndInFallback() {
        run(0.5, 0.0, 0.0)
        run(5.0, 60.0, 30.0)
        assertEquals(TurretFeedbackFault.IMPLAUSIBLE, m.fault)
        assertEquals(3, m.jamCount)
    }
}
