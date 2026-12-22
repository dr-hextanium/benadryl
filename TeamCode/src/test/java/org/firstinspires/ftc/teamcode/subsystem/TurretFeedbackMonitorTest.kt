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
            // As the Turret does: is the reading the command's mirror image?
            val mirrored = TurretFeedbackMonitor.looksMirrored(reading / 3.3 * 360.0, zero, ratio, false, commandDeg, m.params.toleranceDeg)
            m.update(t, reading, expected, measured(reading, commandDeg), commandDeg, estimateDeg, mirrored)
        }
    }

    /** Agreement at center, then off center: the reading tracks. */
    private fun track() {
        run(0.6, 0.0, 0.0)
        run(0.6, 40.0, 40.0)
        assertTrue(m.tracked)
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
        run(1.0, 0.0, 0.0)
        assertFalse("one agreeing angle is not tracking yet", m.tracked)
        run(1.0, 30.0, 30.0)
        assertFalse(m.rejected)
        assertTrue(m.tracked)
        assertFalse(m.jammed)
    }

    @Test fun mirroredReadingAgreesAtCenterButIsImplausibleOffCenter() {
        // analogInverted wrong (or the wire on the mirrored servo): reading = mirror of the turret.
        fun mirrored(deg: Double) = TurretFeedbackMonitor.expectedVolts(deg, zero, ratio, false, true, 3.3)
        run(1.0, 0.0, 0.0, v = { mirrored(0.0) })
        assertFalse(m.rejected)
        assertFalse(m.tracked)
        run(1.5, 40.0, 40.0, v = { mirrored(40.0) })
        assertEquals(TurretFeedbackFault.IMPLAUSIBLE, m.fault)
        assertEquals(TurretFeedbackHint.MIRRORED, m.hint)
        assertFalse(m.jammed)
        assertTrue(
            TurretFeedbackMonitor.looksMirrored(mirrored(40.0) / 3.3 * 360.0, zero, ratio, false, 40.0, 5.0),
        )
        assertFalse(
            TurretFeedbackMonitor.looksMirrored(volts(40.0) / 3.3 * 360.0, zero, ratio, false, 40.0, 5.0),
        )
    }

    @Test fun readingMirroredAboutACalibratedZeroIsRecognized() {
        // Encoder Zeroer ran with the wrong inversion (or the wire is on the mirrored servo): the
        // reading is mirrored about the saved zero, so it agrees at center only.
        val z = 100.0
        fun mirroredEnc(deg: Double) = ((z - deg / ratio) % 360.0 + 360.0) % 360.0
        fun correctEnc(deg: Double) = ((z + deg / ratio) % 360.0 + 360.0) % 360.0
        assertEquals(0.0, TurretFeedbackMonitor.measuredTurretDeg(mirroredEnc(0.0), z, ratio, false, 0.0), 1e-6)
        assertEquals(-40.0, TurretFeedbackMonitor.measuredTurretDeg(mirroredEnc(40.0), z, ratio, false, 40.0), 1e-6)
        assertTrue(TurretFeedbackMonitor.looksMirrored(mirroredEnc(40.0), z, ratio, false, 40.0, 5.0))
        assertFalse(TurretFeedbackMonitor.looksMirrored(correctEnc(40.0), z, ratio, false, 40.0, 5.0))
        assertFalse(TurretFeedbackMonitor.looksMirrored(correctEnc(40.0) + 20.0, z, ratio, false, 40.0, 5.0))
    }

    @Test fun movingCommandIsNeverJudgedButJudgingResumesWhenItStops() {
        track()
        // AIM while the robot turns: the command keeps moving, the servo lags it by 15 deg.
        var cmd = 40.0
        val start = t
        val end = t + 3.0
        while (t < end - 1e-9) {
            t += 0.02
            cmd -= 1.8 // 90 deg/s
            val reading = volts(cmd + 15.0)
            val expected = TurretFeedbackMonitor.expectedVolts(cmd, zero, ratio, false, false, 3.3)
            m.update(t, reading, expected, measured(reading, cmd), cmd, cmd)
            assertFalse(m.jammed)
            if (t > start + 0.05) assertFalse(m.settled)
        }
        assertFalse(m.rejected)
        // Rotation stopped; the turret is blocked 20 deg short: still a jam.
        run(0.8, cmd, cmd + 20.0)
        assertTrue(m.jammed)
    }

    @Test fun commandMustBeStationaryForTheSettleTimeBeforeJudging() {
        track()
        run(m.params.settleMs / 1000.0 - 0.04, 90.0, 60.0)
        assertFalse(m.settled)
        run(0.1, 90.0, 60.0)
        assertTrue(m.settled)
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
        track()
        run(0.8, 60.0, 30.0)
        assertTrue(m.jammed)
        assertFalse(m.rejected)
        // While jammed the Turret holds the measured angle; the jam clears after the hold.
        run(1.0, 30.0, 30.0)
        assertFalse(m.jammed)
        run(0.8, 60.0, 30.0)
        assertTrue(m.jammed)
    }

    @Test fun blockedAfterOneAgreementIsAJamNotImplausible() {
        // Agreed at center only (not tracked yet), then something blocks the turret short of 15 deg.
        run(0.6, 0.0, 0.0)
        assertFalse(m.tracked)
        run(0.8, 15.0, 0.0)
        assertTrue("a real obstruction must block the feed", m.jammed)
        assertFalse(m.rejected)
    }

    @Test fun blockedAfterOneAgreementWithNoiseFreeReadingIsAJamNotFrozen() {
        val stuck = TurretFeedbackMonitor.expectedVolts(0.0, zero, ratio, false, false, 3.3)
        run(0.6, 0.0, 0.0, v = { stuck })
        var sawJam = false
        var cmd = 0.0
        val end = t + 1.5
        while (t < end) {
            t += 0.02
            if (!m.jammed) cmd = minOf(30.0, cmd + 7.2) else cmd = 0.0
            m.update(t, stuck, 0.0, measured(stuck, cmd), cmd, cmd)
            sawJam = sawJam || m.jammed
        }
        assertTrue(sawJam)
        assertFalse(m.fault == TurretFeedbackFault.FROZEN)
    }

    @Test fun blockedAtTheMirrorAngleAfterTrackingIsStillAJam() {
        // Tracked at two angles, so the wire is not mirrored; blocked at +40 while commanded to -40
        // only looks mirrored by coincidence.
        track()
        run(1.0, -40.0, 40.0)
        assertTrue(m.jammed)
        assertFalse(m.rejected)
    }

    @Test fun resetClearsRejection() {
        m.markNoDevice()
        m.reset()
        assertFalse(m.rejected)
    }

    @Test fun steadyOffsetAfterTrackingFallsBackInsteadOfBlockingForever() {
        track()
        // From here the reading sits 6 deg short of every command (offset just past tolerance).
        run(6.0, 6.0, 0.0)
        assertEquals(TurretFeedbackFault.IMPLAUSIBLE, m.fault)
        assertEquals(TurretFeedbackHint.REPEATED_JAMS, m.hint)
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
        track()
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
        track()
        run(5.0, 60.0, 30.0)
        assertEquals(TurretFeedbackFault.IMPLAUSIBLE, m.fault)
        assertEquals(3, m.jamCount)
    }
}
