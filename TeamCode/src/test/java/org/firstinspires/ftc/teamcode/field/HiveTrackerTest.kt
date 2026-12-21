package org.firstinspires.ftc.teamcode.field

import org.firstinspires.ftc.teamcode.core.Alliance
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Test

class HiveTrackerTest {
    private val up = FieldMap.TAG_Z_UP
    private val down = FieldMap.TAG_Z_DOWN

    /** Feed [n] sightings of [id] at [z], 0.05 s apart, starting at [t]. Returns the end time. */
    private fun HiveTracker.see(id: Int, z: Double, n: Int, t: Double): Double {
        var now = t
        repeat(n) {
            onTagObservation(id, z, now)
            now += 0.05
        }
        return now
    }

    @Test
    fun startsAtConstantInitialOrientation() {
        val red = HiveTracker(Alliance.RED)
        assertEquals(CellRole.START_UP, red.upRole)
        assertEquals(HiveTracker.Source.INITIAL, red.source)
        assertEquals(FieldSide.AUDIENCE, red.upCell.fieldSide)
        assertSame(FieldMap.cellOpening(Alliance.RED, CellRole.START_UP), red.upCell)
        assertEquals(HiveTracker.Confidence.MEDIUM, red.confidence(0.0))
        assertEquals(FieldSide.FAR, HiveTracker(Alliance.BLUE).upCell.fieldSide)
    }

    @Test
    fun visionConfirmsThenDetectsTip() {
        val t = HiveTracker(Alliance.RED)
        var now = t.see(34, up + 0.5, 6, 0.0) // START_UP tag at UP height: confirms start state
        assertEquals(CellRole.START_UP, t.visionVerdict)
        assertEquals(HiveTracker.Confidence.HIGH, t.confidence(now))
        now += 2.0
        // After a TIP the START_DOWN tags (30-33) read UP height.
        now = t.see(31, up - 1.0, 6, now)
        assertEquals(CellRole.START_DOWN, t.upRole)
        assertEquals(HiveTracker.Source.VISION, t.source)
        assertEquals(FieldSide.FAR, t.upCell.fieldSide)
        assertEquals(1, t.flips)
    }

    @Test
    fun downHeightTagVotesForTheOtherCell() {
        val t = HiveTracker(Alliance.RED)
        t.see(35, down, 6, 0.0) // START_UP tag seen low: START_DOWN is up
        assertEquals(CellRole.START_DOWN, t.upRole)
    }

    @Test
    fun opponentAndUnknownTagsAndMidTipHeightsAreIgnored() {
        val t = HiveTracker(Alliance.RED)
        assertFalse(t.onTagObservation(42, up, 0.0)) // blue tag
        assertFalse(t.onTagObservation(12, up, 0.0))
        assertFalse(t.onTagObservation(31, 42.7, 0.0)) // HIVE mid-tip
        assertFalse(t.onTagObservation(31, Double.NaN, 0.0))
        assertFalse(t.onTagObservation(31, 70.0, 0.0))
        assertTrue(t.onTagObservation(31, up, 0.0))
        assertNull(t.visionVerdict)
        val blue = HiveTracker(Alliance.BLUE)
        blue.see(38, up, 6, 0.0) // blue START_DOWN (audience) tag at UP height
        assertEquals(CellRole.START_DOWN, blue.upRole)
        assertEquals(FieldSide.AUDIENCE, blue.upCell.fieldSide)
    }

    @Test
    fun tooFewOrSplitVotesGiveNoVerdict() {
        val t = HiveTracker(Alliance.RED)
        t.see(31, up, 5, 0.0)
        assertEquals(CellRole.START_UP, t.upRole)
        val t2 = HiveTracker(Alliance.RED)
        var now = 0.0
        repeat(4) {
            t2.onTagObservation(31, up, now)
            t2.onTagObservation(34, up, now)
            now += 0.05
        }
        assertNull(t2.visionVerdict)
        assertEquals(CellRole.START_UP, t2.upRole)
    }

    @Test
    fun oldVotesExpire() {
        val t = HiveTracker(Alliance.RED)
        t.see(31, up, 3, 0.0)
        t.see(31, up, 3, 5.0) // first three are outside the 0.75 s window
        assertEquals(CellRole.START_UP, t.upRole)
    }

    @Test
    fun shotCountOnlySuspectsByDefault() {
        val t = HiveTracker(Alliance.RED)
        assertEquals(3, t.shotThreshold)
        repeat(3) { t.onShotLanded(1.0) }
        assertTrue(t.tipSuspected)
        assertEquals(HiveTracker.Confidence.LOW, t.confidence(1.0))
        t.update(100.0)
        assertEquals(CellRole.START_UP, t.upRole)
        // While suspected, fewer votes confirm the tip.
        t.see(31, up, 3, 100.0)
        assertEquals(CellRole.START_DOWN, t.upRole)
        assertFalse(t.tipSuspected)
        assertEquals(0, t.shotsInCell)
        assertEquals(8, t.shotThreshold)
    }

    @Test
    fun countMayFlipWhenEnabledAndVisionStale() {
        val cfg = HiveTracker.Config().apply { countMayFlip = true; countFlipDelaySec = 2.0 }
        val t = HiveTracker(Alliance.RED, cfg)
        repeat(3) { t.onShotLanded(1.0) }
        t.update(2.0)
        assertEquals(CellRole.START_UP, t.upRole)
        t.update(3.1)
        assertEquals(CellRole.START_DOWN, t.upRole)
        assertEquals(HiveTracker.Source.COUNT, t.source)
        assertEquals(HiveTracker.Confidence.LOW, t.confidence(3.1))
        // Vision outranks counting: it says no TIP happened.
        t.see(34, up, 6, 4.0)
        assertEquals(CellRole.START_UP, t.upRole)
        assertEquals(HiveTracker.Source.VISION, t.source)
    }

    @Test
    fun countDoesNotFlipWhileVisionIsFresh() {
        val cfg = HiveTracker.Config().apply { countMayFlip = true; countFlipDelaySec = 0.5 }
        val t = HiveTracker(Alliance.RED, cfg)
        val now = t.see(34, up, 6, 0.0)
        repeat(3) { t.onShotLanded(now) }
        t.update(now + 0.6)
        assertEquals(CellRole.START_UP, t.upRole)
    }

    @Test
    fun manualWinsOverDisagreeingVision() {
        val t = HiveTracker(Alliance.RED)
        var now = t.see(34, up, 6, 0.0) // vision: START_UP
        t.manualToggle(now)
        assertEquals(CellRole.START_DOWN, t.upRole)
        assertEquals(HiveTracker.Source.MANUAL, t.source)
        assertTrue(t.conflict)
        assertEquals(HiveTracker.Confidence.LOW, t.confidence(now))
        now = t.see(34, up, 20, now) // vision keeps its old opinion
        assertEquals(CellRole.START_DOWN, t.upRole)
        t.update(now + 1000.0)
        assertEquals(CellRole.START_DOWN, t.upRole)
    }

    @Test
    fun manualWithNoVisionThenVisionDisagreesKeepsManual() {
        val t = HiveTracker(Alliance.RED)
        t.manualToggle(0.0)
        assertEquals(HiveTracker.Confidence.HIGH, t.confidence(0.0))
        t.see(34, up, 6, 1.0)
        assertEquals(CellRole.START_DOWN, t.upRole)
        assertTrue(t.conflict)
    }

    @Test
    fun visionResumesAfterItSeesANewChange() {
        val t = HiveTracker(Alliance.RED)
        var now = t.see(34, up, 6, 0.0) // vision START_UP
        t.manualToggle(now) // driver says START_DOWN
        now = t.see(31, up, 6, now + 1.0) // vision now agrees: START_DOWN
        assertFalse(t.conflict)
        assertEquals(HiveTracker.Confidence.HIGH, t.confidence(now))
        now = t.see(34, up, 6, now + 2.0) // later real TIP back to START_UP
        assertEquals(CellRole.START_UP, t.upRole)
        assertEquals(HiveTracker.Source.VISION, t.source)
    }

    @Test
    fun manualLockoutTimeoutIsConfigurable() {
        val cfg = HiveTracker.Config().apply { manualLockoutSec = 5.0 }
        val t = HiveTracker(Alliance.RED, cfg)
        t.manualToggle(0.0)
        t.see(34, up, 6, 1.0)
        assertEquals(CellRole.START_DOWN, t.upRole)
        t.update(6.0)
        t.see(34, up, 6, 6.0)
        assertEquals(CellRole.START_UP, t.upRole)
    }

    @Test
    fun manualTogglesBackAndReset() {
        val t = HiveTracker(Alliance.RED)
        t.manualToggle(0.0)
        t.manualToggle(0.1)
        assertEquals(CellRole.START_UP, t.upRole)
        t.reset()
        assertEquals(HiveTracker.Source.INITIAL, t.source)
        assertEquals(0, t.flips)
        assertNull(t.visionVerdict)
    }

    @Test
    fun restoreCarriesAutoStateIntoTeleop() {
        val t = HiveTracker(Alliance.RED)
        t.restore(CellRole.START_DOWN, 1)
        assertEquals(FieldSide.FAR, t.upCell.fieldSide)
        assertEquals(8, t.shotThreshold)
        t.restore(CellRole.START_DOWN, 0) // a flipped state implies at least one flip
        assertEquals(8, t.shotThreshold)
        t.restore(CellRole.START_UP, 2)
        assertEquals(8, t.shotThreshold)
    }

    @Test
    fun visionDenyingATipRestartsTheCountFlipDelay() {
        val cfg = HiveTracker.Config().apply { countMayFlip = true; countFlipDelaySec = 2.0 }
        val t = HiveTracker(Alliance.RED, cfg)
        repeat(3) { t.onShotLanded(0.0) }
        val seen = t.see(34, up, 3, 5.0) // suspected: 3 votes confirm START_UP still up
        t.update(seen + 1.6) // vision stale, but delay restarted at the verdict
        assertEquals(CellRole.START_UP, t.upRole)
        t.update(seen + 2.1)
        assertEquals(CellRole.START_DOWN, t.upRole)
    }
}
