package org.firstinspires.ftc.teamcode.field

import org.firstinspires.ftc.teamcode.auto.AutoTiming
import org.firstinspires.ftc.teamcode.auto.autoHiveTracker
import org.firstinspires.ftc.teamcode.auto.shotsToFire
import org.firstinspires.ftc.teamcode.core.Alliance
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

/** The AUTO tracker with Limelight tag votes: vision confirms or denies a TIP; counting is the fallback. */
class HiveTrackerAutoVisionTest {
    private val up = FieldMap.TAG_Z_UP
    private val down = FieldMap.TAG_Z_DOWN
    private val startUpTag = FieldMap.tagsFor(Alliance.RED, CellRole.START_UP).first().id

    /** [n] sightings of our START_UP tag at [z], 0.05 s apart from [t], each also a vision look. Returns the end time. */
    private fun HiveTracker.see(z: Double, n: Int, t: Double): Double {
        var now = t
        repeat(n) {
            onVisionLook(now)
            onTagObservation(startUpTag, z, now)
            now += 0.05
        }
        return now
    }

    private fun HiveTracker.fire(n: Int, t: Double) = repeat(n) { onShotLanded(t) }

    @Test
    fun stillUpAfterTheSettleTimeIsADenialAndReTargetsTheSameCell() {
        val t = autoHiveTracker(Alliance.RED)
        t.fire(AutoTiming.firstTipShots, 0.0)
        assertTrue(t.tipSuspected)
        assertEquals(0, shotsToFire(4, t))
        t.see(up, 10, AutoTiming.tipSettleSec + 0.05)
        t.update(5.0)
        assertEquals(CellRole.START_UP, t.upRole) // no count flip
        assertEquals(0, t.flips)
        assertEquals(1, t.tipDenials)
        assertEquals(false, t.tipSuspected)
        assertTrue(shotsToFire(4, t) > 0) // the next TipHive shoots the same CELL again
    }

    @Test
    fun stillUpRightAfterTheLastShotIsNotADenial() {
        val t = autoHiveTracker(Alliance.RED)
        t.fire(AutoTiming.firstTipShots, 0.0)
        t.see(up, 6, 0.05) // ball still in flight, TIP not started
        assertEquals(0, t.tipDenials)
        assertTrue(t.tipSuspected)
    }

    @Test
    fun settleTimeDefaultsTo1point8Seconds() {
        assertEquals(1.8, AutoTiming.tipSettleSec, 0.0)
        assertEquals(1.8, HiveTracker.Config().tipSettleSec, 0.0)
        assertEquals(1.8, autoHiveTracker(Alliance.RED).config.tipSettleSec, 0.0)
    }

    @Test
    fun slowTipIsNotDeniedByUpVotesFromBeforeTheSettleTime() {
        val t = autoHiveTracker(Alliance.RED)
        t.fire(AutoTiming.firstTipShots, 0.0)
        // Slow TIP: the CELL still reads UP for most of the settle time, then one late UP sighting
        // just past it. The verdict it completes is built from votes stamped before the settle time.
        var now = t.see(up, 34, 0.05)
        t.see(up, 1, AutoTiming.tipSettleSec + 0.05)
        assertEquals(0, t.tipDenials)
        assertTrue(t.tipSuspected)
        now = AutoTiming.tipSettleSec + 0.1
        while (now < 2.6) {
            t.onVisionLook(now)
            t.onTagObservation(startUpTag, (up + down) / 2, now)
            t.update(now)
            now += 0.05
        }
        t.see(down, 10, now)
        assertEquals(0, t.tipDenials)
        assertEquals(CellRole.START_DOWN, t.upRole)
    }

    @Test
    fun enoughUpVotesAfterTheSettleTimeStillDeny() {
        val t = autoHiveTracker(Alliance.RED)
        t.fire(AutoTiming.firstTipShots, 0.0)
        t.see(up, 34, 0.05)
        t.see(up, t.config.minVotesWhenSuspected, AutoTiming.tipSettleSec + 0.01)
        assertEquals(1, t.tipDenials)
    }

    @Test
    fun visionThatLooksButNeverDecidesCannotBlockTheCountFlipForever() {
        val t = autoHiveTracker(Alliance.RED)
        t.fire(AutoTiming.firstTipShots, 0.0)
        var now = 0.0
        val limit = AutoTiming.countFlipDelaySec + t.config.visionLookMaxBlockSec + 0.2
        while (now < limit) {
            t.onVisionLook(now)
            t.onTagObservation(startUpTag, (up + down) / 2, now)
            t.update(now)
            now += 0.05
        }
        assertEquals(CellRole.START_DOWN, t.upRole)
        assertEquals(HiveTracker.Source.COUNT, t.source)
    }

    @Test
    fun countNeverFlipsWhileVisionIsLookingAtOurHive() {
        val t = autoHiveTracker(Alliance.RED)
        t.fire(AutoTiming.firstTipShots, 0.0)
        // Mid-TIP: tags in view but between heights, so no votes, only looks.
        var now = 0.0
        while (now < 3.0) {
            t.onVisionLook(now)
            t.onTagObservation(startUpTag, (up + down) / 2, now)
            t.update(now)
            now += 0.05
        }
        assertEquals(CellRole.START_UP, t.upRole)
        // The TIP completes: vision sees our START_UP CELL down and flips it.
        t.see(down, 10, now)
        assertEquals(CellRole.START_DOWN, t.upRole)
        assertEquals(HiveTracker.Source.VISION, t.source)
    }

    @Test
    fun withoutVisionTheCountStillFlipsAfterTheDelay() {
        val t = autoHiveTracker(Alliance.RED)
        t.fire(AutoTiming.firstTipShots, 0.0)
        t.update(AutoTiming.countFlipDelaySec + 0.01)
        assertEquals(CellRole.START_DOWN, t.upRole)
        assertEquals(HiveTracker.Source.COUNT, t.source)
    }

    @Test
    fun visionThatStoppedLookingLetsTheCountFlip() {
        val t = autoHiveTracker(Alliance.RED)
        t.onVisionLook(0.0)
        t.fire(AutoTiming.firstTipShots, 0.0)
        val later = t.config.visionFreshSec + AutoTiming.countFlipDelaySec + 0.1
        t.update(later)
        assertEquals(CellRole.START_DOWN, t.upRole)
    }

    @Test
    fun teleopKeepsManualOverVisionOverCounting() {
        val t = HiveTracker(Alliance.RED) // teleop config
        t.fire(t.config.firstTipShots, 0.0)
        t.update(30.0)
        assertEquals(CellRole.START_UP, t.upRole) // counting alone never flips in teleop
        var now = t.see(up, 10, 10.0)
        assertEquals(0, t.tipDenials) // re-targeting is an AUTO behavior
        assertTrue(t.tipSuspected)
        t.manualToggle(now)
        assertEquals(CellRole.START_DOWN, t.upRole)
        now = t.see(up, 10, now + 0.1) // vision disagrees with the driver: the driver wins
        assertEquals(CellRole.START_DOWN, t.upRole)
        assertTrue(t.conflict)
    }
}
