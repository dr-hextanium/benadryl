package org.firstinspires.ftc.teamcode.auto

import org.firstinspires.ftc.teamcode.auto.builder.StepTimes
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.field.CellRole
import org.firstinspires.ftc.teamcode.field.FieldMap
import org.firstinspires.ftc.teamcode.field.FieldPose
import org.firstinspires.ftc.teamcode.testfakes.FakeTimeSource
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI

class AutoHiveTest {
    @Test
    fun dryFeedEndsAfterTheGateIsOpenWithNoShot() {
        val w = DryFeedWatch()
        w.reset(0.0)
        w.update(0.5, gateOpen = false, shotCounted = false, limitSec = 0.8) // closed time does not count
        w.update(1.0, gateOpen = true, shotCounted = false, limitSec = 0.8)
        w.update(1.5, gateOpen = true, shotCounted = true, limitSec = 0.8) // a shot resets it
        w.update(2.0, gateOpen = true, shotCounted = false, limitSec = 0.8)
        assertEquals(false, w.dry)
        w.update(2.4, gateOpen = true, shotCounted = false, limitSec = 0.8)
        assertEquals(true, w.dry)
    }

    @Test
    fun autoTrackerFlipsOnCountWithoutVision() {
        val t = autoHiveTracker(Alliance.RED)
        repeat(AutoTiming.firstTipShots) { t.onShotLanded(0.0) }
        t.update(AutoTiming.countFlipDelaySec - 0.01)
        assertEquals(CellRole.START_UP, t.upRole)
        t.update(AutoTiming.countFlipDelaySec + 0.01)
        assertEquals(CellRole.START_DOWN, t.upRole)
    }

    @Test
    fun shotsAreCappedAtWhatTheCellNeedsToTip() {
        val t = autoHiveTracker(Alliance.RED)
        // First TIP: every preload is fired (AutoTiming.firstTipShots = 4), not just the 3 that tip it.
        assertEquals(4, shotsToFire(4, t))
        assertEquals(2, shotsToFire(2, t))
        t.onShotLanded(0.0)
        assertEquals(3, shotsToFire(4, t))
        repeat(3) { t.onShotLanded(0.0) }
        assertEquals(0, shotsToFire(4, t)) // TIP expected: never feed a tipping CELL
        t.update(10.0) // count flip
        assertEquals(4, shotsToFire(4, t)) // empty CELL needs 8
    }

    @Test
    fun collectIsSkippedWhileAnythingMayBeOnBoard() {
        val h = HeldEstimate()
        val g1 = h.collectGate("Collect")
        g1.initialize()
        assertEquals("Collect skipped: may still hold 4 POLLEN (G407)", g1.abortReason)
        h.afterCollect(g1)
        h.afterShoot(counted = 3, ranDry = false)
        assertEquals(1, h.count)
        h.afterShoot(counted = 0, ranDry = true) // gate open, nothing came: empty
        val g2 = h.collectGate("Collect")
        g2.initialize()
        assertEquals(null, g2.abortReason)
        h.afterCollect(g2)
        assertEquals(4, h.count) // a collect is assumed to fill the robot
    }

    private val startUpTag = FieldMap.tagsFor(Alliance.RED, CellRole.START_UP).first().id

    @Test
    fun confirmTipEndsOnAVisionDenialAndSaysSo() {
        val clock = FakeTimeSource()
        val t = autoHiveTracker(Alliance.RED)
        repeat(AutoTiming.firstTipShots) { t.onShotLanded(0.0) }
        val log = ArrayList<String>()
        val confirm = ConfirmTip(t, clock, { log += it }, "Tip")
        confirm.initialize()
        var ticks = 0
        while (!confirm.isFinished && ticks < 500) {
            clock.advance(0.05)
            t.onVisionLook(clock.now)
            t.onTagObservation(startUpTag, FieldMap.TAG_Z_UP, clock.now) // still UP: no TIP
            confirm.execute()
            ticks++
        }
        assertTrue(confirm.isFinished)
        assertEquals(CellRole.START_UP, t.upRole)
        assertTrue(log.last(), "still up" in log.last())
        assertTrue(clock.now < AutoTiming.tipSettleSec + 0.5)
    }

    @Test
    fun confirmTipWaitsLongerWhileVisionWatchesATipInProgress() {
        val clock = FakeTimeSource()
        val t = autoHiveTracker(Alliance.RED)
        repeat(AutoTiming.firstTipShots) { t.onShotLanded(0.0) }
        val confirm = ConfirmTip(t, clock, {}, "Tip")
        confirm.initialize()
        while (clock.now < StepTimes.tipConfirmSec + 0.2) {
            clock.advance(0.05)
            t.onVisionLook(clock.now) // tags in view, mid-TIP heights: no votes
            confirm.execute()
        }
        assertFalse(confirm.isFinished) // past tipConfirmSec, but vision is still watching
        while (clock.now < AutoTiming.tipConfirmVisionMaxSec(t.config) + 0.1) {
            clock.advance(0.05)
            t.onVisionLook(clock.now)
            confirm.execute()
        }
        assertTrue(confirm.isFinished)
    }

    @Test
    fun confirmTipOutlastsTheSettleTimeAndAVoteWindow() {
        val config = autoHiveTracker(Alliance.RED).config
        // A denial needs votes stamped after tipSettleSec, gathered over a vote window.
        assertTrue(AutoTiming.tipConfirmVisionMaxSec(config) >= config.tipSettleSec + config.voteWindowSec + 0.1)
        val saved = AutoTiming.tipSettleSec
        try {
            AutoTiming.tipSettleSec = 3.0 // derived, not hardcoded: a slower settle waits longer
            val slow = autoHiveTracker(Alliance.RED)
            assertTrue(AutoTiming.tipConfirmVisionMaxSec(slow.config) >= 3.0 + slow.config.voteWindowSec + 0.1)
            repeat(AutoTiming.firstTipShots) { slow.onShotLanded(0.0) }
            val clock = FakeTimeSource()
            val confirm = ConfirmTip(slow, clock, {}, "Tip")
            confirm.initialize()
            while (clock.now < 3.0 + slow.config.voteWindowSec) {
                clock.advance(0.05)
                slow.onVisionLook(clock.now)
                confirm.execute()
            }
            assertFalse("gave up before a denial could form", confirm.isFinished)
        } finally {
            AutoTiming.tipSettleSec = saved
        }
    }

    private class StillFollower : PathFollower {
        var px = 30.0
        override val poseValid = true
        override val x get() = px
        override val y = 30.0
        override val headingRad = PI / 2
        override val speedInPerSec = 20.0
        override val turnRateRadPerSec = 0.0
        override fun follow(path: PlannedPath, maxPower: Double) {}
        override fun stop() {}
        override fun setPose(pose: FieldPose) {}
    }

    @Test
    fun pathActivityIsTrueOnlyWhileADriveToFollowsItsPath() {
        val clock = FakeTimeSource()
        val activity = PathActivity()
        val f = StillFollower()
        val drive = DriveTo("go", f, AutoPlanner(Alliance.RED), { FieldPose(30.0, 40.0, PI / 2) }, { 1.0 }, clock, activity = activity)
        assertFalse(activity.active)
        drive.initialize()
        assertTrue(activity.active)
        clock.advance(0.02)
        drive.execute()
        assertTrue(activity.active)
        drive.end(true)
        assertFalse(activity.active)
        drive.end(true) // a second end never goes negative
        drive.initialize()
        assertTrue(activity.active)
        drive.end(false)
        assertFalse(activity.active)
    }

    @Test
    fun feedStopsWhenTheTrackedCellFlipsMidVolley() {
        val t = autoHiveTracker(Alliance.RED)
        val flipsAtStart = t.flips
        assertFalse(feedDone(counted = 1, target = 4, ranDry = false, flipsAtStart = flipsAtStart, tracker = t))
        // Vision sees the TIP during a re-target volley: the latched CELL is now down (G417).
        var now = 0.0
        repeat(10) {
            t.onTagObservation(startUpTag, FieldMap.TAG_Z_DOWN, now)
            now += 0.05
        }
        assertEquals(CellRole.START_DOWN, t.upRole)
        assertTrue(feedDone(counted = 1, target = 4, ranDry = false, flipsAtStart = flipsAtStart, tracker = t))
        assertTrue(feedDone(counted = 4, target = 4, ranDry = false, flipsAtStart = t.flips, tracker = t))
        assertTrue(feedDone(counted = 0, target = 4, ranDry = true, flipsAtStart = t.flips, tracker = t))
    }

    @Test
    fun pathActivityClearsWhenTheStepDeadlineCutsADriveShort() {
        val clock = FakeTimeSource()
        val activity = PathActivity()
        val drive = DriveTo("go", StillFollower(), AutoPlanner(Alliance.RED), { FieldPose(30.0, 40.0, PI / 2) }, { 1.0 }, clock, activity = activity)
        val step = TimedStep("s", { 0.1 }, listOf(drive, RunOnce {}), clock, {})
        step.initialize()
        assertTrue(activity.active)
        repeat(10) {
            clock.advance(0.02)
            step.execute()
        }
        assertTrue(step.isFinished)
        step.end(false)
        assertFalse(activity.active)
    }
}
