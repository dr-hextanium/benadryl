package org.firstinspires.ftc.teamcode.field

import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.subsystem.CameraMount
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.cos
import kotlin.math.sin

class HiveTagClassifierTest {
    private val mount = CameraMount(5.41, 0.0, 8.59, 55.0)
    private val tol = 4.0

    /** Measured height of a field point seen from a robot pose, through camera space and back. */
    private fun measuredHeight(robotX: Double, robotY: Double, headingRad: Double, p: Vec3, m: CameraMount = mount): Double {
        val dx = p.x - robotX
        val dy = p.y - robotY
        val forward = dx * cos(headingRad) + dy * sin(headingRad)
        val left = -dx * sin(headingRad) + dy * cos(headingRad)
        val cam = DoubleArray(3)
        m.toCamera(forward, left, p.z, cam)
        assertTrue("tag must be in front of the lens", cam[2] > 0.0)
        return mount.robotUp(cam[0], cam[1], cam[2])
    }

    /** Tag point rotated [deg] about the HIVE pivot axis (x-parallel, y = 72, z = 43.95). */
    private fun aboutPivot(p: Vec3, deg: Double): Vec3 {
        val a = Math.toRadians(deg)
        val y = p.y - FieldMap.PIVOT_Y
        val z = p.z - FieldMap.PIVOT_Z
        return Vec3(p.x, FieldMap.PIVOT_Y + y * cos(a) - z * sin(a), FieldMap.PIVOT_Z + y * sin(a) + z * cos(a))
    }

    @Test fun upAndDownTagsClassifyFromCameraSpaceRoundTrip() {
        val tag = FieldMap.tag(35)!!
        // Red robot on the audience side facing +y, looking up at its START_UP CELL.
        val zUp = measuredHeight(59.0, 20.0, Math.toRadians(90.0), tag.up)
        assertEquals(FieldMap.TAG_Z_UP, zUp, 1e-6)
        assertEquals(TagState.UP, HiveTagClassifier.classify(zUp, tol))
        val zDown = measuredHeight(59.0, 20.0, Math.toRadians(90.0), tag.down)
        assertEquals(TagState.DOWN, HiveTagClassifier.classify(zDown, tol))
    }

    @Test fun pitchErrorOfTwoDegreesStillClassifies() {
        val tag = FieldMap.tag(35)!!
        val truth = CameraMount(5.41, 0.0, 8.59, 57.0) // real camera 2 deg steeper than configured
        val z = measuredHeight(59.0, 20.0, Math.toRadians(90.0), tag.up, truth)
        assertEquals(TagState.UP, HiveTagClassifier.classify(z, tol))
    }

    @Test fun midTipHeightIsRejected() {
        val tag = FieldMap.tag(35)!!
        val mid = aboutPivot(tag.up, 30.0) // half way through the 60 deg TIP
        val z = measuredHeight(59.0, 20.0, Math.toRadians(90.0), mid)
        assertEquals(TagState.UNKNOWN, HiveTagClassifier.classify(z, tol))
        assertEquals(TagState.UNKNOWN, HiveTagClassifier.classify(Double.NaN, tol))
        assertEquals(TagState.UNKNOWN, HiveTagClassifier.classify(10.0, tol))
    }

    @Test fun downPoseIsTheUpPoseRotatedAboutThePivot() {
        // Sanity check of the geometry the classifier relies on (GAME.md 3.6).
        val tag = FieldMap.tag(35)!!
        val rotated = aboutPivot(tag.up, 60.0)
        assertEquals(tag.down.z, rotated.z, 0.1)
    }

    @Test fun confidenceFallsWithHeightErrorAndRange() {
        val near = HiveTagClassifier.confidence(FieldMap.TAG_Z_UP, 40.0, tol, 120.0)
        assertEquals(1.0, near, 1e-9)
        assertTrue(HiveTagClassifier.confidence(FieldMap.TAG_Z_UP + 2.0, 40.0, tol, 120.0) < near)
        assertTrue(HiveTagClassifier.confidence(FieldMap.TAG_Z_UP, 100.0, tol, 120.0) < near)
        assertEquals(0.0, HiveTagClassifier.confidence(FieldMap.TAG_Z_UP, 130.0, tol, 120.0), 1e-9)
        assertEquals(0.0, HiveTagClassifier.confidence(Double.NaN, 40.0, tol, 120.0), 1e-9)
    }

    @Test fun allMappedTagsUpNeedsEveryHiveTagUp() {
        val ids = intArrayOf(35, 36, 3)
        val z = doubleArrayOf(FieldMap.TAG_Z_UP, FieldMap.TAG_Z_UP + 1.0, 5.0)
        assertTrue(HiveTagClassifier.allMappedTagsUp(ids, z, 3, tol)) // id 3 is not in the map: ignored
        z[1] = FieldMap.TAG_Z_DOWN
        assertFalse(HiveTagClassifier.allMappedTagsUp(ids, z, 3, tol))
        z[1] = 42.0 // mid-tip
        assertFalse(HiveTagClassifier.allMappedTagsUp(ids, z, 3, tol))
        assertFalse(HiveTagClassifier.allMappedTagsUp(intArrayOf(3), doubleArrayOf(5.0), 1, tol))
        assertFalse(HiveTagClassifier.allMappedTagsUp(ids, z, 0, tol))
    }

    // ---- vote filter ----

    private val upIds = intArrayOf(34, 35, 36, 37) // red START_UP sticker
    private val downIds = intArrayOf(30, 31, 32, 33) // red START_DOWN sticker
    private val ranges = DoubleArray(8) { 40.0 }

    private fun frame(ids: IntArray, z: Double) = DoubleArray(ids.size) { z }

    @Test fun oneFrameOfFourTagsIsNotFourVotes() {
        val f = HiveVoteFilter(Alliance.RED)
        val t = HiveTracker(Alliance.RED)
        assertEquals(0, f.onFrame(upIds, frame(upIds, FieldMap.TAG_Z_UP), ranges, 4, 0.0, t))
        assertEquals(TagState.UP, f.state(CellRole.START_UP))
    }

    @Test fun votesNeedSeveralFramesOverTime() {
        val f = HiveVoteFilter(Alliance.RED)
        var now = 0.0
        val sent = IntArray(6)
        for (i in 0 until 6) {
            sent[i] = f.onFrame(upIds, frame(upIds, FieldMap.TAG_Z_UP), ranges, 4, now, null)
            now += 0.05
        }
        // Frame 3 is at 0.10 s (< 0.15 s span); frame 4 at 0.15 s is the first vote.
        assertEquals(listOf(0, 0, 0, 1, 1, 1), sent.toList())
    }

    @Test fun sameFrameTwiceAddsNothing() {
        val f = HiveVoteFilter(Alliance.RED)
        for (i in 0 until 3) f.onFrame(upIds, frame(upIds, FieldMap.TAG_Z_UP), ranges, 4, 0.0, null)
        f.onFrame(upIds, frame(upIds, FieldMap.TAG_Z_UP), ranges, 4, 0.2, null)
        assertEquals(0, f.votesSent)
    }

    @Test fun gapOrStateChangeRestartsTheStreak() {
        val f = HiveVoteFilter(Alliance.RED)
        f.onFrame(upIds, frame(upIds, FieldMap.TAG_Z_UP), ranges, 4, 0.0, null)
        f.onFrame(upIds, frame(upIds, FieldMap.TAG_Z_UP), ranges, 4, 0.05, null)
        f.onFrame(upIds, frame(upIds, FieldMap.TAG_Z_DOWN), ranges, 4, 0.10, null) // flip-flop
        f.onFrame(upIds, frame(upIds, FieldMap.TAG_Z_DOWN), ranges, 4, 0.15, null)
        assertEquals(0, f.votesSent)
        f.onFrame(upIds, frame(upIds, FieldMap.TAG_Z_DOWN), ranges, 4, 0.9, null) // 0.75 s gap
        f.onFrame(upIds, frame(upIds, FieldMap.TAG_Z_DOWN), ranges, 4, 0.95, null)
        f.onFrame(upIds, frame(upIds, FieldMap.TAG_Z_DOWN), ranges, 4, 1.0, null)
        assertEquals(0, f.votesSent)
    }

    @Test fun lowConfidenceFramesDoNotVote() {
        val f = HiveVoteFilter(Alliance.RED)
        val far = DoubleArray(8) { 118.0 }
        var now = 0.0
        repeat(10) {
            f.onFrame(upIds, frame(upIds, FieldMap.TAG_Z_UP), far, 4, now, null)
            now += 0.05
        }
        assertEquals(0, f.votesSent)
    }

    @Test fun medianIgnoresOneBadTagButDisagreementCostsConfidence() {
        val f = HiveVoteFilter(Alliance.RED)
        val z = doubleArrayOf(FieldMap.TAG_Z_UP, FieldMap.TAG_Z_UP + 0.5, 20.0, FieldMap.TAG_Z_UP - 0.5)
        f.onFrame(upIds, z, ranges, 4, 0.0, null)
        assertEquals(TagState.UP, f.state(CellRole.START_UP))
        // Median 49.3 in: margin 0.875, 3 of 4 tags agree.
        assertEquals(0.875 * 0.75, f.confidence(CellRole.START_UP), 1e-9)
    }

    @Test fun opponentTagsNeverVote() {
        val f = HiveVoteFilter(Alliance.RED)
        val blue = intArrayOf(42, 43, 44, 45)
        var now = 0.0
        repeat(10) {
            f.onFrame(blue, frame(blue, FieldMap.TAG_Z_UP), ranges, 4, now, null)
            now += 0.05
        }
        assertEquals(0, f.votesSent)
    }

    /** Debounced vision TIP: the tracker flips, the detector fires once, a manual toggle does not fire. */
    @Test fun visionTipFlipsTrackerAndFiresOnce() {
        val f = HiveVoteFilter(Alliance.RED)
        val t = HiveTracker(Alliance.RED)
        val tip = HiveTipDetector()
        tip.rebase(t)
        var now = 0.0
        var fired = 0
        // After a TIP our START_UP CELL is down: its tags read DOWN height, START_DOWN tags read UP.
        repeat(20) {
            f.onFrame(upIds, frame(upIds, FieldMap.TAG_Z_DOWN), ranges, 4, now, t)
            f.onFrame(downIds, frame(downIds, FieldMap.TAG_Z_UP), ranges, 4, now, t)
            if (tip.update(t)) fired++
            now += 0.05
        }
        assertEquals(CellRole.START_DOWN, t.upRole)
        assertEquals(HiveTracker.Source.VISION, t.source)
        assertEquals(1, fired)

        t.manualToggle(now)
        assertFalse(tip.update(t))
    }

    @Test fun manualToggleStillWinsOverStaleVision() {
        val f = HiveVoteFilter(Alliance.RED)
        val t = HiveTracker(Alliance.RED)
        var now = 0.0
        repeat(12) {
            f.onFrame(upIds, frame(upIds, FieldMap.TAG_Z_UP), ranges, 4, now, t)
            now += 0.05
        }
        assertEquals(CellRole.START_UP, t.upRole)
        t.manualToggle(now)
        // Vision keeps saying the same thing it said at the press: the driver's choice holds.
        repeat(12) {
            f.onFrame(upIds, frame(upIds, FieldMap.TAG_Z_UP), ranges, 4, now, t)
            now += 0.05
        }
        assertEquals(CellRole.START_DOWN, t.upRole)
        assertTrue(t.conflict)
    }

    @Test fun restoreDoesNotFire() {
        val t = HiveTracker(Alliance.RED)
        val tip = HiveTipDetector()
        tip.rebase(t)
        t.restore(CellRole.START_DOWN, 1)
        tip.rebase(t)
        assertFalse(tip.update(t))
    }
}
