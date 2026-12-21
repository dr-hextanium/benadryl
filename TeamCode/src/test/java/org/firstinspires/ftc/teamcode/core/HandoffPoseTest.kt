package org.firstinspires.ftc.teamcode.core

import com.pedropathing.math.Pose
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder
import java.io.File

class HandoffPoseTest {
    @get:Rule
    val tmp = TemporaryFolder()

    @Before
    fun setUp() {
        Globals.poseFile = File(tmp.root, "benadryl/pose.json")
        Globals.forgetInMemory()
    }

    @After
    fun tearDown() {
        Globals.forgetInMemory()
        Globals.poseFile = File(RobotFiles.POSE)
    }

    @Test
    fun savedPoseRestoresFromMemory() {
        assertTrue(Globals.saveHandoffPose(Pose(30.0, 40.0, 1.0), nowMs = 1_000L))
        val p = Globals.restoreHandoffPose(maxAgeMs = 60_000L, nowMs = 2_000L)!!
        assertEquals(30.0, p.x(), 0.0)
        assertEquals(1.0, p.heading(), 1e-12)
    }

    @Test
    fun savedPoseSurvivesAppRestartThroughFile() {
        Globals.saveHandoffPose(Pose(30.0, 40.0, 1.0), nowMs = 1_000L)
        Globals.forgetInMemory()
        val p = Globals.restoreHandoffPose(maxAgeMs = 60_000L, nowMs = 5_000L)!!
        assertEquals(40.0, p.y(), 0.0)
        assertEquals(1_000L, Globals.handoff!!.timeMs)
    }

    @Test
    fun originPlaceholderNaNAndOffFieldAreRejectedAndKeepTheGoodPose() {
        Globals.saveHandoffPose(Pose(30.0, 40.0, 1.0), nowMs = 1_000L)
        assertFalse(Globals.saveHandoffPose(Pose(0.0, 0.0, 0.0), nowMs = 2_000L))
        assertFalse(Globals.saveHandoffPose(Pose(Double.NaN, 1.0, 0.0), nowMs = 2_000L))
        assertFalse(Globals.saveHandoffPose(Pose(500.0, 10.0, 0.0), nowMs = 2_000L))
        Globals.forgetInMemory()
        assertEquals(30.0, Globals.restoreHandoffPose(60_000L, nowMs = 3_000L)!!.x(), 0.0)
    }

    @Test
    fun stalePoseIsNotRestored() {
        Globals.saveHandoffPose(Pose(30.0, 40.0, 1.0), nowMs = 1_000L)
        assertNull(Globals.restoreHandoffPose(maxAgeMs = 10_000L, nowMs = 20_000L))
    }

    @Test
    fun clearedOrCorruptFileRestoresNothing() {
        Globals.saveHandoffPose(Pose(30.0, 40.0, 1.0), nowMs = 1_000L)
        Globals.clearHandoffPose()
        assertNull(Globals.restoreHandoffPose(60_000L, nowMs = 2_000L))
        Globals.poseFile.writeText("garbage")
        assertNull(Globals.restoreHandoffPose(60_000L, nowMs = 2_000L))
    }

    @Test
    fun missingFileRestoresNothing() {
        assertNull(Globals.restoreHandoffPose(60_000L, nowMs = 2_000L))
    }
}
