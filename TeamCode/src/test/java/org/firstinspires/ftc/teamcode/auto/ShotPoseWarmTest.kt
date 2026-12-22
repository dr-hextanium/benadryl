package org.firstinspires.ftc.teamcode.auto

import org.firstinspires.ftc.teamcode.control.ShotModel
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.field.CellRole
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit
import org.firstinspires.ftc.teamcode.control.ShotEnvelope as Shot

/**
 * AUTO warms both CELLs' shot poses in INIT or on the shot table build thread, and a shooting step
 * in the match only ever reads that cache: the grid search never runs on the loop thread.
 */
class ShotPoseWarmTest {
    private val savedDistance = AutoPaths.shotDistanceIn

    @After fun restore() {
        AutoPaths.shotDistanceIn = savedDistance
    }

    @Test fun warmSearchesBothCells() {
        val n = ShotEnvelope.warm()
        assertTrue(ShotEnvelope.isWarm(CellRole.START_UP))
        assertTrue(ShotEnvelope.isWarm(CellRole.START_DOWN))
        assertEquals(CellRole.values().count { ShotEnvelope.bestPose(Alliance.RED, it) != null }, n)
    }

    @Test fun warmPoseIsServedFromTheCacheForEitherAlliance() {
        assertTrue(ShotEnvelope.model.isReady)
        ShotEnvelope.warm()
        for (alliance in Alliance.values()) {
            for (role in CellRole.values()) {
                assertNotNull("$alliance $role has a shot pose", AutoTargets.shoot(alliance, role))
                val t0 = System.nanoTime()
                val pose = AutoTargets.shootCached(alliance, role)
                val ms = (System.nanoTime() - t0) / 1e6
                assertNotNull(pose)
                assertTrue("$alliance $role took $ms ms", ms < 5.0)
            }
        }
    }

    @Test fun matchLookupNeverSearches() {
        ShotEnvelope.clearForTest()
        assertNull(AutoTargets.shootCached(Alliance.BLUE, CellRole.START_DOWN)) // class init, untimed
        val t0 = System.nanoTime()
        assertNull("not warmed and no earlier pose: the step is skipped", AutoTargets.shootCached(Alliance.RED, CellRole.START_UP))
        assertTrue((System.nanoTime() - t0) / 1e6 < 5.0)
        assertFalse("no search ran", ShotEnvelope.isWarm(CellRole.START_UP))
    }

    @Test fun settingsChangedAfterWarmUseTheLastWarmedPoseWithoutSearching() {
        ShotEnvelope.clearForTest()
        ShotEnvelope.warm()
        val warmed = AutoTargets.shootCached(Alliance.RED, CellRole.START_UP)
        assertNotNull(warmed)
        AutoPaths.shotDistanceIn = savedDistance + 7.0 // new key, not searched
        val t0 = System.nanoTime()
        val fallback = AutoTargets.shootCached(Alliance.RED, CellRole.START_UP)
        assertTrue((System.nanoTime() - t0) / 1e6 < 5.0)
        assertSame(warmed, fallback)
        assertFalse(ShotEnvelope.isWarm(CellRole.START_UP))
    }

    @Test fun warmFromABuiltModelOffTheMainThreadFillsTheCache() {
        ShotEnvelope.clearForTest()
        val built = ShotModel().also { it.copyFrom(ShotEnvelope.model) }
        val done = CountDownLatch(1)
        Thread {
            ShotEnvelope.warmFrom(built)
            done.countDown()
        }.start()
        assertTrue(done.await(60, TimeUnit.SECONDS))
        assertTrue(ShotEnvelope.isWarm(CellRole.START_UP))
        assertTrue(ShotEnvelope.isWarm(CellRole.START_DOWN))
    }

    @Test fun autoRegistersTheBuildDoneHook() {
        ShotEnvelope.isWarm(CellRole.START_UP) // initialize the object
        assertNotNull(Shot.model.onBuildDone)
    }
}
