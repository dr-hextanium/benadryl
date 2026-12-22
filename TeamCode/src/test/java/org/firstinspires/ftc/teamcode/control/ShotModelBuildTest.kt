package org.firstinspires.ftc.teamcode.control

import org.firstinspires.ftc.teamcode.core.Robot
import org.firstinspires.ftc.teamcode.subsystem.ShooterConfig
import org.firstinspires.ftc.teamcode.subsystem.ShotPreset
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

/** The robot model's background build: one build per geometry, failures fall back, never crash. */
class ShotModelBuildTest {
    private fun changed() = ShotModel().also { it.openingBottomIn = 54.0 } // not the table's geometry

    private fun waitFor(timeoutMs: Long, cond: () -> Boolean): Boolean {
        val end = System.currentTimeMillis() + timeoutMs
        while (!cond()) {
            if (System.currentTimeMillis() > end) return false
            Thread.sleep(5)
        }
        return true
    }

    @Test fun firstInitStartsExactlyOneBuild() {
        val m = changed()
        m.holdBackgroundBuild = true
        try {
            assertFalse(m.startNonBlocking())
            assertEquals(1, m.buildsStarted)
            assertFalse(m.startNonBlocking())
            assertEquals("a running build for this geometry is reused", 1, m.buildsStarted)
        } finally {
            m.holdBackgroundBuild = false
        }
    }

    @Test fun finishedBuildIsKeptByTheNextInit() {
        val m = changed()
        m.startNonBlocking()
        assertTrue(waitFor(60_000) { m.buildFinished })
        // Next opmode INIT, before any query copied the rows: the finished build is used as is.
        assertTrue(m.startNonBlocking())
        assertEquals(1, m.buildsStarted)
        assertTrue(m.flywheelRpm(60.0).isFinite())
    }

    @Test fun adoptingTheTableAbandonsTheRunningBuild() {
        val m = changed()
        m.holdBackgroundBuild = true
        m.startNonBlocking()
        m.openingBottomIn = ShotModel().openingBottomIn
        assertTrue(m.isReady)
        m.holdBackgroundBuild = false
        assertTrue("old build stopped", waitFor(2_000) { !m.buildRunning })
        assertFalse(m.buildFinished)
    }

    @Test fun abandonedBuildIsRestartedByTheNextInit() {
        val m = changed()
        m.holdBackgroundBuild = true
        m.startNonBlocking()
        m.abandonBuild() // opmode stop
        m.holdBackgroundBuild = false
        assertTrue(waitFor(2_000) { !m.buildRunning })
        assertFalse(m.startNonBlocking())
        assertEquals(2, m.buildsStarted)
        assertTrue(m.awaitReady(60_000))
        assertTrue(m.flywheelRpm(60.0).isFinite())
    }

    @Test fun buildThatThrowsFallsBackAndWarnsInsteadOfCrashing() {
        val m = changed()
        m.failBuildForTest = true
        m.startNonBlocking()
        assertTrue(m.awaitReady(10_000))
        assertTrue(m.buildFailed)
        assertTrue(m.flywheelRpm(60.0).isNaN())
        assertFalse(m.isLegal(60.0))
        assertTrue(Robot.warnings.any { it.contains("shot table build failed") })
    }

    @Test fun nonFiniteGeometryIsUnbuildableNotARecursion() {
        val m = ShotModel()
        m.openingBottomIn = Double.NaN
        assertTrue(m.startNonBlocking())
        assertEquals(0, m.buildsStarted)
        assertTrue(m.buildFailed)
        assertTrue(m.flywheelRpm(60.0).isNaN())
        assertTrue(m.minRangeIn.isNaN())
        // Back to a finite geometry: the table loads again.
        m.openingBottomIn = ShotModel().openingBottomIn
        assertTrue(m.isReady)
        assertFalse(m.buildFailed)
        assertTrue(m.flywheelRpm(60.0).isFinite())
    }

    @Test fun nonFiniteGeometryStandaloneReadsNoWindow() {
        val m = ShotModel()
        m.launchAngleDeg = Double.POSITIVE_INFINITY
        assertTrue(m.flywheelRpm(60.0).isNaN())
        assertTrue(m.isReady)
    }

    @Test fun buildDoneHookRunsOnTheBuildThreadWithAFullyBuiltModel() {
        val m = changed()
        val done = java.util.concurrent.CountDownLatch(1)
        var thread = ""
        var rpm = Double.NaN
        m.onBuildDone = { built ->
            thread = Thread.currentThread().name
            rpm = built.flywheelRpm(60.0)
            done.countDown()
        }
        m.startNonBlocking()
        assertTrue(done.await(60, java.util.concurrent.TimeUnit.SECONDS))
        assertEquals("ShotModelBuild", thread)
        assertEquals(ShotModel().also { it.openingBottomIn = 54.0 }.flywheelRpm(60.0), rpm, 0.0)
    }

    @Test fun failedOrUnbuildableModelUsesTheFixedPresetsNotTheRpmCap() {
        val failed = changed()
        failed.failBuildForTest = true
        failed.startNonBlocking()
        assertTrue(failed.awaitReady(10_000))
        assertEquals(ShooterConfig.DEFAULT_NEAR_RPM, ShooterConfig.presetRpm(ShotPreset.NEAR, failed), 0.0)
        assertEquals(ShooterConfig.DEFAULT_FAR_RPM, ShooterConfig.presetRpm(ShotPreset.FAR, failed), 0.0)
        val nan = ShotModel().also { it.exitHeightIn = Double.NaN }
        nan.startNonBlocking()
        assertEquals(ShooterConfig.DEFAULT_NEAR_RPM, ShooterConfig.presetRpm(ShotPreset.NEAR, nan), 0.0)
    }
}
