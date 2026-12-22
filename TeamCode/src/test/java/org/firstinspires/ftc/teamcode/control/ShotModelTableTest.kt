package org.firstinspires.ftc.teamcode.control

import org.firstinspires.ftc.teamcode.subsystem.ShooterConfig
import org.firstinspires.ftc.teamcode.subsystem.ShotPreset
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Assume.assumeFalse
import org.junit.Assume.assumeTrue
import org.junit.Test
import java.io.File

/**
 * The checked-in [ShotModelTable] is the default model's cache, loads fast, and the robot model
 * never solves on the calling thread.
 *
 * Regenerate after changing a `shot.*` geometry default or the solver:
 * `./gradlew :TeamCode:testDebugUnitTest --tests '*ShotModelTableTest*' -PregenShotTable=true`
 */
class ShotModelTableTest {
    private val regenerating = System.getProperty("regenShotTable") == "true"
    private val n = ShotModel.ROWS * ShotModel.COLS

    @Test fun regenerate() {
        assumeTrue(regenerating)
        val m = ShotModel()
        val lo = DoubleArray(n)
        val hi = DoubleArray(n)
        m.solveCache(lo, hi)
        val geometry = with(m) {
            "launchAngleDeg $launchAngleDeg, exitHeightIn $exitHeightIn, ballRadiusIn $ballRadiusIn, dragPerIn $dragPerIn, " +
                "openingBottomIn $openingBottomIn, openingHeightIn $openingHeightIn, openingWidthIn $openingWidthIn, " +
                "openingTiltDeg $openingTiltDeg, cellDepthIn $cellDepthIn, edgeMarginIn $edgeMarginIn, wallRestitution $wallRestitution"
        }
        val file = File("src/main/java/org/firstinspires/ftc/teamcode/control/ShotModelTable.kt")
        assertTrue("run from the TeamCode module: ${file.absolutePath}", file.parentFile.isDirectory)
        file.writeText(PrecomputedShotTable.source(m.geometryHash(), geometry, lo, hi))
        println("wrote ${file.absolutePath}")
    }

    @Test fun checkedInTableMatchesTheModel() {
        assumeFalse(regenerating)
        val m = ShotModel()
        val regen = "regenerate: ./gradlew :TeamCode:testDebugUnitTest --tests '*ShotModelTableTest*' -PregenShotTable=true"
        assertEquals("shot table hash: $regen", m.geometryHash(), ShotModelTable.HASH)
        val table = PrecomputedShotTable.data
        assertNotNull("shot table empty or malformed: $regen", table)
        val lo = DoubleArray(n)
        val hi = DoubleArray(n)
        m.solveCache(lo, hi)
        for (i in 0 until n) {
            assertEquals("lo[$i]: $regen", lo[i], table!!.lo[i], 0.0)
            assertEquals("hi[$i]: $regen", hi[i], table.hi[i], 0.0)
        }
    }

    @Test fun loadAndLookupTakeUnder20ms() {
        assumeFalse(regenerating)
        var best = Long.MAX_VALUE
        repeat(3) {
            val t0 = System.nanoTime()
            assertNotNull(PrecomputedShotTable.parse(ShotModelTable.ROWS))
            val m = ShotModel()
            assertTrue("default geometry loads the table", m.startNonBlocking())
            assertTrue(m.isReady)
            assertTrue(m.flywheelRpm(60.0, 20.0).isFinite())
            m.isLegal(90.0, 35.0)
            m.minRangeIn
            best = minOf(best, System.nanoTime() - t0)
        }
        println("shot table load + lookup: ${best / 1e6} ms (best of 3)")
        assertTrue("load + lookup took ${best / 1e6} ms", best < 20_000_000L)
    }

    @Test fun loadedTableAnswersLikeTheSolver() {
        assumeFalse(regenerating)
        val loaded = ShotModel().also { it.startNonBlocking() }
        val solved = ShotModel()
        for (d in doubleArrayOf(40.0, 61.0, 89.5, 130.0)) {
            for (a in doubleArrayOf(0.0, 12.5, 40.0)) {
                assertEquals(solved.flywheelRpm(d, a), loaded.flywheelRpm(d, a), 0.0)
                assertEquals(solved.isLegal(d, a), loaded.isLegal(d, a))
            }
        }
        assertEquals(solved.minRangeIn, loaded.minRangeIn, 0.0)
    }

    @Test fun changedGeometryBuildsInTheBackgroundAndReadsOutOfRangeMeanwhile() {
        val m = ShotModel()
        m.openingBottomIn = 54.0 // not the table's geometry
        m.holdBackgroundBuild = true
        try {
            assertFalse(m.startNonBlocking())
            val t0 = System.nanoTime()
            val rpm = m.flywheelRpm(60.0)
            val legal = m.isLegal(60.0)
            val min = m.minRangeIn
            assertTrue("query solved on the calling thread? ${(System.nanoTime() - t0) / 1e6} ms", System.nanoTime() - t0 < 5_000_000L)
            assertTrue(rpm.isNaN())
            assertFalse(legal)
            assertTrue(min.isNaN())
            assertFalse(m.isReady)
            // Presets fall back to fixed speeds, not the 3800 rpm cap.
            assertEquals(ShooterConfig.DEFAULT_NEAR_RPM, ShooterConfig.presetRpm(ShotPreset.NEAR, m), 0.0)
            assertEquals(ShooterConfig.DEFAULT_FAR_RPM, ShooterConfig.presetRpm(ShotPreset.FAR, m), 0.0)
        } finally {
            m.holdBackgroundBuild = false
        }
        assertTrue(m.awaitReady(60_000))
        val reference = ShotModel().also { it.openingBottomIn = 54.0 }
        assertEquals(reference.flywheelRpm(60.0), m.flywheelRpm(60.0), 0.0)
        assertEquals(reference.minRangeIn, m.minRangeIn, 0.0)
    }

    @Test fun geometryChangeAfterLoadRebuildsInTheBackgroundAndChangingBackReloads() {
        val m = ShotModel()
        assertTrue(m.startNonBlocking())
        m.holdBackgroundBuild = true
        m.openingBottomIn = 54.0
        assertFalse(m.isReady)
        assertTrue(m.flywheelRpm(60.0).isNaN())
        m.openingBottomIn = ShotModel().openingBottomIn
        assertTrue("back to the table geometry: loaded again at once", m.isReady)
        m.holdBackgroundBuild = false
    }

    @Test fun defaultPresetFallbacksMatchTheDefaultModel() {
        val m = ShotModel()
        assertEquals(ShooterConfig.presetRpm(ShotPreset.NEAR, m), ShooterConfig.DEFAULT_NEAR_RPM, 15.0)
        assertEquals(ShooterConfig.presetRpm(ShotPreset.FAR, m), ShooterConfig.DEFAULT_FAR_RPM, 15.0)
    }
}
