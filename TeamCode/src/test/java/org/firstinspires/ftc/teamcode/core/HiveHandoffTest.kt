package org.firstinspires.ftc.teamcode.core

import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Before
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder
import java.io.File

class HiveHandoffTest {
    @get:Rule
    val tmp = TemporaryFolder()

    @Before
    fun setUp() {
        Globals.hiveFile = File(tmp.root, "hive.json")
        Globals.forgetInMemory()
    }

    @After
    fun tearDown() {
        Globals.forgetInMemory()
        Globals.hiveFile = File(RobotFiles.HIVE)
    }

    @Test
    fun hiveStateSurvivesAppRestart() {
        Globals.saveHiveState(startCellUp = false, flips = 1, nowMs = 1_000L)
        Globals.forgetInMemory()
        val s = Globals.restoreHiveState(maxAgeMs = 60_000L, nowMs = 2_000L)!!
        assertEquals(false, s.startCellUp)
        assertEquals(1, s.flips)
    }

    @Test
    fun staleOrMissingHiveStateIsIgnored() {
        assertNull(Globals.restoreHiveState(60_000L, nowMs = 0L))
        Globals.saveHiveState(true, 0, nowMs = 1_000L)
        assertNull(Globals.restoreHiveState(maxAgeMs = 500L, nowMs = 2_000L))
    }
}
