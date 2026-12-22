package org.firstinspires.ftc.teamcode.core

import org.firstinspires.ftc.teamcode.opmode.tune.common.TuningStore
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

class TuningStoreDelegationTest {
    @get:Rule
    val tmp = TemporaryFolder()

    private lateinit var file: File

    object Config {
        @JvmField var kV = 0.5
    }

    @Before
    fun setUp() {
        Tunables.clear()
        file = File(tmp.root, "tuning.json")
        Tunables.file = file
        Config.kV = 0.5
    }

    @After
    fun tearDown() {
        Tunables.clear()
        Tunables.file = File(Tunables.DEFAULT_PATH)
    }

    @Test
    fun tunerSaveIsLiveAndReadableByTunables() {
        Tunables.register("shooter.kV", Config::kV)
        val result = TuningStore.putAll(mapOf("shooter.kV" to 0.7, "intake.reversed" to true))
        assertTrue(result.message, result.ok)
        assertEquals("applied to the registered property", 0.7, Config.kV, 0.0)
        Config.kV = 0.1
        Tunables.load()
        assertEquals(0.7, Config.kV, 0.0)
        assertEquals(true, TuningStore.getBoolean("intake.reversed"))
    }

    @Test
    fun writesMergeWithExistingKeys() {
        Tunables.save("drive.slowScale", 0.3)
        TuningStore.put("turret.fixedDeg", 5.0)
        assertEquals(0.3, TuningStore.getDouble("drive.slowScale")!!, 0.0)
        assertEquals(5.0, TuningStore.getDouble("turret.fixedDeg")!!, 0.0)
    }

    @Test
    fun corruptFileIsMovedAsideAndTheSaveSaysSoOnce() {
        file.writeText("{ not json")
        assertNull(TuningStore.load())
        val result = TuningStore.put("shooter.kV", 1.0)
        assertTrue(result.message, result.ok)
        assertTrue(result.message.contains("corrupt"))
        val moved = tmp.root.listFiles()!!.single { it.name.startsWith("tuning.corrupt-") }
        assertEquals("{ not json", moved.readText())
        assertEquals(1.0, TuningStore.getDouble("shooter.kV")!!, 0.0)
        val again = TuningStore.put("shooter.kV", 2.0)
        assertFalse(again.message.contains("corrupt"))
    }

    @Test
    fun badKeysAndValuesAreRejectedWithoutWriting() {
        assertFalse(TuningStore.put("nodot", 1.0).ok)
        assertFalse(TuningStore.put("shooter.kV", Double.NaN).ok)
        assertFalse(TuningStore.putAll(mapOf("shooter.kV" to "x")).ok)
        assertFalse(file.exists())
    }

    @Test
    fun snapshotDoesNotApplyValues() {
        Tunables.register("shooter.kV", Config::kV)
        file.writeText("{\"shooter.kV\": 0.9}")
        assertEquals(0.9, Tunables.snapshot()!!["shooter.kV"])
        assertEquals("live edits survive a tuner read", 0.5, Config.kV, 0.0)
    }
}
