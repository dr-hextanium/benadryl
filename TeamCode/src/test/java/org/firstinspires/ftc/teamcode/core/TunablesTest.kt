package org.firstinspires.ftc.teamcode.core

import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder
import java.io.File

class TunablesTest {
    @get:Rule
    val tmp = TemporaryFolder()

    private lateinit var file: File

    object Config {
        @JvmField var kV = 0.5
        @JvmField var ticks = 28
        @JvmField var reversed = false
    }

    @Before
    fun setUp() {
        Tunables.clear()
        file = File(tmp.root, "sub/dir/tuning.json")
        Tunables.file = file
        Config.kV = 0.5
        Config.ticks = 28
        Config.reversed = false
    }

    @After
    fun tearDown() {
        Tunables.clear()
        Tunables.file = File(Tunables.DEFAULT_PATH)
    }

    private fun registerAll() {
        Tunables.register("launcher.kV", Config::kV)
        Tunables.register("launcher.ticks", Config::ticks)
        Tunables.register("launcher.reversed", Config::reversed)
    }

    @Test
    fun missingFileKeepsDefaultsWithoutError() {
        registerAll()
        val report = Tunables.load()
        assertNull(report.error)
        assertEquals(0, report.applied)
        assertEquals(0.5, Config.kV, 0.0)
    }

    @Test
    fun loadAppliesTypedValues() {
        file.parentFile!!.mkdirs()
        file.writeText("""{"launcher.kV": 0.0012, "launcher.ticks": 537, "launcher.reversed": true, "other.x": 3}""")
        registerAll()
        val report = Tunables.load()
        assertNull(report.error)
        assertEquals(3, report.applied)
        assertEquals(4, report.stored)
        assertEquals(0.0012, Config.kV, 0.0)
        assertEquals(537, Config.ticks)
        assertTrue(Config.reversed)
    }

    @Test
    fun keyRegisteredAfterLoadStillGetsItsValue() {
        file.parentFile!!.mkdirs()
        file.writeText("""{"launcher.kV": 0.25}""")
        Tunables.load()
        assertEquals(0.5, Config.kV, 0.0)
        Tunables.register("launcher.kV", Config::kV)
        assertEquals(0.25, Config.kV, 0.0)
    }

    @Test
    fun wrongTypeIsRejectedAndDefaultKept() {
        file.parentFile!!.mkdirs()
        file.writeText("""{"launcher.kV": true, "launcher.ticks": 2.5}""")
        registerAll()
        val report = Tunables.load()
        assertEquals(listOf("launcher.kV", "launcher.ticks"), report.rejected.sorted())
        assertEquals(0.5, Config.kV, 0.0)
        assertEquals(28, Config.ticks)
    }

    private fun quarantined(): List<File> =
        file.parentFile!!.listFiles()!!.filter { it.name.startsWith("tuning.corrupt-") && it.name.endsWith(".json") }

    @Test
    fun corruptFileWithoutBackupIsQuarantinedAndStartsEmpty() {
        file.parentFile!!.mkdirs()
        file.writeText("{ not json")
        registerAll()
        val report = Tunables.load()
        assertNotNull(report.error)
        assertTrue(report.error!!.contains("starting empty"))
        assertEquals(0.5, Config.kV, 0.0)
        assertEquals(1, quarantined().size)
        assertEquals("{ not json", quarantined().single().readText())
        assertTrue("save is not blocked", Tunables.save("launcher.kV", 0.9))
        assertEquals(0.9, Tunables.snapshot()!!["launcher.kV"])
    }

    @Test
    fun blankFileIsQuarantinedOnSaveAndWarnsOnce() {
        file.parentFile!!.mkdirs()
        file.writeText("  \n\t ")
        registerAll()
        assertNull(Tunables.snapshot())
        assertTrue(Tunables.save("launcher.kV", 0.9))
        assertEquals("  \n\t ", quarantined().single().readText())
        val notice = Tunables.takeNotice()
        assertNotNull(notice)
        assertTrue(notice!!.contains(quarantined().single().name))
        assertNull("warned once", Tunables.takeNotice())
        assertNull(Tunables.load().error)
        assertEquals(0.9, Config.kV, 0.0)
    }

    @Test
    fun twoQuarantinesNeverCollide() {
        file.parentFile!!.mkdirs()
        file.writeText("bad1")
        Tunables.load()
        file.writeText("bad2")
        Tunables.load()
        assertEquals(setOf("bad1", "bad2"), quarantined().map { it.readText() }.toSet())
    }

    @Test
    fun saveKeepsBackupOfLastGoodFile() {
        registerAll()
        assertTrue(Tunables.save("launcher.kV", 0.9))
        assertTrue(Tunables.save("launcher.ticks", 537))
        val bak = File(file.path + ".bak")
        assertTrue(bak.exists())
        assertEquals(file.readText(), bak.readText())
        assertFalse(File(file.path + ".tmp").exists())
    }

    @Test
    fun corruptFileIsQuarantinedAndRestoredFromBackup() {
        registerAll()
        assertTrue(Tunables.save(mapOf("launcher.kV" to 0.75, "launcher.ticks" to 99)))
        file.writeText("")
        Config.kV = 0.5
        Config.ticks = 28
        val report = Tunables.load()
        assertNotNull(report.error)
        assertTrue(report.error!!.contains("restored"))
        assertEquals(0.75, Config.kV, 0.0)
        assertEquals(99, Config.ticks)
        assertEquals("", quarantined().single().readText())
        // The main file is restored from the backup, and saves work again.
        assertEquals(0.75, Tunables.snapshot()!!["launcher.kV"])
        assertTrue(Tunables.save("launcher.kV", 0.1))
        assertEquals(99.0, Tunables.snapshot()!!["launcher.ticks"])
    }

    @Test
    fun writeAtomicallyReplacesContentAndLeavesNoTemp() {
        val target = File(tmp.root, "a/b.json")
        assertTrue(RobotFiles.writeAtomically(target, "one"))
        assertTrue(RobotFiles.writeAtomically(target, "two"))
        assertEquals("two", target.readText())
        assertFalse(File(target.path + ".tmp").exists())
    }

    @Test
    fun saveMergesPreservesOtherKeysAndAppliesLive() {
        file.parentFile!!.mkdirs()
        file.writeText("""{"other.x": 3, "launcher.kV": 0.1}""")
        registerAll()
        Tunables.load()
        assertTrue(Tunables.save("launcher.kV", 0.75))
        assertTrue(Tunables.save("launcher.reversed", true))
        assertTrue(Tunables.save("launcher.ticks", 384))
        assertEquals(0.75, Config.kV, 0.0)
        assertTrue(Config.reversed)

        Tunables.clear()
        val parsed = FlatJson.parse(file.readText())
        assertEquals(3.0, parsed["other.x"])
        assertEquals(0.75, parsed["launcher.kV"])
        assertEquals(true, parsed["launcher.reversed"])
        assertEquals(384.0, parsed["launcher.ticks"])
        assertFalse(File(file.path + ".tmp").exists())
    }

    @Test
    fun saveCreatesParentDirectories() {
        assertTrue(Tunables.save("drive.kP", 0.05))
        assertTrue(file.exists())
        assertEquals(0.05, Tunables.stored("drive.kP"))
    }

    @Test
    fun saveRejectsNonFinite() {
        assertFalse(Tunables.save("drive.kP", Double.NaN))
        assertFalse(file.exists())
    }

    @Test
    fun saveAllWritesEveryRegisteredValue() {
        registerAll()
        Config.kV = 0.3
        assertTrue(Tunables.saveAll())
        val parsed = FlatJson.parse(file.readText())
        assertEquals(0.3, parsed["launcher.kV"])
        assertEquals(28.0, parsed["launcher.ticks"])
        assertEquals(false, parsed["launcher.reversed"])
    }

    @Test
    fun malformedKeysAreRejected() {
        assertThrows(IllegalArgumentException::class.java) { Tunables.register("kV", Config::kV) }
        assertThrows(IllegalArgumentException::class.java) { Tunables.save("launcher.", 1.0) }
        assertThrows(IllegalArgumentException::class.java) { Tunables.save("a b.c", 1.0) }
    }

    @Test
    fun flatJsonRoundTrips() {
        val values = linkedMapOf<String, Any>("a.b" to 1.5, "a.c" to -2.0, "z.flag" to false, "m.e" to 1.0e-7)
        assertEquals(values, FlatJson.parse(FlatJson.write(values)))
        assertEquals(emptyMap<String, Any>(), FlatJson.parse(" { } "))
        assertEquals(mapOf("a.b" to 1.0), FlatJson.parse("""{"a.b": 1, "a.n": null}"""))
    }

    @Test
    fun flatJsonRejectsNestingAndTrailingGarbage() {
        assertThrows(IllegalArgumentException::class.java) { FlatJson.parse("""{"a.b": {"c": 1}}""") }
        assertThrows(IllegalArgumentException::class.java) { FlatJson.parse("""{"a.b": 1} x""") }
        assertThrows(IllegalArgumentException::class.java) { FlatJson.parse("""{"a.b": 1""") }
    }
}
