package org.firstinspires.ftc.teamcode.opmode.tune

import org.firstinspires.ftc.teamcode.core.HardwareNames
import org.firstinspires.ftc.teamcode.core.Tunables
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.TunerKeys
import org.firstinspires.ftc.teamcode.subsystem.FlywheelMath
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.File

class TunerKeysTest {
    private val mainRoot: File =
        listOf("src/main/java", "TeamCode/src/main/java").map(::File).first { it.isDirectory }
    private val teamcode = File(mainRoot, "org/firstinspires/ftc/teamcode")

    /**
     * Every key registered by any code. Initializes every object in a file that calls
     * `Tunables.register`, then reads [Tunables.everRegisteredKeys], which survives the
     * `Tunables.clear()` other tests call (object init blocks run once per JVM).
     */
    private fun registeredKeys(): Set<String> {
        val objectDecl = Regex("""^(?:@\w+\s+)*object\s+(\w+)""", RegexOption.MULTILINE)
        teamcode.walk().filter { it.extension == "kt" }.forEach { f ->
            val text = f.readText()
            if (!text.contains("Tunables.register(") || f.name == "Tunables.kt") return@forEach
            val pkg = Regex("""^package\s+([\w.]+)""", RegexOption.MULTILINE).find(text)!!.groupValues[1]
            for (m in objectDecl.findAll(text)) {
                Class.forName("$pkg.${m.groupValues[1]}", true, javaClass.classLoader)
                    .getDeclaredField("INSTANCE").get(null)
            }
        }
        return Tunables.everRegisteredKeys()
    }

    @Test
    fun everyCatalogKeyIsRegistered() {
        val registered = registeredKeys()
        assertTrue("found no registrations, the object scan is broken", registered.size > 100)
        val missing = TunerKeys.ALL.filter { it !in registered }
        assertTrue("catalog keys no code registers: $missing", missing.isEmpty())
    }

    @Test
    fun everyLookupResolvesToACatalogKey() {
        val all = TunerKeys.ALL.toSet()
        for (slots in TunerKeys.SERVO_SLOTS.values) for (slot in slots) assertTrue(slot.key, slot.key in all)
        for (t in TunerKeys.TimingTarget.entries) assertTrue(t.key, t.key in all)
        assertTrue(TunerKeys.TURRET_DEGREE_KEYS.all { it in all })
        val motors = listOf(
            HardwareNames.Drive.FRONT_LEFT, HardwareNames.Drive.FRONT_RIGHT, HardwareNames.Drive.BACK_LEFT,
            HardwareNames.Drive.BACK_RIGHT, HardwareNames.Intake.MOTOR, HardwareNames.Shooter.LEFT_MOTOR,
            HardwareNames.Shooter.RIGHT_MOTOR,
        )
        for (m in motors) assertTrue(m, TunerKeys.motorReversedKey(m) in all)
        assertNull(TunerKeys.motorReversedKey(HardwareNames.Spare.MOTOR))
        val enc = TunerKeys.encoderKeys(HardwareNames.Turret.ENCODER)!!
        assertTrue(listOf(enc.inverted, enc.maxVoltage, enc.zeroDeg).all { it in all })
    }

    /**
     * Tuners never spell a key: no literal `"a.b"` key and no `"$prefix.name"` template in any
     * tuner source, so every write goes through the catalog.
     */
    @Test
    fun tunersWriteOnlyCatalogKeys() {
        val dirs = listOf(File(teamcode, "opmode/tune"), File(teamcode, "pedroPathing/tuning"))
        val literalKey = Regex(""""[a-z]\w*\.[a-z]\w*"""")
        val templateKey = Regex(""""\$\{?[\w.()]+}?\.\w+"""")
        val allowed = setOf("\"tuning.json\"")
        val offenders = ArrayList<String>()
        for (dir in dirs) {
            dir.walk().filter { it.extension == "kt" && it.name != "TunerKeys.kt" }.forEach { f ->
                f.readLines().forEachIndexed { i, line ->
                    val code = line.substringBefore("//")
                    if (code.trimStart().startsWith("*")) return@forEachIndexed
                    val hits = literalKey.findAll(code).map { it.value }.filter { it !in allowed } +
                        templateKey.findAll(code).map { it.value }
                    for (h in hits) offenders.add("${f.name}:${i + 1} $h")
                }
            }
        }
        assertTrue("tuner keys outside TunerKeys:\n" + offenders.joinToString("\n"), offenders.isEmpty())
    }

    @Test
    fun flywheelGainsConvertToPerFlywheelRpm() {
        // A wheel that reaches 4000 flywheel rpm at full power: kV per TPS is 1 / TPS(4000).
        val kVPerTps = 1.0 / FlywheelMath.ticksPerSecFromRpm(4000.0)
        assertEquals(1.0 / 4000.0, TunerKeys.perTpsToPerFlywheelRpm(kVPerTps), 1e-12)
    }

    @Test
    fun secondsConvertToMilliseconds() {
        assertEquals(300.0, TunerKeys.secToMs(0.3), 1e-9)
    }
}
