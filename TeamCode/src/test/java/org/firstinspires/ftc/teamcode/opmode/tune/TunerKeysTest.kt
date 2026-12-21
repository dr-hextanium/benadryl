package org.firstinspires.ftc.teamcode.opmode.tune

import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.TunerKeys
import org.firstinspires.ftc.teamcode.subsystem.FlywheelMath
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.File

class TunerKeysTest {
    /**
     * Keys registered with a literal `Tunables.register("...")` under subsystem/. Read from source,
     * not from the live registry, because other tests call Tunables.clear() and object init blocks
     * run only once per JVM.
     */
    private fun registeredSubsystemKeys(): Set<String> {
        val root = listOf("src/main/java", "TeamCode/src/main/java").map(::File).first { it.isDirectory }
        val dir = File(root, "org/firstinspires/ftc/teamcode/subsystem")
        val pattern = Regex("""Tunables\.register\(\s*"([^"]+)"""")
        return dir.walk().filter { it.extension == "kt" }
            .flatMap { f -> pattern.findAll(f.readText()).map { it.groupValues[1] } }
            .toSet()
    }

    @Test
    fun everyTunerKeyIsRegisteredBySubsystem() {
        val registered = registeredSubsystemKeys()
        assertTrue("found no registrations, source scan is broken", registered.size > 20)
        for (key in TunerKeys.ALL) assertTrue("$key is not registered by any subsystem", key in registered)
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
