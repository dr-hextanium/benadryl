package org.firstinspires.ftc.teamcode.core

import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.File
import java.nio.file.Files

class PanelsGateTest {
    private val dir: File = Files.createTempDirectory("panels").toFile()
    private val flag = File(dir, "panels.txt")

    @Test fun offByDefaultWhenTheFileIsMissing() {
        assertFalse(PanelsGate.isEnabled(flag))
    }

    @Test fun persistsOnAndOff() {
        assertTrue(PanelsGate.setEnabled(true, flag))
        assertTrue(PanelsGate.isEnabled(flag))
        assertTrue(PanelsGate.setEnabled(false, flag))
        assertFalse(PanelsGate.isEnabled(flag))
    }

    @Test fun anythingButOnIsOff() {
        flag.writeText("yes please\n")
        assertFalse(PanelsGate.isEnabled(flag))
        flag.writeText("  ON \n")
        assertTrue(PanelsGate.isEnabled(flag))
    }

    @Test fun onlyMatchOpModesWithTheFlagOffMustStopPanels() {
        assertTrue(PanelsGate.mustStayOff(OpModeGroup.MATCH, false))
        assertFalse(PanelsGate.mustStayOff(OpModeGroup.MATCH, true))
        assertFalse(PanelsGate.mustStayOff(OpModeGroup.TUNE, false))
        assertFalse(PanelsGate.mustStayOff(null, false))
    }

    @Test fun everyMatchOpModeEnforcesTheGate() {
        // Match OpModes either extend OpModeBase (enforces in init) or call PanelsSwitch themselves.
        val root = listOf("src/main/java", "TeamCode/src/main/java").map(::File).first { it.isDirectory }
        val offenders = File(root, "org/firstinspires/ftc/teamcode").walk().filter { it.extension == "kt" }.filter { f ->
            val t = f.readText()
            (t.contains("group = \"Match\"") || t.contains("group = OpModeGroup.MATCH")) &&
                !t.contains("PanelsSwitch.enforceForMatch(this)") && !Regex(""":\s*OpModeBase\(\)|DriverControlled\(""").containsMatchIn(t)
        }.map { it.name }.toList()
        assertTrue("Match OpModes without the Panels gate: $offenders", offenders.isEmpty())
    }
}
