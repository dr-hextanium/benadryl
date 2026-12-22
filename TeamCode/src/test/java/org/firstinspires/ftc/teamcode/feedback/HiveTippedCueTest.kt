package org.firstinspires.ftc.teamcode.feedback

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.File

class HiveTippedCueTest {
    private val p = ConfiguredFeedbackProfile

    @Test
    fun hiveTippedIsItsOwnCueNotABorrowedOne() {
        val tipped = p.cue(FeedbackEvent.HIVE_TIPPED)
        for (other in listOf(FeedbackEvent.HEADING_RESET, FeedbackEvent.LOCALIZATION_RESET)) {
            val o = p.cue(other)
            assertNotEquals("rgb vs $other", o.rgb, tipped.rgb)
            assertNotEquals("rumble vs $other", other.rumble, FeedbackEvent.HIVE_TIPPED.rumble)
        }
    }

    @Test
    fun hiveTippedCanPlayForEveryTipButNeverSpams() {
        assertFalse(FeedbackEvent.HIVE_TIPPED.oncePerMatch) // a match can TIP more than once
        assertTrue(p.cooldownSec(FeedbackEvent.HIVE_TIPPED) >= 1.0)
    }

    @Test
    fun cooldownSwallowsARepeatWithinTheWindow() {
        val clock = org.firstinspires.ftc.teamcode.input.FakeClock()
        val engine = FeedbackEngine(clock, p)
        engine.signal(FeedbackEvent.HIVE_TIPPED)
        engine.update()
        assertNotNull(engine.takeStarted())
        clock.now = 0.9 * p.cooldownSec(FeedbackEvent.HIVE_TIPPED)
        engine.update()
        engine.signal(FeedbackEvent.HIVE_TIPPED) // vision flapping right after a TIP
        engine.update()
        assertNull(engine.takeStarted())
    }

    @Test
    fun teleopTipDetectionUsesHiveTipped() {
        val src = File("src/main/java/org/firstinspires/ftc/teamcode/opmode/teleop/DriverControlled.kt").readText()
        assertTrue(src.contains("FeedbackEvent.HIVE_TIPPED"))
        assertEquals(1, Regex("FeedbackEvent\\.HEADING_RESET").findAll(src).count()) // the R3 press only
    }
}
