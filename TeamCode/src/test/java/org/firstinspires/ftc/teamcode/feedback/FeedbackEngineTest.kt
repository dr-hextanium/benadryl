package org.firstinspires.ftc.teamcode.feedback

import org.firstinspires.ftc.teamcode.feedback.FeedbackEvent.HEADING_RESET
import org.firstinspires.ftc.teamcode.feedback.FeedbackEvent.HOLDING_FULL
import org.firstinspires.ftc.teamcode.feedback.FeedbackEvent.INTAKE_JAM
import org.firstinspires.ftc.teamcode.feedback.FeedbackEvent.LOW_BATTERY
import org.firstinspires.ftc.teamcode.feedback.FeedbackEvent.SHOT_READY
import org.firstinspires.ftc.teamcode.feedback.FeedbackEvent.TIME_20
import org.firstinspires.ftc.teamcode.feedback.FeedbackEvent.TIME_60
import org.firstinspires.ftc.teamcode.input.FakeClock
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Test

/** Every cue lasts 0.5 s, every cooldown is 2 s, pending cues live 1 s. Event rgb is its ordinal + 1. */
private class TestProfile : FeedbackProfile {
    override fun cue(event: FeedbackEvent) =
        Cue(event.ordinal + 1, event.light, listOf(Blip(1.0, 500)))

    override fun cooldownSec(event: FeedbackEvent) = 2.0
    override val pendingTtlSec = 1.0
    override val time60Sec = 60.0
    override val time20Sec = 20.0
}

class FeedbackEngineTest {
    private val clock = FakeClock()
    private val engine = FeedbackEngine(clock, TestProfile())

    private fun rgbOf(event: FeedbackEvent) = event.ordinal + 1

    private fun at(seconds: Double): Int {
        clock.now = seconds
        return engine.update()
    }

    @Test
    fun signalPlaysOnceThenReturnsToSteady() {
        engine.steadyRgb = 0x123456
        engine.signal(SHOT_READY)
        assertEquals(rgbOf(SHOT_READY), at(0.0))
        assertNotNull(engine.takeStarted())
        assertNull(engine.takeStarted())
        assertEquals(rgbOf(SHOT_READY), at(0.4))
        assertEquals(0x123456, at(0.5))
        assertNull(engine.current)
    }

    @Test
    fun lowBatteryPlaysOncePerMatch() {
        engine.report(LOW_BATTERY, true)
        at(0.0)
        assertNotNull(engine.takeStarted())
        engine.report(LOW_BATTERY, false)
        at(5.0)
        engine.report(LOW_BATTERY, true)
        at(10.0)
        assertNull(engine.takeStarted())
    }

    @Test
    fun cooldownSuppressesRepeats() {
        engine.signal(SHOT_READY)
        engine.takeStarted()
        at(1.0)
        engine.signal(SHOT_READY)
        assertNull(engine.takeStarted())
        at(2.0)
        engine.signal(SHOT_READY)
        assertNotNull(engine.takeStarted())
    }

    @Test
    fun higherPriorityPreemptsAndPreemptedIsDropped() {
        engine.signal(SHOT_READY)
        engine.signal(INTAKE_JAM)
        assertEquals(INTAKE_JAM, engine.current)
        assertEquals(rgbOf(INTAKE_JAM), at(0.0))
        assertNull(engine.queued)
        at(0.5)
        assertNull(engine.current)
    }

    @Test
    fun lowerPriorityQueuesAndPlaysAfter() {
        engine.signal(INTAKE_JAM)
        engine.signal(SHOT_READY)
        assertEquals(SHOT_READY, engine.queued)
        at(0.3)
        assertEquals(INTAKE_JAM, engine.current)
        assertEquals(rgbOf(SHOT_READY), at(0.5))
        assertEquals(SHOT_READY, engine.current)
    }

    @Test
    fun pendingKeepsHigherPriority() {
        engine.signal(INTAKE_JAM)
        engine.signal(SHOT_READY)
        engine.signal(LOW_BATTERY)
        engine.signal(HOLDING_FULL)
        assertEquals(LOW_BATTERY, engine.queued)
    }

    @Test
    fun preemptedCueStaysCooledDown() {
        engine.signal(INTAKE_JAM)
        at(0.0)
        at(0.6)
        engine.signal(INTAKE_JAM) // still cooling down
        engine.signal(SHOT_READY)
        assertEquals(null, engine.queued) // nothing playing, so it played immediately
        assertEquals(SHOT_READY, engine.current)
        engine.signal(HEADING_RESET) // preempts
        engine.signal(SHOT_READY) // cooldown, ignored
        assertNull(engine.queued)
    }

    @Test
    fun queuedCueOlderThanTtlIsDropped() {
        val slow = object : FeedbackProfile by TestProfile() {
            override fun cue(event: FeedbackEvent) = Cue(event.ordinal + 1, event.light, listOf(Blip(1.0, 3000)))
        }
        val e = FeedbackEngine(clock, slow)
        clock.now = 0.0
        e.signal(INTAKE_JAM)
        e.signal(SHOT_READY)
        clock.now = 3.0
        e.update()
        assertNull(e.current)
        assertNull(e.queued)
    }

    @Test
    fun duplicateOfPlayingOrQueuedIsIgnored() {
        engine.signal(INTAKE_JAM)
        engine.takeStarted()
        engine.signal(INTAKE_JAM)
        assertNull(engine.takeStarted())
        engine.signal(SHOT_READY)
        engine.signal(SHOT_READY)
        assertEquals(SHOT_READY, engine.queued)
    }

    @Test
    fun reportFiresOnlyOnRisingEdge() {
        var starts = 0
        for (i in 0 until 400) {
            at(i * 0.02)
            engine.report(INTAKE_JAM, true)
            if (engine.takeStarted() != null) starts++
        }
        assertEquals(1, starts)
        engine.report(INTAKE_JAM, false)
        at(20.0)
        engine.report(INTAKE_JAM, true)
        assertNotNull(engine.takeStarted())
    }

    @Test
    fun matchTimeCuesFireOnceOnCrossing() {
        var cues = 0
        var t = 0.0
        engine.matchTime(120.0)
        var remaining = 120.0
        while (remaining > 0.0) {
            remaining -= 0.05
            t += 0.05
            clock.now = t
            engine.matchTime(remaining)
            engine.update()
            if (engine.takeStarted() != null) cues++
        }
        assertEquals(2, cues)
    }

    @Test
    fun firstMatchTimeSampleIsOnlyABaseline() {
        engine.matchTime(15.0)
        engine.matchTime(14.0)
        assertNull(engine.takeStarted())
    }

    @Test
    fun oncePerMatchResetsWithMatch() {
        engine.matchTime(61.0)
        engine.matchTime(59.0)
        assertEquals(TIME_60, engine.current)
        at(100.0)
        engine.signal(TIME_60)
        assertNull(engine.current)
        engine.resetMatch()
        engine.signal(TIME_60)
        assertEquals(TIME_60, engine.current)
    }

    @Test
    fun time20OutranksTime60() {
        engine.signal(TIME_60)
        engine.signal(TIME_20)
        assertEquals(TIME_20, engine.current)
    }

    @Test
    fun lightFollowsCueThenSteady() {
        engine.steadyLight = IndicatorPalette.BLUE
        engine.signal(INTAKE_JAM)
        at(0.0)
        assertEquals(IndicatorPalette.RED, engine.light)
        at(1.0)
        assertEquals(IndicatorPalette.BLUE, engine.light)
    }
}
