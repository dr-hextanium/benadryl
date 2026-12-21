package org.firstinspires.ftc.teamcode.auto.builder

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class PlanValidatorTest {
    private fun messages(vararg steps: AutoStep, delay: Double = 0.0): List<String> =
        PlanValidator.validate(AutoConfig(startDelaySec = delay, preset = Preset.CUSTOM, steps = steps.toList()))
            .warnings.map { it.message }

    @Test
    fun totalIncludesStartDelay() {
        val config = AutoConfig(startDelaySec = 2.0, preset = Preset.CUSTOM, steps = listOf(AutoStep.Wait(3.0), AutoStep.Park))
        assertEquals(5.0 + StepTimes.parkSec, PlanValidator.validate(config).totalSec, 1e-9)
    }

    @Test
    fun overBudgetIsAnError() {
        val config = AutoConfig(preset = Preset.CUSTOM, steps = listOf(AutoStep.Wait(29.0), AutoStep.Leave, AutoStep.Park))
        val report = PlanValidator.validate(config)
        assertTrue(report.overBudget)
        assertTrue(report.hasErrors)
    }

    @Test
    fun warnsWhenParkNotLast() {
        assertTrue(messages(AutoStep.Leave, AutoStep.Park, AutoStep.Wait(1.0)).any { it.contains("not last") })
        assertFalse(messages(AutoStep.Leave, AutoStep.Park).any { it.contains("not last") })
    }

    @Test
    fun warnsWhenNothingLeavesStart() {
        assertTrue(messages(AutoStep.ScorePreload(HiveTarget.AUTO)).any { it.contains("LEAVE") })
        assertFalse(messages(AutoStep.Collect(PickupSpot.GARDEN)).any { it.contains("LEAVE") })
    }

    @Test
    fun emptyPlanIsAnError() {
        assertTrue(PlanValidator.validate(AutoConfig(preset = Preset.CUSTOM, steps = emptyList())).hasErrors)
    }

    @Test
    fun warnsOnTipWithoutCollect() {
        val m = messages(AutoStep.ScorePreload(HiveTarget.AUTO), AutoStep.TipHive(HiveTarget.AUTO), AutoStep.Park)
        assertTrue(m.any { it.contains("no Collect") })
    }

    @Test
    fun warnsWhenWatchdogWillCut() {
        assertTrue(messages(AutoStep.Wait(27.0), AutoStep.Park).any { it.contains("Watchdog") })
    }
}
