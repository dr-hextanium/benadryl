package org.firstinspires.ftc.teamcode.auto.builder

import org.firstinspires.ftc.teamcode.core.Alliance
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class PresetsTest {
    private val fixed = Preset.values().filter { it != Preset.CUSTOM }

    @Test
    fun everyPresetFitsInAutoAndHasNoErrors() {
        for (preset in fixed) {
            val config = AutoConfig(preset = preset, steps = Presets.stepsFor(preset))
            val report = PlanValidator.validate(config)
            assertFalse("$preset over budget", report.overBudget)
            assertFalse("$preset has errors: ${report.warnings}", report.hasErrors)
        }
    }

    @Test
    fun parkPresetsEndWithPark() {
        for (preset in fixed - Preset.LEAVE_ONLY) {
            assertEquals(preset.name, AutoStep.Park, Presets.stepsFor(preset).last())
        }
        assertEquals(listOf(AutoStep.Leave), Presets.leaveOnly())
    }

    @Test
    fun customKeepsCurrentSteps() {
        val current = listOf(AutoStep.Wait(2.0), AutoStep.Park)
        assertEquals(current, Presets.stepsFor(Preset.CUSTOM, current))
    }

    @Test
    fun tierPresetsCollectBeforeEveryTip() {
        for (preset in listOf(Preset.GARDEN_TIP_PARK, Preset.GARDEN_LZ_CYCLE)) {
            val report = PlanValidator.validate(AutoConfig(preset = preset, steps = Presets.stepsFor(preset)))
            assertTrue(preset.name, report.warnings.none { it.message.contains("Tip hive") })
        }
    }

    @Test
    fun advancedTiersNeedTuningUntilFlagged() {
        val saved = AutoTuning.advancedAutosTuned
        try {
            AutoTuning.advancedAutosTuned = false
            for (preset in fixed) {
                val report = PlanValidator.validate(AutoConfig(preset = preset, steps = Presets.stepsFor(preset)))
                val flagged = report.warnings.any { "NEEDS TUNING" in it.message }
                assertEquals(preset.name, preset == Preset.GARDEN_TIP_PARK || preset == Preset.GARDEN_LZ_CYCLE, flagged)
                assertFalse(report.hasErrors)
            }
            AutoTuning.advancedAutosTuned = true
            assertFalse(Preset.GARDEN_LZ_CYCLE.awaitingTuning)
        } finally {
            AutoTuning.advancedAutosTuned = saved
        }
    }

    @Test
    fun defaultStartIsAllianceRelative() {
        for (preset in fixed) {
            val red = preset.defaultStart(Alliance.RED)!!
            val blue = preset.defaultStart(Alliance.BLUE)!!
            assertTrue("$preset: red and blue optimal starts are opposite absolute sides", red != blue)
        }
        assertEquals(null, Preset.CUSTOM.defaultStart(Alliance.RED))
    }
}
