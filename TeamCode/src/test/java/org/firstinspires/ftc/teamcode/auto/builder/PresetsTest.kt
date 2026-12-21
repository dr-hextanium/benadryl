package org.firstinspires.ftc.teamcode.auto.builder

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
    fun maxTipsCollectsBeforeEveryTip() {
        val report = PlanValidator.validate(AutoConfig(preset = Preset.MAX_TIPS, steps = Presets.maxTips()))
        assertTrue(report.warnings.none { it.message.contains("Tip hive") })
    }
}
