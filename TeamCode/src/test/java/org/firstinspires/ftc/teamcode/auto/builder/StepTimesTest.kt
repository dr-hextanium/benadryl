package org.firstinspires.ftc.teamcode.auto.builder

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class StepTimesTest {
    private val everyKind = listOf(
        AutoStep.Wait(2.0),
        AutoStep.Leave,
        AutoStep.ScorePreload(HiveTarget.AUTO),
        AutoStep.Collect(PickupSpot.GARDEN),
        AutoStep.TipHive(HiveTarget.AUTO),
        AutoStep.Park,
    )

    @Test
    fun worstCaseIsTheRunnersDeadline() {
        assertEquals(2.0, StepTimes.worstCase(AutoStep.Wait(2.0)), 0.0)
        assertEquals(StepTimes.leaveTimeoutSec, StepTimes.worstCase(AutoStep.Leave), 0.0)
        val shoot = StepTimes.shootDriveTimeoutSec + StepTimes.shootFeedTimeoutSec + StepTimes.tipConfirmSec
        assertEquals(shoot, StepTimes.worstCase(AutoStep.ScorePreload(HiveTarget.AUTO)), 0.0)
        assertEquals(shoot, StepTimes.worstCase(AutoStep.TipHive(HiveTarget.NEAR_CELL)), 0.0)
        assertEquals(StepTimes.collectTimeoutSec, StepTimes.worstCase(AutoStep.Collect(PickupSpot.GARDEN)), 0.0)
        assertEquals(StepTimes.parkTimeoutSec, StepTimes.worstCase(AutoStep.Park), 0.0)
    }

    @Test
    fun estimateNeverExceedsDeadline() {
        for (step in everyKind) assertTrue(step.label, StepTimes.estimate(step) <= StepTimes.worstCase(step))
    }

    @Test
    fun estimateIsClampedWhenAnExpectationIsRaisedPastTheDeadline() {
        val old = StepTimes.leaveSec
        try {
            StepTimes.leaveSec = StepTimes.leaveTimeoutSec + 5.0
            assertEquals(StepTimes.leaveTimeoutSec, StepTimes.estimate(AutoStep.Leave), 0.0)
        } finally {
            StepTimes.leaveSec = old
        }
    }

    @Test
    fun warnsWhenWorstCaseIsOverBudgetButExpectedFits() {
        // Expected: 2.5 + 3.5 + 5.0 + 4.0 + 5.0 + 4.0 + 3.0 = 27.0 s. Worst case is far above 30 s.
        val steps = listOf(
            AutoStep.Leave, AutoStep.ScorePreload(HiveTarget.AUTO), AutoStep.Collect(PickupSpot.GARDEN),
            AutoStep.TipHive(HiveTarget.AUTO), AutoStep.Collect(PickupSpot.GARDEN), AutoStep.TipHive(HiveTarget.AUTO),
            AutoStep.Park,
        )
        val report = PlanValidator.validate(AutoConfig(preset = Preset.CUSTOM, steps = steps))
        assertFalse(report.overBudget)
        assertTrue(report.worstCaseSec > StepTimes.autoLengthSec)
        assertTrue(report.warnings.any { it.severity == Severity.WARN && it.message.startsWith("Worst case") })
    }

    @Test
    fun noWorstCaseWarningWhenEveryDeadlineFits() {
        val report = PlanValidator.validate(AutoConfig(preset = Preset.CUSTOM, steps = listOf(AutoStep.Leave, AutoStep.Park)))
        assertTrue(report.worstCaseSec <= StepTimes.autoLengthSec)
        assertFalse(report.warnings.any { it.message.startsWith("Worst case") })
    }
}
