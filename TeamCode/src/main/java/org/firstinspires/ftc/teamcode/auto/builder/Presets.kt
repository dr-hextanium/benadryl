package org.firstinspires.ftc.teamcode.auto.builder

/** Ready-made plans. Each returns a fresh list so callers can edit it freely. */
object Presets {
    /** Default wait for DELAY_PARK, leaves room for an alliance partner's full auto. */
    @JvmField var delayParkWaitSec = 15.0

    fun leaveOnly(): List<AutoStep> = listOf(AutoStep.Leave)

    fun leavePark(): List<AutoStep> = listOf(AutoStep.Leave, AutoStep.Park)

    fun preloadTipPark(): List<AutoStep> = listOf(
        AutoStep.ScorePreload(HiveTarget.AUTO),
        AutoStep.Park,
    )

    /** Two collect cycles fit the default StepTimes; add a third by hand once cycles are faster. */
    fun maxTips(): List<AutoStep> = listOf(
        AutoStep.ScorePreload(HiveTarget.AUTO),
        AutoStep.Collect(PickupSpot.SPIKE_1),
        AutoStep.TipHive(HiveTarget.AUTO),
        AutoStep.Collect(PickupSpot.SPIKE_2),
        AutoStep.TipHive(HiveTarget.AUTO),
        AutoStep.Park,
    )

    fun delayPark(): List<AutoStep> = listOf(
        AutoStep.Wait(delayParkWaitSec),
        AutoStep.Leave,
        AutoStep.Park,
    )

    /** Steps for [preset], or [current] for CUSTOM so hand-edited plans are kept. */
    fun stepsFor(preset: Preset, current: List<AutoStep> = emptyList()): List<AutoStep> =
        when (preset) {
            Preset.LEAVE_ONLY -> leaveOnly()
            Preset.LEAVE_PARK -> leavePark()
            Preset.PRELOAD_TIP_PARK -> preloadTipPark()
            Preset.MAX_TIPS -> maxTips()
            Preset.DELAY_PARK -> delayPark()
            Preset.CUSTOM -> current
        }
}
