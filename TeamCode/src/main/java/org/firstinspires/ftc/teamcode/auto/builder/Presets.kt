package org.firstinspires.ftc.teamcode.auto.builder

/**
 * Ready-made plans in increasing ability. Each returns a fresh list so callers can edit it freely.
 * Orderings and start sides are the optimizer's picks (docs/AUTO.md, AutoSimOptimizer); every
 * preset is run through the offline simulator for both alliances under timing noise by
 * AutoSimCiTest, so a change here that breaks a rule fails the build.
 */
object Presets {
    /** Default wait for the delay presets: room for a partner's T1 to finish its shots first. */
    @JvmField var delayParkWaitSec = 15.0
    @JvmField var delayTipWaitSec = 8.0

    fun leaveOnly(): List<AutoStep> = listOf(AutoStep.Leave)

    /** T0: off the wall, then into the LOADING ZONE without touching the wall (LEAVE 3 + PARK 5). */
    fun leavePark(): List<AutoStep> = listOf(AutoStep.Leave, AutoStep.Park)

    /** T1: the 4 preloads into the up CELL (first TIP needs about 3), then park. */
    fun preloadTipPark(): List<AutoStep> = listOf(
        AutoStep.ScorePreload(HiveTarget.AUTO),
        AutoStep.Park,
    )

    /**
     * T2: T1, then the 4 GARDEN POLLEN into the new up CELL. One cycle cannot reach the ~8 a second
     * TIP needs, so this buys a head start for TELEOP, not AUTO points (docs/AUTO.md).
     */
    fun gardenTipPark(): List<AutoStep> = listOf(
        AutoStep.ScorePreload(HiveTarget.AUTO),
        AutoStep.Collect(PickupSpot.GARDEN),
        AutoStep.TipHive(HiveTarget.AUTO),
        AutoStep.Park,
    )

    /**
     * T3: T2, then a sweep of our LOADING ZONE for a no-show partner's preloads and a second load.
     * A spill sweep was the first choice but fails G407 in the simulator: the intake cannot take the
     * 3 spilled NECTAR and pushes them while holding POLLEN (docs/AUTO.md).
     */
    fun gardenLzCycle(): List<AutoStep> = listOf(
        AutoStep.ScorePreload(HiveTarget.AUTO),
        AutoStep.Collect(PickupSpot.GARDEN),
        AutoStep.TipHive(HiveTarget.AUTO),
        AutoStep.Collect(PickupSpot.LOADING_ZONE),
        AutoStep.TipHive(HiveTarget.AUTO),
        AutoStep.Park,
    )

    fun delayPark(): List<AutoStep> = listOf(
        AutoStep.Wait(delayParkWaitSec),
        AutoStep.Leave,
        AutoStep.Park,
    )

    /** T1 after a wait, for a partner that wants the same CELL or start first. */
    fun delayTipPark(): List<AutoStep> = listOf(
        AutoStep.Wait(delayTipWaitSec),
        AutoStep.ScorePreload(HiveTarget.AUTO),
        AutoStep.Park,
    )

    /** Steps for [preset], or [current] for CUSTOM so hand-edited plans are kept. */
    fun stepsFor(preset: Preset, current: List<AutoStep> = emptyList()): List<AutoStep> =
        when (preset) {
            Preset.LEAVE_ONLY -> leaveOnly()
            Preset.LEAVE_PARK -> leavePark()
            Preset.PRELOAD_TIP_PARK -> preloadTipPark()
            Preset.DELAY_PARK -> delayPark()
            Preset.GARDEN_TIP_PARK -> gardenTipPark()
            Preset.GARDEN_LZ_CYCLE -> gardenLzCycle()
            Preset.DELAY_TIP_PARK -> delayTipPark()
            Preset.CUSTOM -> current
        }
}
