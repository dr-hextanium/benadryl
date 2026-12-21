package org.firstinspires.ftc.teamcode.auto.builder

import com.bylazar.configurables.annotations.Configurable

/**
 * Pure model for the driver-station auto builder. No SDK imports (only the Panels annotation), so
 * it runs in JVM unit tests.
 *
 * The plan is alliance-agnostic: the alliance ([org.firstinspires.ftc.teamcode.core.Alliance]) is
 * chosen in the menu and applied by the step runner (180 degree rotation), never baked into the steps.
 */

/** Placeholder start tiles until the field drawings are final. */
enum class StartPosition(val label: String) {
    NEAR_WALL_AUDIENCE("Wall, audience side"),
    NEAR_WALL_FAR("Wall, far side"),
}

enum class HiveTarget(val label: String) {
    AUTO("Auto-pick"),
    NEAR_CELL("Near cell"),
    FAR_CELL("Far cell"),
}

/** Placeholder POLLEN pickup spots. */
enum class PickupSpot(val label: String) {
    GARDEN("Garden"),
    LOADING_ZONE("Loading zone"),
    SPIKE_1("Spike 1"),
    SPIKE_2("Spike 2"),
    SPIKE_3("Spike 3"),
}

enum class Preset(val label: String) {
    LEAVE_ONLY("Leave only"),
    LEAVE_PARK("Leave + park"),
    PRELOAD_TIP_PARK("Preload tip + park"),
    MAX_TIPS("Max tips"),
    DELAY_PARK("Delay + park"),
    CUSTOM("Custom"),
}

sealed class AutoStep {
    abstract val label: String

    /** True when the step drives the robot off its start tile (counts toward LEAVE). */
    open val leavesStart: Boolean get() = true

    data class Wait(val sec: Double) : AutoStep() {
        override val label: String get() = "Wait ${formatSec(sec)}"
        override val leavesStart: Boolean get() = false
    }

    data object Leave : AutoStep() {
        override val label: String get() = "Leave"
    }

    data class ScorePreload(val target: HiveTarget) : AutoStep() {
        override val label: String get() = "Score preload: ${target.label}"
        override val leavesStart: Boolean get() = false
    }

    data class Collect(val spot: PickupSpot) : AutoStep() {
        override val label: String get() = "Collect: ${spot.label}"
    }

    data class TipHive(val target: HiveTarget) : AutoStep() {
        override val label: String get() = "Tip hive: ${target.label}"
    }

    data object Park : AutoStep() {
        override val label: String get() = "Park"
    }
}

/**
 * Step durations, in seconds. Two numbers per step, and both live here:
 * - [estimate]: the EXPECTED duration, summed for the builder's time budget. Tune from match video.
 *   It is never larger than the step's deadline, because the runner cuts the step there.
 * - [worstCase]: the step's real deadline, exactly what auto/PedroStepRunner hands its TimedStep.
 *   The runner reads the timeout fields below, so the builder and the runner cannot drift apart.
 *
 * The timeout fields keep their tuning.json keys `autoTiming.<name>` (registered by AutoTiming).
 */
@Configurable
object StepTimes {
    @JvmField var autoLengthSec = 30.0
    @JvmField var parkReserveSec = 4.0

    // Expected durations (budget).
    @JvmField var leaveSec = 2.5
    @JvmField var scorePreloadSec = 3.5
    @JvmField var collectSec = 5.0
    @JvmField var tipHiveSec = 4.0
    @JvmField var parkSec = 3.0

    // Deadlines (worst case). A step that runs out is cut and the plan moves on.
    @JvmField var leaveTimeoutSec = 3.5
    @JvmField var shootDriveTimeoutSec = 4.0
    @JvmField var shootFeedTimeoutSec = 3.5
    /** After the last shot, wait up to this long for HiveTracker to confirm the TIP. */
    @JvmField var tipConfirmSec = 1.5
    @JvmField var collectTimeoutSec = 6.0
    @JvmField var parkTimeoutSec = 6.0

    /** Deadline of a shooting step: drive, feed, then wait for the TIP. */
    val shootTimeoutSec: Double get() = shootDriveTimeoutSec + shootFeedTimeoutSec + tipConfirmSec

    /** The deadline the runner gives [step]. Park is further capped by the match clock at run time. */
    fun worstCase(step: AutoStep): Double = when (step) {
        is AutoStep.Wait -> step.sec
        AutoStep.Leave -> leaveTimeoutSec
        is AutoStep.ScorePreload, is AutoStep.TipHive -> shootTimeoutSec
        is AutoStep.Collect -> collectTimeoutSec
        AutoStep.Park -> parkTimeoutSec
    }

    /** Expected duration of [step], never more than its deadline. */
    fun estimate(step: AutoStep): Double = minOf(expected(step), worstCase(step))

    private fun expected(step: AutoStep): Double = when (step) {
        is AutoStep.Wait -> step.sec
        AutoStep.Leave -> leaveSec
        is AutoStep.ScorePreload -> scorePreloadSec
        is AutoStep.Collect -> collectSec
        is AutoStep.TipHive -> tipHiveSec
        AutoStep.Park -> parkSec
    }
}

data class AutoConfig(
    val startPosition: StartPosition = StartPosition.NEAR_WALL_AUDIENCE,
    val startDelaySec: Double = 0.0,
    val preset: Preset = Preset.LEAVE_PARK,
    val steps: List<AutoStep> = Presets.stepsFor(Preset.LEAVE_PARK),
) {
    val hasPark: Boolean get() = steps.any { it == AutoStep.Park }

    fun estimatedSec(): Double = startDelaySec + steps.sumOf { StepTimes.estimate(it) }

    /** Every step running to its deadline. */
    fun worstCaseSec(): Double = startDelaySec + steps.sumOf { StepTimes.worstCase(it) }

    companion object {
        const val MAX_START_DELAY_SEC = 20.0
        const val DELAY_STEP_SEC = 0.5
    }
}

enum class Severity { INFO, WARN, ERROR }

data class PlanWarning(val severity: Severity, val message: String)

data class PlanReport(
    val totalSec: Double,
    val budgetSec: Double,
    val warnings: List<PlanWarning>,
    val worstCaseSec: Double = totalSec,
) {
    val overBudget: Boolean get() = totalSec > budgetSec
    val hasErrors: Boolean get() = warnings.any { it.severity == Severity.ERROR }
}

object PlanValidator {
    fun validate(config: AutoConfig): PlanReport {
        val budget = StepTimes.autoLengthSec
        val total = config.estimatedSec()
        val steps = config.steps
        val warnings = ArrayList<PlanWarning>()

        if (steps.isEmpty()) {
            warnings += PlanWarning(Severity.ERROR, "Plan is empty, robot will not move")
        }
        if (total > budget) {
            warnings += PlanWarning(
                Severity.ERROR,
                "Over budget: ${formatSec(total)} of ${formatSec(budget)}",
            )
        }
        val worstCase = config.worstCaseSec()
        if (total <= budget && worstCase > budget) {
            warnings += PlanWarning(
                Severity.WARN,
                "Worst case ${formatSec(worstCase)} is over ${formatSec(budget)}, late steps may be cut",
            )
        }
        if (steps.isNotEmpty() && steps.none { it.leavesStart }) {
            warnings += PlanWarning(Severity.WARN, "No step leaves the start tile, LEAVE is lost")
        }

        val parkCount = steps.count { it == AutoStep.Park }
        if (parkCount == 0 && steps.isNotEmpty()) {
            warnings += PlanWarning(Severity.INFO, "No Park, PARK points are lost")
        }
        if (parkCount > 1) {
            warnings += PlanWarning(Severity.WARN, "Park appears $parkCount times, runs once at the end")
        }
        if (parkCount > 0 && steps.last() != AutoStep.Park) {
            warnings += PlanWarning(Severity.WARN, "Park is not last, it will be moved to the end")
        }
        if (parkCount > 0) {
            val beforePark = total - StepTimes.parkSec * parkCount
            val cutoff = budget - StepTimes.parkReserveSec
            if (beforePark > cutoff) {
                warnings += PlanWarning(
                    Severity.WARN,
                    "Watchdog cuts steps at ${formatSec(cutoff)} to park",
                )
            }
        }

        val preloadIndices = steps.indices.filter { steps[it] is AutoStep.ScorePreload }
        if (preloadIndices.size > 1) {
            warnings += PlanWarning(Severity.WARN, "Preload is scored more than once")
        }
        preloadIndices.firstOrNull()?.let { first ->
            if (steps.subList(0, first).any { it !is AutoStep.Wait }) {
                warnings += PlanWarning(Severity.WARN, "Score preload should come first")
            }
        }

        var loaded = true // preload counts as loaded until scored
        for (step in steps) {
            when (step) {
                is AutoStep.ScorePreload -> loaded = false
                is AutoStep.Collect -> loaded = true
                is AutoStep.TipHive -> {
                    if (!loaded) {
                        warnings += PlanWarning(Severity.WARN, "Tip hive with no Collect before it")
                        break
                    }
                    loaded = false
                }
                else -> Unit
            }
        }

        return PlanReport(total, budget, warnings, worstCase)
    }
}

internal fun formatSec(sec: Double): String {
    val tenths = Math.round(sec * 10.0)
    return "${tenths / 10}.${Math.abs(tenths % 10)}s"
}
