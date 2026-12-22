package org.firstinspires.ftc.teamcode.auto.sim

import org.firstinspires.ftc.teamcode.auto.builder.AutoConfig
import org.firstinspires.ftc.teamcode.core.Alliance
import kotlin.random.Random

/** Monte Carlo summary of one plan from one start. */
data class SimStats(
    val runs: Int,
    val meanPoints: Double,
    val p10Points: Double,
    val tipRate: Double,
    val leaveRate: Double,
    val parkRate: Double,
    val meanFinish: Double,
    /** Slowest finish: every timing family at +20 percent, and the slowest random run. */
    val worstFinish: Double,
    val violationRuns: Int,
    val nearRate: Double,
    val downCellRate: Double,
    val minG402: Double,
    val minKeepOut: Double,
    val meanHeadStart: Double,
    val maxControlled: Int,
    val firstViolations: List<String>,
    val nearKinds: Set<String>,
) {
    /**
     * Robust objective: expected points, minus 2 per unit rate of near-misses, minus 5 x the
     * chance of finishing within 1 s of 30 s (a slow field could cut Park).
     */
    val score: Double get() = meanPoints - 2.0 * nearRate - (if (worstFinish > 29.0) 5.0 else 0.0) -
        (if (violationRuns > 0) 100.0 else 0.0)
}

object SimEval {
    /**
     * [runs] Monte Carlo runs with independent noise (uniform +/-20 percent per family) and random
     * outcomes, plus the all-slow corner for the worst-case time. Seeds are common across calls, so
     * two plans see the same draws (common random numbers).
     */
    fun evaluate(
        alliance: Alliance,
        config: AutoConfig,
        scenario: Scenario,
        params: SimParams,
        runs: Int,
        firstTipShots: Int,
        seed0: Long = 1000L,
    ): SimStats {
        val results = ArrayList<SimResult>(runs + 2)
        for (i in 0 until runs) {
            val noise = Noise.random(Random(seed0 + 7919L * i))
            results += AutoSim(alliance, config, params, noise, seed0 + i, scenario, firstTipShots).run()
        }
        val slow = AutoSim(alliance, config, params, Noise.SLOW, seed0 - 1, scenario, firstTipShots).run()
        val fast = AutoSim(alliance, config, params, Noise.FAST, seed0 - 2, scenario, firstTipShots).run()
        val all = results + slow + fast
        val pts = results.map { it.points }.sorted()
        val finishes = all.map { if (it.finishSec.isNaN()) 99.0 else it.finishSec }
        return SimStats(
            runs = runs,
            meanPoints = pts.average(),
            p10Points = pts[(pts.size * 0.1).toInt().coerceAtMost(pts.size - 1)],
            tipRate = results.map { it.tips.toDouble() }.average(),
            leaveRate = results.count { it.leave }.toDouble() / runs,
            parkRate = results.count { it.park }.toDouble() / runs,
            meanFinish = results.map { if (it.finishSec.isNaN()) 99.0 else it.finishSec }.average(),
            worstFinish = finishes.maxOrNull() ?: 0.0,
            violationRuns = all.count { it.violations.isNotEmpty() },
            nearRate = results.count { it.nearMisses.isNotEmpty() }.toDouble() / runs,
            downCellRate = results.count { it.downCellShots > 0 }.toDouble() / runs,
            minG402 = all.minOf { it.g402MarginIn },
            minKeepOut = all.minOf { it.keepOutMarginIn },
            meanHeadStart = results.map { it.headStart.toDouble() }.average(),
            maxControlled = all.maxOf { it.maxControlled },
            firstViolations = all.flatMap { it.violations }.distinct().take(5),
            nearKinds = results.flatMap { it.nearMisses }.toSortedSet(),
        )
    }
}
