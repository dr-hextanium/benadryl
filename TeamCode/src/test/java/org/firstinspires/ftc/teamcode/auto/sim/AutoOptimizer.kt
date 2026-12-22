package org.firstinspires.ftc.teamcode.auto.sim

import org.firstinspires.ftc.teamcode.auto.builder.AutoConfig
import org.firstinspires.ftc.teamcode.auto.builder.AutoStep
import org.firstinspires.ftc.teamcode.auto.builder.Preset
import org.firstinspires.ftc.teamcode.auto.builder.StartPosition
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.Field
import org.firstinspires.ftc.teamcode.field.FieldPose
import org.firstinspires.ftc.teamcode.field.FieldSide
import kotlin.math.min

/** A start candidate, RED frame, with the Leave target derived from it. */
data class StartCandidate(val name: String, val start: FieldPose, val leave: FieldPose) {
    val side: FieldSide get() = if (start.y < 72.0) FieldSide.AUDIENCE else FieldSide.FAR

    fun scenario(alliance: Alliance): Scenario =
        if (alliance == Alliance.RED) Scenario(start, leave) else Scenario(start.rotated(), leave.rotated())

    fun describe(): String = "(%.1f, %.1f, %d deg)".format(start.x, start.y, Math.round(Math.toDegrees(start.headingRad)).toInt())
}

data class Ranked(val candidate: StartCandidate, val stats: SimStats)

/**
 * Searches legal start poses and step orderings with the simulator. Pure test code: it never
 * writes AutoPaths or StepTimes; results are copied into the code defaults by hand.
 */
object AutoOptimizer {
    private const val HALF = 9.0 // 18 in start cube
    private const val STEP = 2.0
    /** Leave target: this far straight off each touched wall. */
    const val LEAVE_OFF_IN = 14.0

    /**
     * Every G304-legal red start on the wall segments of our half, every [STEP] in, headings
     * 0/90/180/270, that also passes the planner's start rule. Legal segments (GAME.md 3.9): the
     * audience wall clear of the GARDEN, the side wall outside FLOWER F3 and the LOADING ZONE, the
     * far wall on both sides of FLOWER F1.
     */
    fun startCandidates(): List<StartCandidate> {
        val lo = Field.WALL_INNER_MIN + HALF
        val hi = Field.WALL_INNER_MAX - HALF
        val spots = ArrayList<Pair<Double, Double>>()
        var v = lo
        while (v <= 72.0) {
            spots += Pair(v, lo) // audience wall
            spots += Pair(v, hi) // far wall
            v += STEP
        }
        v = lo
        while (v <= hi) {
            spots += Pair(lo, v) // side wall
            v += STEP
        }
        val out = ArrayList<StartCandidate>()
        for ((x, y) in spots.distinct()) {
            for (deg in listOf(0, 90, 180, 270)) {
                val h = Math.toRadians(deg.toDouble())
                val start = FieldPose(x, y, h)
                if (AutoSim.startProblems(Alliance.RED, start).isNotEmpty()) continue
                out += StartCandidate("x%.0f y%.0f h%d".format(x, y, deg), start, leaveFor(start))
            }
        }
        return out
    }

    /** Straight off every wall the start cube touches, heading kept. */
    fun leaveFor(s: FieldPose): FieldPose {
        var x = s.x
        var y = s.y
        if (s.x - HALF - Field.WALL_INNER_MIN < 0.1) x += LEAVE_OFF_IN
        if (Field.WALL_INNER_MAX - (s.x + HALF) < 0.1) x -= LEAVE_OFF_IN
        if (s.y - HALF - Field.WALL_INNER_MIN < 0.1) y += LEAVE_OFF_IN
        if (Field.WALL_INNER_MAX - (s.y + HALF) < 0.1) y -= LEAVE_OFF_IN
        return FieldPose(x, y, s.headingRad)
    }

    fun config(preset: Preset, steps: List<AutoStep>, side: FieldSide, alliance: Alliance = Alliance.RED) =
        AutoConfig(StartPosition.forAlliance(alliance, side), 0.0, preset, steps)

    /**
     * Two-stage search over [candidates]: [quickRuns] each, then the best [keep] again with
     * [fullRuns]. Best by [SimStats.score], ties by margins.
     */
    fun rankStarts(
        preset: Preset,
        steps: List<AutoStep>,
        candidates: List<StartCandidate>,
        params: SimParams,
        firstTipShots: Int,
        quickRuns: Int = 24,
        keep: Int = 6,
        fullRuns: Int = 300,
    ): List<Ranked> {
        val quick = candidates.map { c ->
            Ranked(c, SimEval.evaluate(Alliance.RED, config(preset, steps, c.side), c.scenario(Alliance.RED), params, quickRuns, firstTipShots))
        }.sortedWith(order)
        return quick.take(keep).map { r ->
            Ranked(r.candidate, SimEval.evaluate(Alliance.RED, config(preset, steps, r.candidate.side), r.candidate.scenario(Alliance.RED), params, fullRuns, firstTipShots))
        }.sortedWith(order)
    }

    val order: Comparator<Ranked> = compareByDescending<Ranked> { Math.round(it.stats.score * 4.0) / 4.0 }
        .thenByDescending { min(it.stats.minG402, 6.0) + min(it.stats.minKeepOut, 6.0) }
        .thenBy { it.stats.worstFinish }

    /**
     * Longest start wait (0.5 s steps) that keeps the plan violation-free, its worst case at or
     * under 29 s, and its expected points within 0.5 of the undelayed plan.
     */
    fun maxSafeDelay(preset: Preset, steps: List<AutoStep>, c: StartCandidate, params: SimParams, firstTipShots: Int, runs: Int = 60): Double {
        val base = SimEval.evaluate(Alliance.RED, config(preset, steps, c.side), c.scenario(Alliance.RED), params, runs, firstTipShots)
        var best = 0.0
        var d = 0.5
        while (d <= 25.0) {
            val cfg = config(preset, steps, c.side).copy(startDelaySec = d)
            val st = SimEval.evaluate(Alliance.RED, cfg, c.scenario(Alliance.RED), params, runs, firstTipShots)
            if (st.violationRuns > 0 || st.worstFinish > 29.0 || st.meanPoints < base.meanPoints - 0.5) break
            best = d
            d += 0.5
        }
        return best
    }
}
