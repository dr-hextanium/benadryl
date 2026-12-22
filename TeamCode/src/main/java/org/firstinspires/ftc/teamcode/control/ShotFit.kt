package org.firstinspires.ftc.teamcode.control

import kotlin.math.abs
import kotlin.math.max
import kotlin.math.min

/**
 * Fits the shot model's slip efficiency (and optionally its launch angle) to real shots, and turns
 * the makes into distance -> rpm table entries. Used by the Shot Table Tuner. Pure; allocates.
 *
 * The geometry does not depend on slip: at a distance the model has a window of ball speeds that
 * score, [vLo, vHi]. A shot at `rpm` leaves at `s x c x rpm` (c = wheel circumference / 60), so a
 * make says `s` lies in [vLo / (c rpm), vHi / (c rpm)], and a miss says it does not. The fit picks
 * the slip that agrees with the most shots; among equally good slips, the one that puts the makes
 * nearest their window centers (least squares, clamped into the best agreeing interval).
 */
object ShotFit {
    class Shot @JvmOverloads constructor(
        val distanceIn: Double,
        val rpm: Double,
        val made: Boolean,
        val approachDeg: Double = 0.0,
    )

    class Result(
        val slipEfficiency: Double,
        val launchAngleDeg: Double,
        /** Shots the fitted model agrees with (makes it predicts as makes, misses as misses). */
        val agreeing: Int,
        val total: Int,
        val makes: Int,
    ) {
        override fun toString(): String =
            "slip %.3f, launch %.1f deg, agrees with %d of %d shots".format(slipEfficiency, launchAngleDeg, agreeing, total)
    }

    const val SLIP_MIN = 0.15
    const val SLIP_MAX = 1.0

    /**
     * Best slip (launch angle fixed at [base]'s) or, with [fitAngle], best (slip, angle) over
     * [angleMinDeg]..[angleMaxDeg] in [angleStepDeg] steps (ties go to the angle nearest [base]'s).
     * Null without a usable make. [base] is not changed.
     */
    @JvmOverloads
    fun fit(
        base: ShotModel,
        shots: List<Shot>,
        fitAngle: Boolean = false,
        angleMinDeg: Double = 55.0,
        angleMaxDeg: Double = 61.0,
        angleStepDeg: Double = 0.5,
    ): Result? {
        val usable = shots.filter { it.distanceIn.isFinite() && it.rpm.isFinite() && it.rpm > 0.0 }
        if (usable.none { it.made }) return null
        val work = ShotModel().also { it.copyFrom(base) }
        val angles = if (!fitAngle) {
            doubleArrayOf(base.launchAngleDeg)
        } else {
            val n = ((angleMaxDeg - angleMinDeg) / angleStepDeg + 1e-9).toInt() + 1
            DoubleArray(n) { angleMinDeg + it * angleStepDeg }
        }
        var best: Candidate? = null
        for (a in angles) {
            work.launchAngleDeg = a
            val c = fitSlip(work, usable) ?: continue
            val b = best
            val better = b == null || c.agreeing > b.agreeing ||
                (c.agreeing == b.agreeing && c.residual < b.residual - 1e-9) ||
                (c.agreeing == b.agreeing && abs(c.residual - b.residual) <= 1e-9 &&
                    abs(a - base.launchAngleDeg) < abs(b.angle - base.launchAngleDeg))
            if (better) best = Candidate(a, c.slip, c.agreeing, c.residual)
        }
        val b = best ?: return null
        return Result(b.slip, b.angle, b.agreeing, usable.size, usable.count { it.made })
    }

    private class Candidate(val angle: Double, val slip: Double, val agreeing: Int, val residual: Double)

    private class SlipFit(val slip: Double, val agreeing: Int, val residual: Double)

    /** One shot's slip interval that predicts a make; null when nothing scores there. */
    private class Interval(val lo: Double, val hi: Double, val made: Boolean, val a: Double, val mid: Double, val half: Double)

    private fun fitSlip(m: ShotModel, shots: List<Shot>): SlipFit? {
        val c = Math.PI * m.wheelDiameterMm / 25.4 / 60.0 // in/s per rpm at slip 1
        if (!(c > 0.0)) return null
        val window = DoubleArray(2)
        val intervals = ArrayList<Interval>()
        var alwaysAgree = 0 // misses where nothing can score: agree with any slip
        for (s in shots) {
            m.solveSpeedWindow(s.distanceIn, s.approachDeg, window)
            val a = c * s.rpm
            if (window[0].isNaN()) {
                if (!s.made) alwaysAgree++
                continue
            }
            intervals += Interval(window[0] / a, window[1] / a, s.made, a, 0.5 * (window[0] + window[1]), 0.5 * (window[1] - window[0]))
        }
        if (intervals.none { it.made }) return null
        // Candidate slips: every interval end, plus the midpoints between consecutive ends.
        val ends = ArrayList<Double>()
        for (iv in intervals) {
            ends += iv.lo
            ends += iv.hi
        }
        ends += SLIP_MIN
        ends += SLIP_MAX
        ends.sort()
        val probes = ArrayList<Double>()
        for (i in ends.indices) {
            probes += ends[i]
            if (i + 1 < ends.size) probes += 0.5 * (ends[i] + ends[i + 1])
        }
        var bestAgree = -1
        for (p in probes) if (p in SLIP_MIN..SLIP_MAX) bestAgree = max(bestAgree, agree(intervals, p))
        // Least-squares slip on the makes, then the agreeing probe nearest to it.
        var num = 0.0
        var den = 0.0
        for (iv in intervals) {
            if (!iv.made) continue
            val w = 1.0 / (iv.half * iv.half)
            num += iv.a * iv.mid * w
            den += iv.a * iv.a * w
        }
        val ls = (num / den).coerceIn(SLIP_MIN, SLIP_MAX)
        var slip = Double.NaN
        if (agree(intervals, ls) == bestAgree) {
            slip = ls
        } else {
            // Nearest point of the best-agreeing set: scan probes and the segment ends.
            var bestDist = Double.POSITIVE_INFINITY
            for (p in probes) {
                if (p !in SLIP_MIN..SLIP_MAX || agree(intervals, p) != bestAgree) continue
                val d = abs(p - ls)
                if (d < bestDist) {
                    bestDist = d
                    slip = p
                }
            }
        }
        var residual = 0.0
        for (iv in intervals) if (iv.made) residual += ((slip * iv.a - iv.mid) / iv.half).let { it * it }
        return SlipFit(slip, bestAgree + alwaysAgree, residual)
    }

    private fun agree(intervals: List<Interval>, slip: Double): Int {
        var n = 0
        for (iv in intervals) {
            val inside = slip >= iv.lo - 1e-12 && slip <= iv.hi + 1e-12
            if (inside == iv.made) n++
        }
        return n
    }

    /**
     * Shot-table entries from the makes: makes within [mergeIn] of each other are one distance
     * (mean distance, mean rpm), sorted by distance; at most [maxEntries], spread evenly across
     * the measured range when there are more clusters. Returns (distance, rpm) pairs.
     */
    @JvmOverloads
    fun tableFromMakes(shots: List<Shot>, maxEntries: Int = 6, mergeIn: Double = 3.0): List<Pair<Double, Double>> {
        val makes = shots.filter { it.made && it.distanceIn.isFinite() && it.rpm.isFinite() && it.rpm > 0.0 }
            .sortedBy { it.distanceIn }
        val clusters = ArrayList<MutableList<Shot>>()
        for (s in makes) {
            val last = clusters.lastOrNull()
            if (last != null && s.distanceIn - last.first().distanceIn <= mergeIn) last += s else clusters += mutableListOf(s)
        }
        val points = clusters.map { c -> Pair(c.sumOf { it.distanceIn } / c.size, c.sumOf { it.rpm } / c.size) }
        if (points.size <= maxEntries || maxEntries <= 0) return if (maxEntries <= 0) emptyList() else points
        if (maxEntries == 1) return listOf(points[points.size / 2])
        val out = ArrayList<Pair<Double, Double>>()
        for (i in 0 until maxEntries) {
            val idx = Math.round(i * (points.size - 1).toDouble() / (maxEntries - 1)).toInt()
            if (out.isEmpty() || out.last() !== points[idx]) out += points[idx]
        }
        return out
    }

    /** One CSV line per shot: `distanceIn,rpm,made(1/0),approachDeg`. */
    fun format(s: Shot): String = "%.2f,%.1f,%d,%.1f".format(java.util.Locale.ROOT, s.distanceIn, s.rpm, if (s.made) 1 else 0, s.approachDeg)

    /** Parses [format] lines; skips blank, comment (#) and malformed lines. */
    fun parse(text: String): List<Shot> {
        val out = ArrayList<Shot>()
        for (raw in text.lineSequence()) {
            val line = raw.trim()
            if (line.isEmpty() || line.startsWith("#")) continue
            val f = line.split(',')
            if (f.size < 3) continue
            val d = f[0].trim().toDoubleOrNull() ?: continue
            val rpm = f[1].trim().toDoubleOrNull() ?: continue
            val made = when (f[2].trim()) {
                "1" -> true
                "0" -> false
                else -> continue
            }
            val a = if (f.size > 3) f[3].trim().toDoubleOrNull() ?: 0.0 else 0.0
            if (!d.isFinite() || !rpm.isFinite()) continue
            out += Shot(d, rpm, made, min(abs(a), 90.0))
        }
        return out
    }
}
