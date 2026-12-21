package org.firstinspires.ftc.teamcode.opmode.tune.auto.common

import org.firstinspires.ftc.teamcode.control.FeedforwardFit
import org.firstinspires.ftc.teamcode.control.KneeFinder
import org.firstinspires.ftc.teamcode.control.PolePlacement
import kotlin.math.abs
import kotlin.math.sign

/** A settled open-loop sample: commanded [power], measured [velocity]. [gravity] is the gravity regressor (cos angle, 1, or 0). */
data class PowerVelocity(val power: Double, val velocity: Double, val gravity: Double = 0.0)

/** A step-response sample: seconds [t] since the step, measured [velocity]. */
data class TimedVelocity(val t: Double, val velocity: Double)

/**
 * The only file in the auto tuners that touches `control/` math. Every call returns a [Result] so
 * a bad fit becomes a telemetry message, never a crash. If the `control/` API changes, fix it here.
 */
object Identification {
    class OneWayFit(val kS: Double, val kV: Double, val r2: Double, val n: Int)

    class TwoWayFit(
        val kS: Double,
        val kV: Double,
        val kSPositive: Double,
        val kSNegative: Double,
        val r2Positive: Double,
        val r2Negative: Double,
    )

    class GravityFit(val kS: Double, val kV: Double, val kG: Double, val r2: Double, val n: Int)

    class TimeConstant(val tau: Double, val r2: Double)

    class PositionGains(val kP: Double, val kD: Double, val kdClamped: Boolean)

    class VelocityGain(val kP: Double, val capped: Boolean)

    class Knee(val x: Double, val wellDefined: Boolean)

    /** `power = kS + kV*v` over one travel direction (flywheels). */
    fun fitOneWay(samples: List<PowerVelocity>, minSpeed: Double): Result<OneWayFit> = runCatching {
        val r = FeedforwardFit.fitSteadyStateSingleDirection(samples.map { FeedforwardFit.Sample(it.power, it.velocity) }, minSpeed)
        OneWayFit(r.kStatic, r.kV, r.r2, r.n)
    }

    /** `power = kS*sign(v) + kV*v`, one line per direction so asymmetric friction shows up. */
    fun fitTwoWay(samples: List<PowerVelocity>, minSpeed: Double): Result<TwoWayFit> = runCatching {
        val r = FeedforwardFit.fitSteadyState(samples.map { FeedforwardFit.Sample(it.power, it.velocity) }, minSpeed)
        TwoWayFit(r.kStatic, r.kV, r.kStaticPositive, r.kStaticNegative, r.positive.r2, r.negative.r2)
    }

    /**
     * `power = kS*sign(v) + kV*v + kG*g`, solved jointly by least squares, where `g` is each sample's
     * [PowerVelocity.gravity] (cos of the arm angle). Not in `control/` because only arms need it.
     */
    fun fitWithGravity(samples: List<PowerVelocity>, minSpeed: Double): Result<GravityFit> = runCatching {
        val usable = samples.filter { abs(it.velocity) > minSpeed }
        require(usable.size >= 6) { "need >= 6 moving samples, had ${usable.size}" }
        val rows = usable.map { doubleArrayOf(sign(it.velocity), it.velocity, it.gravity) }
        val y = usable.map { it.power }
        val solution = LeastSquares.solve(rows, y) ?: error("gravity fit is singular; sweep more of the arm's range")
        GravityFit(solution[0], solution[1], solution[2], LeastSquares.r2(rows, y, solution), usable.size)
    }

    /** Time constant from a step whose terminal speed is [vTerm] (it need not plateau). */
    fun fitTimeConstant(samples: List<TimedVelocity>, vTerm: Double, kV: Double): Result<TimeConstant> = runCatching {
        val r = FeedforwardFit.fitTimeConstant(samples.map { FeedforwardFit.StepSample(it.t, it.velocity) }, vTerm, kV)
        TimeConstant(r.tau, r.r2)
    }

    /** Position-loop kP, kD placing both poles for [settleSec] at [damping]. */
    fun positionGains(kV: Double, kA: Double, settleSec: Double, damping: Double): Result<PositionGains> = runCatching {
        val g = PolePlacement.positionGains(kV, kA, settleSec, damping)
        PositionGains(g.kP, g.kD, g.kdClamped)
    }

    /** First-order velocity-loop kP for a closed-loop time constant of [closedLoopTau]. */
    fun velocityGain(kV: Double, kA: Double, closedLoopTau: Double): Result<VelocityGain> = runCatching {
        val g = PolePlacement.velocityLoopGain(kV, kA, closedLoopTau)
        VelocityGain(g.kP, g.kpCapped)
    }

    /** Knee of a (x, y) trade-off curve, such as (current limit, spin-up seconds). */
    fun knee(points: List<Pair<Double, Double>>): Result<Knee> = runCatching {
        val k = KneeFinder.findKnee(points.map { KneeFinder.Point(it.first, it.second) })
        Knee(k.x, k.welldefined)
    }
}

/** Ordinary least squares via the normal equations; fine for the 2 to 4 regressors used here. */
object LeastSquares {
    /** Coefficients minimizing |rows*b - y|, or null when the system is singular. */
    fun solve(rows: List<DoubleArray>, y: List<Double>): DoubleArray? {
        val n = rows.firstOrNull()?.size ?: return null
        val a = Array(n) { DoubleArray(n + 1) }
        for ((k, row) in rows.withIndex()) {
            for (i in 0 until n) {
                for (j in 0 until n) a[i][j] += row[i] * row[j]
                a[i][n] += row[i] * y[k]
            }
        }
        for (col in 0 until n) {
            val pivot = (col until n).maxByOrNull { abs(a[it][col]) } ?: return null
            if (abs(a[pivot][col]) < 1e-12) return null
            val swap = a[col]; a[col] = a[pivot]; a[pivot] = swap
            for (r in 0 until n) {
                if (r == col) continue
                val factor = a[r][col] / a[col][col]
                for (c in col..n) a[r][c] -= factor * a[col][c]
            }
        }
        return DoubleArray(n) { a[it][n] / a[it][it] }
    }

    fun r2(rows: List<DoubleArray>, y: List<Double>, b: DoubleArray): Double {
        val mean = y.average()
        var ssRes = 0.0
        var ssTot = 0.0
        for ((k, row) in rows.withIndex()) {
            val predicted = row.indices.sumOf { row[it] * b[it] }
            ssRes += (y[k] - predicted) * (y[k] - predicted)
            ssTot += (y[k] - mean) * (y[k] - mean)
        }
        return if (ssTot > 0.0) 1.0 - ssRes / ssTot else 1.0
    }
}
