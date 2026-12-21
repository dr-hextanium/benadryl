package org.firstinspires.ftc.teamcode.control

/**
 * Piecewise-linear lookup table. Queries clamp flat outside the table (never extrapolate) and
 * allocate nothing, so `lut[x]` is safe in the loop.
 *
 * ```
 * val lut = InterpLUT().add(0.0, 0.0).add(10.0, 100.0)
 * lut[5.0] // 50.0
 * ```
 *
 * Points may be added in any order; the table sorts itself on the first query after a change
 * (or call [createLUT] at init to keep that work out of the loop). Duplicate x values keep the
 * first point.
 */
class InterpLUT {
    private val pending = ArrayList<Pair<Double, Double>>()
    private var xs = DoubleArray(0)
    private var ys = DoubleArray(0)
    private var built = false

    val size: Int get() = pending.size

    /** Add a point. Returns this table for chaining. */
    fun add(x: Double, y: Double): InterpLUT {
        require(x.isFinite() && y.isFinite()) { "points must be finite, was ($x, $y)" }
        pending.add(x to y)
        built = false
        return this
    }

    /** Sort and pack the points. Optional; the first query after a change does it too. */
    fun createLUT() {
        val sorted = pending.sortedBy { it.first }.distinctBy { it.first }
        xs = DoubleArray(sorted.size) { sorted[it].first }
        ys = DoubleArray(sorted.size) { sorted[it].second }
        built = true
    }

    /** Interpolated y at [x], clamped to the end values outside the table. */
    operator fun get(x: Double): Double {
        require(pending.isNotEmpty()) { "LUT must have at least one point before querying." }
        if (!built) createLUT()
        return interpolate(xs, ys, xs.size, x)
    }

    internal companion object {
        /**
         * Clamped linear interpolation over the first [n] entries of sorted [xs] and [ys].
         * Binary search, no allocation. [n] must be > 0.
         */
        fun interpolate(xs: DoubleArray, ys: DoubleArray, n: Int, x: Double): Double {
            if (x <= xs[0]) return ys[0]
            if (x >= xs[n - 1]) return ys[n - 1]
            var lo = 0
            var hi = n - 1
            while (hi - lo > 1) {
                val mid = (lo + hi) ushr 1
                if (xs[mid] <= x) lo = mid else hi = mid
            }
            val span = xs[hi] - xs[lo]
            if (span <= 0.0) return ys[lo]
            return ys[lo] + (x - xs[lo]) / span * (ys[hi] - ys[lo])
        }
    }
}
