package org.firstinspires.ftc.teamcode.control

import java.util.Locale
import kotlin.math.abs

/**
 * Empirical shot table: hand-captured `(distance -> launcher velocity, hood position)` points,
 * interpolated piecewise-linearly and held flat outside the captured range. A launcher must never
 * extrapolate its speed to a distance nobody tested.
 *
 * Units are the caller's: distance in inches, velocity in whatever the launcher closes its loop
 * on (ticks per second), hood as a servo position. Capture points with a tuner, persist them
 * through Tunables, and reload them with [capture] at init.
 *
 * Queries ([velocityAt], [hoodAt]) are allocation-free and return NaN on an empty table, so a
 * caller can fall back to fixed presets. [capture] and [deleteNearest] allocate; use them from
 * tuners, not the match loop.
 *
 * jimmy-2 lesson: pick presets or a table up front, not both on the default path.
 */
class ShotTable @JvmOverloads constructor(
    /** Two captures closer than this (inches) are the same point: the newer one overwrites. */
    var mergeDistance: Double = 1.0,
) {
    data class Shot(val distance: Double, val velocity: Double, val hood: Double)

    private val shotList = ArrayList<Shot>()
    private var distances = DoubleArray(0)
    private var velocities = DoubleArray(0)
    private var hoods = DoubleArray(0)

    /** Captured shots, sorted by distance. */
    val shots: List<Shot> get() = shotList

    val size: Int get() = shotList.size

    val isEmpty: Boolean get() = shotList.isEmpty()

    /**
     * Add the shot at [distance], or overwrite the existing one within [mergeDistance].
     * Returns true if it replaced an existing point.
     */
    fun capture(distance: Double, velocity: Double, hood: Double): Boolean {
        require(distance.isFinite() && velocity.isFinite() && hood.isFinite()) {
            "shot must be finite, was ($distance, $velocity, $hood)"
        }
        val index = shotList.indexOfFirst { abs(it.distance - distance) <= mergeDistance }
        val shot = Shot(distance, velocity, hood)
        if (index >= 0) shotList[index] = shot else shotList.add(shot)
        rebuild()
        return index >= 0
    }

    /** Remove and return the shot nearest [distance], or null when empty. */
    fun deleteNearest(distance: Double): Shot? {
        val nearest = shotList.minByOrNull { abs(it.distance - distance) } ?: return null
        shotList.remove(nearest)
        rebuild()
        return nearest
    }

    fun clear() {
        shotList.clear()
        rebuild()
    }

    /** Interpolated launcher velocity at [distance]; NaN when empty. */
    fun velocityAt(distance: Double): Double =
        if (isEmpty) Double.NaN else InterpLUT.interpolate(distances, velocities, size, distance)

    /** Interpolated hood position at [distance]; NaN when empty. */
    fun hoodAt(distance: Double): Double =
        if (isEmpty) Double.NaN else InterpLUT.interpolate(distances, hoods, size, distance)

    private fun rebuild() {
        shotList.sortBy { it.distance }
        distances = DoubleArray(size) { shotList[it].distance }
        velocities = DoubleArray(size) { shotList[it].velocity }
        hoods = DoubleArray(size) { shotList[it].hood }
    }

    /**
     * Least-squares polynomial of one field against distance, low order first
     * (`c0 + c1*d + c2*d^2 ...`). For readout only, never the live model. Empty when there are
     * fewer than `degree + 1` points or the system is singular. Keep degree at 2 or below: raw
     * distance normal equations become ill-conditioned fast.
     */
    fun fitPolynomial(degree: Int, select: (Shot) -> Double): DoubleArray {
        val deg = degree.coerceAtLeast(0)
        if (size < deg + 1) return DoubleArray(0)
        val cols = deg + 1
        val ata = Array(cols) { DoubleArray(cols) }
        val aty = DoubleArray(cols)
        val powers = DoubleArray(2 * deg + 1)
        for (shot in shotList) {
            val y = select(shot)
            powers[0] = 1.0
            for (p in 1 until powers.size) powers[p] = powers[p - 1] * shot.distance
            for (r in 0 until cols) {
                for (c in 0 until cols) ata[r][c] += powers[r + c]
                aty[r] += powers[r] * y
            }
        }
        return solve(ata, aty)
    }

    /** Human-readable dump of every point plus quadratic fits, for the driver station. */
    fun readout(fitDegree: Int = 2): String {
        if (isEmpty) return "ShotTable: empty (use presets)\n"
        val sb = StringBuilder("ShotTable: $size points\n")
        for (s in shotList) {
            sb.append(String.format(Locale.US, "d=%.1f  v=%.1f  hood=%.3f\n", s.distance, s.velocity, s.hood))
        }
        sb.append("velocity(d) = ").append(formatFit(fitPolynomial(fitDegree) { it.velocity })).append('\n')
        sb.append("hood(d) = ").append(formatFit(fitPolynomial(fitDegree) { it.hood })).append('\n')
        return sb.toString()
    }

    private companion object {
        /** Gauss-Jordan elimination with partial pivoting. Empty on a singular system. */
        fun solve(a: Array<DoubleArray>, b: DoubleArray): DoubleArray {
            val n = b.size
            val m = Array(n) { r -> DoubleArray(n + 1).also { row -> a[r].copyInto(row); row[n] = b[r] } }
            for (col in 0 until n) {
                var pivot = col
                for (r in col + 1 until n) if (abs(m[r][col]) > abs(m[pivot][col])) pivot = r
                if (abs(m[pivot][col]) < 1e-12) return DoubleArray(0)
                val tmp = m[col]
                m[col] = m[pivot]
                m[pivot] = tmp
                for (r in 0 until n) {
                    if (r == col) continue
                    val factor = m[r][col] / m[col][col]
                    for (c in col..n) m[r][c] -= factor * m[col][c]
                }
            }
            return DoubleArray(n) { r -> m[r][n] / m[r][r] }
        }

        fun formatFit(coeffs: DoubleArray): String {
            if (coeffs.isEmpty()) return "(too few points)"
            return coeffs.indices.joinToString(" + ") { i ->
                when (i) {
                    0 -> String.format(Locale.US, "%.4g", coeffs[0])
                    1 -> String.format(Locale.US, "%.4g*d", coeffs[1])
                    else -> String.format(Locale.US, "%.4g*d^%d", coeffs[i], i)
                }
            }
        }
    }
}
