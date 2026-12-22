package org.firstinspires.ftc.teamcode.control

import kotlin.math.PI
import kotlin.math.atan
import kotlin.math.tan

/**
 * Physics seed for the shooter: flywheel rpm and CELL entry angle versus horizontal distance, for
 * a fixed-hood shooter. Drag-free, through [ProjectileSolver]. Pure, allocation-free, inches.
 *
 * Geometry (docs/CAD.md follow-up measurements, Dec 21): launch [launchAngleDeg] 58 +/- 3 deg above
 * horizontal, exit [exitHeightIn] 13.8 in above the floor, one 72 mm wheel with about 3 mm of ball
 * compression. Target (docs/GAME.md 3.5): the up-CELL opening center, 59.5 in above the floor
 * (bottom edge 53.5 in, 14 in opening tilted 60 deg).
 *
 * Entry: a ball must arrive descending [minEntryDeg] to [maxEntryDeg] (GAME.md: 20 to 45 deg
 * descending enters). Through a fixed point the descent angle has a closed form,
 * `tan(descent) = tan(launch) - 2 h / d`, so close shots arrive still rising and cannot enter.
 * The legal envelope is [minRangeIn]..[maxRangeIn]: entry legal and rpm at most [maxRpm].
 *
 * Ball speed is [slipEfficiency] times the wheel surface speed. 0.5 is the usual starting guess
 * for a single wheel against a fixed hood (the ball rolls along the hood, so it leaves at about
 * half the surface speed). Tune it from real shots: if the measured rpm for a distance is higher
 * than [flywheelRpm], lower the efficiency.
 */
class ShotModel {
    @JvmField var launchAngleDeg = 58.0
    @JvmField var exitHeightIn = 13.8
    @JvmField var targetHeightIn = 59.5
    @JvmField var wheelDiameterMm = 72.0
    @JvmField var slipEfficiency = 0.5
    @JvmField var minEntryDeg = 20.0
    @JvmField var maxEntryDeg = 45.0
    /** Highest rpm the envelope may ask for: 95% of the 4000 rpm flywheel free speed, for headroom. */
    @JvmField var maxRpm = 3800.0

    private val riseIn: Double get() = targetHeightIn - exitHeightIn
    private val launchRad: Double get() = Math.toRadians(launchAngleDeg)

    /** Ball exit speed (in/s) that passes through the opening center at [distanceIn]; NaN if none. */
    fun exitSpeedInPerSec(distanceIn: Double): Double =
        ProjectileSolver.solveExitSpeed(distanceIn * M_PER_IN, riseIn * M_PER_IN, launchRad) / M_PER_IN

    /** Flywheel rpm for [distanceIn]; NaN if unreachable or the inputs are unusable. */
    fun flywheelRpm(distanceIn: Double): Double {
        val v = exitSpeedInPerSec(distanceIn)
        val circumferenceIn = PI * wheelDiameterMm / 25.4
        if (!v.isFinite() || !(slipEfficiency > 0.0) || !(circumferenceIn > 0.0)) return Double.NaN
        return v / (slipEfficiency * circumferenceIn) * 60.0
    }

    /** Angle below horizontal at which the ball arrives, degrees. Negative = still rising. */
    fun entryDescentDeg(distanceIn: Double): Double {
        if (!(distanceIn > 0.0)) return Double.NaN
        return Math.toDegrees(atan(tan(launchRad) - 2.0 * riseIn / distanceIn))
    }

    fun entryLegal(distanceIn: Double): Boolean {
        val a = entryDescentDeg(distanceIn)
        return a.isFinite() && a >= minEntryDeg - EPS && a <= maxEntryDeg + EPS
    }

    fun isLegal(distanceIn: Double): Boolean {
        if (!entryLegal(distanceIn)) return false
        val rpm = flywheelRpm(distanceIn)
        return rpm.isFinite() && rpm <= maxRpm + EPS
    }

    /** Shortest legal distance, inches; NaN when no distance is legal. */
    val minRangeIn: Double
        get() {
            val lo = entryDistance(minEntryDeg)
            val hi = maxRangeIn
            return if (lo.isFinite() && hi.isFinite() && lo <= hi + EPS) lo else Double.NaN
        }

    /** Longest legal distance, inches; NaN when no distance is legal. */
    val maxRangeIn: Double
        get() {
            val lo = entryDistance(minEntryDeg)
            if (!lo.isFinite()) return Double.NaN
            val entryHi = entryDistance(maxEntryDeg).let { if (it.isFinite()) it else MAX_SEARCH_IN }
            if (fits(entryHi)) return entryHi
            if (!fits(lo)) return Double.NaN
            // Required speed rises with distance on the envelope (it starts past the minimum-speed
            // distance), so bisect for the rpm cap.
            var a = lo
            var b = entryHi
            repeat(60) {
                val mid = 0.5 * (a + b)
                if (fits(mid)) a = mid else b = mid
            }
            return a
        }

    /**
     * Fills [distances] and [rpms] with points spread evenly across the envelope, for seeding the
     * shot table. Returns how many were written (0 without an envelope).
     */
    fun seed(distances: DoubleArray, rpms: DoubleArray): Int {
        val n = minOf(distances.size, rpms.size)
        val lo = minRangeIn
        val hi = maxRangeIn
        if (n == 0 || !lo.isFinite() || !hi.isFinite()) return 0
        for (i in 0 until n) {
            val d = if (n == 1) lo else lo + (hi - lo) * i / (n - 1)
            distances[i] = d
            rpms[i] = flywheelRpm(d)
        }
        return n
    }

    private fun fits(distanceIn: Double): Boolean {
        val rpm = flywheelRpm(distanceIn)
        return rpm.isFinite() && rpm <= maxRpm
    }

    /** Distance at which the ball arrives descending [descentDeg]; NaN if it never does. */
    private fun entryDistance(descentDeg: Double): Double {
        val gap = tan(launchRad) - tan(Math.toRadians(descentDeg))
        if (!(gap > 0.0) || !(riseIn > 0.0)) return Double.NaN
        return 2.0 * riseIn / gap
    }

    private companion object {
        const val M_PER_IN = 0.0254
        const val EPS = 1e-9
        const val MAX_SEARCH_IN = 200.0
    }
}

/**
 * The robot's shot envelope: one shared [ShotModel] whose fields are the tunables
 * (`shot.<field>`, registered by ShooterConfig). The shooter seeds its distance table from it.
 * AimSolver's range check still uses its own placeholder (see AimSolver.Config.minRangeIn): the
 * auto shooting poses sit about 31 in from the CELL, inside the minimum legal distance.
 */
object ShotEnvelope {
    @JvmField val model = ShotModel()

    val minRangeIn: Double get() = model.minRangeIn
    val maxRangeIn: Double get() = model.maxRangeIn
}
