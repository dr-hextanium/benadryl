package org.firstinspires.ftc.teamcode.subsystem

import kotlin.math.abs

/**
 * Turret angle to servo position mapping, and the soft limits.
 *
 * Geometry (docs/CAD.md, Turret): two ganged Axon Minis drive 80T gears into a 20T pinion, whose
 * shaft carries a 33T gear on the 115T ring: turret angle = (80/20)(33/115) x servo angle =
 * [CAD_RATIO] x servo angle.
 *
 * Conventions: turret angle in degrees relative to the robot, 0 = facing robot forward, positive
 * counter-clockwise seen from above (same sense as Pedro heading). Servo position p in [0, 1]
 * sweeps [servoRangeDeg] of servo travel; [centerPosition] is the position at turret 0.
 * [inverted] flips which way increasing position turns the turret.
 *
 * Pure and allocation-free; fields are plain vars so the subsystem can refresh them from config
 * each loop.
 */
class TurretMapping(
    @JvmField var ratio: Double = CAD_RATIO,
    @JvmField var servoRangeDeg: Double = 355.0,
    @JvmField var centerPosition: Double = 0.5,
    @JvmField var inverted: Boolean = false,
    @JvmField var softMinDeg: Double = -150.0,
    @JvmField var softMaxDeg: Double = 150.0,
) {
    private val sign: Double get() = if (inverted) -1.0 else 1.0

    /** Turret degrees per unit of servo position. */
    val degPerPosition: Double get() = ratio * servoRangeDeg

    fun positionFor(turretDeg: Double): Double = centerPosition + sign * turretDeg / degPerPosition

    fun turretDegFor(position: Double): Double = sign * (position - centerPosition) * degPerPosition

    /** Lowest commandable turret angle: soft limit and servo travel, whichever is tighter. */
    val minDeg: Double get() = maxOf(minOf(softMinDeg, softMaxDeg), minOf(turretDegFor(0.0), turretDegFor(1.0)))

    /** Highest commandable turret angle. */
    val maxDeg: Double get() = minOf(maxOf(softMinDeg, softMaxDeg), maxOf(turretDegFor(0.0), turretDegFor(1.0)))

    /** Clamp to the commandable range. NaN stays NaN so the caller can reject it. */
    fun clamp(turretDeg: Double): Double = if (turretDeg.isNaN()) turretDeg else turretDeg.coerceIn(minDeg, maxDeg)

    /**
     * Best commandable angle for a desired robot-relative direction. Tries every equivalent angle
     * (desired + k*360) inside the limits and picks the one closest to [currentDeg], so the turret
     * never unwinds the long way when a shorter equivalent exists. If none is reachable (target
     * behind the robot, in the dead zone), holds the limit nearest to the target direction.
     */
    fun resolve(desiredDeg: Double, currentDeg: Double): Double {
        if (!desiredDeg.isFinite()) return clamp(currentDeg)
        val lo = minDeg
        val hi = maxDeg
        if (lo > hi) return clamp(currentDeg)
        val base = wrap180(desiredDeg)
        var best = Double.NaN
        var bestDist = Double.POSITIVE_INFINITY
        for (k in -2..2) {
            val candidate = base + 360.0 * k
            if (candidate < lo || candidate > hi) continue
            val dist = abs(candidate - currentDeg)
            if (dist < bestDist) {
                best = candidate
                bestDist = dist
            }
        }
        if (!best.isNaN()) return best
        val toLo = abs(wrap180(base - lo))
        val toHi = abs(wrap180(base - hi))
        return if (toLo <= toHi) lo else hi
    }

    companion object {
        const val CAD_RATIO = (80.0 / 20.0) * (33.0 / 115.0)

        /** Wrap to (-180, 180]. */
        fun wrap180(deg: Double): Double {
            var d = deg % 360.0
            if (d <= -180.0) d += 360.0
            if (d > 180.0) d -= 360.0
            return d
        }
    }
}

/** Turret control mode, in fallback order. */
enum class TurretMode { AIM, FIXED, MANUAL }
