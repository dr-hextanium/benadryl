package org.firstinspires.ftc.teamcode.field

import org.firstinspires.ftc.teamcode.control.ShotEnvelope
import org.firstinspires.ftc.teamcode.control.ShotModel
import org.firstinspires.ftc.teamcode.core.Field
import org.firstinspires.ftc.teamcode.subsystem.TurretConfig
import kotlin.math.acos
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

/**
 * Turret aim at a CELL opening from a robot pose.
 *
 * Conventions match subsystem.TurretMapping: robot-relative turret angle in degrees, 0 = robot
 * forward, counter-clockwise positive. Field angle in radians, Pedro sense. Distance is
 * horizontal, from the turret pivot (not the robot center) to the opening center.
 *
 * Allocation-free per loop: [solve] writes into a caller-owned [AimSolution].
 */
class AimSolver @JvmOverloads constructor(@JvmField val config: Config = Config()) {
    class Config {
        /** Turret axis in the robot frame: 0.60 in forward of center, centered (docs/CAD.md). */
        @JvmField var pivotForwardIn = 0.60
        @JvmField var pivotLeftIn = 0.0
        /**
         * Commandable turret range: usable servo travel and soft limits, from [TurretConfig], the
         * single source of truth (about +/-200.9 deg by default, so every direction is reachable).
         */
        val softMinDeg: Double get() = TurretConfig.minDeg
        val softMaxDeg: Double get() = TurretConfig.maxDeg
        /**
         * Range check: the shot model's envelope (robust rpm window at this distance and approach
         * angle, pivot to opening, horizontal). The shared `shot.*` model unless a test swaps it.
         */
        @JvmField var model: ShotModel = ShotEnvelope.model
        /** Max angle between the shot's horizontal direction and the opening's outward normal. */
        @JvmField var maxApproachDeg = 65.0
        /** Pose plausibility: robot center may be at most this far outside the inner walls. */
        @JvmField var wallSlackIn = 2.0
        /** Velocity lead. OFF by default: reliability first. */
        @JvmField var leadEnabled = false
        /** Mean horizontal ball speed for time of flight, in/s. Tune before enabling lead. */
        @JvmField var ballHorizontalSpeedInPerSec = 250.0
        @JvmField var maxLeadIn = 18.0
    }

    enum class Status { OK, POSE_IMPLAUSIBLE, WRONG_SIDE, OUT_OF_RANGE, OUTSIDE_TURRET_LIMITS }

    /**
     * Solve into [out]. Velocity is the robot's field velocity in in/s; pass 0 when unknown. It is
     * ignored unless [Config.leadEnabled].
     */
    @JvmOverloads
    fun solve(
        robotX: Double,
        robotY: Double,
        robotHeadingRad: Double,
        target: CellOpening,
        out: AimSolution,
        velX: Double = 0.0,
        velY: Double = 0.0,
    ): AimSolution {
        val c = config
        out.posePlausible = isPlausible(robotX, robotY, robotHeadingRad)
        if (!out.posePlausible) {
            out.fieldRad = Double.NaN
            out.turretDeg = Double.NaN
            out.distanceIn = Double.NaN
            out.approachDeg = Double.NaN
            out.onOpeningSide = false
            out.inRange = false
            out.withinTurretLimits = false
            out.status = Status.POSE_IMPLAUSIBLE
            return out
        }
        val cosH = cos(robotHeadingRad)
        val sinH = sin(robotHeadingRad)
        val px = robotX + c.pivotForwardIn * cosH - c.pivotLeftIn * sinH
        val py = robotY + c.pivotForwardIn * sinH + c.pivotLeftIn * cosH

        var tx = target.center.x
        var ty = target.center.y
        var dist = hypot(tx - px, ty - py)
        if (c.leadEnabled && (velX != 0.0 || velY != 0.0) && velX.isFinite() && velY.isFinite() &&
            c.ballHorizontalSpeedInPerSec > 0.0
        ) {
            // Ball inherits robot velocity; aim at the target shifted against it. Two fixed-point passes.
            repeat(2) {
                val tof = dist / c.ballHorizontalSpeedInPerSec
                var lx = velX * tof
                var ly = velY * tof
                val lead = hypot(lx, ly)
                if (lead > c.maxLeadIn) {
                    lx *= c.maxLeadIn / lead
                    ly *= c.maxLeadIn / lead
                }
                tx = target.center.x - lx
                ty = target.center.y - ly
                dist = hypot(tx - px, ty - py)
            }
        }

        val fieldRad = atan2(ty - py, tx - px)
        out.fieldRad = fieldRad
        out.turretDeg = Angles.wrap180(Math.toDegrees(Angles.wrapPi(fieldRad - robotHeadingRad)))
        out.distanceIn = dist

        // Horizontal approach: from the pivot toward the opening must run against the outward normal.
        val nx = target.normal.x
        val ny = target.normal.y
        val nh = hypot(nx, ny)
        val toPivotX = px - target.center.x
        val toPivotY = py - target.center.y
        val toPivotLen = hypot(toPivotX, toPivotY)
        var approachDeg = Double.NaN
        out.onOpeningSide = if (nh < 1e-9 || toPivotLen < 1e-9) {
            false
        } else {
            val cosApproach = (toPivotX * nx + toPivotY * ny) / (nh * toPivotLen)
            approachDeg = Math.toDegrees(acos(cosApproach.coerceIn(-1.0, 1.0)))
            cosApproach > 0.0 && cosApproach >= cos(Math.toRadians(c.maxApproachDeg))
        }
        out.approachDeg = approachDeg
        out.inRange = out.onOpeningSide && c.model.isLegal(dist, approachDeg)
        out.withinTurretLimits = reachable(out.turretDeg)
        out.status = when {
            !out.onOpeningSide -> Status.WRONG_SIDE
            !out.inRange -> Status.OUT_OF_RANGE
            !out.withinTurretLimits -> Status.OUTSIDE_TURRET_LIMITS
            else -> Status.OK
        }
        return out
    }

    /** Allocating convenience for init-time and tests. */
    fun solve(pose: FieldPose, target: CellOpening): AimSolution =
        solve(pose.x, pose.y, pose.headingRad, target, AimSolution())

    /**
     * True if some equivalent of [turretDeg] (k * 360) is commandable. The Turret picks the
     * equivalent nearest its current angle ([org.firstinspires.ftc.teamcode.subsystem.TurretMapping.resolve]).
     */
    fun reachable(turretDeg: Double): Boolean = TurretConfig.reachable(turretDeg)

    private fun isPlausible(x: Double, y: Double, h: Double): Boolean {
        if (!x.isFinite() || !y.isFinite() || !h.isFinite()) return false
        if (x == 0.0 && y == 0.0 && h == 0.0) return false
        val lo = Field.WALL_INNER_MIN - config.wallSlackIn
        val hi = Field.WALL_INNER_MAX + config.wallSlackIn
        return x in lo..hi && y in lo..hi
    }
}

/** Mutable aim result, reused every loop. [valid] is the one flag to gate auto-aim and feeding. */
class AimSolution {
    @JvmField var fieldRad = Double.NaN
    @JvmField var turretDeg = Double.NaN
    @JvmField var distanceIn = Double.NaN
    /**
     * Angle between the horizontal shot and the opening's outward normal, degrees (0 = straight
     * on). The shot model's rpm window depends on it, so the shooter speed lookup takes it too.
     */
    @JvmField var approachDeg = Double.NaN
    @JvmField var posePlausible = false
    @JvmField var onOpeningSide = false
    @JvmField var inRange = false
    @JvmField var withinTurretLimits = false
    @JvmField var status = AimSolver.Status.POSE_IMPLAUSIBLE

    val valid: Boolean get() = status == AimSolver.Status.OK
}
