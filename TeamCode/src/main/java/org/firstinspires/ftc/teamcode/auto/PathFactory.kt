package org.firstinspires.ftc.teamcode.auto

import com.pedropathing.algorithm.Foresight
import com.pedropathing.api.Paths
import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import org.firstinspires.ftc.teamcode.field.FieldPose
import org.firstinspires.ftc.teamcode.pedroPathing.Constants
import org.firstinspires.ftc.teamcode.pedroPathing.PoseGuard
import kotlin.math.hypot

/**
 * The ONLY auto file that calls Pedro (3.0.2).
 *
 * Rules for 3.0.2 (PEDRO.md 8.3): straight Paths.line segments, 2-argument linear or constant
 * heading per segment. Never the 3-argument linear or piecewise heading (PiecewiseInterpolator NPE,
 * #207). Callbacks, path-end gating and stuck detection are ours (AutoGuards.kt ProgressWatch,
 * AutoCommands.kt DriveTo): 3.x has neither callbacks nor a stuck detector, and isBusy() stays true
 * forever for a blocked robot.
 */
object PathFactory {
    /** Shorter segments are dropped: 3.x Line throws on zero length. */
    const val MIN_SEGMENT_IN = 1e-3

    fun pose(p: FieldPose): Pose = Pose(p.x, p.y, p.headingRad)

    /**
     * One compound path for the whole planned path, or null when every segment is shorter than
     * [MIN_SEGMENT_IN] (a turn in place: hold the end pose instead). With pathSkip on, Foresight
     * carries momentum through the joins and brakes once, at the end.
     */
    fun chain(path: PlannedPath): Path? {
        val segments = ArrayList<Path>(path.segmentCount)
        for (i in 0 until path.segmentCount) {
            val a = path.waypoints[i]
            val b = path.waypoints[i + 1]
            if (hypot(b.x - a.x, b.y - a.y) < MIN_SEGMENT_IN) continue
            val line = Paths.line(pose(a), pose(b))
            segments += if (path.isTurning(i)) line.linear(a.headingRad, b.headingRad) else line.constant(b.headingRad)
        }
        return when (segments.size) {
            0 -> null
            1 -> segments[0]
            else -> Paths.path(*segments.toTypedArray())
        }
    }
}

/**
 * [PathFollower] over a Pedro [Follower]. The follower is updated once per loop by core/Robot;
 * this only reads it and hands it paths. [trusted] adds the drive's localization watchdog.
 */
class PedroPathFollower(
    private val follower: Follower,
    private val trusted: () -> Boolean = { true },
) : PathFollower {
    override val poseValid: Boolean
        // 3.x has no isLocalizationNAN; PoseGuard.isPlausible rejects non-finite values.
        get() = PoseGuard.isPlausible(follower.pose()) && trusted()

    override val x: Double get() = follower.pose().x()
    override val y: Double get() = follower.pose().y()
    override val headingRad: Double get() = follower.pose().heading()
    override val speedInPerSec: Double get() = follower.velocity().linSpeed()
    override val turnRateRadPerSec: Double get() = follower.velocity().omega

    /**
     * [maxPower] becomes Foresight's maxPathSpeed: a fraction of top SPEED, not a wheel-power cap as
     * in 2.x. Braking and corrections keep full authority. The modifier reverts when the path ends.
     */
    override fun follow(path: PlannedPath, maxPower: Double) {
        val built = PathFactory.chain(path)
        if (built == null) {
            follower.hold(PathFactory.pose(path.end))
            return
        }
        val speed = Constants.pathSpeed(maxPower)
        val algorithm = follower.algorithm()
        val capped = if (speed > 0.0 && speed < 1.0 && algorithm is Foresight) {
            built.with(algorithm.config.maxPathSpeed.at(speed))
        } else {
            built
        }
        follower.follow(capped)
    }

    override fun stop() {
        follower.stop()
    }

    override fun setPose(pose: FieldPose) {
        follower.setPose(PathFactory.pose(pose))
    }
}
