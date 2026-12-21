package org.firstinspires.ftc.teamcode.auto

import com.pedropathing.follower.Follower
import com.pedropathing.geometry.BezierLine
import com.pedropathing.geometry.Pose
import com.pedropathing.paths.PathChain
import org.firstinspires.ftc.teamcode.field.FieldPose
import org.firstinspires.ftc.teamcode.pedroPathing.PoseGuard

/**
 * The ONLY auto file that calls Pedro (2.1.2). A Pedro 3 migration rewrites this file and nothing
 * else in auto/.
 *
 * Kept deliberately to the API shared by 2.1.2 and 3.x: BezierLine segments, 2-argument linear or
 * constant heading per segment (no 3-argument linear, no piecewise heading: NPE #207 in 3.x), and
 * the NO-ARG setGlobalDeceleration() (the 1-arg form mutates the static default constraints in
 * 2.1.2, PEDRO.md 5.3.3). Callbacks, path-end gating and stuck detection are ours (AutoGuards.kt,
 * AutoCommands.kt), not Pedro's.
 */
object PathFactory {
    fun pose(p: FieldPose): Pose = Pose(p.x, p.y, p.headingRad)

    /** One chain for the whole planned path, decelerating once at its end. */
    fun chain(follower: Follower, path: PlannedPath): PathChain {
        val builder = follower.pathBuilder()
        for (i in 0 until path.segmentCount) {
            val a = path.waypoints[i]
            val b = path.waypoints[i + 1]
            builder.addPath(BezierLine(pose(a), pose(b)))
            if (path.isTurning(i)) {
                builder.setLinearHeadingInterpolation(a.headingRad, b.headingRad)
            } else {
                builder.setConstantHeadingInterpolation(b.headingRad)
            }
        }
        // Chained segments do not stop at the joins; braking is planned over the whole chain.
        if (path.segmentCount > 1) builder.setGlobalDeceleration()
        return builder.build()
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
        get() {
            if (follower.isLocalizationNAN) return false
            return PoseGuard.isPlausible(follower.pose) && trusted()
        }

    override val x: Double get() = follower.pose.x
    override val y: Double get() = follower.pose.y
    override val headingRad: Double get() = follower.pose.heading
    override val speedInPerSec: Double get() = follower.velocity.magnitude
    override val turnRateRadPerSec: Double get() = follower.angularVelocity

    override fun follow(path: PlannedPath, maxPower: Double) {
        follower.setMaxPower(maxPower)
        follower.followPath(PathFactory.chain(follower, path), true)
    }

    override fun stop() {
        follower.breakFollowing()
    }

    override fun setPose(pose: FieldPose) {
        follower.setStartingPose(PathFactory.pose(pose))
    }
}
