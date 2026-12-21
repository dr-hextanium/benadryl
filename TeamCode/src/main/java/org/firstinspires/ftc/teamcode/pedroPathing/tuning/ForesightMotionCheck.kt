package org.firstinspires.ftc.teamcode.pedroPathing.tuning

import com.pedropathing.drivetrain.Drivetrain
import com.pedropathing.localization.Localizer
import com.pedropathing.math.Pose
import com.qualcomm.robotcore.util.ElapsedTime
import kotlin.math.abs
import kotlin.math.max

/**
 * Port of Quickstart master (d06a187) ForesightTuner.java MotionCheck: stops a Foresight step and
 * fails it when the localizer returns non-finite values, the robot moves along the wrong axis or the
 * wrong way, stops making progress, or takes too long.
 */
internal class MotionCheck(private val forward: Boolean, private val maxSeconds: Double) {
    private val timer = ElapsedTime()
    private val progressTimer = ElapsedTime()
    private var start: Pose = Pose.zero()
    private var direction = 1
    private var furthest = 0.0
    private var directionChecked = false

    init {
        reset(Pose.zero(), 1)
    }

    fun reset(start: Pose, direction: Int) {
        this.start = start
        this.direction = direction
        furthest = 0.0
        directionChecked = false
        timer.reset()
        progressTimer.reset()
    }

    fun check(localizer: Localizer, drivetrain: Drivetrain) {
        val pose = localizer.pose()
        if (!pose.x().isFinite() || !pose.y().isFinite() || !pose.heading().isFinite()) {
            fail(drivetrain, "localizer returned $pose, check the localizer config")
        }

        val main = (if (forward) pose.x() - start.x() else pose.y() - start.y()) * direction
        val cross = if (forward) pose.y() - start.y() else pose.x() - start.x()
        val twist = localizer.twist().toVector2D()
        val velocity = (if (forward) twist.x() else twist.y()) * direction

        if (abs(cross) > max(WRONG_AXIS_INCHES, abs(main))) {
            fail(drivetrain, "robot moved along the wrong axis, check pod ports and directions")
        }

        if (!directionChecked && (timer.seconds() > DIRECTION_SECONDS || abs(main) > DIRECTION_INCHES)) {
            if (velocity < -1) fail(drivetrain, "robot moved the wrong way, check motor directions and rollers")
            if (velocity > 1) directionChecked = true
        }

        if (main > furthest + PROGRESS_INCHES) {
            furthest = main
            progressTimer.reset()
        }
        if (progressTimer.seconds() > PROGRESS_SECONDS) fail(drivetrain, "robot isn't moving, check motors and localizer")
        if (timer.seconds() > maxSeconds) fail(drivetrain, "robot took too long, check localizer")
    }

    private fun fail(drivetrain: Drivetrain, message: String): Nothing {
        drivetrain.stop()
        throw IllegalStateException(message)
    }

    private companion object {
        const val PROGRESS_SECONDS = 2.0
        const val PROGRESS_INCHES = 1.0
        const val WRONG_AXIS_INCHES = 12.0
        const val DIRECTION_SECONDS = 0.3
        const val DIRECTION_INCHES = 2.0
    }
}
