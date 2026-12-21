package org.firstinspires.ftc.teamcode.control

import kotlin.math.sqrt

/**
 * Trapezoidal motion profile over (position, velocity) states, bounded by [maxVelocity] and
 * [maxAcceleration]. A port of WPILib's TrapezoidProfile: arbitrary start and goal velocities,
 * either direction of travel, planned in a canonical +position frame and mirrored back.
 *
 * Two ways to use it:
 * - One-shot plan: [totalTime] gives the duration and [calculate] samples the state at any time.
 * - Reference governor ([Governor]): each loop, advance the setpoint by `dt` toward the target,
 *   re-planning from where it is. A moving target is then handled like a step, with velocity and
 *   acceleration always bounded. The governor allocates nothing per loop.
 */
class TrapezoidalProfile(val maxVelocity: Double, val maxAcceleration: Double) {
    init {
        require(maxVelocity > 0.0) { "maxVelocity must be > 0, was $maxVelocity" }
        require(maxAcceleration > 0.0) { "maxAcceleration must be > 0, was $maxAcceleration" }
    }

    /** A point on the profile: [position] in the profiled unit, [velocity] in unit per second. */
    data class State(val position: Double = 0.0, val velocity: Double = 0.0)

    // Plan of the most recent call, in the canonical +position frame. Reused to avoid allocation.
    private var direction = 1.0
    private var initialPos = 0.0
    private var initialVel = 0.0
    private var goalPos = 0.0
    private var goalVel = 0.0
    private var endAccel = 0.0
    private var endFullSpeed = 0.0
    private var endDecel = 0.0

    // Output of the most recent [sample].
    private var outPosition = 0.0
    private var outVelocity = 0.0

    private fun plan(currentPos: Double, currentVel: Double, targetPos: Double, targetVel: Double) {
        direction = if (currentPos > targetPos) -1.0 else 1.0
        initialPos = currentPos * direction
        initialVel = (currentVel * direction).coerceAtMost(maxVelocity)
        goalPos = targetPos * direction
        goalVel = targetVel * direction

        // Treat the move as a full trapezoid from and to rest by adding back the phantom
        // accel/decel segments that non-zero endpoint velocities imply.
        val cutoffBegin = initialVel / maxAcceleration
        val cutoffDistBegin = cutoffBegin * cutoffBegin * maxAcceleration / 2.0
        val cutoffEnd = goalVel / maxAcceleration
        val cutoffDistEnd = cutoffEnd * cutoffEnd * maxAcceleration / 2.0

        val fullTrapezoidDist = cutoffDistBegin + (goalPos - initialPos) + cutoffDistEnd
        var accelerationTime = maxVelocity / maxAcceleration
        var fullSpeedDist = fullTrapezoidDist - accelerationTime * accelerationTime * maxAcceleration

        if (fullSpeedDist < 0.0) { // never reaches cruise: triangular profile
            accelerationTime = sqrt(fullTrapezoidDist / maxAcceleration)
            fullSpeedDist = 0.0
        }

        endAccel = accelerationTime - cutoffBegin
        endFullSpeed = endAccel + fullSpeedDist / maxVelocity
        endDecel = endFullSpeed + accelerationTime - cutoffEnd
    }

    private fun sample(t: Double) {
        val tt = t.coerceAtLeast(0.0)
        val pos: Double
        val vel: Double
        when {
            tt < endAccel -> {
                vel = initialVel + tt * maxAcceleration
                pos = initialPos + (initialVel + tt * maxAcceleration / 2.0) * tt
            }
            tt < endFullSpeed -> {
                vel = maxVelocity
                pos = initialPos +
                    (initialVel + endAccel * maxAcceleration / 2.0) * endAccel +
                    maxVelocity * (tt - endAccel)
            }
            tt <= endDecel -> {
                val timeLeft = endDecel - tt
                vel = goalVel + timeLeft * maxAcceleration
                pos = goalPos - (goalVel + timeLeft * maxAcceleration / 2.0) * timeLeft
            }
            else -> {
                vel = goalVel
                pos = goalPos
            }
        }
        outPosition = pos * direction
        outVelocity = vel * direction
    }

    /** The profiled state [t] seconds after a move from [current] to [goal] begins. */
    fun calculate(t: Double, current: State, goal: State): State {
        plan(current.position, current.velocity, goal.position, goal.velocity)
        sample(t)
        return State(outPosition, outVelocity)
    }

    /** Seconds to travel from [current] to [goal] under the constraints. */
    fun totalTime(current: State, goal: State): Double {
        plan(current.position, current.velocity, goal.position, goal.velocity)
        return endDecel
    }

    /**
     * Allocation-free reference governor: holds a setpoint ([position], [velocity]) and advances it
     * toward a goal each loop under the profile's limits.
     */
    class Governor(val profile: TrapezoidalProfile) {
        var position: Double = 0.0
            private set
        var velocity: Double = 0.0
            private set

        /** Snap the setpoint to [position] at [velocity], e.g. the measured state at enable. */
        @JvmOverloads
        fun reset(position: Double, velocity: Double = 0.0) {
            this.position = position
            this.velocity = velocity
        }

        /** Advance the setpoint by [dt] seconds toward ([goalPosition], [goalVelocity]). */
        @JvmOverloads
        fun update(dt: Double, goalPosition: Double, goalVelocity: Double = 0.0) {
            if (dt <= 0.0) return
            profile.plan(position, velocity, goalPosition, goalVelocity)
            profile.sample(dt)
            position = profile.outPosition
            velocity = profile.outVelocity
        }
    }
}
