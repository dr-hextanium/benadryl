package org.firstinspires.ftc.teamcode.pedroPathing

import com.pedropathing.math.Pose

/**
 * Last trustworthy follower pose, for the auto to teleop handoff.
 *
 * Pedro 2.1.x issue #160 returned (0, 0, 0) from `follower.getPose()` at the end of an OpMode. 3.x
 * closed it, but a pose read in stop() is still not trusted: the Pinpoint can drop out, and 3.x
 * passes NaN straight through (no isLocalizationNAN). Call [track] once per loop with the follower's pose, and at
 * stop save [pose] instead of reading the follower again. This depends only on [Pose], so it
 * survives a Pedro version switch unchanged.
 *
 * Wired into `core/Robot`: read() tracks, stop() saves the tracked pose.
 */
class PoseGuard {
    /** Most recent plausible pose, or null if none has been seen. */
    var pose: Pose? = null
        private set

    /** Keep [current] if it is plausible. No allocation. */
    fun track(current: Pose?) {
        if (current != null && isPlausible(current)) pose = current
    }

    fun reset() {
        pose = null
    }

    companion object {
        /** Finite, and not the exact origin that #160 returns. A real robot never sits at exactly (0, 0, 0). */
        @JvmStatic
        fun isPlausible(p: Pose): Boolean =
            p.x().isFinite() && p.y().isFinite() && p.heading().isFinite() &&
                !(p.x() == 0.0 && p.y() == 0.0 && p.heading() == 0.0)
    }
}
