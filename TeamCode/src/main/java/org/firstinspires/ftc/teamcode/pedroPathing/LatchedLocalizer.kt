package org.firstinspires.ftc.teamcode.pedroPathing

import com.pedropathing.localization.Localizer
import com.pedropathing.localization.MotionState
import com.pedropathing.math.Pose

/**
 * Splits Pedro 3's `Follower.update()` into "read the pose" and "drive on it".
 *
 * 3.x `Follower.update()` reads the localizer and writes the wheels in one call, so a subsystem
 * could only judge a pose after Pedro had already driven on it. core/Robot instead calls [refresh]
 * in its read phase (the only Pinpoint I2C read of the loop), lets the subsystems validate the
 * pose, and calls `follower.update()` in its write phase. That update finds the refresh flag set and
 * skips the second read.
 *
 * Code that never calls [refresh] (the tuners) gets the normal behavior: every update() reads.
 */
class LatchedLocalizer(val inner: Localizer) : Localizer {
    private var refreshed = false

    /** Read the sensor now; the next [update] is then free. */
    fun refresh() {
        inner.update()
        refreshed = true
    }

    override fun update() {
        if (refreshed) {
            refreshed = false
            return
        }
        inner.update()
    }

    override fun state(): MotionState = inner.state()

    override fun setPose(pose: Pose) = inner.setPose(pose)

    override fun reset() = inner.reset()

    override fun debug(): MutableMap<String, Any> = inner.debug()
}
