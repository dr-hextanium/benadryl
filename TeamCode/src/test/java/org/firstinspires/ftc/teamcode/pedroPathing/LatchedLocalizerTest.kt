package org.firstinspires.ftc.teamcode.pedroPathing

import com.pedropathing.localization.Localizer
import com.pedropathing.localization.MotionState
import com.pedropathing.math.Pose
import org.junit.Assert.assertEquals
import org.junit.Test

class LatchedLocalizerTest {
    private class CountingLocalizer : Localizer {
        var reads = 0
        override fun setPose(pose: Pose) {}
        override fun state(): MotionState = MotionState.zero()
        override fun update() {
            reads++
        }
        override fun reset() {}
    }

    @Test
    fun refreshThenUpdateReadsOnce() {
        val inner = CountingLocalizer()
        val latched = LatchedLocalizer(inner)
        latched.refresh()
        latched.update()
        assertEquals(1, inner.reads)
        latched.refresh()
        latched.update()
        assertEquals(2, inner.reads)
    }

    @Test
    fun updateWithoutRefreshReadsEveryTime() {
        val inner = CountingLocalizer()
        val latched = LatchedLocalizer(inner)
        latched.update()
        latched.update()
        assertEquals(2, inner.reads)
    }
}
