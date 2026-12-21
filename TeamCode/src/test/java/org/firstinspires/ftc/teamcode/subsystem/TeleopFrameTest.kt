package org.firstinspires.ftc.teamcode.subsystem

import org.junit.Assert.assertEquals
import org.junit.Test
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/** Pedro 2.1.2 setTeleOpDrive semantics, reproduced for 3.x Follower.manual (robot-frame powers). */
class TeleopFrameTest {
    private val out = DoubleArray(3)

    private fun robot(f: Double, s: Double, t: Double, robotCentric: Boolean, h: Double, off: Double) =
        TeleopFrame.toRobot(f, s, t, robotCentric, h, off, out).copyOf()

    @Test
    fun rightAfterResetHeadingStickForwardIsRobotForward() {
        // resetHeading sets offset = current heading; 0 and pi offsets would hide a sign error.
        val r = robot(1.0, 0.0, 0.0, false, 0.7, 0.7)
        assertEquals(1.0, r[0], 1e-12)
        assertEquals(0.0, r[1], 1e-12)
    }

    @Test
    fun fieldCentricRotatesByOffsetMinusHeading() {
        val h = 0.7
        val off = 0.2
        val r = robot(1.0, 0.0, 0.3, false, h, off)
        assertEquals(cos(off - h), r[0], 1e-12)
        assertEquals(sin(off - h), r[1], 1e-12)
        assertEquals(0.3, r[2], 0.0)
    }

    @Test
    fun robotCentricIgnoresHeading() {
        val r = robot(0.4, -0.5, -0.2, true, 2.0, 0.0)
        assertEquals(0.4, r[0], 1e-12)
        assertEquals(-0.5, r[1], 1e-12)
        assertEquals(-0.2, r[2], 0.0)
    }

    @Test
    fun magnitudeClampedToOneAndNonFiniteHeadingStopsTranslation() {
        val r = robot(1.0, 1.0, 5.0, true, 0.0, 0.0)
        assertEquals(1.0 / sqrt(2.0), r[0], 1e-12)
        assertEquals(1.0, r[2], 0.0)
        val n = robot(1.0, 0.0, 0.5, false, Double.NaN, 0.0)
        assertEquals(0.0, n[0], 0.0)
        assertEquals(0.0, n[1], 0.0)
        assertEquals(0.5, n[2], 0.0)
    }
}
