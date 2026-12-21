package org.firstinspires.ftc.teamcode.subsystem

import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorSimple
import org.firstinspires.ftc.teamcode.subsystem.DriveFallback.Action
import org.firstinspires.ftc.teamcode.subsystem.DriveFallback.Mode
import org.firstinspires.ftc.teamcode.testfakes.FakeDcMotorEx
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs

class DriveFallbackTest {
    private val fallback = DriveFallback(resumeLoops = 3)

    @Test
    fun healthyPoseStaysOnFollower() {
        repeat(10) { assertEquals(Action.NONE, fallback.update(poseUsable = true, headingTrusted = true)) }
        assertEquals(Mode.FOLLOWER, fallback.mode)
    }

    @Test
    fun badPoseGivesExactlyOneZeroedLoopThenDirect() {
        assertEquals(Action.ENTER, fallback.update(poseUsable = false, headingTrusted = false))
        assertEquals(Mode.ZEROED, fallback.mode)
        assertEquals(Action.GO_DIRECT, fallback.update(poseUsable = false, headingTrusted = false))
        assertEquals(Mode.DIRECT, fallback.mode)
        repeat(20) { assertEquals(Action.NONE, fallback.update(poseUsable = false, headingTrusted = false)) }
        assertEquals("never stuck stopped", Mode.DIRECT, fallback.mode)
    }

    @Test
    fun untrustedHeadingAloneAlsoBypasses() {
        assertEquals(Action.ENTER, fallback.update(poseUsable = true, headingTrusted = false))
    }

    @Test
    fun resumesOnlyAfterConsecutiveGoodLoops() {
        fallback.update(false, false)
        fallback.update(false, false)
        assertEquals(Action.NONE, fallback.update(true, true))
        assertEquals(Action.NONE, fallback.update(true, true))
        assertEquals("a bad loop restarts the count", Action.NONE, fallback.update(true, false))
        assertEquals(0, fallback.goodStreak)
        assertEquals(Action.NONE, fallback.update(true, true))
        assertEquals(Action.NONE, fallback.update(true, true))
        assertEquals(Action.RESUME, fallback.update(true, true))
        assertEquals(Mode.FOLLOWER, fallback.mode)
        assertFalse(fallback.bypassing)
    }

    @Test
    fun mixIsRobotCentricAndNormalized() {
        val out = DoubleArray(4)
        MecanumMix.robotCentric(1.0, 0.0, 0.0, out)
        out.forEach { assertEquals(1.0, it, 1e-9) }
        MecanumMix.robotCentric(0.0, 1.0, 0.0, out) // strafe left
        assertEquals(-1.0, out[MecanumMix.FL], 1e-9)
        assertEquals(1.0, out[MecanumMix.BL], 1e-9)
        assertEquals(1.0, out[MecanumMix.FR], 1e-9)
        assertEquals(-1.0, out[MecanumMix.BR], 1e-9)
        MecanumMix.robotCentric(0.0, 0.0, 1.0, out) // turn CCW: left back, right forward
        assertTrue(out[MecanumMix.FL] < 0 && out[MecanumMix.BL] < 0 && out[MecanumMix.FR] > 0 && out[MecanumMix.BR] > 0)
        MecanumMix.robotCentric(1.0, 1.0, 1.0, out)
        assertEquals(1.0, out.maxOf { abs(it) }, 1e-9)
        assertEquals("ratios kept", -1.0 / 3.0, out[MecanumMix.FL], 1e-9)
        MecanumMix.robotCentric(Double.NaN, 0.0, Double.NaN, out)
        out.forEach { assertEquals(0.0, it, 0.0) }
    }

    @Test
    fun directMecanumWritesPedroDirectionsAndPowers() {
        val motors = Array(4) { FakeDcMotorEx() }
        val dirs = arrayOf(
            DcMotorSimple.Direction.REVERSE, DcMotorSimple.Direction.REVERSE,
            DcMotorSimple.Direction.FORWARD, DcMotorSimple.Direction.FORWARD,
        )
        val direct = DirectMecanum(motors[0], motors[1], motors[2], motors[3], dirs)
        direct.engage()
        for (i in 0..3) {
            assertEquals(dirs[i], motors[i].direction)
            assertEquals(DcMotor.ZeroPowerBehavior.BRAKE, motors[i].zeroPowerBehavior)
        }
        direct.drive(0.5, 0.0, 0.0)
        motors.forEach { assertEquals(0.5, it.power, 1e-9) }
        direct.drive(0.0, 0.5, 0.0)
        assertEquals(-0.5, motors[MecanumMix.FL].power, 1e-9)
        assertEquals(0.5, motors[MecanumMix.FR].power, 1e-9)

        val writes = motors[0].powerWrites
        direct.drive(0.0, 0.5, 0.0)
        assertEquals("unchanged power is not rewritten", writes, motors[0].powerWrites)
        direct.stop()
        motors.forEach { assertEquals(0.0, it.power, 0.0) }
    }

    @Test
    fun directMecanumSkipsMissingMotors() {
        val fr = FakeDcMotorEx()
        val direct = DirectMecanum(null, null, fr, null)
        direct.engage()
        direct.drive(1.0, 0.0, 0.0)
        assertEquals(1.0, fr.power, 1e-9)
    }
}
