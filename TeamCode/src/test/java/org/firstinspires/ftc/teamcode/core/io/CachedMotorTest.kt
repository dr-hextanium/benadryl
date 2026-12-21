package org.firstinspires.ftc.teamcode.core.io

import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorSimple
import org.firstinspires.ftc.teamcode.testfakes.FakeDcMotorEx
import org.junit.Assert.assertEquals
import org.junit.Test

class CachedMotorTest {
    private val fake = FakeDcMotorEx()
    private val motor = CachedMotor(fake, powerThreshold = 0.01)

    @Test
    fun firstWriteAlwaysLandsEvenAtZero() {
        motor.power = 0.0
        assertEquals(1, fake.powerWrites)
    }

    @Test
    fun smallChangesAreSuppressedLargeOnesLand() {
        motor.power = 0.5
        motor.power = 0.505
        motor.power = 0.509
        assertEquals(1, fake.powerWrites)
        motor.power = 0.52
        assertEquals(2, fake.powerWrites)
        assertEquals(0.52, fake.power, 0.0)
    }

    @Test
    fun stopAlwaysLandsEvenWithinThreshold() {
        motor.power = 0.005
        motor.power = 0.0
        assertEquals(2, fake.powerWrites)
        assertEquals(0.0, fake.power, 0.0)
        motor.power = 0.0
        assertEquals(2, fake.powerWrites)
    }

    @Test
    fun fullPowerAlwaysLandsAndInputIsClamped() {
        motor.power = 0.995
        motor.power = 1.0
        assertEquals(2, fake.powerWrites)
        motor.power = 1.7
        assertEquals(2, fake.powerWrites) // clamps to 1.0, unchanged
        motor.power = -3.0
        assertEquals(-1.0, fake.power, 0.0)
    }

    @Test
    fun nonFiniteBecomesStop() {
        motor.power = 0.6
        motor.power = Double.NaN
        assertEquals(0.0, fake.power, 0.0)
        motor.power = 0.6
        motor.power = Double.POSITIVE_INFINITY
        assertEquals(0.0, fake.power, 0.0)
    }

    @Test
    fun invalidateForcesNextWrite() {
        motor.power = 0.3
        motor.invalidate()
        motor.power = 0.3
        assertEquals(2, fake.powerWrites)
    }

    @Test
    fun modeAndDirectionWriteOnlyOnChange() {
        motor.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
        motor.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
        motor.direction = DcMotorSimple.Direction.REVERSE
        motor.direction = DcMotorSimple.Direction.REVERSE
        assertEquals(1, fake.modeWrites)
        assertEquals(1, fake.directionWrites)
        assertEquals(DcMotorSimple.Direction.REVERSE, fake.direction)
    }

    @Test
    fun modeChangeResendsPower() {
        motor.power = 0.4
        motor.mode = DcMotor.RunMode.RUN_USING_ENCODER
        motor.power = 0.4
        assertEquals(2, fake.powerWrites)
    }

    @Test
    fun readLatchesAndZeroIsSoftware() {
        fake.fakeCurrentPosition = 1000
        fake.fakeVelocity = 250.0
        motor.read()
        assertEquals(1000, motor.position)
        assertEquals(250.0, motor.velocity, 0.0)

        fake.fakeCurrentPosition = 1234
        assertEquals(1000, motor.position) // latched until the next read

        motor.read()
        motor.zeroPosition()
        assertEquals(0, motor.position)
        fake.fakeCurrentPosition = 1300
        motor.read()
        assertEquals(66, motor.position)
        assertEquals(1300, motor.rawPosition)
        assertEquals(0, fake.modeWrites) // no STOP_AND_RESET_ENCODER
    }
}
