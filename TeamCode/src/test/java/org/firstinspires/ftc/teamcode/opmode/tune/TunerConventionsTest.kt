package org.firstinspires.ftc.teamcode.opmode.tune

import org.firstinspires.ftc.teamcode.core.HardwareNames
import org.firstinspires.ftc.teamcode.core.io.AnalogEncoder
import org.firstinspires.ftc.teamcode.opmode.tune.auto.FlywheelAutoTune
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.TunerKeys
import org.firstinspires.ftc.teamcode.testfakes.FakeAnalogInput
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test

/** Tuner values must be in the convention of the code that reads them. */
class TunerConventionsTest {
    private fun wrap180(d: Double): Double {
        var x = ((d % 360.0) + 360.0) % 360.0
        if (x >= 180.0) x -= 360.0
        return x
    }

    /** The zero Encoder Zeroer saves makes the Turret's servo angle read 0 at the captured spot. */
    @Test fun encoderZeroMatchesTheTurretsAngle() {
        for (inverted in listOf(false, true)) {
            for (volts in listOf(0.2, 1.65, 3.1)) {
                val zero = EncoderZeroer.consumerAngleDeg(volts, 3.3, inverted)
                val input = FakeAnalogInput(volts)
                val enc = AnalogEncoder(input, 3.3, 0.0, inverted)
                enc.read()
                assertEquals("inverted=$inverted volts=$volts", 0.0, wrap180(enc.angleDeg - zero), 1e-9)
            }
        }
    }

    /** Flipping the direction negates the Turret's angle, so the flipped zero still reads 0. */
    @Test fun flippedZeroStillReadsZero() {
        val zero = EncoderZeroer.consumerAngleDeg(1.0, 3.3, false)
        val flipped = EncoderZeroer.wrap360(-zero)
        val enc = AnalogEncoder(FakeAnalogInput(1.0), 3.3, 0.0, true)
        enc.read()
        assertEquals(0.0, wrap180(enc.angleDeg - flipped), 1e-9)
    }

    @Test fun flywheelSavesReversalByConfigNameNotOrder() {
        assertEquals(TunerKeys.SHOOTER_LEFT_REVERSED, FlywheelAutoTune.shooterReversedKey(HardwareNames.Shooter.LEFT_MOTOR))
        assertEquals(TunerKeys.SHOOTER_RIGHT_REVERSED, FlywheelAutoTune.shooterReversedKey(HardwareNames.Shooter.RIGHT_MOTOR))
        assertNull(FlywheelAutoTune.shooterReversedKey(HardwareNames.Intake.MOTOR))
        assertNull(FlywheelAutoTune.shooterReversedKey("someMotor"))
    }

    /** A clean run cannot prove the wheel launches outward, so directions need the operator's word. */
    @Test fun flywheelDirectionsSaveOnlyWhenConfirmed() {
        val picks = listOf(HardwareNames.Shooter.RIGHT_MOTOR to false, HardwareNames.Shooter.LEFT_MOTOR to true)
        assertEquals(emptyMap<String, Boolean>(), FlywheelAutoTune.directionResults(picks, confirmed = false))
        assertEquals(
            mapOf(TunerKeys.SHOOTER_RIGHT_REVERSED to false, TunerKeys.SHOOTER_LEFT_REVERSED to true),
            FlywheelAutoTune.directionResults(picks, confirmed = true),
        )
        assertEquals(
            mapOf(TunerKeys.SHOOTER_LEFT_REVERSED to true),
            FlywheelAutoTune.directionResults(listOf(HardwareNames.Shooter.LEFT_MOTOR to true, null to false), confirmed = true),
        )
    }
}
