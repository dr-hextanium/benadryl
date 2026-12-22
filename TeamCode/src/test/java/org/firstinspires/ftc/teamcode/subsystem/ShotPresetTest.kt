package org.firstinspires.ftc.teamcode.subsystem

import org.firstinspires.ftc.teamcode.control.ShotEnvelope
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

/** NEAR/FAR presets are distances; their rpm comes from the shot model, never a hardcoded number. */
class ShotPresetTest {
    private val model = ShotEnvelope.model
    private val savedNear = ShooterConfig.nearDistanceIn
    private val savedFar = ShooterConfig.farDistanceIn
    private val savedSlip = model.slipEfficiency

    @After fun restore() {
        ShooterConfig.nearDistanceIn = savedNear
        ShooterConfig.farDistanceIn = savedFar
        model.slipEfficiency = savedSlip
    }

    @Test fun defaultPresetsSitInsideTheLegalEnvelope() {
        assertTrue(model.isLegal(ShooterConfig.nearDistanceIn))
        assertTrue(model.isLegal(ShooterConfig.farDistanceIn))
        assertTrue(ShooterConfig.farDistanceIn > ShooterConfig.nearDistanceIn)
    }

    @Test fun presetRpmIsTheModelRpmAtThePresetDistance() {
        assertEquals(model.flywheelRpm(ShooterConfig.nearDistanceIn), ShooterConfig.presetRpm(ShotPreset.NEAR), 1e-9)
        assertEquals(model.flywheelRpm(ShooterConfig.farDistanceIn), ShooterConfig.presetRpm(ShotPreset.FAR), 1e-9)
        assertTrue(ShooterConfig.presetRpm(ShotPreset.FAR) > ShooterConfig.presetRpm(ShotPreset.NEAR))
    }

    @Test fun retuningTheModelMovesThePresets() {
        val before = ShooterConfig.presetRpm(ShotPreset.NEAR)
        model.slipEfficiency = savedSlip * 1.25
        assertEquals(before / 1.25, ShooterConfig.presetRpm(ShotPreset.NEAR), 1.0)
    }

    @Test fun aDistanceOutsideTheEnvelopeIsClampedToIt() {
        ShooterConfig.nearDistanceIn = 10.0 // inside the minimum: the ball would still be rising
        assertEquals(model.flywheelRpm(model.minRangeIn), ShooterConfig.presetRpm(ShotPreset.NEAR), 1e-6)
        ShooterConfig.farDistanceIn = 500.0
        assertEquals(model.flywheelRpm(model.maxRangeIn), ShooterConfig.presetRpm(ShotPreset.FAR), 1e-6)
    }

    @Test fun anUnusableModelStillGivesAFiniteCappedPreset() {
        model.slipEfficiency = 0.0
        val rpm = ShooterConfig.presetRpm(ShotPreset.NEAR)
        assertTrue(rpm.isFinite())
        assertTrue(rpm > 0.0 && rpm <= model.maxRpm)
    }
}
