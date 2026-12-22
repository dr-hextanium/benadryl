package org.firstinspires.ftc.teamcode.subsystem

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class ShooterReviewFixesTest {
    // ---- Shot detector: target step-ups are not shots ----

    @Test fun targetStepUpIsNotAShot() {
        val d = ShotDetector()
        d.update(0.0, 2600.0, 2600.0, true, 200.0, 0.1, 80.0)
        assertFalse(d.update(0.02, 3400.0, 2600.0, false, 200.0, 0.1, 80.0))
        assertFalse(d.update(0.30, 3400.0, 3000.0, false, 200.0, 0.1, 80.0))
        assertEquals(0, d.shotCount)
        // Ready at the new target re-arms; a real dip then counts.
        d.update(0.60, 3400.0, 3400.0, true, 200.0, 0.1, 80.0)
        assertTrue(d.update(0.62, 3400.0, 3100.0, false, 200.0, 0.1, 80.0))
        assertEquals(1, d.shotCount)
    }

    @Test fun targetChangeWithinToleranceStaysArmed() {
        val d = ShotDetector()
        d.update(0.0, 3000.0, 3000.0, true, 200.0, 0.1, 80.0)
        assertTrue(d.update(0.02, 3050.0, 2700.0, false, 200.0, 0.1, 80.0))
    }

    // ---- Velocity sanity: reseed does not reset the dead count ----

    @Test fun deadStreakSurvivesReseed() {
        val v = VelocitySanity()
        v.accept(0.0, 500.0)
        repeat(VelocitySanity.RESEED_AFTER) { v.accept(2000.0, 500.0) }
        repeat(VelocitySanity.RESEED_AFTER) { v.accept(0.0, 500.0) }
        assertEquals(2 * VelocitySanity.RESEED_AFTER, v.deadStreak)
        v.accept(0.0, 500.0)
        assertEquals(0, v.deadStreak)
    }

    // ---- Frozen-at-zero encoder ----

    private fun dead(d: DeadSensorDetector, t: Double, power: Double, rpm: Double) =
        d.update(t, power, rpm, minPower = 0.3, maxRpm = 30.0, deadSec = 0.5)

    @Test fun poweredWheelReadingZeroIsADeadSensor() {
        val d = DeadSensorDetector()
        assertFalse(dead(d, 0.0, 0.8, 0.0))
        assertFalse(dead(d, 0.4, 0.8, 0.0))
        assertTrue(dead(d, 0.5, 0.8, 0.0))
        assertTrue("latched", dead(d, 0.6, 0.0, 3000.0))
        d.reset()
        assertFalse(d.isDead)
    }

    @Test fun movingWheelOrLowPowerIsNotDead() {
        val d = DeadSensorDetector()
        dead(d, 0.0, 0.8, 0.0)
        dead(d, 0.1, 0.8, 400.0)
        assertFalse(dead(d, 0.55, 0.8, 0.0))
        assertFalse(dead(d, 0.9, 0.8, 0.0))
        val low = DeadSensorDetector()
        dead(low, 0.0, 0.1, 0.0)
        assertFalse(dead(low, 2.0, 0.1, 0.0))
    }

    private val params = DeadSensorDetector.Params().apply {
        minPower = 0.3
        maxRpm = 30.0
        deadSec = 0.5
        loadedFraction = 0.6
        stallAmps = 9.2
        loadedMinAmps = 2.5
        kS = 0.03
        kV = 1.0 / 4000.0
        recoverFraction = 0.5
        recoverLoops = 3
    }

    @Test fun highCurrentHoldsTheVerdictLowCurrentGivesIt() {
        val d = DeadSensorDetector()
        d.update(0.0, 0.68, 0.0, 6.3, params)
        assertFalse("jam current: not a dead encoder", d.update(0.5, 0.68, 0.0, Double.NaN, params))
        assertFalse(d.update(0.8, 0.68, 0.0, 6.3, params))
        assertTrue("current back to free spin", d.update(0.9, 0.68, 0.0, 1.5, params))
    }

    @Test fun staleHighCurrentSampleDoesNotHoldTheVerdict() {
        val d = DeadSensorDetector()
        d.update(0.0, 0.68, 0.0, 6.3, params)
        assertFalse(d.update(0.5, 0.68, 0.0, Double.NaN, params))
        assertTrue("sample older than deadSec", d.update(0.51, 0.68, 0.0, Double.NaN, params))
    }

    @Test fun plausibleSpeedForNLoopsRePromotes() {
        val d = DeadSensorDetector()
        d.update(0.0, 0.68, 0.0, Double.NaN, params)
        assertTrue(d.update(0.5, 0.68, 0.0, Double.NaN, params))
        // 0.68 power expects (0.68 - 0.03) x 4000 = 2600 rpm; half of that is plausible.
        assertTrue(d.update(0.51, 0.68, 1400.0, Double.NaN, params))
        assertTrue(d.update(0.52, 0.68, 1400.0, Double.NaN, params))
        assertTrue("a slow loop restarts the count", d.update(0.53, 0.68, 1000.0, Double.NaN, params))
        assertTrue(d.update(0.54, 0.68, 1400.0, Double.NaN, params))
        assertTrue(d.update(0.55, 0.68, 1400.0, Double.NaN, params))
        assertFalse(d.update(0.56, 0.68, 1400.0, Double.NaN, params))
    }

    @Test fun deadEncoderOrUnpoweredWheelNeverRePromotes() {
        val d = DeadSensorDetector()
        d.update(0.0, 0.68, 0.0, Double.NaN, params)
        d.update(0.5, 0.68, 0.0, Double.NaN, params)
        for (i in 1..100) assertTrue(d.update(0.5 + i * 0.01, 0.68, 5.0, 1.5, params))
        for (i in 1..100) assertTrue(d.update(2.0 + i * 0.01, 0.0, 3000.0, Double.NaN, params))
        for (i in 1..100) assertTrue("backwards", d.update(4.0 + i * 0.01, 0.68, -2600.0, Double.NaN, params))
    }

    @Test fun nanReadingCountsAsFrozen() {
        val d = DeadSensorDetector()
        dead(d, 0.0, 0.8, Double.NaN)
        assertTrue(dead(d, 0.5, 0.8, Double.NaN))
    }

    // ---- Degraded open-loop power ----

    @Test fun untunedOpenLoopPowerInterpolatesThePresetPowers() {
        fun p(t: Double) = OpenLoopPower.forTarget(t, 2600.0, 3400.0, 0.6, 0.9)
        assertEquals(0.6, p(2600.0), 1e-12)
        assertEquals(0.9, p(3400.0), 1e-12)
        assertEquals(0.7875, p(3100.0), 1e-12)
        assertEquals(0.7125, p(2900.0), 1e-12)
        // Past the presets: along the same line, but at most 10 percent of the segment beyond them.
        assertEquals(0.585, p(2560.0), 1e-12)
        assertEquals(0.57, p(2200.0), 1e-12)
        assertEquals("never extrapolated to full power", 0.93, p(5000.0), 1e-12)
        // Presets in either order clamp the same way.
        assertEquals(0.93, OpenLoopPower.forTarget(5000.0, 3400.0, 2600.0, 0.9, 0.6), 1e-12)
        assertEquals(0.0, p(0.0), 0.0)
        assertEquals(0.0, p(Double.NaN), 0.0)
    }

    @Test fun tunedOpenLoopPowerIsTheFeedforward() {
        fun p(t: Double) = OpenLoopPower.forTarget(t, 2600.0, 3400.0, 0.6, 0.9, kS = 0.05, kV = 0.00025, feedforwardTuned = true)
        assertEquals(0.8, p(3000.0), 1e-12)
        assertEquals(0.05 + 0.00025 * 3186.0, p(3186.0), 1e-12)
        assertEquals(0.0, p(0.0), 0.0)
        // Tuned flag without a usable kV: back to the presets.
        assertEquals(0.75, OpenLoopPower.forTarget(3000.0, 2600.0, 3400.0, 0.6, 0.9, kS = 0.05, kV = 0.0, feedforwardTuned = true), 1e-12)
    }

    @Test fun presetPowerDefaultsMatchTheCurrentPresets() {
        // The fallback powers are kS + kV x preset rpm with the default (untuned) law; retune them with the presets.
        for ((preset, power) in listOf(ShotPreset.NEAR to ShooterConfig.degradedNearPower, ShotPreset.FAR to ShooterConfig.degradedFarPower)) {
            val ff = ShooterConfig.kS + ShooterConfig.kV * ShooterConfig.presetRpm(preset)
            assertEquals("$preset", ff, power, 0.015)
        }
        assertEquals(false, ShooterConfig.feedforwardTuned)
    }

    // ---- Guard clearing ----

    private fun guard(g: ShooterGuard, t: Double, power: Double, rpm: Double, shot: Boolean, stallClearSec: Double = 0.0) =
        g.update(
            t, true, power, rpm, Double.NaN, 4400.0, 20.0, 0.5, 0.3, 150.0, 1.0,
            shotRequested = shot, stallClearSec = stallClearSec,
        )

    @Test fun faultClearsWhenShotReleasedEvenWhileIdling() {
        val g = ShooterGuard()
        guard(g, 0.0, 0.8, 0.0, true)
        assertEquals(ShooterFault.STALL, guard(g, 1.1, 0.8, 0.0, true))
        assertEquals(ShooterFault.STALL, guard(g, 1.2, 0.0, 0.0, true))
        assertEquals(ShooterFault.NONE, guard(g, 1.3, 0.0, 0.0, false))
    }

    @Test fun overspeedStillGuardedWhileIdling() {
        val g = ShooterGuard()
        assertEquals(ShooterFault.OVERSPEED, guard(g, 0.0, 0.3, 5000.0, false))
    }

    @Test fun stallAutoClearsAfterCooldown() {
        val g = ShooterGuard()
        guard(g, 0.0, 0.8, 0.0, true, 2.0)
        assertEquals(ShooterFault.STALL, guard(g, 1.1, 0.8, 0.0, true, 2.0))
        assertEquals(ShooterFault.STALL, guard(g, 2.0, 0.0, 0.0, true, 2.0))
        assertEquals(ShooterFault.NONE, guard(g, 3.2, 0.0, 0.0, true, 2.0))
    }

    @Test fun overspeedDoesNotAutoClear() {
        val g = ShooterGuard()
        guard(g, 0.0, 0.8, 5000.0, true, 2.0)
        assertEquals(ShooterFault.OVERSPEED, guard(g, 10.0, 0.0, 0.0, true, 2.0))
    }

    // ---- Spin-up timeout from the last loss of readiness ----

    @Test fun spinUpTimeoutCountsFromLastLossOfReadiness() {
        val s = SpinUpTimer()
        assertFalse(s.update(0.0, shotRequested = true, ready = false, timeoutSec = 2.5))
        assertFalse(s.update(1.0, shotRequested = true, ready = true, timeoutSec = 2.5))
        assertFalse(s.update(5.0, shotRequested = true, ready = false, timeoutSec = 2.5))
        assertFalse(s.update(6.0, shotRequested = true, ready = false, timeoutSec = 2.5))
        assertTrue(s.update(7.5, shotRequested = true, ready = false, timeoutSec = 2.5))
        assertFalse(s.update(7.6, shotRequested = false, ready = false, timeoutSec = 2.5))
        assertFalse(s.update(7.7, shotRequested = true, ready = false, timeoutSec = 2.5))
    }

    // ---- Low battery idle cap ----

    @Test fun lowBatteryCapsOrDisablesIdle() {
        assertEquals(1200.0, ShooterTargets.idleRpm(1200.0, batteryLow = false, lowBatteryIdleRpm = 800.0), 0.0)
        assertEquals(800.0, ShooterTargets.idleRpm(1200.0, batteryLow = true, lowBatteryIdleRpm = 800.0), 0.0)
        assertEquals(0.0, ShooterTargets.idleRpm(1200.0, batteryLow = true, lowBatteryIdleRpm = 0.0), 0.0)
        assertEquals(600.0, ShooterTargets.idleRpm(600.0, batteryLow = true, lowBatteryIdleRpm = 800.0), 0.0)
    }
}
