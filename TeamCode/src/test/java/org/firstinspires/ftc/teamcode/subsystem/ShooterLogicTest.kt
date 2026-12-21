package org.firstinspires.ftc.teamcode.subsystem

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class ShooterLogicTest {
    @Test fun flywheelConversion() {
        assertEquals(42.0, FlywheelMath.COUNTS_PER_FLYWHEEL_REV, 1e-9)
        assertEquals(4000.0, FlywheelMath.MAX_FLYWHEEL_RPM, 1e-9)
        // 42 counts per second is one flywheel rev per second.
        assertEquals(60.0, FlywheelMath.rpmFromTicksPerSec(42.0), 1e-9)
        assertEquals(3000.0, FlywheelMath.rpmFromTicksPerSec(FlywheelMath.ticksPerSecFromRpm(3000.0)), 1e-9)
        // Motor at 6000 rpm = 2800 ticks/s -> flywheel 4000 rpm.
        assertEquals(4000.0, FlywheelMath.rpmFromTicksPerSec(6000.0 / 60.0 * 28.0), 1e-9)
    }

    @Test fun lawIsFeedforwardFirstAndClamped() {
        assertEquals(0.05 + 0.5, FlywheelLaw.power(2000.0, 0.0, 2000.0, 0.05, 1.0 / 4000.0, 0.0, 0.001), 1e-9)
        assertEquals(1.0, FlywheelLaw.power(4000.0, 0.0, 0.0, 0.05, 1.0 / 4000.0, 0.0, 0.01), 1e-9)
        assertEquals(0.0, FlywheelLaw.power(1000.0, 0.0, 5000.0, 0.0, 0.0, 0.0, 0.01), 1e-9)
        assertEquals(0.0, FlywheelLaw.power(0.0, 0.0, 1000.0, 0.05, 0.001, 0.0, 0.01), 1e-9)
        // NaN measurement: feedforward only.
        assertEquals(0.55, FlywheelLaw.power(2000.0, 0.0, Double.NaN, 0.05, 1.0 / 4000.0, 0.0, 0.01), 1e-9)
    }

    @Test fun readinessNeedsContinuousDwell() {
        val r = ShooterReadiness()
        fun step(t: Double, meas: Double) = r.update(t, 3000.0, meas, 50.0, 0.1, 500.0)
        assertFalse(step(0.00, 3000.0))
        assertFalse(step(0.05, 3010.0))
        assertTrue(step(0.10, 2990.0))
        // Leaving the band resets the dwell.
        assertFalse(step(0.12, 2900.0))
        assertFalse(step(0.15, 3000.0))
        assertFalse(step(0.20, 3000.0))
        assertTrue(step(0.26, 3000.0))
    }

    @Test fun readinessHysteresisSurvivesNoiseButNotADip() {
        val r = ShooterReadiness()
        fun step(t: Double, meas: Double) = r.update(t, 3000.0, meas, 50.0, 0.0, 500.0, 150.0)
        assertTrue(step(0.0, 3000.0))
        // Noise outside the entry band but inside the exit band keeps it ready.
        assertTrue(step(0.01, 2900.0))
        // A shot-sized dip (beyond the exit band) drops it.
        assertFalse(step(0.02, 2800.0))
        // Re-entry needs the tight band again.
        assertFalse(step(0.03, 2900.0))
        assertTrue(step(0.04, 2980.0))
    }

    @Test fun readinessRejectsLowTargetAndNaN() {
        val r = ShooterReadiness()
        assertFalse(r.update(0.0, 300.0, 300.0, 50.0, 0.0, 500.0))
        assertFalse(r.update(1.0, 3000.0, Double.NaN, 50.0, 0.0, 500.0))
    }

    @Test fun shotCountedOncePerDip() {
        val d = ShotDetector()
        assertFalse(d.update(0.0, 3000.0, 3000.0, true, 200.0, 0.1))
        assertTrue(d.update(0.02, 3000.0, 2700.0, false, 200.0, 0.1))
        // Still low on following loops: no double count.
        assertFalse(d.update(0.04, 3000.0, 2600.0, false, 200.0, 0.1))
        assertFalse(d.update(0.30, 3000.0, 2750.0, false, 200.0, 0.1))
        assertEquals(1, d.shotCount)
        // Recover to ready, then a second dip counts.
        assertFalse(d.update(0.50, 3000.0, 3000.0, true, 200.0, 0.1))
        assertTrue(d.update(0.52, 3000.0, 2600.0, false, 200.0, 0.1))
        assertEquals(2, d.shotCount)
    }

    @Test fun spinUpIsNotAShot() {
        val d = ShotDetector()
        // Never ready yet: low speed during spin-up must not count.
        assertFalse(d.update(0.0, 3000.0, 0.0, false, 200.0, 0.1))
        assertFalse(d.update(0.1, 3000.0, 1500.0, false, 200.0, 0.1))
        assertEquals(0, d.shotCount)
    }

    @Test fun shotDebounceInterval() {
        val d = ShotDetector()
        d.update(0.0, 3000.0, 3000.0, true, 200.0, 0.0)
        assertTrue(d.update(0.01, 3000.0, 2700.0, false, 200.0, 0.0))
        d.update(0.02, 3000.0, 3000.0, true, 200.0, 0.5)
        assertFalse(d.update(0.03, 3000.0, 2700.0, false, 200.0, 0.5))
        assertTrue(d.update(0.60, 3000.0, 2700.0, false, 200.0, 0.5))
    }

    @Test fun stoppingTheWheelIsNotAShot() {
        val d = ShotDetector()
        d.update(0.0, 3000.0, 3000.0, true, 200.0, 0.1)
        assertFalse(d.update(0.1, 0.0, 2000.0, false, 200.0, 0.1))
        assertEquals(0, d.shotCount)
    }

    private fun guardStep(g: ShooterGuard, t: Double, power: Double, rpm: Double, amps: Double = Double.NaN, requested: Boolean = true) =
        g.update(t, requested, power, rpm, amps, 4400.0, 20.0, 0.5, 0.3, 150.0, 1.0)

    @Test fun overspeedLatchesUntilRequestDropped() {
        val g = ShooterGuard()
        assertEquals(ShooterFault.OVERSPEED, guardStep(g, 0.0, 0.5, 4500.0))
        assertEquals(ShooterFault.OVERSPEED, guardStep(g, 0.1, 0.0, 2000.0))
        assertEquals(ShooterFault.NONE, guardStep(g, 0.2, 0.0, 0.0, requested = false))
    }

    @Test fun stallAfterTimeWhilePowered() {
        val g = ShooterGuard()
        assertEquals(ShooterFault.NONE, guardStep(g, 0.0, 0.8, 0.0))
        assertEquals(ShooterFault.NONE, guardStep(g, 0.9, 0.8, 50.0))
        assertEquals(ShooterFault.STALL, guardStep(g, 1.0, 0.8, 50.0))
    }

    @Test fun normalSpinUpIsNotAStall() {
        val g = ShooterGuard()
        guardStep(g, 0.0, 1.0, 0.0)
        guardStep(g, 0.3, 1.0, 800.0)
        assertEquals(ShooterFault.NONE, guardStep(g, 1.5, 1.0, 2500.0))
    }

    @Test fun backwardsWheelFaultsAndIsNeverReady() {
        val g = ShooterGuard()
        guardStep(g, 0.0, 0.8, -900.0)
        assertEquals(ShooterFault.REVERSED, guardStep(g, 1.0, 0.8, -900.0))
        val r = ShooterReadiness()
        assertFalse(r.update(0.0, 900.0, -900.0, 50.0, 0.0, 500.0))
    }

    @Test fun overcurrentNeedsDuration() {
        val g = ShooterGuard()
        assertEquals(ShooterFault.NONE, guardStep(g, 0.0, 0.5, 2000.0, 25.0))
        assertEquals(ShooterFault.NONE, guardStep(g, 0.2, 0.5, 2000.0, 10.0))
        assertEquals(ShooterFault.NONE, guardStep(g, 0.3, 0.5, 2000.0, 25.0))
        assertEquals(ShooterFault.NONE, guardStep(g, 0.6, 0.5, 2000.0, Double.NaN))
        assertEquals(ShooterFault.OVERCURRENT, guardStep(g, 0.8, 0.5, 2000.0, 25.0))
    }

    @Test fun velocitySanityRejectsGlitchesThenReseeds() {
        val v = VelocitySanity()
        assertEquals(1000.0, v.accept(1000.0, 500.0), 1e-9)
        assertEquals(1000.0, v.accept(Double.NaN, 500.0), 1e-9)
        assertEquals(1000.0, v.accept(9000.0, 500.0), 1e-9)
        assertEquals(2, v.badStreak)
        assertEquals(1200.0, v.accept(1200.0, 500.0), 1e-9)
        assertEquals(0, v.badStreak)
        repeat(VelocitySanity.RESEED_AFTER - 1) { v.accept(3000.0, 500.0) }
        assertEquals(1200.0, v.value, 1e-9)
        assertEquals(3000.0, v.accept(3000.0, 500.0), 1e-9)
    }

    @Test fun slewLimiterRampsAndReportsRate() {
        val s = SlewLimiter(1000.0)
        s.reset(0.0)
        assertEquals(100.0, s.step(3000.0, 0.1), 1e-9)
        assertEquals(1000.0, s.lastRate, 1e-9)
        val step = SlewLimiter(0.0)
        assertEquals(3000.0, step.step(3000.0, 0.1), 1e-9)
        assertEquals(0.0, step.lastRate, 1e-9)
    }

    @Test fun throttleIsPhasedAndPeriodic() {
        val t = Throttle(0.1, 0.05)
        assertFalse(t.ready(0.0))
        assertTrue(t.ready(0.05))
        assertFalse(t.ready(0.10))
        assertTrue(t.ready(0.151))
        // Fell far behind: fires once, then resumes the period.
        assertTrue(t.ready(1.0))
        assertFalse(t.ready(1.05))
        assertTrue(t.ready(1.101))
    }
}
