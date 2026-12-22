package org.firstinspires.ftc.teamcode.subsystem

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * Power-relative jam cutoff with the shipped [ShooterConfig] defaults. The [Sim] runs the same
 * detector and guard sequence as Shooter.update: dead-sensor detector on last loop's power and
 * the raw speed, open-loop fallback at the preset power, the guard with NaN speed in open loop
 * but the raw speed for the jam test, and current sampled per motor every 50 ms (left and right
 * staggered, NaN between samples).
 */
class ShooterJamTest {
    private class Sim(val presetPower: Double, val closedLoopPower: Double = 1.0, val forceManual: Boolean = false) {
        val dead = DeadSensorDetector()
        val deadParams = DeadSensorDetector.Params()
        val guard = ShooterGuard()
        val jam = ShooterGuard.JamParams()
        val signal = FaultSignal { signals++ }
        var signals = 0
        var power = 0.0
        var openLoop = false
        var t = 0.0
        private var i = 0

        /** One 10 ms loop. [rawRpm] is the encoder reading, [amps] the per-motor draw this loop. */
        fun step(rawRpm: Double, amps: Double, shot: Boolean = true): ShooterFault {
            t = i * 0.01
            val sample = i % 5 == 0
            i++
            ShooterConfig.deadSensorParams(deadParams)
            dead.update(t, power, rawRpm, if (sample) amps else Double.NaN, deadParams)
            openLoop = forceManual || dead.isDead
            power = if (!shot) 0.0 else if (openLoop) presetPower else closedLoopPower
            ShooterConfig.jamParams(jam)
            val fault = guard.update(
                t, shot, power, if (openLoop) Double.NaN else rawRpm, if (sample) amps else Double.NaN,
                ShooterConfig.overspeedRpm, ShooterConfig.overcurrentAmps, ShooterConfig.overcurrentMs / 1000.0,
                ShooterConfig.stallMinPower, ShooterConfig.stallRpm,
                if (openLoop) 0.0 else ShooterConfig.stallMs / 1000.0,
                shotRequested = shot, stallClearSec = ShooterConfig.stallClearMs / 1000.0,
                jamRpm = rawRpm, jam = jam,
            )
            signal.update(fault != ShooterFault.NONE)
            if (fault != ShooterFault.NONE) power = 0.0
            return fault
        }

        /** Jammed wheel: 0 rpm, current = stall current x last applied power. */
        fun runJammed(untilSec: Double): ShooterFault {
            var f = ShooterFault.NONE
            while (t < untilSec - 1e-9) f = step(0.0, STALL_AMPS * power.coerceAtLeast(0.0))
            return f
        }
    }

    @Test fun defaults() {
        assertEquals(0.6, ShooterConfig.jamStallFraction, 0.0)
        assertEquals(9.2, ShooterConfig.stallCurrentAmps, 0.0)
        assertEquals(500.0, ShooterConfig.jamMs, 0.0)
        assertTrue(ShooterConfig.jamBlankingMs > 0.0)
        assertTrue(ShooterConfig.jamCooldownMs > 0.0)
        assertTrue(ShooterConfig.jamMaxRetries > 0)
        assertTrue("hard cap stays on", ShooterConfig.overcurrentAmps > 0.0)
    }

    @Test fun jamAtNearPresetPowerTrips() {
        // The original bug: 0.68 power x 9.2 A = 6.3 A never crossed the 7 A absolute cutoff.
        val sim = Sim(presetPower = 0.68, closedLoopPower = 0.68)
        val fault = sim.runJammed(1.5)
        assertEquals(ShooterFault.JAM, fault)
        assertEquals(0.0, sim.power, 0.0)
        assertEquals(1, sim.signals)
    }

    @Test fun jamInClosedLoopTripsWithoutDroppingToOpenLoop() {
        // Closed loop saturates at 1.0; the stall current keeps the dead-sensor verdict off.
        val sim = Sim(presetPower = 0.68, closedLoopPower = 1.0)
        assertEquals(ShooterFault.JAM, sim.runJammed(1.2))
        assertFalse("a jam is not a dead encoder", sim.openLoop)
    }

    @Test fun jamCutThenClearedIsClosedLoopAgain() {
        val sim = Sim(presetPower = 0.68, closedLoopPower = 0.68)
        assertEquals(ShooterFault.JAM, sim.runJammed(1.5))
        assertFalse(sim.openLoop)
        // Jam removed, retry after the cooldown: the wheel spins and the encoder reads it.
        var f = ShooterFault.JAM
        while (sim.t < 6.0) f = sim.step(if (sim.power > 0.0) 2600.0 else 0.0, 1.5)
        assertEquals(ShooterFault.NONE, f)
        assertFalse(sim.openLoop)
        assertEquals(0.68, sim.power, 0.0)
    }

    @Test fun jamThatLatchedTheDeadSensorReturnsToClosedLoopAfterClearing() {
        // Current reads shed at first: the jam reads as a dead encoder and drops to open loop.
        val sim = Sim(presetPower = 0.68, closedLoopPower = 1.0)
        while (sim.t < 0.7) sim.step(0.0, Double.NaN)
        assertTrue(sim.openLoop)
        // Current comes back, the jam test cuts power.
        assertEquals(ShooterFault.JAM, sim.runJammed(2.0))
        // Jam cleared by hand (gamepad2): open loop power again, the wheel spins up and reads.
        sim.guard.clear()
        var rpm = 0.0
        var f = ShooterFault.NONE
        var promotedAt = Double.NaN
        while (sim.t < 5.0) {
            if (sim.power > 0.0) rpm = minOf(rpm + 40.0, 2600.0)
            f = sim.step(rpm, 1.5)
            if (!sim.openLoop && promotedAt.isNaN()) promotedAt = sim.t
        }
        assertEquals(ShooterFault.NONE, f)
        assertFalse("closed loop again", sim.openLoop)
        assertEquals(1.0, sim.power, 0.0)
        assertTrue("needs N plausible loops", promotedAt > 2.0 + ShooterConfig.sensorRecoverLoops * 0.01)
    }

    @Test fun deadEncoderStaysOpenLoopThroughFaultsAndRetries() {
        val sim = Sim(presetPower = 0.88, closedLoopPower = 1.0)
        var f = ShooterFault.NONE
        while (sim.t < 10.0) f = sim.step(0.0, 1.8)
        assertEquals(ShooterFault.NONE, f)
        assertTrue(sim.openLoop)
        assertEquals(0.88, sim.power, 0.0)
    }

    @Test fun jamAtNearPresetTripsWhenAlreadyOpenLoop() {
        val sim = Sim(presetPower = 0.68, forceManual = true)
        assertEquals(ShooterFault.JAM, sim.runJammed(1.2))
    }

    @Test fun jamAtFullPowerTrips() {
        val sim = Sim(presetPower = 1.0, closedLoopPower = 1.0, forceManual = true)
        assertEquals(ShooterFault.NONE, sim.runJammed(0.4))
        assertEquals(ShooterFault.JAM, sim.runJammed(1.2))
    }

    @Test fun deadEncoderAtNormalCurrentStaysDegradedAndPowered() {
        for (preset in doubleArrayOf(0.68, 0.88, 1.0)) {
            val sim = Sim(presetPower = preset)
            var f = ShooterFault.NONE
            while (sim.t < 4.0) f = sim.step(0.0, 1.8)
            assertEquals("preset $preset", ShooterFault.NONE, f)
            assertTrue(sim.openLoop)
            assertEquals(preset, sim.power, 0.0)
            assertEquals(0, sim.signals)
        }
    }

    @Test fun deadEncoderAtIdlePowerDoesNotTrip() {
        // Idle open loop is kS + kV x idle rpm, about 0.33: 0.6 x 0.33 x 9.2 = 1.8 A would trip.
        val sim = Sim(presetPower = 0.33, closedLoopPower = 0.33)
        var f = ShooterFault.NONE
        while (sim.t < 4.0) f = sim.step(0.0, 2.0)
        assertEquals(ShooterFault.NONE, f)
    }

    @Test fun spinUpSurgeWithDeadEncoderDoesNotTrip() {
        // Encoder reads 0 through the whole surge, so only blanking plus jam time protects. The
        // wheel really spins up: current = stall x (power - speed fraction) + friction.
        for (preset in doubleArrayOf(0.68, 0.88, 1.0)) {
            for (manual in booleanArrayOf(false, true)) {
                val sim = Sim(presetPower = preset, closedLoopPower = 1.0, forceManual = manual)
                var f = ShooterFault.NONE
                while (sim.t < 3.0) {
                    val speedFraction = (sim.t / 1.0).coerceAtMost(0.75)
                    val amps = STALL_AMPS * (sim.power - speedFraction).coerceAtLeast(0.0) + 1.0
                    f = sim.step(0.0, amps)
                    assertFalse("preset $preset manual $manual t ${sim.t}", f == ShooterFault.JAM)
                }
                assertEquals("preset $preset manual $manual", ShooterFault.NONE, f)
                assertTrue("dead encoder falls back before the stall test", sim.openLoop)
            }
        }
    }

    @Test fun oldEightHundredMsSurgeWithDeadEncoderDoesNotTrip() {
        val g = ShooterGuard()
        val p = ShooterGuard.JamParams().also { ShooterConfig.jamParams(it) }
        var t = 0.0
        while (t < 2.0) {
            val f = g.update(
                t, true, 1.0, Double.NaN, if (t < 0.8) 9.0 else 2.0, 4400.0, 0.0, 1.0, 0.3, 150.0, 0.0,
                jamRpm = 0.0, jam = p,
            )
            assertEquals("t $t", ShooterFault.NONE, f)
            t += 0.05
        }
    }

    @Test fun midShotJamIsNotBlanked() {
        // Already spinning when the jam hits: no power rise, so it trips after jam time alone.
        val g = ShooterGuard()
        val p = ShooterGuard.JamParams().also { ShooterConfig.jamParams(it) }
        fun step(t: Double, rpm: Double, amps: Double) = g.update(
            t, true, 0.68, rpm, amps, 4400.0, 0.0, 1.0, 0.3, 150.0, 0.0, jamRpm = rpm, jam = p,
        )
        var t = 0.0
        while (t < 3.0) { step(t, 2600.0, 1.5); t += 0.05 }
        step(3.0, 0.0, 6.3)
        assertEquals(ShooterFault.NONE, step(3.4, 0.0, 6.3))
        assertEquals(ShooterFault.JAM, step(3.55, 0.0, 6.3))
    }

    @Test fun spinUpSurgeWithWorkingEncoderDoesNotTrip() {
        // Open loop at 0.88 with a live encoder: high current while rpm climbs past the threshold.
        val sim = Sim(presetPower = 0.88, forceManual = true)
        var f = ShooterFault.NONE
        while (sim.t < 3.0) {
            val rpm = (sim.t * 3000.0).coerceAtMost(3000.0)
            val amps = STALL_AMPS * 0.88 * (1.0 - rpm / 3500.0) + 1.0
            f = sim.step(rpm, amps)
        }
        assertEquals(ShooterFault.NONE, f)
    }

    @Test fun jamAutoClearsAfterCooldownThenGivesUpAfterRetryLimit() {
        val sim = Sim(presetPower = 0.68, forceManual = true)
        assertEquals(ShooterFault.JAM, sim.runJammed(1.0))
        val cooldown = ShooterConfig.jamCooldownMs / 1000.0
        val jam = ShooterConfig.jamMs / 1000.0
        var end = sim.t
        repeat(ShooterConfig.jamMaxRetries) {
            // Retry: power comes back after the cooldown, the jam is still there, it trips again.
            end += cooldown + ShooterConfig.jamBlankingMs / 1000.0 + jam + 0.3
            var sawRetry = false
            while (sim.t < end) {
                if (sim.step(0.0, STALL_AMPS * sim.power) == ShooterFault.NONE) sawRetry = true
            }
            assertTrue("retry ${it + 1} re-powered", sawRetry)
            assertEquals(ShooterFault.JAM, sim.guard.fault)
        }
        // Retries spent: latched for good.
        var f = ShooterFault.NONE
        while (sim.t < end + 10.0) f = sim.step(0.0, STALL_AMPS * sim.power)
        assertEquals(ShooterFault.JAM, f)
        assertEquals(0.0, sim.power, 0.0)
        assertEquals(1 + ShooterConfig.jamMaxRetries, sim.signals)
    }

    @Test fun releasingTheShotDoesNotRefillRetries() {
        val g = ShooterGuard()
        val p = ShooterGuard.JamParams().also { ShooterConfig.jamParams(it) }
        p.maxRetries = 0
        p.blankingSec = 0.0
        fun step(t: Double, shot: Boolean, amps: Double) = g.update(
            t, shot, if (shot) 0.68 else 0.0, Double.NaN, amps, 4400.0, 0.0, 1.0, 0.3, 150.0, 0.0,
            shotRequested = shot, jamRpm = 0.0, jam = p,
        )
        step(0.0, true, 6.3)
        assertEquals(ShooterFault.JAM, step(0.6, true, 6.3))
        assertEquals(ShooterFault.JAM, step(5.0, true, Double.NaN))
        // Release clears the latch (driver intent) ...
        assertEquals(ShooterFault.NONE, step(5.1, false, Double.NaN))
        // ... but a fresh jam with no retries left latches again with no auto-clear.
        step(5.2, true, 6.3)
        assertEquals(ShooterFault.JAM, step(5.8, true, 6.3))
        assertEquals(ShooterFault.JAM, step(20.0, true, Double.NaN))
    }

    @Test fun gamepad2ClearResetsFaultAndRetryBudget() {
        val g = ShooterGuard()
        val p = ShooterGuard.JamParams().also { ShooterConfig.jamParams(it) }
        p.maxRetries = 1
        p.cooldownSec = 1.0
        p.blankingSec = 0.0
        fun step(t: Double, amps: Double) = g.update(
            t, true, 0.68, Double.NaN, amps, 4400.0, 0.0, 1.0, 0.3, 150.0, 0.0, jamRpm = 0.0, jam = p,
        )
        step(0.0, 6.3)
        assertEquals(ShooterFault.JAM, step(0.6, 6.3))
        assertEquals(ShooterFault.NONE, step(1.7, Double.NaN)) // auto retry 1
        step(1.8, 6.3)
        assertEquals(ShooterFault.JAM, step(2.4, 6.3))
        assertEquals(ShooterFault.JAM, step(9.0, Double.NaN)) // budget spent
        g.clear()
        assertEquals(ShooterFault.NONE, g.fault)
        step(9.1, 6.3)
        assertEquals(ShooterFault.JAM, step(9.7, 6.3))
        assertEquals(ShooterFault.NONE, step(10.8, Double.NaN)) // budget refilled
    }

    @Test fun belowThresholdSampleRestartsTheTimer() {
        val g = ShooterGuard()
        val p = ShooterGuard.JamParams().also { ShooterConfig.jamParams(it) }
        p.blankingSec = 0.0
        fun step(t: Double, amps: Double) = g.update(
            t, true, 0.68, Double.NaN, amps, 4400.0, 0.0, 1.0, 0.3, 150.0, 0.0, jamRpm = 0.0, jam = p,
        )
        step(0.0, 6.3)
        step(0.3, 1.5)
        assertEquals(ShooterFault.NONE, step(0.6, 6.3))
        assertEquals(ShooterFault.NONE, step(0.9, 6.3))
        assertEquals(ShooterFault.JAM, step(1.1, 6.3))
    }

    @Test fun spinningWheelIsNeverAJam() {
        val g = ShooterGuard()
        val p = ShooterGuard.JamParams().also { ShooterConfig.jamParams(it) }
        for (k in 0..100) {
            val f = g.update(
                k * 0.05, true, 1.0, 2000.0, 9.0, 4400.0, 0.0, 1.0, 0.3, 150.0, 1.0, jamRpm = 2000.0, jam = p,
            )
            assertFalse(f == ShooterFault.JAM)
        }
    }

    @Test fun hardCapStillCutsAsSecondGuard() {
        val g = ShooterGuard()
        fun step(t: Double, amps: Double) = g.update(
            t, true, 1.0, 2000.0, amps, ShooterConfig.overspeedRpm, ShooterConfig.overcurrentAmps,
            ShooterConfig.overcurrentMs / 1000.0, ShooterConfig.stallMinPower, ShooterConfig.stallRpm,
            ShooterConfig.stallMs / 1000.0, jamRpm = 2000.0, jam = ShooterGuard.JamParams().also { ShooterConfig.jamParams(it) },
        )
        step(0.0, 12.0)
        assertEquals(ShooterFault.OVERCURRENT, step(ShooterConfig.overcurrentMs / 1000.0 + 0.01, 12.0))
    }

    @Test fun faultSignalFiresOncePerFault() {
        var n = 0
        val s = FaultSignal { n++ }
        s.update(false)
        s.update(true)
        s.update(true)
        s.update(true)
        assertEquals(1, n)
        s.update(false)
        s.update(true)
        assertEquals(2, n)
    }

    private companion object {
        const val STALL_AMPS = 9.2
    }
}
