package org.firstinspires.ftc.teamcode.subsystem

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * The jam cutoff and the overcurrent hard cap are on by default, so a jammed flywheel (0 rpm, high
 * current) is cut while a dead encoder (0 rpm, normal current) keeps running open loop (DEGRADED). Runs the same
 * detector and guard sequence as Shooter.update with the shipped [ShooterConfig] defaults and the
 * throttled current samples (NaN between samples).
 */
class ShooterOvercurrentDefaultTest {
    private class Sim {
        val dead = DeadSensorDetector()
        val guard = ShooterGuard()
        val jam = ShooterGuard.JamParams().also { ShooterConfig.jamParams(it) }
        var power = 0.8
        var openLoop = false

        fun step(t: Double, amps: Double, sampleCurrent: Boolean): ShooterFault {
            dead.update(
                t, power, 0.0, ShooterConfig.deadSensorMinPower, ShooterConfig.deadSensorMaxRpm,
                ShooterConfig.deadSensorMs / 1000.0,
            )
            openLoop = dead.isDead
            if (openLoop) power = ShooterConfig.degradedFarPower
            val fault = guard.update(
                t, true, power, if (openLoop) Double.NaN else 0.0, if (sampleCurrent) amps else Double.NaN,
                ShooterConfig.overspeedRpm, ShooterConfig.overcurrentAmps, ShooterConfig.overcurrentMs / 1000.0,
                ShooterConfig.stallMinPower, ShooterConfig.stallRpm,
                if (openLoop) 0.0 else ShooterConfig.stallMs / 1000.0,
                shotRequested = true, stallClearSec = ShooterConfig.stallClearMs / 1000.0,
                jamRpm = 0.0, jam = jam,
            )
            if (fault != ShooterFault.NONE) power = 0.0
            return fault
        }

        /** 20 ms loops, current sampled every 100 ms, until [endSec]. */
        fun run(endSec: Double, amps: Double): ShooterFault {
            var fault = ShooterFault.NONE
            var i = 0
            while (i * 0.02 <= endSec + 1e-9) {
                fault = step(i * 0.02, amps, i % 5 == 0)
                i++
            }
            return fault
        }
    }

    @Test fun overcurrentCutoffIsOnByDefault() {
        assertTrue("overcurrent cutoff must default on", ShooterConfig.overcurrentAmps > 0.0)
        assertEquals(7.0, ShooterConfig.overcurrentAmps, 1.0)
        assertEquals(1000.0, ShooterConfig.overcurrentMs, 0.0)
    }

    @Test fun jammedFlywheelIsCut() {
        val sim = Sim()
        assertEquals(ShooterFault.NONE, sim.run(0.4, 9.0))
        assertEquals(ShooterFault.JAM, sim.run(1.2, 9.0))
        assertEquals(0.0, sim.power, 0.0)
    }

    @Test fun deadEncoderAtNormalCurrentStaysDegradedAndPowered() {
        val sim = Sim()
        assertEquals(ShooterFault.NONE, sim.run(3.0, 3.0))
        assertTrue(sim.openLoop)
        assertEquals(ShooterConfig.degradedFarPower, sim.power, 0.0)
    }

    @Test fun shortSpinUpSurgeDoesNotTrip() {
        val g = ShooterGuard()
        val jam = ShooterGuard.JamParams().also { ShooterConfig.jamParams(it) }
        fun step(t: Double, amps: Double) = g.update(
            t, true, 1.0, 1500.0, amps, ShooterConfig.overspeedRpm, ShooterConfig.overcurrentAmps,
            ShooterConfig.overcurrentMs / 1000.0, ShooterConfig.stallMinPower, ShooterConfig.stallRpm,
            ShooterConfig.stallMs / 1000.0, jamRpm = 1500.0, jam = jam,
        )
        assertEquals(ShooterFault.NONE, step(0.0, 9.0))
        assertEquals(ShooterFault.NONE, step(0.8, 9.0))
        assertEquals(ShooterFault.NONE, step(0.9, 2.0))
        assertFalse(step(1.5, 9.0) == ShooterFault.OVERCURRENT)
    }
}
