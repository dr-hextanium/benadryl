package org.firstinspires.ftc.teamcode.field

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.sin

class AimGateTest {
    private val gate = AimGate()
    private var t = 0.0

    private fun run(sec: Double, hardInvalid: Boolean = false, raw: (Double) -> Pair<Boolean, Double>) {
        val end = t + sec
        while (t < end - 1e-9) {
            t += 0.02
            val (ok, rpm) = raw(t)
            gate.update(t, ok, hardInvalid, rpm)
        }
    }

    @Test fun jitteringDistanceOnAnEnvelopeEdgeDoesNotChatterTheGate() {
        // Mostly inside, dipping across the edge every cycle: stays in, rpm held.
        assertEquals(1, toggles(78.0, 2.5, requireRpm = true))
        // Straddling the edge: settles one way, at most one change.
        assertTrue(toggles(80.0, 1.5, requireRpm = false) <= 1)
    }

    /** Debounced verdict changes in 4 s with the distance jittering [amp] around [center] at about 6 Hz. */
    private fun toggles(center: Double, amp: Double, requireRpm: Boolean): Int {
        val solverLike = { d: Double -> d < 80.0 }
        var toggles = 0
        var last = false
        val rpms = ArrayList<Double>()
        // Distance jitters across a gap in the envelope: the raw verdict flips every few loops.
        val g = AimGate()
        var time = 0.0
        while (time < 4.0) {
            time += 0.02
            val d = center + amp * sin(time * 40.0)
            val ok = solverLike(d)
            g.update(time, ok, false, if (ok) 3100.0 + d else Double.NaN)
            if (g.valid != last) {
                toggles++
                last = g.valid
            }
            if (g.valid) rpms += g.rpm
        }
        if (requireRpm) {
            assertTrue(rpms.isNotEmpty())
            assertTrue(rpms.all { it.isFinite() && it > 3000.0 })
        }
        return toggles
    }

    @Test fun neverTogglesFasterThanTheMinPeriod() {
        val g = AimGate().apply { config.enterMs = 0.0; config.exitMs = 0.0; config.minToggleMs = 300.0 }
        var time = 0.0
        var lastToggle = Double.NEGATIVE_INFINITY
        var last = false
        var raw = true
        while (time < 5.0) {
            time += 0.02
            raw = !raw // flips every loop
            g.update(time, raw, false, 3000.0)
            if (g.valid != last) {
                assertTrue("toggled after ${(time - lastToggle) * 1000} ms", (time - lastToggle) * 1000.0 >= 300.0 - 1e-6)
                lastToggle = time
                last = g.valid
            }
        }
    }

    @Test fun holdsTheLastValidRpmWhileBrieflyOut() {
        run(0.5) { Pair(true, 3150.0) }
        assertTrue(gate.valid)
        run(0.1) { Pair(false, Double.NaN) }
        assertTrue(gate.valid)
        assertEquals(3150.0, gate.rpm, 0.0)
        run(1.0) { Pair(false, Double.NaN) }
        assertFalse(gate.valid)
        assertTrue(gate.rpm.isNaN())
    }

    @Test fun entersOnlyAfterTheEnterTime() {
        run(gate.config.enterMs / 1000.0 - 0.04) { Pair(true, 3000.0) }
        assertFalse(gate.valid)
        run(0.1) { Pair(true, 3000.0) }
        assertTrue(gate.valid)
    }

    @Test fun hardInvalidDropsAtOnce() {
        run(0.5) { Pair(true, 3000.0) }
        assertTrue(gate.valid)
        run(0.02, hardInvalid = true) { Pair(true, 3000.0) }
        assertFalse(gate.valid)
        assertTrue(gate.rpm.isNaN())
    }
}
