package org.firstinspires.ftc.teamcode.control

import org.firstinspires.ftc.teamcode.control.ShotFit.Shot
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class ShotFitTest {
    /** Shots a robot with [truth] would make or miss: at each distance, rpm swept around the window. */
    private fun session(truth: ShotModel, distances: DoubleArray, approachDeg: Double = 0.0): List<Shot> {
        val out = ArrayList<Shot>()
        for (d in distances) {
            val center = truth.flywheelRpm(d, approachDeg)
            var rpm = center - 300.0
            while (rpm <= center + 300.0) {
                out += Shot(d, rpm, truth.scores(d, rpm, approachDeg), approachDeg)
                rpm += 50.0
            }
        }
        return out
    }

    @Test fun recoversTheSlipFromMakesAndMisses() {
        val truth = ShotModel().apply { slipEfficiency = 0.62 }
        val shots = session(truth, doubleArrayOf(42.0, 50.0, 58.0))
        val r = ShotFit.fit(ShotModel(), shots)
        assertNotNull(r)
        assertEquals(0.62, r!!.slipEfficiency, 0.02)
        assertEquals(58.0, r.launchAngleDeg, 0.0)
        assertEquals(shots.size, r.total)
        assertTrue("${r.agreeing} of ${r.total}", r.agreeing >= r.total - 2)
    }

    @Test fun makesAloneCenterTheWindow() {
        // Only makes, each at the true window center: the fit lands on the true slip.
        val truth = ShotModel().apply { slipEfficiency = 0.45 }
        val shots = doubleArrayOf(45.0, 55.0, 62.0).map { Shot(it, truth.flywheelRpm(it), true) }
        val r = ShotFit.fit(ShotModel(), shots)!!
        assertEquals(0.45, r.slipEfficiency, 0.01)
        assertEquals(3, r.agreeing)
    }

    @Test fun fitsLaunchAngleWhenAsked() {
        val truth = ShotModel().apply { slipEfficiency = 0.55; launchAngleDeg = 60.0 }
        val shots = session(truth, doubleArrayOf(40.0, 50.0, 60.0, 90.0))
        val r = ShotFit.fit(ShotModel(), shots, fitAngle = true)!!
        assertEquals(60.0, r.launchAngleDeg, 1.0)
        assertEquals(0.55, r.slipEfficiency, 0.03)
    }

    @Test fun offAxisShotsUseTheirApproachAngle() {
        val truth = ShotModel().apply { slipEfficiency = 0.58 }
        val shots = session(truth, doubleArrayOf(48.0, 56.0), approachDeg = 45.0)
        assertEquals(0.58, ShotFit.fit(ShotModel(), shots)!!.slipEfficiency, 0.02)
    }

    @Test fun noMakesNoFit() {
        assertNull(ShotFit.fit(ShotModel(), listOf(Shot(50.0, 2000.0, false), Shot(50.0, 3900.0, false))))
        assertNull(ShotFit.fit(ShotModel(), emptyList()))
    }

    @Test fun baseModelIsNotChanged() {
        val base = ShotModel()
        ShotFit.fit(base, listOf(Shot(50.0, 2500.0, true)), fitAngle = true)
        assertEquals(0.5, base.slipEfficiency, 0.0)
        assertEquals(58.0, base.launchAngleDeg, 0.0)
    }

    @Test fun tableEntriesMergeNearbyMakesAndIgnoreMisses() {
        val shots = listOf(
            Shot(40.0, 3000.0, true), Shot(41.0, 3100.0, true), Shot(41.0, 2500.0, false),
            Shot(60.0, 2900.0, true), Shot(80.0, 3050.0, true),
        )
        val t = ShotFit.tableFromMakes(shots)
        assertEquals(3, t.size)
        assertEquals(40.5, t[0].first, 1e-9)
        assertEquals(3050.0, t[0].second, 1e-9)
        assertEquals(80.0, t[2].first, 1e-9)
    }

    @Test fun tableEntriesAreCappedAndSpread() {
        val shots = (0 until 10).map { Shot(30.0 + 10.0 * it, 3000.0 + it, true) }
        val t = ShotFit.tableFromMakes(shots, maxEntries = 6)
        assertEquals(6, t.size)
        assertEquals(30.0, t.first().first, 1e-9)
        assertEquals(120.0, t.last().first, 1e-9)
    }

    @Test fun csvRoundTripSkipsJunk() {
        val shots = listOf(Shot(50.25, 3012.5, true, 30.0), Shot(61.0, 2800.0, false))
        val text = "# shots\n" + shots.joinToString("\n") { ShotFit.format(it) } + "\nnot,a,shot\n\n"
        val back = ShotFit.parse(text)
        assertEquals(2, back.size)
        assertEquals(50.25, back[0].distanceIn, 1e-9)
        assertEquals(3012.5, back[0].rpm, 1e-9)
        assertTrue(back[0].made)
        assertEquals(30.0, back[0].approachDeg, 1e-9)
        assertEquals(false, back[1].made)
    }
}
