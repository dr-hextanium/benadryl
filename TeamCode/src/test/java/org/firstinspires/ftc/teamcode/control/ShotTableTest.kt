package org.firstinspires.ftc.teamcode.control

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class ShotTableTest {
    private fun table(vararg shots: Triple<Double, Double, Double>) =
        ShotTable().apply { shots.forEach { capture(it.first, it.second, it.third) } }

    @Test
    fun interpolatesLinearlyBetweenPoints() {
        val t = table(Triple(24.0, 500.0, 0.50), Triple(72.0, 900.0, 0.70))
        assertEquals(700.0, t.velocityAt(48.0), 1e-9)
        assertEquals(0.60, t.hoodAt(48.0), 1e-9)
        assertEquals(600.0, t.velocityAt(36.0), 1e-9)
    }

    @Test
    fun clampsFlatBeyondRange() {
        val t = table(Triple(24.0, 500.0, 0.50), Triple(72.0, 900.0, 0.70))
        assertEquals(500.0, t.velocityAt(0.0), 1e-9)
        assertEquals(0.50, t.hoodAt(-10.0), 1e-9)
        assertEquals(900.0, t.velocityAt(240.0), 1e-9)
        assertEquals(0.70, t.hoodAt(999.0), 1e-9)
    }

    @Test
    fun singlePointIsConstant() {
        val t = table(Triple(50.0, 777.0, 0.42))
        assertEquals(777.0, t.velocityAt(10.0), 1e-9)
        assertEquals(777.0, t.velocityAt(500.0), 1e-9)
        assertEquals(0.42, t.hoodAt(123.0), 1e-9)
    }

    @Test
    fun emptyTableReturnsNaN() {
        val t = ShotTable()
        assertTrue(t.isEmpty)
        assertTrue(t.velocityAt(10.0).isNaN())
        assertTrue(t.hoodAt(10.0).isNaN())
    }

    @Test
    fun captureOverwritesWithinMergeWindowAndKeepsSorted() {
        val t = table(Triple(72.0, 900.0, 0.70), Triple(24.0, 500.0, 0.50))
        assertEquals(2, t.size)
        assertEquals(24.0, t.shots.first().distance, 1e-9)
        assertEquals(72.0, t.shots.last().distance, 1e-9)

        assertTrue(t.capture(24.4, 550.0, 0.55))
        assertEquals(2, t.size)
        assertEquals(550.0, t.velocityAt(24.4), 1e-9)

        assertFalse(t.capture(48.0, 700.0, 0.60))
        assertEquals(3, t.size)
    }

    @Test
    fun deleteNearestRemovesClosestPoint() {
        val t = table(Triple(24.0, 500.0, 0.50), Triple(72.0, 900.0, 0.70))
        assertEquals(72.0, t.deleteNearest(70.0)!!.distance, 1e-9)
        assertEquals(1, t.size)
        assertEquals(500.0, t.velocityAt(72.0), 1e-9) // table rebuilt without the removed point
        assertEquals(24.0, t.deleteNearest(0.0)!!.distance, 1e-9)
        assertNull(t.deleteNearest(50.0))
    }

    @Test
    fun fitPolynomialRecoversKnownQuadratic() {
        val f = { d: Double -> 2.0 + 3.0 * d + 0.5 * d * d }
        val t = ShotTable()
        for (d in listOf(10.0, 30.0, 60.0, 100.0)) t.capture(d, f(d), 0.5)
        val c = t.fitPolynomial(2) { it.velocity }
        assertEquals(3, c.size)
        assertEquals(2.0, c[0], 1e-4)
        assertEquals(3.0, c[1], 1e-4)
        assertEquals(0.5, c[2], 1e-6)
    }

    @Test
    fun fitPolynomialWithTooFewPointsIsEmpty() {
        val t = table(Triple(10.0, 100.0, 0.5), Triple(20.0, 200.0, 0.5))
        assertEquals(0, t.fitPolynomial(2) { it.velocity }.size)
    }

    @Test
    fun readoutListsPointsAndFits() {
        assertTrue(ShotTable().readout().contains("empty"))
        val r = table(
            Triple(24.0, 500.0, 0.50),
            Triple(48.0, 700.0, 0.60),
            Triple(72.0, 900.0, 0.70),
        ).readout()
        assertTrue(r.contains("d=24.0"))
        assertTrue(r.contains("velocity(d)"))
        assertTrue(r.contains("hood(d)"))
    }
}
