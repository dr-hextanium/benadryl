package org.firstinspires.ftc.teamcode.field

import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.Field
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI

/** Blue values are derived by rotation; these tests compare them with GAME.md's literal blue numbers. */
class FieldMapTest {
    private val tol = 0.05

    private fun assertVec(expected: Vec3, actual: Vec3, t: Double = tol) {
        assertEquals("x", expected.x, actual.x, t)
        assertEquals("y", expected.y, actual.y, t)
        assertEquals("z", expected.z, actual.z, t)
    }

    private fun assertRect(xMin: Double, xMax: Double, yMin: Double, yMax: Double, r: Rect) {
        assertEquals(xMin, r.xMin, tol)
        assertEquals(xMax, r.xMax, tol)
        assertEquals(yMin, r.yMin, tol)
        assertEquals(yMax, r.yMax, tol)
    }

    @Test
    fun redCellOpeningsMatchGameMd() {
        val up = FieldMap.cellOpening(Alliance.RED, CellRole.START_UP)
        assertVec(Vec3(59.26, 56.2, 59.5), up.center)
        assertVec(Vec3(0.0, -0.866, 0.5), up.normal)
        assertEquals(FieldSide.AUDIENCE, up.fieldSide)
        val far = FieldMap.cellOpening(Alliance.RED, CellRole.START_DOWN)
        assertVec(Vec3(59.26, 87.8, 59.5), far.center)
        assertEquals(FieldSide.FAR, far.fieldSide)
    }

    @Test
    fun blueCellOpeningsMatchGameMdLiterals() {
        val up = FieldMap.cellOpening(Alliance.BLUE, CellRole.START_UP)
        assertVec(Vec3(84.76, 87.8, 59.5), up.center)
        assertVec(Vec3(0.0, 0.866, 0.5), up.normal)
        assertEquals(74.76, up.xMin, tol)
        assertEquals(94.76, up.xMax, tol)
        assertEquals(FieldSide.FAR, up.fieldSide)
        val down = FieldMap.cellOpening(Alliance.BLUE, CellRole.START_DOWN)
        assertVec(Vec3(84.76, 56.2, 59.5), down.center)
        assertVec(Vec3(0.0, -0.866, 0.5), down.normal)
        assertEquals(FieldSide.AUDIENCE, down.fieldSide)
    }

    @Test
    fun downOpeningsFaceDownAndOutward() {
        for (a in Alliance.values()) for (r in CellRole.values()) {
            val d = FieldMap.cellOpeningDown(a, r)
            val u = FieldMap.cellOpening(a, r)
            assertTrue(d.normal.z < 0.0)
            assertTrue(d.center.z < u.center.z)
            assertEquals(Math.signum(u.normal.y), Math.signum(d.normal.y), 0.0)
        }
    }

    @Test
    fun blueTagsMatchGameMdLiterals() {
        // id, x; y/z UP and DOWN from GAME.md 3.6.
        val audience = mapOf(38 to 78.26, 39 to 82.01, 40 to 87.51, 41 to 91.26)
        val far = mapOf(42 to 91.26, 43 to 87.51, 44 to 82.01, 45 to 78.26)
        for ((id, x) in audience) {
            val t = FieldMap.tag(id)!!
            assertEquals(Alliance.BLUE, t.alliance)
            assertEquals(CellRole.START_DOWN, t.role)
            assertVec(Vec3(x, 58.90, 49.80), t.up)
            assertVec(Vec3(x, 60.39, 35.53), t.down)
            assertVec(Vec3(0.0, -0.5, -0.866), t.upNormal)
            assertVec(Vec3(0.0, 0.5, -0.866), t.downNormal)
        }
        for ((id, x) in far) {
            val t = FieldMap.tag(id)!!
            assertEquals(CellRole.START_UP, t.role)
            assertVec(Vec3(x, 85.10, 49.80), t.up)
            assertVec(Vec3(x, 83.61, 35.53), t.down)
            assertVec(Vec3(0.0, 0.5, -0.866), t.upNormal)
            assertVec(Vec3(0.0, -0.5, -0.866), t.downNormal)
        }
    }

    @Test
    fun redTagsMatchGameMd() {
        val t30 = FieldMap.tag(30)!!
        assertEquals(CellRole.START_DOWN, t30.role)
        assertVec(Vec3(65.76, 85.10, 49.80), t30.up)
        val t34 = FieldMap.tag(34)!!
        assertEquals(CellRole.START_UP, t34.role)
        assertVec(Vec3(52.76, 60.39, 35.53), t34.down)
        assertEquals(4, FieldMap.tagsFor(Alliance.RED, CellRole.START_UP).size)
        assertEquals((34..37).toList(), FieldMap.tagsFor(Alliance.RED, CellRole.START_UP).map { it.id })
        assertEquals(16, FieldMap.tags.size)
        assertNull(FieldMap.tag(29))
        assertNull(FieldMap.tag(46))
    }

    @Test
    fun tagsSitUnderTheirCellOnTheSameSide() {
        for (t in FieldMap.tags) {
            val c = FieldMap.cellOpening(t.alliance, t.role)
            assertTrue(t.up.x in c.xMin..c.xMax)
            assertEquals(Math.signum(c.center.y - 72.0), Math.signum(t.up.y - 72.0), 0.0)
        }
    }

    @Test
    fun zonesMatchGameMdLiterals() {
        assertRect(1.9, 12.9, 95.9, 118.6, FieldMap.loadingZone(Alliance.RED))
        assertRect(131.1, 142.1, 25.4, 48.1, FieldMap.loadingZone(Alliance.BLUE))
        assertRect(1.9, 24.6, 1.9, 3.9, FieldMap.garden(Alliance.RED))
        assertRect(119.4, 142.1, 140.1, 142.1, FieldMap.garden(Alliance.BLUE))
    }

    @Test
    fun flowersMatchGameMdLiterals() {
        val byName = FieldMap.flowers.associateBy { it.name }
        assertVec(Vec3(95.4, 3.9, 21.5), byName.getValue("F2").ring)
        assertRect(92.5, 98.3, 1.5, 6.4, byName.getValue("F2").footprint)
        assertVec(Vec3(140.1, 95.4, 21.5), byName.getValue("F4").ring)
        assertRect(137.6, 142.6, 92.5, 98.3, byName.getValue("F4").footprint)
        for (f in FieldMap.flowers) assertTrue(FieldMap.isOwnHalf(f.half, f.ring.x))
        val grown = FieldMap.flowerKeepOuts(1.0)
        assertEquals(FieldMap.flowers[0].footprint.xMin - 1.0, grown[0].xMin, 1e-12)
    }

    @Test
    fun startsAreLegal() {
        val keepOuts = FieldMap.flowerKeepOuts(0.0)
        for (a in Alliance.values()) for (s in StartSpot.values()) {
            val p = FieldMap.start(a, s)
            val h = FieldMap.START_HALF_IN
            // Fully on own half.
            assertTrue("$a $s", FieldMap.depthIntoOwnHalf(a, p.x) >= h)
            // Touching a wall.
            val touch = listOf(p.x - h, p.y - h).any { Math.abs(it - Field.WALL_INNER_MIN) < 1e-9 } ||
                listOf(p.x + h, p.y + h).any { Math.abs(it - Field.WALL_INNER_MAX) < 1e-9 }
            assertTrue("$a $s touches wall", touch)
            val box = Rect(p.x - h, p.x + h, p.y - h, p.y + h)
            for (k in keepOuts + FieldMap.loadingZone(Alliance.RED) + FieldMap.loadingZone(Alliance.BLUE)) {
                val overlap = box.xMin < k.xMax && box.xMax > k.xMin && box.yMin < k.yMax && box.yMax > k.yMin
                assertFalse("$a $s overlaps $k", overlap)
            }
        }
    }

    @Test
    fun forAllianceRotatesNotMirrors() {
        val red = FieldPose(10.0, 20.0, PI / 2)
        val blue = FieldMap.forAlliance(Alliance.BLUE, red)
        assertEquals(134.0, blue.x, 1e-9)
        assertEquals(124.0, blue.y, 1e-9)
        assertEquals(3 * PI / 2, blue.headingRad, 1e-9)
        assertEquals(red, FieldMap.forAlliance(Alliance.RED, red))
        assertEquals(134.0, FieldMap.forAllianceX(Alliance.BLUE, 10.0), 1e-9)
        assertEquals(124.0, FieldMap.forAllianceY(Alliance.BLUE, 20.0), 1e-9)
        assertEquals(PI, FieldMap.forAllianceHeading(Alliance.BLUE, 0.0), 1e-9)
        assertVec(Vec3(134.0, 124.0, 5.0), FieldMap.forAlliancePoint(Alliance.BLUE, Vec3(10.0, 20.0, 5.0)), 1e-9)
    }

    @Test
    fun ownHalf() {
        assertTrue(FieldMap.isOwnHalf(Alliance.RED, 71.9))
        assertFalse(FieldMap.isOwnHalf(Alliance.RED, 72.0))
        assertTrue(FieldMap.isOwnHalf(Alliance.BLUE, 72.1))
        assertEquals(2.0, FieldMap.depthIntoOwnHalf(Alliance.BLUE, 74.0), 1e-12)
        assertEquals(-2.0, FieldMap.depthIntoOwnHalf(Alliance.RED, 74.0), 1e-12)
    }

    @Test
    fun hiveFrameAndRectContains() {
        assertTrue(FieldMap.hiveFrame.contains(72.0, 72.0))
        assertFalse(FieldMap.hiveFrame.contains(72.0, 50.0))
        assertTrue(FieldMap.hiveFrame.contains(72.0, 50.0, margin = 3.0))
        val r = FieldMap.hiveFrame.rotated()
        assertRect(47.27, 96.73, 52.52, 91.48, r)
    }
}
