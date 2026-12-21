package org.firstinspires.ftc.teamcode.core

import com.pedropathing.math.Pose
import org.junit.Assert.assertEquals
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI

class AllianceTest {
    @Test
    fun authoredAllianceIsIdentity() {
        val p = Pose(10.0, 20.0, 0.3)
        assertSame(p, Alliance.AUTHORED.pose(p))
        assertEquals(10.0, Alliance.AUTHORED.x(10.0), 0.0)
        assertEquals(0.3, Alliance.AUTHORED.heading(0.3), 0.0)
    }

    @Test
    fun otherAllianceRotatesAboutFieldCenter() {
        val other = Alliance.AUTHORED.opposite
        val m = other.pose(Pose(10.0, 20.0, 0.0))
        assertEquals(Field.SIZE_IN - 10.0, m.x(), 1e-9)
        assertEquals(Field.SIZE_IN - 20.0, m.y(), 1e-9)
        assertEquals(PI, m.heading(), 1e-9)
        assertEquals(3 * PI / 2, other.heading(PI / 2), 1e-9) // facing +y becomes facing -y
        assertEquals(Field.SIZE_IN - 20.0, other.y(20.0), 1e-9)
    }

    @Test
    fun rotationIsAnInvolution() {
        for (h in listOf(0.0, 0.4, PI / 2, 2.0, PI, 4.5)) {
            val twice = Field.rotateHeading(Field.rotateHeading(h))
            assertEquals(Field.normalizeAngle(h), twice, 1e-9)
            assertEquals(h, Field.rotateX(Field.rotateX(h)), 1e-9)
            assertEquals(h, Field.rotateY(Field.rotateY(h)), 1e-9)
        }
    }

    @Test
    fun rotatedHeadingStaysInRange() {
        for (h in listOf(-7.0, -0.1, 0.0, 3.0, 6.5, 20.0)) {
            val m = Field.rotateHeading(h)
            assertTrue("heading $m out of [0, 2pi)", m >= 0.0 && m < 2 * PI)
        }
    }

    @Test
    fun interiorMatchesCadWallFaces() {
        assertEquals(141.06, Field.INTERIOR_IN, 1e-9)
        assertEquals(Field.SIZE_IN, Field.WALL_INNER_MIN + Field.WALL_INNER_MAX, 1e-9)
    }
}
