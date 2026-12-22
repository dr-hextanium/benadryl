package org.firstinspires.ftc.teamcode.field

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.File

class LimelightFieldMapTest {
    private val repoRoot: File = listOf(File(".."), File(".")).first { File(it, "config").isDirectory || File(it, "TeamCode").isDirectory }
    private val fmapFile = File(repoRoot, "config/biobuzz.fmap")

    @Test fun rotationIsOrthonormalAndXIsTheFaceNormal() {
        for (tag in FieldMap.tags) {
            val t = LimelightFieldMap.transform(tag)
            val cols = Array(3) { c -> doubleArrayOf(t[c], t[4 + c], t[8 + c]) }
            for (a in 0 until 3) for (b in 0 until 3) {
                val dot = cols[a][0] * cols[b][0] + cols[a][1] * cols[b][1] + cols[a][2] * cols[b][2]
                assertEquals("tag ${tag.id} cols $a.$b", if (a == b) 1.0 else 0.0, dot, 1e-4)
            }
            // det = +1 (right-handed)
            val x = cols[0]
            val y = cols[1]
            val z = cols[2]
            val det = x[0] * (y[1] * z[2] - y[2] * z[1]) - x[1] * (y[0] * z[2] - y[2] * z[0]) + x[2] * (y[0] * z[1] - y[1] * z[0])
            assertEquals(1.0, det, 1e-4)
            // X = face normal, Pedro (nx, ny, nz) -> FTC (-ny, nx, nz); it points down at 60 deg.
            assertEquals(-tag.upNormal.y, x[0], 1e-3)
            assertEquals(tag.upNormal.x, x[1], 1e-3)
            assertEquals(-0.866, x[2], 1e-3)
            // Printed up (Z) points up and away from the center line.
            assertTrue(z[2] > 0.0)
        }
    }

    @Test fun translationRoundTripsToPedro() {
        for (tag in FieldMap.tags) {
            val t = LimelightFieldMap.transform(tag)
            val xIn = t[3] / 0.0254
            val yIn = t[7] / 0.0254
            assertEquals(tag.up.x, FtcFieldFrame.toPedroX(xIn, yIn), 1e-6)
            assertEquals(tag.up.y, FtcFieldFrame.toPedroY(xIn, yIn), 1e-6)
            assertEquals(tag.up.z, t[11] / 0.0254, 1e-6)
        }
    }

    @Test fun ascendingIdsRunToTheViewersRight() {
        // Tag +Y is the viewer's right; ids run left to right on each sticker (GAME.md 3.6).
        for (first in listOf(30, 34, 38, 42)) {
            val a = LimelightFieldMap.transform(FieldMap.tag(first)!!)
            val b = LimelightFieldMap.transform(FieldMap.tag(first + 1)!!)
            val d = doubleArrayOf(b[3] - a[3], b[7] - a[7], b[11] - a[11])
            val yAxis = doubleArrayOf(a[1], a[5], a[9])
            assertTrue("sticker $first", d[0] * yAxis[0] + d[1] * yAxis[1] + d[2] * yAxis[2] > 0.0)
        }
    }

    /** `WRITE_FMAP=1 ./gradlew :TeamCode:testDebugUnitTest` regenerates config/biobuzz.fmap. */
    @Test fun checkedInFmapMatchesFieldMap() {
        val json = LimelightFieldMap.json()
        if (System.getenv("WRITE_FMAP") == "1") fmapFile.writeText(json)
        assertTrue("missing ${fmapFile.absolutePath}", fmapFile.isFile)
        assertEquals("config/biobuzz.fmap is stale: rerun with WRITE_FMAP=1", json, fmapFile.readText())
        assertEquals(16, Regex("\"id\": ").findAll(json).count())
    }
}
