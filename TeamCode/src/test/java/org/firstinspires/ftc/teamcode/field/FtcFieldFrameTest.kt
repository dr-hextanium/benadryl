package org.firstinspires.ftc.teamcode.field

import org.junit.Assert.assertEquals
import org.junit.Test
import kotlin.math.PI

class FtcFieldFrameTest {
    @Test
    fun ftcToPedroMatchesPedro212ConvertToPedro() {
        // Golden values captured from 2.1.2 FTCCoordinates -> PedroCoordinates on the baseline.
        assertEquals(92.0, FtcFieldFrame.toPedroX(10.0, 20.0), 1e-9)
        assertEquals(62.0, FtcFieldFrame.toPedroY(10.0, 20.0), 1e-9)
        assertEquals(0.3 - PI / 2, FtcFieldFrame.toPedroHeading(0.3), 1e-9)
        assertEquals(77.0, FtcFieldFrame.toPedroX(-30.0, 5.0), 1e-9)
        assertEquals(102.0, FtcFieldFrame.toPedroY(-30.0, 5.0), 1e-9)
    }

    @Test
    fun roundTripIsIdentity() {
        for ((x, y, h) in listOf(Triple(10.0, 20.0, 0.3), Triple(-30.0, 5.0, -1.0), Triple(0.0, 0.0, 0.0))) {
            val px = FtcFieldFrame.toPedroX(x, y)
            val py = FtcFieldFrame.toPedroY(x, y)
            assertEquals(x, FtcFieldFrame.toFtcX(px, py), 1e-9)
            assertEquals(y, FtcFieldFrame.toFtcY(px, py), 1e-9)
            assertEquals(h, FtcFieldFrame.pedroToFtcHeading(FtcFieldFrame.toPedroHeading(h)), 1e-9)
        }
    }
}
