package org.firstinspires.ftc.teamcode.subsystem

import org.firstinspires.ftc.teamcode.core.Alliance
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.atan
import kotlin.math.hypot

class VisionLogicTest {
    private val cadMount = CameraMount(5.41, 0.0, 8.59, 55.0)

    private fun limits() = RelocalizeLimits(
        minTags = 1, singleTagMaxDistIn = 48.0, maxAvgTagDistIn = 100.0, maxLatencyMs = 80.0,
        maxStalenessMs = 150.0, maxSpeedInPerSec = 4.0, maxTurnDegPerSec = 20.0, maxCorrectionIn = 24.0,
        maxHeadingCorrectionDeg = 10.0,
    )

    private fun accept(
        tags: Int = 2,
        dist: Double = 50.0,
        allUp: Boolean = true,
        speed: Double = 0.0,
        correction: Double = 3.0,
        headingErr: Double = 1.0,
        l: RelocalizeLimits = limits(),
    ) = VisionGate.accept(true, tags, dist, allUp, 30.0, 20.0, speed, 0.0, correction, headingErr, l)

    // ---- relocalization gate ----

    @Test fun acceptsStillMultiTagAllUp() = assertTrue(accept())

    @Test fun anyDownOrMidTipTagRejects() = assertFalse(accept(allUp = false))

    @Test fun singleTagOnlyWhenClose() {
        assertTrue(accept(tags = 1, dist = 40.0))
        assertFalse(accept(tags = 1, dist = 60.0))
        assertTrue(accept(tags = 2, dist = 60.0))
        assertFalse(accept(tags = 2, dist = 110.0))
        assertFalse(accept(tags = 2, dist = Double.NaN))
    }

    @Test fun headingOutliersReject() {
        assertFalse("3 in / 30 deg is a bad solve", accept(correction = 3.0, headingErr = 30.0))
        assertFalse(accept(headingErr = -11.0))
        assertFalse(accept(headingErr = Double.NaN))
        assertTrue(accept(headingErr = -9.0))
    }

    @Test fun outliersAndMotionReject() {
        assertFalse(accept(correction = 30.0))
        assertFalse(accept(correction = Double.NaN))
        assertFalse(accept(speed = 10.0))
    }

    @Test fun pathLimitsAreStricter() {
        val path = limits().apply {
            minTags = 2; maxAvgTagDistIn = 60.0; maxCorrectionIn = 4.0; maxSpeedInPerSec = 12.0
            maxHeadingCorrectionDeg = 3.0
        }
        assertFalse(accept(tags = 2, dist = 50.0, headingErr = 5.0, l = path))
        assertTrue(accept(tags = 2, dist = 50.0, speed = 10.0, correction = 3.0, l = path))
        assertFalse(accept(tags = 1, dist = 30.0, speed = 10.0, l = path))
        assertFalse(accept(tags = 3, dist = 70.0, l = path))
        assertFalse(accept(tags = 3, dist = 50.0, correction = 6.0, l = path))
    }

    @Test fun configPathLimitsNeverLoosenNormalOnes() {
        val l = limits()
        VisionConfig.limits(l, duringPath = true)
        assertTrue(l.minTags >= VisionConfig.minTags)
        assertTrue(l.maxCorrectionIn <= VisionConfig.maxCorrectionIn)
        assertTrue(l.maxAvgTagDistIn <= VisionConfig.maxAvgTagDistIn)
        assertTrue(l.maxHeadingCorrectionDeg <= VisionConfig.maxHeadingCorrectionDeg)
        assertFalse(VisionConfig.relocalizeDuringPath)
        assertFalse(VisionConfig.useMt2)
    }

    // ---- watchdog ----

    @Test fun disconnectAndNoDataDisableUntilRecovered() {
        val w = VisionWatchdog(noDataMs = 500.0, frozenMs = 1000.0, recoverMs = 500.0)
        w.reset(0.0)
        assertEquals(VisionWatchdog.State.OK, w.update(0.02, true, 10.0, 1.0))
        assertTrue(w.usable)
        assertEquals(VisionWatchdog.State.DISCONNECTED, w.update(0.04, false, 10.0, 2.0))
        assertFalse(w.usable)
        assertEquals(VisionWatchdog.State.OK, w.update(0.06, true, 10.0, 3.0))
        assertFalse("needs recoverMs of good data", w.usable)
        w.update(0.40, true, 10.0, 4.0)
        assertFalse(w.usable)
        w.update(0.57, true, 10.0, 5.0)
        assertTrue(w.usable)
        assertEquals(VisionWatchdog.State.NO_DATA, w.update(0.60, true, 900.0, 6.0))
        assertFalse(w.usable)
    }

    @Test fun frozenTimestampIsNoData() {
        val w = VisionWatchdog(noDataMs = 500.0, frozenMs = 1000.0, recoverMs = 500.0)
        w.reset(0.0)
        w.update(0.1, true, 10.0, 7.0)
        assertEquals(VisionWatchdog.State.OK, w.update(1.0, true, 10.0, 7.0))
        assertEquals(VisionWatchdog.State.NO_DATA, w.update(1.2, true, 10.0, 7.0))
        assertFalse(w.usable)
    }

    // ---- pipeline switching ----

    @Test fun switchDropsOldPipelineFramesAndRetries() {
        val s = PipelineSwitcher(retrySec = 0.5)
        assertTrue(s.want(0, 0.0))
        assertTrue(s.accepts(0))
        assertFalse(s.want(0, 0.1))
        assertTrue(s.want(1, 0.2)) // switch to color
        assertFalse(s.accepts(0)) // latency: frame from the old pipeline is dropped
        assertFalse(s.want(1, 0.3))
        assertTrue("resend after retrySec", s.want(1, 0.75))
        assertTrue(s.accepts(1))
        assertTrue(s.settled)
        assertFalse(s.want(1, 2.0))
    }

    // ---- POLLEN finder ----

    @Test fun cadMountNeverSeesTheFloor() {
        assertFalse(PollenFinder.floorInView(cadMount))
        val out = PollenSighting()
        var ty = -21.0
        while (ty <= 21.0) {
            var tx = -27.0
            while (tx <= 27.0) {
                assertFalse("tx $tx ty $ty", PollenFinder.groundIntercept(tx, ty, cadMount, out))
                tx += 3.0
            }
            ty += 1.0
        }
    }

    @Test fun groundInterceptRoundTripsOnADownwardMount() {
        val m = CameraMount(5.0, 0.0, 8.6, -20.0)
        assertTrue(PollenFinder.floorInView(m))
        // Ball 30 in ahead, 6 in left: project to tx/ty with the pinhole model, then solve back.
        val cam = DoubleArray(3)
        m.toCamera(30.0, 6.0, PollenFinder.BALL_CENTER_Z_IN, cam)
        val tx = Math.toDegrees(atan(cam[0] / cam[2]))
        val ty = Math.toDegrees(atan(-cam[1] / cam[2]))
        assertTrue("left of center means tx < 0", tx < 0.0)
        val out = PollenSighting()
        assertTrue(PollenFinder.groundIntercept(tx, ty, m, out))
        assertEquals(30.0, out.forwardIn, 1e-6)
        assertEquals(6.0, out.leftIn, 1e-6)
        assertEquals(hypot(30.0, 6.0), out.rangeIn, 1e-6)
        assertFalse(PollenFinder.groundIntercept(Double.NaN, 0.0, m, out))
    }

    @Test fun pickNearestPrefersShortestGroundRangeElseLargestArea() {
        val m = CameraMount(5.0, 0.0, 8.6, -20.0)
        val out = PollenSighting()
        val scratch = PollenSighting()
        // ty -10 is closer than ty -5 on a downward camera.
        assertTrue(PollenFinder.pickNearest(doubleArrayOf(5.0, -3.0, 0.0), doubleArrayOf(-5.0, -10.0, 0.0), doubleArrayOf(1.0, 0.5, 0.01), 3, m, 0.05, out, scratch))
        assertEquals(-3.0, out.txDeg, 1e-9)
        assertTrue(out.groundValid)
        // CAD mount: no ground solution, so the biggest blob wins.
        assertTrue(PollenFinder.pickNearest(doubleArrayOf(5.0, -3.0), doubleArrayOf(-5.0, -10.0), doubleArrayOf(0.4, 0.9), 2, cadMount, 0.05, out, scratch))
        assertEquals(-3.0, out.txDeg, 1e-9)
        assertFalse(out.groundValid)
        assertFalse(PollenFinder.pickNearest(doubleArrayOf(1.0), doubleArrayOf(1.0), doubleArrayOf(0.01), 1, m, 0.05, out, scratch))
        assertFalse(out.valid)
    }

    @Test fun assistTurnsTowardTheTargetAndYieldsToTheDriver() {
        assertTrue("target right turns clockwise", PollenAssist.turn(10.0, 0.02, 0.5, 1.5) < 0.0)
        assertTrue(PollenAssist.turn(-10.0, 0.02, 0.5, 1.5) > 0.0)
        assertEquals(0.0, PollenAssist.turn(1.0, 0.02, 0.5, 1.5), 0.0)
        assertEquals(-0.5, PollenAssist.turn(90.0, 0.02, 0.5, 1.5), 0.0)
        assertEquals(0.0, PollenAssist.turn(Double.NaN, 0.02, 0.5, 1.5), 0.0)
        assertEquals(-0.2, PollenAssist.blend(0.1, -0.2, 0.2), 0.0)
        assertEquals(0.6, PollenAssist.blend(0.6, -0.2, 0.2), 0.0)
        assertEquals(0.1, PollenAssist.blend(0.1, Double.NaN, 0.2), 0.0)
    }

    @Test fun approachTargetStopsShortFacesBallAndStaysOnOwnHalf() {
        // Red robot at (30, 30) facing +x; ball 20 in ahead.
        val t = PollenApproach.target(30.0, 30.0, 0.0, 20.0, 0.0, 4.0, 60.0, Alliance.RED)
        assertNotNull(t)
        assertEquals(46.0, t!!.x, 1e-9)
        assertEquals(30.0, t.y, 1e-9)
        assertEquals(0.0, t.headingRad, 1e-9)
        // Ball across the center line in AUTO: refused (G402).
        assertNull(PollenApproach.target(55.0, 30.0, 0.0, 20.0, 0.0, 4.0, 60.0, Alliance.RED))
        // Too far, or NaN: refused.
        assertNull(PollenApproach.target(30.0, 30.0, 0.0, 70.0, 0.0, 4.0, 60.0, null))
        assertNull(PollenApproach.target(Double.NaN, 30.0, 0.0, 20.0, 0.0, 4.0, 60.0, null))
        // Ball to the robot's left while facing +y lands at smaller x.
        val l = PollenApproach.target(30.0, 30.0, Math.toRadians(90.0), 0.0, 10.0, 0.0, 60.0, null)!!
        assertEquals(20.0, l.x, 1e-9)
        assertEquals(30.0, l.y, 1e-9)
    }

    @Test fun cameraMountRoundTrip() {
        val cam = DoubleArray(3)
        cadMount.toCamera(40.0, -3.0, 49.8, cam)
        assertEquals(40.0, cadMount.robotForward(cam[0], cam[1], cam[2]), 1e-9)
        assertEquals(-3.0, cadMount.robotLeft(cam[0], cam[1], cam[2]), 1e-9)
        assertEquals(49.8, cadMount.robotUp(cam[0], cam[1], cam[2]), 1e-9)
        // A point straight down the optical axis rises at the pitch angle.
        assertEquals(8.59 + 10.0 * Math.sin(Math.toRadians(55.0)), cadMount.robotUp(0.0, 0.0, 10.0), 1e-9)
    }
}
