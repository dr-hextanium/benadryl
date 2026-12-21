package org.firstinspires.ftc.teamcode.opmode.tune.common

import org.firstinspires.ftc.teamcode.testfakes.FakePwmServo
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class ServoGangTest {
    private val a = FakePwmServo()
    private val b = FakePwmServo()
    private val c = FakePwmServo()
    private val gang = ServoGang(listOf(a, b, c))

    @Test
    fun selectingDisablesEveryOtherServo() {
        gang.select(a)
        assertFalse(b.isPwmEnabled)
        assertFalse(c.isPwmEnabled)
        assertEquals(0, a.writes)
    }

    @Test
    fun noMotionBeforeArm() {
        gang.select(a)
        assertFalse(gang.write(0.4))
        assertEquals(0, a.writes)
        gang.arm()
        assertTrue(gang.write(0.4))
        assertEquals(1, a.writes)
        assertTrue(a.isPwmEnabled)
        assertEquals(0.4, a.position, 0.0)
    }

    @Test
    fun writeOnlyReachesSelection() {
        gang.arm()
        gang.select(a)
        gang.write(0.3)
        gang.select(b)
        assertFalse("previous selection released", a.isPwmEnabled)
        gang.write(0.6)
        assertEquals(1, a.writes)
        assertEquals(1, b.writes)
        assertEquals(0, c.writes)
        assertFalse(c.isPwmEnabled)
    }

    @Test
    fun pairDrivesBothWithMirrorAndTrim() {
        gang.arm()
        gang.selectPair(a, b, mirrored = true, trim = 0.02)
        assertFalse(c.isPwmEnabled)
        gang.write(0.3)
        assertEquals(0.3, a.position, 1e-12)
        assertEquals(0.72, b.position, 1e-12)
        assertTrue(a.isPwmEnabled && b.isPwmEnabled)
        gang.setPairMapping(mirrored = false, trim = -0.01)
        gang.write(0.3)
        assertEquals(0.29, b.position, 1e-12)
    }

    @Test
    fun pairSecondPositionIsClamped() {
        assertEquals(1.0, ServoGang.pairedPosition(0.995, mirrored = false, trim = 0.02), 0.0)
        assertEquals(0.0, ServoGang.pairedPosition(1.0, mirrored = true, trim = -0.02), 0.0)
    }

    @Test
    fun releaseDisablesAllAndNextWriteReenables() {
        gang.arm()
        gang.selectPair(a, b, mirrored = false, trim = 0.0)
        gang.write(0.5)
        gang.releaseAll()
        assertFalse(a.isPwmEnabled || b.isPwmEnabled || c.isPwmEnabled)
        gang.write(0.5)
        assertTrue(a.isPwmEnabled && b.isPwmEnabled)
        assertFalse(c.isPwmEnabled)
    }
}
