package org.firstinspires.ftc.teamcode.core.io

import org.firstinspires.ftc.teamcode.testfakes.FakePwmServo
import org.firstinspires.ftc.teamcode.testfakes.FakeTimeSource
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class CachedServoTest {
    private val fake = FakePwmServo()
    private val clock = FakeTimeSource()

    @Test
    fun unchangedTargetIsResentAfterKeepalive() {
        IoConfig.keepaliveMs = 250.0
        val s = CachedServo(fake, clock = clock)
        s.position = 0.5
        clock.advance(0.24)
        s.position = 0.5
        assertEquals(1, fake.writes)
        clock.advance(0.01)
        s.position = 0.5
        assertEquals(2, fake.writes)
        clock.advance(0.1)
        s.position = 0.5
        assertEquals(2, fake.writes)
    }

    @Test
    fun keepaliveBypassesRateLimit() {
        IoConfig.keepaliveMs = 250.0
        val s = CachedServo(fake, epsilon = 0.0, minWriteIntervalSec = 1.0, clock = clock)
        s.position = 0.5
        clock.advance(0.3)
        s.position = 0.5
        assertEquals(2, fake.writes)
    }

    @Test
    fun suppressesWritesWithinEpsilon() {
        val s = CachedServo(fake, epsilon = 0.01)
        s.position = 0.5
        s.position = 0.505
        assertEquals(1, fake.writes)
        s.position = 0.52
        assertEquals(2, fake.writes)
        assertEquals(0.52, fake.position, 0.0)
    }

    @Test
    fun clampsAndIgnoresNonFinite() {
        val s = CachedServo(fake)
        s.position = 1.4
        assertEquals(1.0, fake.position, 0.0)
        s.position = Double.NaN
        assertEquals(1, fake.writes)
        assertEquals(1.0, s.position, 0.0)
    }

    @Test
    fun disableThenEnableResendsSamePosition() {
        val s = CachedServo(fake)
        s.position = 0.3
        s.disable()
        assertFalse(fake.isPwmEnabled)
        assertFalse(s.isEnabled)
        s.enable()
        assertTrue(fake.isPwmEnabled)
        s.position = 0.3
        assertEquals(2, fake.writes)
    }

    @Test
    fun rateLimitHoldsChangesUntilIntervalPasses() {
        val s = CachedServo(fake, epsilon = 0.0, minWriteIntervalSec = 0.02, clock = clock)
        s.position = 0.1
        clock.advance(0.01)
        s.position = 0.2
        assertEquals(1, fake.writes)
        clock.advance(0.011)
        s.position = 0.25
        assertEquals(2, fake.writes)
        assertEquals(0.25, fake.position, 0.0)
    }
}
