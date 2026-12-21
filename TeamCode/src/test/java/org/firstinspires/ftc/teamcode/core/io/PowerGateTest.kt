package org.firstinspires.ftc.teamcode.core.io

import org.firstinspires.ftc.teamcode.testfakes.FakeTimeSource
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test

class PowerGateTest {
    private val clock = FakeTimeSource()

    @Before fun setUp() { IoConfig.keepaliveMs = 250.0 }

    @After fun tearDown() { IoConfig.keepaliveMs = 250.0 }

    @Test
    fun keepaliveResendsUnchangedValue() {
        val g = PowerGate(0.01, clock, keepalive = true)
        assertEquals(0.5, g.filter(0.5), 0.0)
        clock.advance(0.24)
        assertTrue(g.filter(0.5).isNaN())
        clock.advance(0.01)
        assertEquals(0.5, g.filter(0.5), 0.0)
        clock.advance(0.1)
        assertTrue(g.filter(0.5).isNaN())
    }

    @Test
    fun keepaliveOffNeverResends() {
        val g = PowerGate(0.01, clock)
        g.filter(0.5)
        clock.advance(10.0)
        assertTrue(g.filter(0.5).isNaN())
    }

    @Test
    fun zeroKeepaliveDisablesResend() {
        IoConfig.keepaliveMs = 0.0
        val g = PowerGate(0.01, clock, keepalive = true)
        g.filter(0.5)
        clock.advance(10.0)
        assertTrue(g.filter(0.5).isNaN())
    }
}
