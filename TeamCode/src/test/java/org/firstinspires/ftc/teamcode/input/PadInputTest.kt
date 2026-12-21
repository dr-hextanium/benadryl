package org.firstinspires.ftc.teamcode.input

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class PadInputTest {
    private val clock = FakeClock()
    private val state = PadSnapshot()
    private val pad = Pad(PadSource { into -> copy(state, into) }, clock)

    private fun copy(from: PadSnapshot, into: PadSnapshot) {
        into.cross = from.cross
        into.l2 = from.l2
        into.leftX = from.leftX
        into.leftY = from.leftY
    }

    private fun step(dt: Double = 0.02, cross: Boolean = state.cross) {
        clock.advance(dt)
        state.cross = cross
        pad.read()
    }

    @Test
    fun pressedAndReleasedAreSingleLoopEdges() {
        step(cross = true)
        assertTrue(pad.cross.pressed)
        assertTrue(pad.cross.isDown)
        step()
        assertFalse(pad.cross.pressed)
        assertTrue(pad.cross.isDown)
        step(cross = false)
        assertTrue(pad.cross.released)
        step()
        assertFalse(pad.cross.released)
    }

    @Test
    fun onPressFiresOncePerPress() {
        var count = 0
        pad.cross.onPress { count++ }
        step(cross = true)
        step()
        step()
        step(cross = false)
        step(cross = true)
        assertEquals(2, count)
    }

    @Test
    fun heldForAndOnHeldFireOncePerPress() {
        var holds = 0
        pad.cross.onHeld(0.5) { holds++ }
        step(cross = true)
        step(dt = 0.3)
        assertFalse(pad.cross.heldFor(0.5))
        step(dt = 0.3)
        assertTrue(pad.cross.heldFor(0.5))
        assertEquals(0.6, pad.cross.heldSeconds, 1e-9)
        step(dt = 1.0)
        assertEquals(1, holds)
        step(cross = false)
        assertEquals(0.0, pad.cross.heldSeconds, 0.0)
        step(cross = true)
        step(dt = 0.6)
        assertEquals(2, holds)
    }

    @Test
    fun doubleTapInsideWindow() {
        var taps = 0
        pad.cross.onDoubleTap { taps++ }
        step(cross = true)
        step(dt = 0.1, cross = false)
        step(dt = 0.1, cross = true)
        assertTrue(pad.cross.doubleTap)
        assertEquals(1, taps)
    }

    @Test
    fun doubleTapOutsideWindowIsNot() {
        step(cross = true)
        step(dt = 0.2, cross = false)
        step(dt = 0.2, cross = true)
        assertFalse(pad.cross.doubleTap)
    }

    @Test
    fun tripleTapCountsOneDoubleThenResets() {
        var taps = 0
        pad.cross.onDoubleTap { taps++ }
        repeat(3) {
            step(dt = 0.05, cross = true)
            step(dt = 0.05, cross = false)
        }
        assertEquals(1, taps)
    }

    @Test
    fun triggerHysteresis() {
        state.l2 = 0.25
        step()
        assertFalse(pad.l2.isDown)
        state.l2 = 0.3
        step()
        assertTrue(pad.l2.pressed)
        state.l2 = 0.21
        step()
        assertTrue(pad.l2.isDown)
        state.l2 = 0.2
        step()
        assertTrue(pad.l2.released)
        state.l2 = 0.29
        step()
        assertFalse(pad.l2.isDown)
    }

    @Test
    fun whileAboveUsesRawThreshold() {
        var loops = 0
        pad.l2.whileAbove(0.6) { loops++ }
        state.l2 = 0.5
        step()
        state.l2 = 0.7
        step()
        step()
        assertEquals(2, loops)
    }

    @Test
    fun stickReadsSourceValue() {
        state.leftY = 1.0
        step()
        assertEquals(1.0, pad.leftStick.y.value, 1e-9)
    }
}
