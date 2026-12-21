package org.firstinspires.ftc.teamcode.input

private class HoldBinding(val seconds: Double, val action: () -> Unit) {
    var fired = false
}

/**
 * Edge state, double tap, hold timing and callback bindings for one input.
 *
 * Advanced once per loop by [Pad.read]. Advancing never allocates: bindings are stored at
 * registration and dispatched by index.
 */
abstract class PadInput(private val doubleTapWindowSec: Double) {
    /** True while the input is held, after any hysteresis. */
    var isDown = false
        private set

    /** True only on the loop the input went down. */
    var pressed = false
        private set

    /** True only on the loop the input went up. */
    var released = false
        private set

    /** True only on the loop of a press that came within the double-tap window of the previous press. */
    var doubleTap = false
        private set

    /** Seconds since the current press began, or 0 when up. */
    var heldSeconds = 0.0
        private set

    private var pressedAt = 0.0
    private var lastPressAt = Double.NEGATIVE_INFINITY

    private val onPressActions = ArrayList<() -> Unit>()
    private val onReleaseActions = ArrayList<() -> Unit>()
    private val whileDownActions = ArrayList<() -> Unit>()
    private val onDoubleTapActions = ArrayList<() -> Unit>()
    private val onHeldActions = ArrayList<HoldBinding>()

    /** Runs [action] on the loop the input goes down. */
    fun onPress(action: () -> Unit) {
        onPressActions.add(action)
    }

    /** Runs [action] on the loop the input goes up. */
    fun onRelease(action: () -> Unit) {
        onReleaseActions.add(action)
    }

    /** Runs [action] every loop the input is down. */
    fun whileDown(action: () -> Unit) {
        whileDownActions.add(action)
    }

    /** Runs [action] on the loop of a double tap. */
    fun onDoubleTap(action: () -> Unit) {
        onDoubleTapActions.add(action)
    }

    /** Runs [action] once per press, on the loop the press has lasted at least [seconds]. */
    fun onHeld(seconds: Double, action: () -> Unit) {
        onHeldActions.add(HoldBinding(seconds, action))
    }

    /** True while the input is down and has been for at least [seconds]. */
    fun heldFor(seconds: Double): Boolean = isDown && heldSeconds >= seconds

    internal fun advance(down: Boolean, time: Double) {
        val wasDown = isDown
        isDown = down
        pressed = down && !wasDown
        released = wasDown && !down
        doubleTap = false

        if (pressed) {
            doubleTap = time - lastPressAt <= doubleTapWindowSec
            lastPressAt = if (doubleTap) Double.NEGATIVE_INFINITY else time
            pressedAt = time
        }
        heldSeconds = if (down) time - pressedAt else 0.0
        if (released) {
            for (i in onHeldActions.indices) onHeldActions[i].fired = false
        }

        if (pressed) fire(onPressActions)
        if (released) fire(onReleaseActions)
        if (doubleTap) fire(onDoubleTapActions)
        if (down) {
            fire(whileDownActions)
            fireHolds()
        }
    }

    private fun fireHolds() {
        for (i in onHeldActions.indices) {
            val binding = onHeldActions[i]
            if (!binding.fired && heldSeconds >= binding.seconds) {
                binding.fired = true
                binding.action()
            }
        }
    }

    private fun fire(actions: List<() -> Unit>) {
        for (i in actions.indices) actions[i]()
    }
}

/** A digital input (face button, bumper, stick click, d-pad, PS or touchpad). */
class Button(doubleTapWindowSec: Double) : PadInput(doubleTapWindowSec) {
    internal fun update(down: Boolean, time: Double) = advance(down, time)
}

/**
 * An analog trigger. It goes down at [pressAt] and up below [releaseAt], so noise near one
 * threshold cannot chatter the state.
 */
class AnalogTrigger(
    private val pressAt: Double,
    private val releaseAt: Double,
    doubleTapWindowSec: Double,
) : PadInput(doubleTapWindowSec) {
    init {
        require(releaseAt < pressAt) { "releaseAt must be below pressAt" }
    }

    /** Latest analog value, 0 to 1. */
    var value = 0.0
        private set

    private class ThresholdBinding(val threshold: Double, val action: () -> Unit)

    private val whileAboveActions = ArrayList<ThresholdBinding>()

    /** Runs [action] every loop the raw value is at or above [threshold], independent of hysteresis. */
    fun whileAbove(threshold: Double, action: () -> Unit) {
        whileAboveActions.add(ThresholdBinding(threshold, action))
    }

    internal fun update(raw: Double, time: Double) {
        value = raw.coerceIn(0.0, 1.0)
        advance(if (isDown) value > releaseAt else value >= pressAt, time)
        for (i in whileAboveActions.indices) {
            val binding = whileAboveActions[i]
            if (value >= binding.threshold) binding.action()
        }
    }
}
