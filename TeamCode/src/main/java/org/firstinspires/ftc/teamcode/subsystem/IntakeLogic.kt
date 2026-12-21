package org.firstinspires.ftc.teamcode.subsystem

/** Jam handling state. */
enum class JamState {
    /** Passing the requested power through. */
    NORMAL,

    /** Running the reverse pulse. */
    UNJAMMING,

    /** Back to the requested power, current ignored while the rollers recover. */
    COOLDOWN,

    /** Retry limit reached: stopped until the driver drops the intake request. */
    GAVE_UP,
}

/**
 * Intake jam detection with automatic unjam.
 *
 * Current is sampled sparsely (a throttled read), so stall time is measured between sample
 * timestamps, never by counting loops. A jam is a current above [Params.thresholdAmps] on every
 * sample for at least [Params.stallSec] while intaking forward. Samples taken within
 * [Params.blankingSec] of a change in the requested power are ignored (start-up inrush looks like
 * a jam).
 *
 * On a jam: reverse at [Params.unjamPower] for [Params.unjamSec], then run the requested power
 * again with current ignored for [Params.cooldownSec]. More than [Params.maxRetries] jams within
 * [Params.retryWindowSec] gives up (power 0) until the request goes to zero or reverses.
 */
class JamDetector {
    class Params(
        @JvmField var thresholdAmps: Double = 6.0,
        @JvmField var stallSec: Double = 0.3,
        @JvmField var blankingSec: Double = 0.4,
        @JvmField var unjamPower: Double = -0.8,
        @JvmField var unjamSec: Double = 0.25,
        @JvmField var cooldownSec: Double = 0.5,
        @JvmField var maxRetries: Int = 3,
        @JvmField var retryWindowSec: Double = 5.0,
    )

    var state: JamState = JamState.NORMAL
        private set

    /** Jams detected since [reset]. */
    var jamCount: Int = 0
        private set

    /** True on the loop a jam is detected. */
    var jamDetected: Boolean = false
        private set

    val gaveUp: Boolean get() = state == JamState.GAVE_UP

    private var lastRequested = 0.0
    private var requestChangedSec = Double.NEGATIVE_INFINITY
    private var overSinceSec = Double.NaN
    private var phaseEndSec = 0.0
    private val retryTimes = DoubleArray(MAX_TRACKED)
    private var retryHead = 0

    /**
     * @param requestedPower what the driver or command wants, in [-1, 1].
     * @param ampsSample a fresh current sample this loop, or NaN when none was taken.
     * @return the power to send.
     */
    fun update(nowSec: Double, requestedPower: Double, ampsSample: Double, p: Params): Double {
        jamDetected = false
        val requested = if (requestedPower.isFinite()) requestedPower.coerceIn(-1.0, 1.0) else 0.0
        if (requested != lastRequested) {
            requestChangedSec = nowSec
            overSinceSec = Double.NaN
            // Dropping or reversing the request is the driver's acknowledgement of a give-up.
            if (requested <= 0.0) state = JamState.NORMAL
            lastRequested = requested
        }

        when (state) {
            JamState.GAVE_UP -> return 0.0
            JamState.UNJAMMING -> {
                if (nowSec < phaseEndSec) return p.unjamPower
                state = JamState.COOLDOWN
                phaseEndSec = nowSec + p.cooldownSec
                return requested
            }
            JamState.COOLDOWN -> {
                if (nowSec < phaseEndSec) return requested
                state = JamState.NORMAL
                overSinceSec = Double.NaN
            }
            JamState.NORMAL -> {}
        }

        if (requested <= 0.0 || p.thresholdAmps <= 0.0) {
            overSinceSec = Double.NaN
            return requested
        }
        if (!ampsSample.isFinite() || nowSec - requestChangedSec < p.blankingSec) return requested

        if (ampsSample <= p.thresholdAmps) {
            overSinceSec = Double.NaN
            return requested
        }
        if (overSinceSec.isNaN()) overSinceSec = nowSec
        if (nowSec - overSinceSec < p.stallSec) return requested

        // Jam.
        jamDetected = true
        jamCount++
        overSinceSec = Double.NaN
        if (retriesInWindow(nowSec, p.retryWindowSec) >= p.maxRetries) {
            state = JamState.GAVE_UP
            return 0.0
        }
        recordRetry(nowSec)
        state = JamState.UNJAMMING
        phaseEndSec = nowSec + p.unjamSec
        return p.unjamPower
    }

    fun reset() {
        state = JamState.NORMAL
        jamCount = 0
        jamDetected = false
        lastRequested = 0.0
        requestChangedSec = Double.NEGATIVE_INFINITY
        overSinceSec = Double.NaN
        retryTimes.fill(Double.NEGATIVE_INFINITY)
        retryHead = 0
    }

    private fun recordRetry(nowSec: Double) {
        retryTimes[retryHead] = nowSec
        retryHead = (retryHead + 1) % MAX_TRACKED
    }

    private fun retriesInWindow(nowSec: Double, windowSec: Double): Int {
        var n = 0
        for (t in retryTimes) if (nowSec - t <= windowSec) n++
        return n
    }

    init {
        reset()
    }

    private companion object {
        const val MAX_TRACKED = 16
    }
}

/**
 * Counts held POLLEN. The robot has no element sensors (docs/CAD.md), so possession is not
 * enforced; [NoOpPossessionCounter] is the default. A real counter (beam break, current-pulse
 * counting) can be dropped in later without touching the intake.
 */
interface PossessionCounter {
    /** Held count, or null when unknown. */
    val count: Int?

    /** True when the robot must not take more (G407-style limit). Never true when unknown. */
    val isFull: Boolean

    fun onIntakeSample(nowSec: Double, power: Double, amps: Double) {}

    fun onShot() {}

    fun reset() {}
}

object NoOpPossessionCounter : PossessionCounter {
    override val count: Int? get() = null
    override val isFull: Boolean get() = false
}
