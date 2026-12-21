package org.firstinspires.ftc.teamcode.core

/**
 * Loop-time meter over a rolling window, with zero allocation per [tick].
 *
 * Samples live in a preallocated ring buffer and the window sum is kept incrementally, so [tick]
 * is O(1). The window worst case is scanned only when [worstMs] is read, which happens on
 * throttled telemetry frames, not every loop. The lifetime worst case ([lifetimeWorstMs]) is what
 * exposes rare GC or I2C stalls.
 *
 * The first [tick] after construction or [reset] only sets the reference timestamp.
 *
 * Watchdog: [isSlow] turns on when the window average exceeds [slowThresholdMs] and off only
 * once it drops below [recoverFraction] of it, so nonessential work (vision, current reads,
 * diagnostics) is shed and restored without chattering.
 *
 * @param windowSize number of most recent loops averaged.
 * @param slowThresholdMs window average above which the loop counts as slow.
 * @param nanoClock monotonic clock in nanoseconds; injectable for tests.
 */
class LoopTimer(
    windowSize: Int = 50,
    var slowThresholdMs: Double = DEFAULT_SLOW_THRESHOLD_MS,
    var recoverFraction: Double = 0.8,
    private val nanoClock: () -> Long = System::nanoTime,
) {
    init {
        require(windowSize > 0) { "windowSize must be > 0, was $windowSize" }
    }

    private val samples = LongArray(windowSize)
    private var head = 0
    private var filled = 0
    private var windowSumNs = 0L
    private var lastNs = 0L
    private var started = false

    /** Loops measured since the last [reset]. */
    var count: Long = 0L
        private set

    /** Duration of the most recent loop, ms. */
    var lastMs: Double = 0.0
        private set

    /** Longest single loop since the last [reset], ms. */
    var lifetimeWorstMs: Double = 0.0
        private set

    /** True while loops are slow enough that nonessential work should be shed. */
    var isSlow: Boolean = false
        private set

    /** Mark the end of one loop. Call exactly once per loop. */
    fun tick() {
        val now = nanoClock()
        if (!started) {
            lastNs = now
            started = true
            return
        }
        val dt = now - lastNs
        lastNs = now

        if (filled == samples.size) windowSumNs -= samples[head] else filled++
        samples[head] = dt
        windowSumNs += dt
        head = (head + 1) % samples.size

        count++
        lastMs = dt / NANOS_PER_MS
        if (lastMs > lifetimeWorstMs) lifetimeWorstMs = lastMs

        // Need a full window before judging, so one init-time hiccup cannot trip the watchdog.
        if (filled == samples.size) {
            val avg = averageMs
            if (!isSlow && avg > slowThresholdMs) {
                isSlow = true
            } else if (isSlow && avg < slowThresholdMs * recoverFraction) {
                isSlow = false
            }
        }
    }

    /** Mean loop time over the window, ms. 0 before the first measured loop. */
    val averageMs: Double
        get() = if (filled == 0) 0.0 else windowSumNs / NANOS_PER_MS / filled

    /** Longest loop inside the window, ms. O(window), meant for telemetry frames only. */
    val worstMs: Double
        get() {
            var worst = 0L
            for (i in 0 until filled) if (samples[i] > worst) worst = samples[i]
            return worst / NANOS_PER_MS
        }

    /** Loop rate implied by [averageMs]. 0 before the first measured loop. */
    val hz: Double
        get() = averageMs.let { if (it > 0.0) 1000.0 / it else 0.0 }

    /** Forget every sample. The next [tick] only sets the reference timestamp. */
    fun reset() {
        head = 0
        filled = 0
        windowSumNs = 0L
        started = false
        count = 0L
        lastMs = 0.0
        lifetimeWorstMs = 0.0
        isSlow = false
    }

    companion object {
        /** 25 ms is 40 Hz: below that, drive and aim start to feel laggy. */
        const val DEFAULT_SLOW_THRESHOLD_MS = 25.0
        private const val NANOS_PER_MS = 1e6
    }
}
