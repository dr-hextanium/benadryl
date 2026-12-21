package org.firstinspires.ftc.teamcode.opmode.tune.auto.common

import kotlin.math.abs
import kotlin.math.exp

/** First-order low-pass with a time constant, robust to an uneven loop period. */
class LowPass(private val tauSec: Double) {
    var value = 0.0
        private set
    private var primed = false

    fun reset() {
        primed = false
        value = 0.0
    }

    fun update(sample: Double, dt: Double): Double {
        if (!primed || tauSec <= 0.0) {
            value = sample
            primed = true
        } else {
            value += (1.0 - exp(-dt / tauSec)) * (sample - value)
        }
        return value
    }
}

/**
 * Decides when a filtered signal has reached its plateau after a level change (LESSONS #27):
 * - timers restart per level ([restart]), never per phase;
 * - nothing settles before [minClimbSec] of climb;
 * - then the FILTERED value must stay inside [band] for [dwellSec];
 * - a caller that hits its own per-level timeout records [value] (the best estimate) instead of
 *   dropping the point.
 */
class SettleDetector(
    private val band: Double,
    private val dwellSec: Double,
    private val minClimbSec: Double,
    filterTauSec: Double,
) {
    private val filter = LowPass(filterTauSec)
    private var levelStart = 0.0
    private var referenceValue = 0.0
    private var referenceTime = 0.0

    /** Filtered signal, the value to record when settled or timed out. */
    val value: Double get() = filter.value

    /** Seconds since the current level began. */
    fun levelSeconds(now: Double) = now - levelStart

    fun restart(now: Double) {
        levelStart = now
        referenceValue = filter.value
        referenceTime = now
    }

    /** Feeds one raw sample. Returns true once settled. [bandOverride] replaces [band] if positive. */
    fun update(raw: Double, now: Double, dt: Double, bandOverride: Double = 0.0): Boolean {
        val filtered = filter.update(raw, dt)
        val activeBand = if (bandOverride > 0.0) bandOverride else band
        if (now - levelStart < minClimbSec || abs(filtered - referenceValue) > activeBand) {
            referenceValue = filtered
            referenceTime = now
            return false
        }
        return now - referenceTime >= dwellSec
    }
}

/** Small order statistics for current and timing samples. */
object Stats {
    /** Linear-interpolated percentile, [fraction] in 0..1. NaN for an empty list. */
    fun percentile(values: List<Double>, fraction: Double): Double {
        if (values.isEmpty()) return Double.NaN
        val sorted = values.sorted()
        val position = fraction.coerceIn(0.0, 1.0) * (sorted.size - 1)
        val low = position.toInt()
        val high = (low + 1).coerceAtMost(sorted.size - 1)
        return sorted[low] + (sorted[high] - sorted[low]) * (position - low)
    }

    fun median(values: List<Double>) = percentile(values, 0.5)
}

/** Evenly spaced levels from [low] to [high] inclusive, at least two. */
fun sweepLevels(low: Double, high: Double, count: Int): List<Double> {
    val n = count.coerceAtLeast(2)
    return List(n) { i -> low + (high - low) * i / (n - 1) }
}
