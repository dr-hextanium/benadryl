package org.firstinspires.ftc.teamcode.field

import org.firstinspires.ftc.teamcode.core.Alliance
import kotlin.math.abs

/** HIVE state of one tag's CELL, from the tag's measured height. */
enum class TagState { UP, DOWN, UNKNOWN }

/**
 * Classifies HIVE tags as UP or DOWN from their height above the TILES (49.80 in vs 35.53 in,
 * GAME.md 3.6). The height comes from the tag's camera-space position and the fixed camera mount,
 * so it needs no odometry: a bad pose cannot fake a TIP. Pure, no allocation.
 */
object HiveTagClassifier {
    /** UP or DOWN when [heightIn] is within [toleranceIn] of that state's height, else UNKNOWN (mid-tip or junk). */
    fun classify(heightIn: Double, toleranceIn: Double): TagState = when {
        !heightIn.isFinite() -> TagState.UNKNOWN
        abs(heightIn - FieldMap.TAG_Z_UP) <= toleranceIn -> TagState.UP
        abs(heightIn - FieldMap.TAG_Z_DOWN) <= toleranceIn -> TagState.DOWN
        else -> TagState.UNKNOWN
    }

    /**
     * Confidence in [0, 1] of one sighting: 1 at the reference height falling to 0 at the
     * tolerance edge, scaled down linearly from full at half of [maxRangeIn] to 0 at [maxRangeIn]
     * (far tags have noisier poses). 0 for UNKNOWN or non-finite input.
     */
    fun confidence(heightIn: Double, rangeIn: Double, toleranceIn: Double, maxRangeIn: Double): Double {
        if (!heightIn.isFinite() || !rangeIn.isFinite() || toleranceIn <= 0.0 || maxRangeIn <= 0.0) return 0.0
        val dz = minOf(abs(heightIn - FieldMap.TAG_Z_UP), abs(heightIn - FieldMap.TAG_Z_DOWN))
        val margin = (1.0 - dz / toleranceIn).coerceIn(0.0, 1.0)
        val rangeFactor = ((maxRangeIn - rangeIn) / (maxRangeIn / 2.0)).coerceIn(0.0, 1.0)
        return margin * rangeFactor
    }

    /**
     * True when every HIVE tag in the frame (both alliances, IDs 30 to 45) reads UP. The Limelight
     * field map holds UP poses only, so one visible DOWN or mid-tip tag corrupts the MegaTag1
     * botpose by about 14 in of height and 60 deg of tilt. Tags outside 30 to 45 are ignored (they
     * are not in the map). False for a frame with no HIVE tag.
     */
    fun allMappedTagsUp(ids: IntArray, heightsIn: DoubleArray, n: Int, toleranceIn: Double): Boolean {
        var seen = 0
        for (i in 0 until n) {
            if (FieldMap.tag(ids[i]) == null) continue
            if (classify(heightsIn[i], toleranceIn) != TagState.UP) return false
            seen++
        }
        return seen > 0
    }
}

/**
 * Debounces per-frame tag sightings into [HiveTracker] votes.
 *
 * Per frame and per CELL of our HIVE: the median height of that CELL's visible tags is classified;
 * its confidence is the median sighting's [HiveTagClassifier.confidence] times the fraction of
 * that CELL's tags that agree. One frame gives at most one vote per CELL (four tags on one sticker
 * are not four independent votes). A CELL votes only after the same state held for
 * [Config.minFrames] distinct frames spanning at least [Config.minSpanSec], with no gap over
 * [Config.maxGapSec]; then one vote per frame goes to [HiveTracker.onTagObservation], which adds
 * its own window and supermajority. Manual toggles stay in the tracker and win as before.
 *
 * Call [onFrame] only for a NEW camera result (never twice for the same frame). Pure and clock-free.
 */
class HiveVoteFilter @JvmOverloads constructor(
    val alliance: Alliance,
    @JvmField val config: Config = Config(),
) {
    class Config {
        @JvmField var heightToleranceIn = 4.0
        @JvmField var maxRangeIn = 120.0
        @JvmField var minConfidence = 0.3
        @JvmField var minFrames = 3
        @JvmField var minSpanSec = 0.15
        @JvmField var maxGapSec = 0.3
    }

    private class Streak {
        var state = TagState.UNKNOWN
        var frames = 0
        var startSec = Double.NaN
        var lastSec = Double.NaN
        var confidence = 0.0
        var heightIn = Double.NaN

        fun clear() {
            state = TagState.UNKNOWN
            frames = 0
            startSec = Double.NaN
            lastSec = Double.NaN
            confidence = 0.0
        }
    }

    private val streaks = arrayOf(Streak(), Streak()) // indexed by CellRole.ordinal
    private val scratchZ = DoubleArray(MAX_PER_CELL)
    private val scratchR = DoubleArray(MAX_PER_CELL)
    private val scratchId = IntArray(MAX_PER_CELL)

    /** Votes sent to the tracker since [reset]. */
    var votesSent: Int = 0
        private set

    /** Latest debounced state of [role]'s CELL (UNKNOWN until a streak forms). */
    fun state(role: CellRole): TagState = streaks[role.ordinal].let { if (it.frames > 0) it.state else TagState.UNKNOWN }

    fun confidence(role: CellRole): Double = streaks[role.ordinal].confidence

    fun heightIn(role: CellRole): Double = streaks[role.ordinal].heightIn

    fun reset() {
        for (s in streaks) {
            s.clear()
            s.heightIn = Double.NaN
        }
        votesSent = 0
    }

    /**
     * One new camera frame: [n] sightings with tag [ids], heights above the TILES [heightsIn] and
     * camera ranges [rangesIn]. Feeds [tracker] (may be null for tests) and returns the votes sent.
     */
    fun onFrame(ids: IntArray, heightsIn: DoubleArray, rangesIn: DoubleArray, n: Int, nowSec: Double, tracker: HiveTracker?): Int {
        if (!nowSec.isFinite()) return 0
        var sent = 0
        for (role in ROLES) {
            val s = streaks[role.ordinal]
            var m = 0
            for (i in 0 until n) {
                if (m >= MAX_PER_CELL) break
                val tag = FieldMap.tag(ids[i]) ?: continue
                if (tag.alliance != alliance || tag.role != role) continue
                if (!heightsIn[i].isFinite()) continue
                scratchZ[m] = heightsIn[i]
                scratchR[m] = rangesIn[i]
                scratchId[m] = ids[i]
                m++
            }
            if (m == 0) {
                if (!s.lastSec.isNaN() && nowSec - s.lastSec > config.maxGapSec) s.clear()
                continue
            }
            val mid = medianIndex(m)
            val z = scratchZ[mid]
            val state = HiveTagClassifier.classify(z, config.heightToleranceIn)
            var agree = 0
            for (i in 0 until m) if (HiveTagClassifier.classify(scratchZ[i], config.heightToleranceIn) == state) agree++
            val conf = HiveTagClassifier.confidence(z, scratchR[mid], config.heightToleranceIn, config.maxRangeIn) *
                agree / m
            s.heightIn = z
            if (state == TagState.UNKNOWN || conf < config.minConfidence) {
                s.clear()
                s.confidence = conf
                continue
            }
            if (s.frames > 0 && s.state == state && nowSec <= s.lastSec) continue // same frame twice: no new evidence
            if (s.frames > 0 && s.state == state && nowSec - s.lastSec <= config.maxGapSec) {
                s.frames++
            } else {
                s.state = state
                s.frames = 1
                s.startSec = nowSec
            }
            s.lastSec = nowSec
            s.confidence = conf
            if (s.frames >= config.minFrames && nowSec - s.startSec >= config.minSpanSec) {
                if (tracker == null || tracker.onTagObservation(scratchId[mid], z, nowSec)) sent++
            }
        }
        votesSent += sent
        return sent
    }

    /** Sorts the first [m] scratch entries by height (insertion sort, m <= 4) and returns the median index. */
    private fun medianIndex(m: Int): Int {
        for (i in 1 until m) {
            val z = scratchZ[i]
            val r = scratchR[i]
            val id = scratchId[i]
            var j = i - 1
            while (j >= 0 && scratchZ[j] > z) {
                scratchZ[j + 1] = scratchZ[j]
                scratchR[j + 1] = scratchR[j]
                scratchId[j + 1] = scratchId[j]
                j--
            }
            scratchZ[j + 1] = z
            scratchR[j + 1] = r
            scratchId[j + 1] = id
        }
        return (m - 1) / 2
    }

    private companion object {
        const val MAX_PER_CELL = 8
        val ROLES = CellRole.entries.toTypedArray()
    }
}

/**
 * One-shot "our HIVE just TIPPED" detector: true once when [HiveTracker.flips] goes up and the
 * flip came from vision. Manual toggles and shot counting never fire it (the driver already knows,
 * or nobody saw it). [rebase] after [HiveTracker.reset] or [HiveTracker.restore].
 */
class HiveTipDetector {
    private var baseline = -1

    fun rebase(tracker: HiveTracker) {
        baseline = tracker.flips
    }

    fun update(tracker: HiveTracker): Boolean {
        val flips = tracker.flips
        if (baseline < 0) {
            baseline = flips
            return false
        }
        val fired = flips > baseline && tracker.source == HiveTracker.Source.VISION
        baseline = flips
        return fired
    }
}
