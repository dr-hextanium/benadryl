package org.firstinspires.ftc.teamcode.field

import org.firstinspires.ftc.teamcode.core.Alliance
import kotlin.math.abs

/**
 * Which CELL of our HIVE is up, so the turret aims at the right opening.
 *
 * Starts at the constant match-start orientation ([FieldMap.INITIAL_UP], GAME.md 2.3). Inputs, in
 * priority order (manual > vision > counting):
 * - [manualToggle]: driver override on gamepad2. Always wins: vision cannot undo it until vision
 *   itself sees a new change (its verdict moves away from what it reported at the press, which
 *   means a real TIP happened), or [Config.manualLockoutSec] runs out (default: never).
 *   A mis-tap is fixed by tapping again.
 * - [onTagObservation]: Limelight tag id plus measured tag height. Our own tags only. A tag at
 *   UP height votes "its CELL is up", at DOWN height votes "the other CELL is up". Heights between
 *   (HIVE mid-tip) or off the table are rejected. A verdict needs [Config.minVotes] votes in the
 *   last [Config.voteWindowSec] with at least [Config.supermajority] agreement.
 * - [onShotLanded]: counts POLLEN into the up CELL. Never flips the state on its own (unless
 *   [Config.countMayFlip]); reaching the threshold only raises [tipSuspected], drops confidence,
 *   and lowers the votes vision needs to confirm. A count flip waits while vision is looking at
 *   our HIVE ([onVisionLook]): a TIP in progress shows mid heights, so vision will settle it. That
 *   wait ends after [Config.visionLookMaxBlockSec] more, so vision that looks but never decides
 *   cannot block the flip forever.
 * - [Config.retargetOnVisionDenial] (AUTO): vision still sees the up CELL up [Config.tipSettleSec]
 *   after the last counted shot. The TIP failed: the count is cleared ([tipDenials] goes up), so
 *   no count flip happens and the next shooting step fires at the same CELL again. Only votes
 *   stamped after the settle time count toward a denial, so the UP sightings of a slow TIP
 *   (before it starts to move) never deny it.
 *
 * Pure and clock-free: every call takes the current time in seconds. Wiring to gamepad2 and the
 * Limelight belongs in the opmode or subsystem layer.
 */
class HiveTracker @JvmOverloads constructor(
    val alliance: Alliance,
    @JvmField val config: Config = Config(),
) {
    class Config {
        /** Accept a tag height within this of [FieldMap.TAG_Z_UP] or [FieldMap.TAG_Z_DOWN]. */
        @JvmField var heightToleranceIn = 4.0
        @JvmField var voteWindowSec = 0.75
        @JvmField var minVotes = 6
        /** Votes needed while [tipSuspected]. */
        @JvmField var minVotesWhenSuspected = 3
        @JvmField var supermajority = 0.8
        /** A vision verdict older than this no longer counts as confirmation. */
        @JvmField var visionFreshSec = 1.5
        /** Shots that tip the starting CELL (3 NECTAR preloaded). */
        @JvmField var firstTipShots = 3
        /** Shots that tip an empty CELL. */
        @JvmField var tipShots = 8
        /** If true, a shot count past threshold flips the state when vision is stale for [countFlipDelaySec]. */
        @JvmField var countMayFlip = false
        @JvmField var countFlipDelaySec = 3.0
        /** A count flip waits for a looking vision at most this long past [countFlipDelaySec]. */
        @JvmField var visionLookMaxBlockSec = 3.0
        @JvmField var manualLockoutSec = Double.POSITIVE_INFINITY
        /** AUTO: a fresh "still up" verdict after [tipSettleSec] past the last shot clears the count (re-target). */
        @JvmField var retargetOnVisionDenial = false
        /**
         * Seconds after the last counted shot before "still up" means the TIP failed (ball flight
         * plus a slow TIP start). Only votes stamped after it count toward the denial.
         */
        @JvmField var tipSettleSec = 1.8
    }

    enum class Source { INITIAL, VISION, MANUAL, COUNT }

    enum class Confidence { LOW, MEDIUM, HIGH }

    var upRole: CellRole = FieldMap.INITIAL_UP
        private set
    var source: Source = Source.INITIAL
        private set

    /** Vision and the driver disagree; the driver's choice is in effect. */
    var conflict: Boolean = false
        private set

    /** Enough shots landed that a TIP is expected but not seen yet. */
    val tipSuspected: Boolean get() = shotsInCell >= shotThreshold

    var shotsInCell: Int = 0
        private set

    /** Flips of the tracked state since reset (any source). */
    var flips: Int = 0
        private set

    /** TIPs vision saw fail (still up after the settle time) since reset. */
    var tipDenials: Int = 0
        private set

    /** Latest vision verdict, or null if none yet. */
    var visionVerdict: CellRole? = null
        private set
    private var visionVerdictSec = Double.NEGATIVE_INFINITY

    private var manualLock = false
    private var manualAtSec = 0.0
    private var visionAtManual: CellRole? = null
    private var suspectedSinceSec = Double.NaN
    private var lastShotSec = Double.NaN
    private var visionLookSec = Double.NEGATIVE_INFINITY

    private val voteTimes = DoubleArray(VOTE_CAPACITY)
    private val voteUp = BooleanArray(VOTE_CAPACITY) // true = START_UP is up
    private var voteHead = 0
    private var voteCount = 0

    val upCell: CellOpening get() = FieldMap.cellOpening(alliance, upRole)

    val shotThreshold: Int get() = if (flips == 0 && upRole == FieldMap.INITIAL_UP) config.firstTipShots else config.tipShots

    fun confidence(nowSec: Double): Confidence = when {
        conflict -> Confidence.LOW
        isVisionFresh(nowSec) && visionVerdict == upRole -> Confidence.HIGH
        source == Source.MANUAL -> Confidence.HIGH
        source == Source.COUNT || tipSuspected -> Confidence.LOW
        else -> Confidence.MEDIUM
    }

    fun isVisionFresh(nowSec: Double): Boolean = nowSec - visionVerdictSec <= config.visionFreshSec

    /** True while vision looked at our HIVE within [Config.visionFreshSec], whatever heights it read. */
    fun isVisionLooking(nowSec: Double): Boolean = nowSec - visionLookSec <= config.visionFreshSec

    /**
     * The camera is working and has at least one of our HIVE tags in this frame (any height, also
     * mid-TIP). Blocks the count flip while it lasts.
     */
    fun onVisionLook(nowSec: Double) {
        if (nowSec.isFinite()) visionLookSec = nowSec
    }

    /** Back to the match-start state. Call at auto init, not at teleop init (the HIVE state carries over). */
    fun reset() {
        upRole = FieldMap.INITIAL_UP
        source = Source.INITIAL
        conflict = false
        shotsInCell = 0
        flips = 0
        visionVerdict = null
        visionVerdictSec = Double.NEGATIVE_INFINITY
        manualLock = false
        voteCount = 0
        voteHead = 0
        suspectedSinceSec = Double.NaN
        lastShotSec = Double.NaN
        visionLookSec = Double.NEGATIVE_INFINITY
        tipDenials = 0
    }

    /**
     * Seed the state carried over from auto (the opmode layer stores [upRole] and [flips] at auto
     * stop). Without this a teleop tracker would aim at the starting CELL after an AUTO TIP.
     */
    fun restore(upRole: CellRole, flips: Int) {
        reset()
        this.upRole = upRole
        this.flips = flips.coerceAtLeast(if (upRole == FieldMap.INITIAL_UP) 0 else 1)
        source = Source.INITIAL
    }

    /** Driver override: flip the believed up CELL. */
    fun manualToggle(nowSec: Double) {
        setState(upRole.other, Source.MANUAL)
        manualLock = true
        manualAtSec = nowSec
        visionAtManual = if (isVisionFresh(nowSec)) visionVerdict else null
        conflict = visionAtManual != null && visionAtManual != upRole
    }

    /**
     * One tag sighting: [id] and its measured height above the TILES in inches. Returns true if the
     * observation was accepted as a vote.
     */
    fun onTagObservation(id: Int, measuredZ: Double, nowSec: Double): Boolean {
        val tag = FieldMap.tag(id) ?: return false
        if (tag.alliance != alliance || !measuredZ.isFinite() || !nowSec.isFinite()) return false
        val tol = config.heightToleranceIn
        val tagCellUp = when {
            abs(measuredZ - FieldMap.TAG_Z_UP) <= tol -> true
            abs(measuredZ - FieldMap.TAG_Z_DOWN) <= tol -> false
            else -> return false
        }
        val upIsStartUp = (tag.role == CellRole.START_UP) == tagCellUp
        voteTimes[voteHead] = nowSec
        voteUp[voteHead] = upIsStartUp
        voteHead = (voteHead + 1) % VOTE_CAPACITY
        if (voteCount < VOTE_CAPACITY) voteCount++
        tallyVotes(nowSec)
        return true
    }

    /** One POLLEN counted into the up CELL (from the shooter's shot counter). */
    fun onShotLanded(nowSec: Double) {
        shotsInCell++
        lastShotSec = nowSec
        if (tipSuspected && suspectedSinceSec.isNaN()) suspectedSinceSec = nowSec
    }

    /** Call every loop: handles the manual lockout timeout and the optional count flip. */
    fun update(nowSec: Double) {
        if (manualLock && nowSec - manualAtSec >= config.manualLockoutSec) {
            manualLock = false
            conflict = false
        }
        val suspectedSec = if (suspectedSinceSec.isNaN()) Double.NaN else nowSec - suspectedSinceSec
        val lookBlocks = isVisionLooking(nowSec) && suspectedSec < config.countFlipDelaySec + config.visionLookMaxBlockSec
        if (config.countMayFlip && tipSuspected && !manualLock && !isVisionFresh(nowSec) && !lookBlocks &&
            suspectedSec >= config.countFlipDelaySec
        ) {
            setState(upRole.other, Source.COUNT)
        }
    }

    private fun tallyVotes(nowSec: Double) {
        var up = 0
        var total = 0
        for (i in 0 until voteCount) {
            if (nowSec - voteTimes[i] > config.voteWindowSec) continue
            total++
            if (voteUp[i]) up++
        }
        val needed = if (tipSuspected) config.minVotesWhenSuspected else config.minVotes
        if (total < needed) return
        val verdict = when {
            up >= config.supermajority * total -> CellRole.START_UP
            total - up >= config.supermajority * total -> CellRole.START_DOWN
            else -> return
        }
        visionVerdict = verdict
        visionVerdictSec = nowSec
        applyVision(verdict)
    }

    private fun applyVision(verdict: CellRole) {
        if (manualLock) {
            when {
                verdict == upRole -> {
                    manualLock = false
                    conflict = false
                }
                visionAtManual != null && verdict != visionAtManual -> {
                    // Vision saw a change after the press: a real TIP. Follow it.
                    manualLock = false
                    conflict = false
                    setState(verdict, Source.VISION)
                }
                else -> conflict = true
            }
            return
        }
        conflict = false
        if (verdict != upRole) {
            setState(verdict, Source.VISION)
        } else {
            if (source == Source.COUNT) source = Source.VISION
            if (config.retargetOnVisionDenial && tipSuspected && settledVotesSay(verdict)) {
                // Still up well after the last shot: the TIP failed. Clear the count so nothing flips
                // on it and the next shooting step targets this CELL again.
                tipDenials++
                shotsInCell = 0
                suspectedSinceSec = Double.NaN
            } else if (!suspectedSinceSec.isNaN()) {
                // Vision says no TIP yet: restart the count-flip delay from now.
                suspectedSinceSec = visionVerdictSec
            }
        }
    }

    /**
     * True if the votes stamped at least [Config.tipSettleSec] after the last shot alone make a
     * [verdict] (enough of them, with the supermajority). Votes from before then may show a slow
     * TIP that has not started to move yet.
     */
    private fun settledVotesSay(verdict: CellRole): Boolean {
        val from = if (lastShotSec.isNaN()) Double.NEGATIVE_INFINITY else lastShotSec + config.tipSettleSec
        val wantUp = verdict == CellRole.START_UP
        var agree = 0
        var total = 0
        for (i in 0 until voteCount) {
            val t = voteTimes[i]
            if (t < from || visionVerdictSec - t > config.voteWindowSec) continue
            total++
            if (voteUp[i] == wantUp) agree++
        }
        val needed = if (tipSuspected) config.minVotesWhenSuspected else config.minVotes
        return total >= needed && agree >= config.supermajority * total
    }

    private fun setState(role: CellRole, newSource: Source) {
        if (role != upRole) {
            upRole = role
            flips++
            shotsInCell = 0
            suspectedSinceSec = Double.NaN
        }
        source = newSource
    }

    private companion object {
        const val VOTE_CAPACITY = 32
    }
}
