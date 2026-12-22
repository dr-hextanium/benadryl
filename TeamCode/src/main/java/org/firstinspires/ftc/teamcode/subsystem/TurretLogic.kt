package org.firstinspires.ftc.teamcode.subsystem

import kotlin.math.abs
import kotlin.math.exp

/**
 * Turret angle to servo position mapping, and the soft limits.
 *
 * Geometry (docs/CAD.md, Turret): two ganged Axon Minis drive 80T gears into a 20T pinion, whose
 * shaft carries a 33T gear on the 115T ring: turret angle = (80/20)(33/115) x servo angle =
 * [CAD_RATIO] x servo angle.
 *
 * Conventions: turret angle in degrees relative to the robot, 0 = facing robot forward, positive
 * counter-clockwise seen from above (same sense as Pedro heading). Servo position p in [0, 1]
 * sweeps [servoRangeDeg] of servo travel; [centerPosition] is the position at turret 0.
 * [inverted] flips which way increasing position turns the turret.
 *
 * Travel (owner, Dec 21): the Axons are programmed for 355 deg, and only the middle
 * [usableServoDeg] (350) is commanded so the servo never drives into its own ends. That is
 * positions [margin, 1 - margin] with margin = (range - usable) / (2 * range), about +/-200.9
 * turret degrees around a centered [centerPosition]. No cable-wrap limit for now, so the soft
 * limits default wide open (+/-[OPEN_SOFT_LIMIT_DEG]) and only bind once someone tunes them.
 *
 * Pure and allocation-free; fields are plain vars so the subsystem can refresh them from config
 * each loop.
 */
class TurretMapping(
    @JvmField var ratio: Double = CAD_RATIO,
    @JvmField var servoRangeDeg: Double = 355.0,
    @JvmField var centerPosition: Double = 0.5,
    @JvmField var inverted: Boolean = false,
    @JvmField var softMinDeg: Double = -OPEN_SOFT_LIMIT_DEG,
    @JvmField var softMaxDeg: Double = OPEN_SOFT_LIMIT_DEG,
    @JvmField var usableServoDeg: Double = 350.0,
) {
    private val sign: Double get() = if (inverted) -1.0 else 1.0

    /** Turret degrees per unit of servo position. */
    val degPerPosition: Double get() = ratio * servoRangeDeg

    fun positionFor(turretDeg: Double): Double = centerPosition + sign * turretDeg / degPerPosition

    fun turretDegFor(position: Double): Double = sign * (position - centerPosition) * degPerPosition

    /** Position kept clear of each servo end: half the unused part of the programmed range. */
    val endMargin: Double
        get() {
            if (!(servoRangeDeg > 0.0) || !usableServoDeg.isFinite()) return 0.0
            val usable = usableServoDeg.coerceIn(0.0, servoRangeDeg)
            return (servoRangeDeg - usable) / (2.0 * servoRangeDeg)
        }

    /** Lowest commandable turret angle: soft limit and usable servo travel, whichever is tighter. */
    val minDeg: Double
        get() {
            val m = endMargin
            return maxOf(minOf(softMinDeg, softMaxDeg), minOf(turretDegFor(m), turretDegFor(1.0 - m)))
        }

    /** Highest commandable turret angle. */
    val maxDeg: Double
        get() {
            val m = endMargin
            return minOf(maxOf(softMinDeg, softMaxDeg), maxOf(turretDegFor(m), turretDegFor(1.0 - m)))
        }

    /** True if some equivalent of [turretDeg] (k * 360) is commandable. */
    fun reachable(turretDeg: Double): Boolean {
        if (!turretDeg.isFinite()) return false
        val lo = minDeg
        val hi = maxDeg
        val base = wrap180(turretDeg)
        for (k in -2..2) {
            val a = base + 360.0 * k
            if (a in lo..hi) return true
        }
        return false
    }

    /** Clamp to the commandable range. NaN stays NaN so the caller can reject it. */
    fun clamp(turretDeg: Double): Double = if (turretDeg.isNaN()) turretDeg else turretDeg.coerceIn(minDeg, maxDeg)

    /**
     * Best commandable angle for a desired robot-relative direction. Tries every equivalent angle
     * (desired + k*360) inside the limits and picks the one closest to [currentDeg], so the turret
     * never unwinds the long way when a shorter equivalent exists. If none is reachable (target
     * behind the robot, in the dead zone), holds the limit nearest to the target direction.
     */
    fun resolve(desiredDeg: Double, currentDeg: Double): Double {
        if (!desiredDeg.isFinite()) return clamp(currentDeg)
        val lo = minDeg
        val hi = maxDeg
        if (lo > hi) return clamp(currentDeg)
        val base = wrap180(desiredDeg)
        var best = Double.NaN
        var bestDist = Double.POSITIVE_INFINITY
        for (k in -2..2) {
            val candidate = base + 360.0 * k
            if (candidate < lo || candidate > hi) continue
            val dist = abs(candidate - currentDeg)
            if (dist < bestDist) {
                best = candidate
                bestDist = dist
            }
        }
        if (!best.isNaN()) return best
        val toLo = abs(wrap180(base - lo))
        val toHi = abs(wrap180(base - hi))
        return if (toLo <= toHi) lo else hi
    }

    companion object {
        const val CAD_RATIO = (80.0 / 20.0) * (33.0 / 115.0)

        /** Default soft limit: wider than the servo can reach, so servo travel governs. */
        const val OPEN_SOFT_LIMIT_DEG = 720.0

        /** Wrap to (-180, 180]. */
        fun wrap180(deg: Double): Double {
            var d = deg % 360.0
            if (d <= -180.0) d += 360.0
            if (d > 180.0) d -= 360.0
            return d
        }
    }
}

/** Turret control mode, in fallback order. */
enum class TurretMode { AIM, FIXED, MANUAL }

/** Why the turret stopped trusting its analog feedback. [NONE] = trusted. */
enum class TurretFeedbackFault { NONE, NO_DEVICE, NOT_FINITE, STUCK_AT_RAIL, FROZEN, IMPLAUSIBLE }

/** Likely cause of an IMPLAUSIBLE verdict, for the driver station. Constant strings, no allocation. */
enum class TurretFeedbackHint(val message: String) {
    NONE(""),
    /** The reading is the mirror image of the command: wrong inversion or the mirrored servo's wire. */
    MIRRORED("reading is mirrored: flip turret.analogInverted, or the feedback wire is on the other (mirrored) servo"),
    /** Never agreed with a settled command, not mirrored. */
    MISMATCH("reading never matched the command: check turret.analogZeroServoDeg (Encoder Zeroer), turret.ratio and the feedback wire"),
    /** Tracked, then stayed short after every jam retry. */
    REPEATED_JAMS("reading stayed off the command after every jam retry: obstruction or zero drift (turret.analogZeroServoDeg)"),
}

/**
 * Open-loop model of where the turret physically is: the servos follow the command with a
 * first-order lag ([lagMs]) and at most [maxSpeedDegPerSec]. Pure and allocation-free.
 */
class TurretEstimator {
    var estimateDeg: Double = 0.0
        private set

    fun reset(deg: Double) {
        estimateDeg = deg
    }

    fun step(commandDeg: Double, dtSec: Double, maxSpeedDegPerSec: Double, lagMs: Double) {
        if (!commandDeg.isFinite() || !(dtSec > 0.0)) return
        if (!estimateDeg.isFinite()) {
            estimateDeg = commandDeg
            return
        }
        val error = commandDeg - estimateDeg
        val lagSec = lagMs / 1000.0
        var move = if (lagSec > 0.0) error * (1.0 - exp(-dtSec / lagSec)) else error
        if (maxSpeedDegPerSec > 0.0) {
            val maxStep = maxSpeedDegPerSec * dtSec
            move = move.coerceIn(-maxStep, maxStep)
        }
        estimateDeg += move
    }
}

/**
 * Health of the Axon analog feedback, and turret jam detection from it. Pure and allocation-free.
 *
 * The owner assumes the feedback wire is connected, so the Turret trusts it by default and falls
 * back to the open-loop estimate (signals FALLBACK_ENGAGED once) the first time any check fails.
 * A rejection latches until [reset]. Each check must hold for its own time window first:
 * - [TurretFeedbackFault.NO_DEVICE]: no analog input in the configuration ([markNoDevice]).
 * - [TurretFeedbackFault.NOT_FINITE]: NaN or infinite voltage or angle.
 * - [TurretFeedbackFault.STUCK_AT_RAIL]: voltage within [Params.railMarginV] of 0 V or of
 *   [Params.maxVoltage] while the command predicts a voltage well away from that end (a healthy
 *   reading near a servo end legitimately sits close to a rail).
 * - [TurretFeedbackFault.FROZEN] (only before the reading has ever agreed): the command moved
 *   more than [Params.frozenMoveDeg] while the voltage stayed within [Params.frozenEpsV].
 * - [TurretFeedbackFault.IMPLAUSIBLE]: the turret is settled, but the reading has never agreed
 *   with the command within [Params.toleranceDeg] (wrong zero, wrong wire, wrong scale, wrong
 *   inversion); or it agreed once, not yet tracked, and now reads the command's mirror image (the
 *   `mirrored` argument of [update]: wrong inversion, or the wire on the mirrored servo); or [Params.maxJams]
 *   jams in a row never got back within tolerance (a steady offset, not a real obstruction). Better to feed open loop than to block
 *   shooting forever: [Params.toleranceDeg] is also the Turret's aim-ready tolerance, so no
 *   offset can leave the turret never ready and never rejected. [hint] names the likely cause.
 *
 * Settled: the command stayed within [Params.settledToleranceDeg] of one angle for
 * [Params.settleMs] AND the open-loop (lag-modeled) estimate is within that tolerance of it. A
 * moving command (a swing, or AIM while the robot turns) is never judged, so a servo that lags
 * the command is not a jam.
 *
 * Tracked: the reading agreed with settled commands at least [Params.trackMinDeg] apart. Only a
 * confidence flag: with the wrong analog inversion (or the feedback wire on the mirrored servo)
 * the reading is the command's mirror image and agrees at exactly one angle, usually center, so
 * the mirror check, not tracking, separates that from an obstruction.
 *
 * Jam: once the reading has agreed with a settled command at least once, a settled turret that
 * reads more than [Params.toleranceDeg] away (and not the mirror image) for [Params.jamMs] is
 * blocked. Disagreement before any agreement is IMPLAUSIBLE. [jammed] then holds for
 * [Params.jamHoldMs] so the Turret stops pushing (it holds the measured angle), then clears and the
 * Turret retries; a turret still blocked jams again, up to [Params.maxJams].
 */
class TurretFeedbackMonitor {
    class Params {
        @JvmField var maxVoltage = 3.3
        @JvmField var railMarginV = 0.03
        /** A rail reading only counts when the expected voltage is at least this far from that rail. */
        @JvmField var railExpectMarginV = 0.3
        @JvmField var invalidMs = 250.0
        @JvmField var frozenEpsV = 0.002
        @JvmField var frozenMoveDeg = 10.0
        @JvmField var frozenMs = 400.0
        @JvmField var mismatchMs = 500.0
        /** Open-loop estimate within this of the command = arrived; also the stationary band. */
        @JvmField var settledToleranceDeg = 2.0
        /** The command must stay inside the stationary band this long before arrival is judged. */
        @JvmField var settleMs = 300.0
        /** Agreement at two settled commands this far apart before the reading counts as tracking. */
        @JvmField var trackMinDeg = 30.0
        /** Reading within this of a settled command = on target (tracking, aim-ready, no jam). */
        @JvmField var toleranceDeg = 5.0
        @JvmField var jamMs = 300.0
        @JvmField var jamHoldMs = 750.0
        /** Jams in a row without getting back within tolerance before the feedback is rejected. */
        @JvmField var maxJams = 3
    }

    @JvmField val params = Params()

    var fault: TurretFeedbackFault = TurretFeedbackFault.NONE
        private set

    /** Likely cause once [fault] is IMPLAUSIBLE ([TurretFeedbackHint.MISMATCH] or REPEATED_JAMS; the Turret may refine it). */
    var hint: TurretFeedbackHint = TurretFeedbackHint.NONE

    val rejected: Boolean get() = fault != TurretFeedbackFault.NONE

    /** The reading agreed with settled commands [Params.trackMinDeg] apart since [reset]. */
    var tracked: Boolean = false
        private set

    var jammed: Boolean = false
        private set

    /** The command has been stationary and the estimate arrived (judging is on) this loop. */
    var settled: Boolean = false
        private set

    /** Jams since the reading was last within tolerance of a settled command. */
    var jamCount: Int = 0
        private set

    private var invalidSinceSec = Double.NaN
    private var railSinceSec = Double.NaN
    private var mismatchSinceSec = Double.NaN
    private var jamSinceSec = Double.NaN
    private var jamUntilSec = Double.NaN
    private var anchorVolts = Double.NaN
    private var anchorCommandDeg = Double.NaN
    private var anchorSec = Double.NaN
    private var stillAnchorDeg = Double.NaN
    private var stillSinceSec = Double.NaN
    private var agreedAtDeg = Double.NaN

    fun reset() {
        fault = TurretFeedbackFault.NONE
        hint = TurretFeedbackHint.NONE
        tracked = false
        jammed = false
        settled = false
        jamCount = 0
        agreedAtDeg = Double.NaN
        clearTimers()
        jamUntilSec = Double.NaN
    }

    fun markNoDevice() {
        fault = TurretFeedbackFault.NO_DEVICE
        jammed = false
    }

    /** Forget partial windows (servos limp, robot not started): nothing is commanded. */
    fun pause() {
        clearTimers()
        jammed = false
        settled = false
        jamUntilSec = Double.NaN
    }

    /**
     * One loop. [volts] raw reading, [expectedVolts] what the command predicts, [measuredDeg] the
     * reading in turret degrees, [commandDeg] the command, [estimateDeg] the open-loop estimate,
     * [mirrored] the reading is the command's mirror image ([looksMirrored]).
     */
    fun update(
        nowSec: Double,
        volts: Double,
        expectedVolts: Double,
        measuredDeg: Double,
        commandDeg: Double,
        estimateDeg: Double,
        mirrored: Boolean = false,
    ) {
        if (rejected) return
        val p = params

        // Stationary command: inside a small band around an anchor, re-anchored when it leaves.
        if (stillAnchorDeg.isNaN() || !(abs(commandDeg - stillAnchorDeg) <= p.settledToleranceDeg)) {
            stillAnchorDeg = commandDeg
            stillSinceSec = nowSec
        }

        if (!volts.isFinite() || !measuredDeg.isFinite()) {
            settled = false
            if (invalidSinceSec.isNaN()) invalidSinceSec = nowSec
            if (held(nowSec, invalidSinceSec, p.invalidMs)) reject(TurretFeedbackFault.NOT_FINITE)
            return
        }
        invalidSinceSec = Double.NaN

        val atLow = volts <= p.railMarginV && expectedVolts.isFinite() && expectedVolts >= p.railExpectMarginV
        val atHigh = volts >= p.maxVoltage - p.railMarginV && expectedVolts.isFinite() &&
            expectedVolts <= p.maxVoltage - p.railExpectMarginV
        if (atLow || atHigh) {
            if (railSinceSec.isNaN()) railSinceSec = nowSec
            if (held(nowSec, railSinceSec, p.invalidMs)) {
                reject(TurretFeedbackFault.STUCK_AT_RAIL)
                return
            }
        } else {
            railSinceSec = Double.NaN
        }

        if (jammed) {
            settled = false
            if (nowSec >= jamUntilSec) {
                jammed = false
                jamSinceSec = Double.NaN
                anchor(nowSec, volts, commandDeg)
            }
            return
        }

        if (agreedAtDeg.isNaN()) {
            // Once the reading has agreed with a settled command it is alive: a reading that then
            // stops changing is a blocked turret, the jam path below.
            if (anchorVolts.isNaN() || abs(volts - anchorVolts) > p.frozenEpsV) {
                anchor(nowSec, volts, commandDeg)
            } else if (abs(commandDeg - anchorCommandDeg) > p.frozenMoveDeg && held(nowSec, anchorSec, p.frozenMs)) {
                reject(TurretFeedbackFault.FROZEN)
                return
            }
        }

        settled = held(nowSec, stillSinceSec, p.settleMs) && abs(estimateDeg - commandDeg) <= p.settledToleranceDeg
        val error = abs(measuredDeg - commandDeg)
        if (!settled) {
            mismatchSinceSec = Double.NaN
            jamSinceSec = Double.NaN
            return
        }
        if (error <= p.toleranceDeg) {
            if (!tracked) {
                if (agreedAtDeg.isNaN()) {
                    agreedAtDeg = commandDeg
                } else if (abs(commandDeg - agreedAtDeg) >= p.trackMinDeg) {
                    tracked = true
                }
            }
            jamCount = 0
            mismatchSinceSec = Double.NaN
            jamSinceSec = Double.NaN
            return
        }
        if (agreedAtDeg.isNaN() || (mirrored && !tracked)) {
            // Never agreed: wrong zero, wire, scale or inversion. Agreed once but now the mirror
            // image of the command: wrong inversion or the mirrored servo's wire (agrees at center
            // only). Once tracked at two angles the wire is proven, so a mirror-looking reading is a
            // turret blocked at the mirror angle: a jam.
            jamSinceSec = Double.NaN
            if (mismatchSinceSec.isNaN()) mismatchSinceSec = nowSec
            if (held(nowSec, mismatchSinceSec, p.mismatchMs)) {
                hint = if (mirrored) TurretFeedbackHint.MIRRORED else TurretFeedbackHint.MISMATCH
                reject(TurretFeedbackFault.IMPLAUSIBLE)
            }
            return
        }
        // Agreed at least once and not mirrored: a real obstruction. Hold, block the feed, retry.
        mismatchSinceSec = Double.NaN
        if (jamSinceSec.isNaN()) jamSinceSec = nowSec
        if (held(nowSec, jamSinceSec, p.jamMs)) {
            jamCount++
            if (jamCount >= p.maxJams.coerceAtLeast(1)) {
                hint = TurretFeedbackHint.REPEATED_JAMS
                reject(TurretFeedbackFault.IMPLAUSIBLE)
                return
            }
            jammed = true
            settled = false
            jamUntilSec = nowSec + p.jamHoldMs / 1000.0
        }
    }

    private fun anchor(nowSec: Double, volts: Double, commandDeg: Double) {
        anchorVolts = volts
        anchorCommandDeg = commandDeg
        anchorSec = nowSec
    }

    private fun reject(why: TurretFeedbackFault) {
        fault = why
        jammed = false
        settled = false
    }

    private fun clearTimers() {
        invalidSinceSec = Double.NaN
        railSinceSec = Double.NaN
        mismatchSinceSec = Double.NaN
        jamSinceSec = Double.NaN
        anchorVolts = Double.NaN
        anchorCommandDeg = Double.NaN
        anchorSec = Double.NaN
        stillAnchorDeg = Double.NaN
        stillSinceSec = Double.NaN
    }

    private fun held(nowSec: Double, sinceSec: Double, ms: Double): Boolean =
        !sinceSec.isNaN() && nowSec - sinceSec >= ms / 1000.0

    companion object {
        /**
         * Turret degrees from an Axon reading [encoderDeg] (0..360, after inversion), resolved to the
         * servo-angle equivalent nearest the commanded one so a reading near the servo ends never
         * aliases to the other side. [zeroServoDeg] is the reading at turret 0.
         */
        fun measuredTurretDeg(encoderDeg: Double, zeroServoDeg: Double, ratio: Double, inverted: Boolean, commandDeg: Double): Double {
            val sign = if (inverted) -1.0 else 1.0
            val commandServoDeg = if (commandDeg.isFinite() && ratio != 0.0) sign * commandDeg / ratio else 0.0
            val servoDeg = commandServoDeg + TurretMapping.wrap180(encoderDeg - zeroServoDeg - commandServoDeg)
            return sign * servoDeg * ratio
        }

        /**
         * True if the Axon reading [encoderDeg] (0..360, after the configured inversion) disagrees
         * with [commandDeg] but agrees within [toleranceDeg] once mirrored: about the zero
         * (2 x zero - reading: zeroed with the wrong inversion, or the wire on the other, mirrored
         * servo) or about 0 (360 - reading: analogInverted flipped after zeroing).
         */
        fun looksMirrored(encoderDeg: Double, zeroServoDeg: Double, ratio: Double, inverted: Boolean, commandDeg: Double, toleranceDeg: Double): Boolean {
            if (!encoderDeg.isFinite() || !commandDeg.isFinite()) return false
            val direct = measuredTurretDeg(encoderDeg, zeroServoDeg, ratio, inverted, commandDeg)
            if (abs(direct - commandDeg) <= toleranceDeg) return false
            val aboutZero = measuredTurretDeg(2.0 * zeroServoDeg - encoderDeg, zeroServoDeg, ratio, inverted, commandDeg)
            val aboutOrigin = measuredTurretDeg(360.0 - encoderDeg, zeroServoDeg, ratio, inverted, commandDeg)
            return abs(aboutZero - commandDeg) <= toleranceDeg || abs(aboutOrigin - commandDeg) <= toleranceDeg
        }

        /** Voltage the Axon should report at [commandDeg]: the inverse of [measuredTurretDeg]. */
        fun expectedVolts(commandDeg: Double, zeroServoDeg: Double, ratio: Double, inverted: Boolean, analogInverted: Boolean, maxVoltage: Double): Double {
            if (!commandDeg.isFinite() || ratio == 0.0) return Double.NaN
            val sign = if (inverted) -1.0 else 1.0
            val encoderDeg = zeroServoDeg + sign * commandDeg / ratio
            val raw = if (analogInverted) -encoderDeg else encoderDeg
            val wrapped = ((raw % 360.0) + 360.0) % 360.0
            return wrapped / 360.0 * maxVoltage
        }
    }
}
