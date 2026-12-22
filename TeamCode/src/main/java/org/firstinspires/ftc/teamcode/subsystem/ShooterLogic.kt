package org.firstinspires.ftc.teamcode.subsystem

import kotlin.math.abs
import kotlin.math.max
import kotlin.math.sign

/**
 * Flywheel unit conversions. Two goBILDA 6000 rpm bare motors (28 counts per motor revolution)
 * drive the flywheel shaft through 20T:30T, so the flywheel turns at 2/3 of motor speed and one
 * flywheel revolution is 42 encoder counts (docs/CAD.md, Shooter).
 */
object FlywheelMath {
    const val COUNTS_PER_MOTOR_REV = 28.0
    const val MOTOR_TO_FLYWHEEL = 20.0 / 30.0
    const val MOTOR_FREE_RPM = 6000.0
    const val MAX_FLYWHEEL_RPM = MOTOR_FREE_RPM * MOTOR_TO_FLYWHEEL
    const val COUNTS_PER_FLYWHEEL_REV = COUNTS_PER_MOTOR_REV / MOTOR_TO_FLYWHEEL

    fun rpmFromTicksPerSec(ticksPerSec: Double): Double = ticksPerSec * 60.0 / COUNTS_PER_FLYWHEEL_REV

    fun ticksPerSecFromRpm(rpm: Double): Double = rpm * COUNTS_PER_FLYWHEEL_REV / 60.0
}

/**
 * Feedforward-first flywheel law, single direction (never drives the wheel backwards):
 * `power = kS + kV*setpoint + kA*setpointAccel + kP*(setpoint - measured)`, clamped to [0, 1].
 * All speeds in flywheel RPM. A zero setpoint commands exactly 0 (coast).
 */
object FlywheelLaw {
    fun power(
        setpointRpm: Double,
        setpointAccelRpmPerSec: Double,
        measuredRpm: Double,
        kS: Double,
        kV: Double,
        kA: Double,
        kP: Double,
    ): Double {
        if (!(setpointRpm > 0.0)) return 0.0
        val feedback = if (measuredRpm.isFinite()) kP * (setpointRpm - measuredRpm) else 0.0
        val out = kS * sign(setpointRpm) + kV * setpointRpm + kA * setpointAccelRpmPerSec + feedback
        return if (out.isFinite()) out.coerceIn(0.0, 1.0) else 0.0
    }
}

/**
 * Moves a setpoint toward a goal at a bounded rate and reports the implied acceleration (for kA).
 * A non-positive [rate] means step changes (acceleration reported as 0).
 */
class SlewLimiter(var rate: Double = 0.0) {
    var value: Double = 0.0
        private set
    var lastRate: Double = 0.0
        private set

    fun reset(to: Double) {
        value = to
        lastRate = 0.0
    }

    fun step(goal: Double, dtSec: Double): Double {
        if (!goal.isFinite()) return value
        val previous = value
        value = if (rate <= 0.0 || dtSec <= 0.0) {
            if (rate <= 0.0) goal else value
        } else {
            val maxStep = rate * dtSec
            previous + (goal - previous).coerceIn(-maxStep, maxStep)
        }
        lastRate = if (rate > 0.0 && dtSec > 0.0) (value - previous) / dtSec else 0.0
        return value
    }
}

/**
 * "At speed" gate with hysteresis. Becomes ready once the measured speed has stayed within
 * [toleranceRpm] of the FINAL target (never a ramped setpoint) for [holdSec] without a break;
 * stays ready while within the wider [exitToleranceRpm], so one noisy sample does not close the
 * feed gate mid-shot. Keep [exitToleranceRpm] below the shot-dip threshold so a shot still drops
 * readiness. Targets below [minTargetRpm] are never ready.
 */
class ShooterReadiness {
    var isReady: Boolean = false
        private set
    private var inBandSinceSec = Double.NaN

    fun update(
        nowSec: Double,
        targetRpm: Double,
        measuredRpm: Double,
        toleranceRpm: Double,
        holdSec: Double,
        minTargetRpm: Double,
        exitToleranceRpm: Double = toleranceRpm,
    ): Boolean {
        val valid = targetRpm >= minTargetRpm && measuredRpm.isFinite()
        val error = abs(measuredRpm - targetRpm)
        if (isReady && valid && error <= maxOf(exitToleranceRpm, toleranceRpm)) return true
        val inBand = valid && error <= toleranceRpm
        if (!inBand) {
            inBandSinceSec = Double.NaN
            isReady = false
            return false
        }
        if (inBandSinceSec.isNaN()) inBandSinceSec = nowSec
        isReady = nowSec - inBandSinceSec >= holdSec
        return isReady
    }

    fun reset() {
        isReady = false
        inBandSinceSec = Double.NaN
    }
}

/**
 * Counts shots by flywheel speed dip. A dip counts only when the wheel was ready before it
 * (armed), counts once, and re-arms only after the wheel is ready again (hysteresis), so a slow
 * recovery or noise near the threshold never double counts. [minIntervalSec] debounces further.
 *
 * A target change of more than [retargetToleranceRpm] from the target the detector armed at (a
 * NEAR to FAR step, a new table speed) disarms it: the wheel is then below the new target because
 * it has not caught up, not because a ball left. It re-arms once ready at the new target.
 */
class ShotDetector {
    var shotCount: Int = 0
        private set
    var lastShotSec: Double = Double.NEGATIVE_INFINITY
        private set
    private var armed = false
    private var armedTargetRpm = Double.NaN

    /** True on the loop a new shot is detected. */
    fun update(
        nowSec: Double,
        targetRpm: Double,
        measuredRpm: Double,
        ready: Boolean,
        dipRpm: Double,
        minIntervalSec: Double,
        retargetToleranceRpm: Double = Double.POSITIVE_INFINITY,
    ): Boolean {
        if (ready) {
            armed = true
            armedTargetRpm = targetRpm
            return false
        }
        if (armed && abs(targetRpm - armedTargetRpm) > retargetToleranceRpm) armed = false
        if (!armed || !measuredRpm.isFinite() || targetRpm <= 0.0) {
            if (targetRpm <= 0.0) armed = false
            return false
        }
        if (measuredRpm < targetRpm - dipRpm && nowSec - lastShotSec >= minIntervalSec) {
            armed = false
            shotCount++
            lastShotSec = nowSec
            return true
        }
        return false
    }

    fun resetCount() {
        shotCount = 0
    }

    fun reset() {
        armed = false
        armedTargetRpm = Double.NaN
        shotCount = 0
        lastShotSec = Double.NEGATIVE_INFINITY
    }
}

/** Why the shooter cut its own power. */
enum class ShooterFault { NONE, OVERSPEED, OVERCURRENT, JAM, STALL, REVERSED }

/**
 * Shooter cutoffs. A fault latches (power must be 0) until the whole spin request goes to zero,
 * the shot request is released (falling edge of `shotRequested`, so an idle target never keeps a
 * fault latched), or [clear] is called, so a fault can never re-arm itself mid-shot. A STALL also
 * clears on its own `stallClearSec` after it latched (0 = never), so a transient jam retries.
 *
 * - Overspeed: measured above [overspeedRpm] (runaway sign or a broken law).
 * - Jam ([JamParams]): power-relative stall test. Commanded at least [JamParams.minPower], the
 *   encoder ([jamRpm], raw, NaN = unknown counts as slow) below [JamParams.rpm], and a per-motor
 *   current sample at least `stallFraction x commandedPower x stallCurrentAmps` (and at least
 *   [JamParams.minAmps]), held for [JamParams.sec] once [JamParams.blankingSec] of spin-up has
 *   passed. A NaN sample (throttled read skipped) holds the timer; a low sample resets
 *   it. Works in open loop, where a jam and a dead encoder both read 0 rpm: a dead encoder draws
 *   free-spin current (1-2 A), far under the stall line. Auto-clears after
 *   [JamParams.cooldownSec] up to [JamParams.maxRetries] times; only [clear] (gamepad2) or a new
 *   guard refills the retries, a shot release or zero request does not.
 * - Overcurrent (hard cap): a current sample above [overcurrentAmps] for [overcurrentSec],
 *   whatever the speed or power.
 * - Stall: commanded at least [stallMinPower] but measured below [stallRpm] for [stallSec]
 *   (jammed wheel, unplugged motor or dead encoder). A thrown belt shows up here too.
 * - Reversed: commanded at least [stallMinPower] but measured below -[stallRpm] for [stallSec]
 *   (motor direction or encoder sign configured wrong; the feed roller would run backwards).
 * Set any threshold to 0 or less to disable that check; `jam = null` disables the jam test.
 */
class ShooterGuard {
    /** Jam test settings. Any of [stallFraction], [stallCurrentAmps], [sec] <= 0 disables it. */
    class JamParams {
        var stallFraction = 0.0
        var stallCurrentAmps = 0.0
        /** Floor on the current line, so low (idle) power never trips on free-spin current. */
        var minAmps = 0.0
        var sec = 0.0
        /**
         * Spin-up blanking: the test ignores samples this long after power rises through
         * [minPower] or a fault latch drops (retry, release, clear). A dead encoder reads 0 rpm
         * through the whole spin-up surge, so only time tells the surge from a jam.
         */
        var blankingSec = 0.0
        var rpm = 0.0
        var minPower = 0.0
        var cooldownSec = 0.0
        var maxRetries = 0
    }

    var fault: ShooterFault = ShooterFault.NONE
        private set

    /** Jam auto-clears used since the last [clear]. */
    var jamRetriesUsed: Int = 0
        private set
    private var overCurrentSinceSec = Double.NaN
    private var jamSinceSec = Double.NaN
    private var jamBlankSinceSec = Double.NaN
    private var restartJamBlanking = true
    private var lastCommandedPower = 0.0
    private var stallSinceSec = Double.NaN
    private var faultSinceSec = Double.NaN
    private var wasShotRequested = false

    /**
     * [spinRequested]: any nonzero target (shot or idle); the checks run while it is set.
     * [shotRequested]: a shot target; its release clears a latched fault.
     * [jamRpm]: the raw encoder speed for the jam test, even in open loop (NaN = unknown).
     */
    fun update(
        nowSec: Double,
        spinRequested: Boolean,
        commandedPower: Double,
        measuredRpm: Double,
        ampsSample: Double,
        overspeedRpm: Double,
        overcurrentAmps: Double,
        overcurrentSec: Double,
        stallMinPower: Double,
        stallRpm: Double,
        stallSec: Double,
        shotRequested: Boolean = spinRequested,
        stallClearSec: Double = 0.0,
        jamRpm: Double = measuredRpm,
        jam: JamParams? = null,
    ): ShooterFault {
        val shotReleased = wasShotRequested && !shotRequested
        wasShotRequested = shotRequested
        if (jam != null && commandedPower >= jam.minPower && !(lastCommandedPower >= jam.minPower)) restartJamBlanking = true
        lastCommandedPower = commandedPower
        if (!spinRequested || shotReleased) {
            dropLatch()
            if (!spinRequested) return fault
        }
        if (fault == ShooterFault.STALL && stallClearSec > 0.0 && nowSec - faultSinceSec >= stallClearSec) dropLatch()
        if (fault == ShooterFault.JAM && jam != null && jam.cooldownSec > 0.0 && jamRetriesUsed < jam.maxRetries &&
            nowSec - faultSinceSec >= jam.cooldownSec
        ) {
            jamRetriesUsed++
            dropLatch()
        }
        if (fault != ShooterFault.NONE) return fault
        evaluate(
            nowSec, commandedPower, measuredRpm, ampsSample, overspeedRpm, overcurrentAmps, overcurrentSec,
            stallMinPower, stallRpm, stallSec, jamRpm, jam,
        )
        if (fault != ShooterFault.NONE) faultSinceSec = nowSec
        return fault
    }

    private fun evaluate(
        nowSec: Double,
        commandedPower: Double,
        measuredRpm: Double,
        ampsSample: Double,
        overspeedRpm: Double,
        overcurrentAmps: Double,
        overcurrentSec: Double,
        stallMinPower: Double,
        stallRpm: Double,
        stallSec: Double,
        jamRpm: Double,
        jam: JamParams?,
    ) {
        if (overspeedRpm > 0.0 && measuredRpm.isFinite() && abs(measuredRpm) > overspeedRpm) {
            fault = ShooterFault.OVERSPEED
            return
        }

        if (jam != null && jam.stallFraction > 0.0 && jam.stallCurrentAmps > 0.0 && jam.sec > 0.0) {
            if (restartJamBlanking) {
                jamBlankSinceSec = nowSec
                restartJamBlanking = false
            }
            val blanked = jam.blankingSec > 0.0 && nowSec - jamBlankSinceSec < jam.blankingSec
            val armed = !blanked && commandedPower.isFinite() && commandedPower > 0.0 && commandedPower >= jam.minPower &&
                (!jamRpm.isFinite() || abs(jamRpm) < jam.rpm)
            if (!armed) {
                jamSinceSec = Double.NaN
            } else if (ampsSample.isFinite()) {
                if (ampsSample >= max(jam.minAmps, jam.stallFraction * commandedPower * jam.stallCurrentAmps)) {
                    if (jamSinceSec.isNaN()) jamSinceSec = nowSec
                    if (nowSec - jamSinceSec >= jam.sec) {
                        fault = ShooterFault.JAM
                        return
                    }
                } else {
                    jamSinceSec = Double.NaN
                }
            }
        }

        if (overcurrentAmps > 0.0 && ampsSample.isFinite()) {
            if (ampsSample > overcurrentAmps) {
                if (overCurrentSinceSec.isNaN()) overCurrentSinceSec = nowSec
                if (nowSec - overCurrentSinceSec >= overcurrentSec) {
                    fault = ShooterFault.OVERCURRENT
                    return
                }
            } else {
                overCurrentSinceSec = Double.NaN
            }
        }

        val powered = stallSec > 0.0 && commandedPower >= stallMinPower
        val reversed = powered && measuredRpm.isFinite() && measuredRpm <= -stallRpm
        val stalled = powered && (!measuredRpm.isFinite() || abs(measuredRpm) < stallRpm)
        if (stalled || reversed) {
            if (stallSinceSec.isNaN()) stallSinceSec = nowSec
            if (nowSec - stallSinceSec >= stallSec) fault = if (reversed) ShooterFault.REVERSED else ShooterFault.STALL
        } else {
            stallSinceSec = Double.NaN
        }
    }

    /** Drop any fault and refill the jam retries (gamepad2 "clear faults", opmode reset). */
    fun clear() {
        dropLatch()
        jamRetriesUsed = 0
    }

    private fun dropLatch() {
        fault = ShooterFault.NONE
        overCurrentSinceSec = Double.NaN
        jamSinceSec = Double.NaN
        restartJamBlanking = true
        stallSinceSec = Double.NaN
        faultSinceSec = Double.NaN
    }
}

/**
 * Velocity sample sanity: rejects NaN and single-loop jumps larger than [maxJumpRpm] (a dropped
 * bulk packet or a wrapped encoder), holding the last good value. [badStreak] counts consecutive
 * rejections since the last accept or reseed. [deadStreak] counts consecutive rejections and is
 * reset only by an in-band sample (never by a reseed), so the caller can declare the sensor dead
 * and fall back to open loop.
 */
class VelocitySanity {
    var value: Double = 0.0
        private set
    var badStreak: Int = 0
        private set
    var deadStreak: Int = 0
        private set
    private var seeded = false

    fun accept(sample: Double, maxJumpRpm: Double): Double {
        val ok = sample.isFinite() && (!seeded || maxJumpRpm <= 0.0 || abs(sample - value) <= maxJumpRpm)
        if (ok) {
            value = sample
            seeded = true
            badStreak = 0
            deadStreak = 0
        } else {
            badStreak++
            deadStreak++
            // A real step that persists is accepted after a few loops instead of stalling forever.
            if (sample.isFinite() && badStreak >= RESEED_AFTER) {
                value = sample
                badStreak = 0
            }
        }
        return value
    }

    fun reset() {
        value = 0.0
        badStreak = 0
        deadStreak = 0
        seeded = false
    }

    companion object {
        const val RESEED_AFTER = 5
    }
}

/**
 * Encoder unplugged or broken: commanded at least [Params.minPower] (last loop's applied power)
 * while the raw speed stays within [Params.maxRpm] of zero (or NaN) for [Params.deadSec]. Keep
 * `deadSec` shorter than the stall time so the shooter falls back to open loop instead of cutting
 * power on a STALL.
 *
 * A jammed wheel reads 0 rpm too, but draws high current. The verdict waits while the latest
 * current sample (no older than `deadSec`) is at or above the jam current line, so a jam is cut
 * by the guard's jam test ([ShooterGuard.JamParams]) and never classed as a dead sensor. Only the
 * verdict waits, not the frozen timer: a dead encoder in its spin-up surge still falls back as
 * soon as the surge current drops, before the closed-loop stall test fires. No current sample at
 * all (reads off or shed) keeps the rpm-only test.
 *
 * Re-promotion: once dead, a raw speed above [Params.maxRpm] and at least [Params.recoverFraction]
 * of the feedforward speed for the applied power, `(power - kS) / kV`, for [Params.recoverLoops]
 * consecutive loops clears the verdict (the wheel was jammed, not the encoder dead). A dead
 * encoder never reads that, so it stays open loop until [reset].
 */
class DeadSensorDetector {
    class Params {
        var minPower = 0.0
        var maxRpm = 0.0
        var deadSec = 0.0
        /** Jam current line: `max(loadedMinAmps, loadedFraction x power x stallAmps)`. Any <= 0 turns the gate off. */
        var loadedFraction = 0.0
        var stallAmps = 0.0
        var loadedMinAmps = 0.0
        var kS = 0.0
        var kV = 0.0
        /** 0 or less (or [recoverLoops] 0 or less, or kV 0 or less) turns re-promotion off. */
        var recoverFraction = 0.0
        var recoverLoops = 0
    }

    var isDead: Boolean = false
        private set
    private var frozenSinceSec = Double.NaN
    private var lastAmps = Double.NaN
    private var lastAmpsSec = Double.NaN
    private var liveLoops = 0
    private val legacy = Params()

    /** Rpm-only test, no current gate and no re-promotion. */
    fun update(nowSec: Double, power: Double, rawRpm: Double, minPower: Double, maxRpm: Double, deadSec: Double): Boolean {
        legacy.minPower = minPower
        legacy.maxRpm = maxRpm
        legacy.deadSec = deadSec
        return update(nowSec, power, rawRpm, Double.NaN, legacy)
    }

    /** [ampsSample]: the per-motor current sample this loop, NaN when none was taken. */
    fun update(nowSec: Double, power: Double, rawRpm: Double, ampsSample: Double, p: Params): Boolean {
        if (ampsSample.isFinite()) {
            lastAmps = ampsSample
            lastAmpsSec = nowSec
        }
        if (isDead) {
            val live = p.recoverLoops > 0 && p.recoverFraction > 0.0 && p.kV > 0.0 && power >= p.minPower &&
                rawRpm.isFinite() && rawRpm > p.maxRpm && rawRpm >= p.recoverFraction * (power - p.kS) / p.kV
            liveLoops = if (live) liveLoops + 1 else 0
            if (live && liveLoops >= p.recoverLoops) {
                isDead = false
                frozenSinceSec = Double.NaN
                liveLoops = 0
            }
            return isDead
        }
        val frozen = p.deadSec > 0.0 && power >= p.minPower && (!rawRpm.isFinite() || abs(rawRpm) <= p.maxRpm)
        if (!frozen) {
            frozenSinceSec = Double.NaN
            return false
        }
        if (frozenSinceSec.isNaN()) frozenSinceSec = nowSec
        if (nowSec - frozenSinceSec < p.deadSec) return false
        val gateOn = p.loadedFraction > 0.0 && p.stallAmps > 0.0
        val fresh = lastAmpsSec.isFinite() && nowSec - lastAmpsSec <= p.deadSec
        val loaded = gateOn && fresh && lastAmps >= max(p.loadedMinAmps, p.loadedFraction * power * p.stallAmps)
        if (!loaded) {
            isDead = true
            liveLoops = 0
        }
        return isDead
    }

    fun reset() {
        isDead = false
        frozenSinceSec = Double.NaN
        lastAmps = Double.NaN
        lastAmpsSec = Double.NaN
        liveLoops = 0
    }
}

/**
 * Degraded (open-loop) shot power for any target speed. Once the feedforward is tuned
 * ([feedforwardTuned], set by the Flywheel Auto Tune with kS and kV) it is kS + kV x rpm. Until
 * then the tuned law is a placeholder, so it is the line through the two preset (rpm, power)
 * points, followed at most [EXTRAPOLATE_FRACTION] of the preset segment past either preset (a
 * target far outside them never extrapolates to full power). Clamped to [0, 1].
 */
object OpenLoopPower {
    /** How far past the presets, as a share of the segment between them, the untuned line runs. */
    const val EXTRAPOLATE_FRACTION = 0.1

    @JvmOverloads
    fun forTarget(
        targetRpm: Double,
        nearRpm: Double,
        farRpm: Double,
        nearPower: Double,
        farPower: Double,
        kS: Double = Double.NaN,
        kV: Double = Double.NaN,
        feedforwardTuned: Boolean = false,
    ): Double {
        if (!(targetRpm > 0.0)) return 0.0
        val power = if (feedforwardTuned && kV > 0.0 && kV.isFinite() && kS.isFinite()) {
            kS + kV * targetRpm
        } else if (nearRpm.isFinite() && farRpm.isFinite() && abs(farRpm - nearRpm) > 1.0) {
            val t = ((targetRpm - nearRpm) / (farRpm - nearRpm)).coerceIn(-EXTRAPOLATE_FRACTION, 1.0 + EXTRAPOLATE_FRACTION)
            nearPower + (farPower - nearPower) * t
        } else {
            if (abs(targetRpm - farRpm) < abs(targetRpm - nearRpm)) farPower else nearPower
        }
        return if (power.isFinite()) power.coerceIn(0.0, 1.0) else 0.0
    }
}

/**
 * Spin-up timeout measured from the last loss of readiness while a shot is requested (or from the
 * request itself when the wheel was never ready), so a wheel that was ready and then dipped gets
 * the full timeout again.
 */
class SpinUpTimer {
    private var notReadySinceSec = Double.NaN

    fun update(nowSec: Double, shotRequested: Boolean, ready: Boolean, timeoutSec: Double): Boolean {
        if (!shotRequested || ready) {
            notReadySinceSec = Double.NaN
            return false
        }
        if (notReadySinceSec.isNaN()) notReadySinceSec = nowSec
        return nowSec - notReadySinceSec >= timeoutSec
    }

    fun reset() {
        notReadySinceSec = Double.NaN
    }
}

/** Target selection helpers. */
object ShooterTargets {
    /** Idle speed, capped at [lowBatteryIdleRpm] on a low battery (0 or less turns idle off). */
    fun idleRpm(idleRpm: Double, batteryLow: Boolean, lowBatteryIdleRpm: Double): Double {
        if (!batteryLow) return idleRpm
        if (!(lowBatteryIdleRpm > 0.0)) return 0.0
        return minOf(idleRpm, lowBatteryIdleRpm)
    }
}
