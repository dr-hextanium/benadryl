package org.firstinspires.ftc.teamcode.subsystem

import kotlin.math.abs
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
 */
class ShotDetector {
    var shotCount: Int = 0
        private set
    var lastShotSec: Double = Double.NEGATIVE_INFINITY
        private set
    private var armed = false

    /** True on the loop a new shot is detected. */
    fun update(
        nowSec: Double,
        targetRpm: Double,
        measuredRpm: Double,
        ready: Boolean,
        dipRpm: Double,
        minIntervalSec: Double,
    ): Boolean {
        if (ready) {
            armed = true
            return false
        }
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
        shotCount = 0
        lastShotSec = Double.NEGATIVE_INFINITY
    }
}

/** Why the shooter cut its own power. */
enum class ShooterFault { NONE, OVERSPEED, OVERCURRENT, STALL, REVERSED }

/**
 * Shooter cutoffs. A fault latches (power must be 0) until the spin request goes to zero or
 * [clear] is called, so a fault can never re-arm itself mid-shot.
 *
 * - Overspeed: measured above [overspeedRpm] (runaway sign or a broken law).
 * - Overcurrent: a current sample above [overcurrentAmps] for [overcurrentSec].
 * - Stall: commanded at least [stallMinPower] but measured below [stallRpm] for [stallSec]
 *   (jammed wheel, unplugged motor or dead encoder). A thrown belt shows up here too.
 * - Reversed: commanded at least [stallMinPower] but measured below -[stallRpm] for [stallSec]
 *   (motor direction or encoder sign configured wrong; the feed roller would run backwards).
 * Set any threshold to 0 or less to disable that check.
 */
class ShooterGuard {
    var fault: ShooterFault = ShooterFault.NONE
        private set
    private var overCurrentSinceSec = Double.NaN
    private var stallSinceSec = Double.NaN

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
    ): ShooterFault {
        if (!spinRequested) {
            clear()
            return fault
        }
        if (fault != ShooterFault.NONE) return fault

        if (overspeedRpm > 0.0 && measuredRpm.isFinite() && abs(measuredRpm) > overspeedRpm) {
            fault = ShooterFault.OVERSPEED
            return fault
        }

        if (overcurrentAmps > 0.0 && ampsSample.isFinite()) {
            if (ampsSample > overcurrentAmps) {
                if (overCurrentSinceSec.isNaN()) overCurrentSinceSec = nowSec
                if (nowSec - overCurrentSinceSec >= overcurrentSec) {
                    fault = ShooterFault.OVERCURRENT
                    return fault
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
        return fault
    }

    fun clear() {
        fault = ShooterFault.NONE
        overCurrentSinceSec = Double.NaN
        stallSinceSec = Double.NaN
    }
}

/**
 * Velocity sample sanity: rejects NaN and single-loop jumps larger than [maxJumpRpm] (a dropped
 * bulk packet or a wrapped encoder), holding the last good value. [badStreak] counts consecutive
 * rejections so the caller can declare the sensor dead and fall back to open loop.
 */
class VelocitySanity {
    var value: Double = 0.0
        private set
    var badStreak: Int = 0
        private set
    private var seeded = false

    fun accept(sample: Double, maxJumpRpm: Double): Double {
        val ok = sample.isFinite() && (!seeded || maxJumpRpm <= 0.0 || abs(sample - value) <= maxJumpRpm)
        if (ok) {
            value = sample
            seeded = true
            badStreak = 0
        } else {
            badStreak++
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
        seeded = false
    }

    companion object {
        const val RESEED_AFTER = 5
    }
}
