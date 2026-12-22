package org.firstinspires.ftc.teamcode.opmode.tune.auto

import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior
import com.qualcomm.robotcore.hardware.DcMotorEx
import org.firstinspires.ftc.teamcode.control.CurrentLimiter
import org.firstinspires.ftc.teamcode.core.HardwareNames
import org.firstinspires.ftc.teamcode.core.Tunables
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.AutoTuneOpMode
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.EncoderSource
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.Identification
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.LowPass
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.MotorGroup
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.PowerVelocity
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.SettleDetector
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.TimedVelocity
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.TunerKeys
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.sweepLevels
import org.firstinspires.ftc.teamcode.opmode.tune.common.TelemetryMenu
import org.firstinspires.ftc.teamcode.subsystem.FlywheelMath
import org.firstinspires.ftc.teamcode.subsystem.ShooterConfig
import kotlin.math.abs
import kotlin.math.max
import kotlin.math.min

/**
 * Self-tuner for the shooter flywheel (one or two paired motors). Single direction only: power is
 * clamped to 0..1. Motors run in FLOAT, as the Shooter runs them. Results are saved under the
 * Shooter's own keys ([TunerKeys]) in its units (per flywheel rpm), measured in encoder ticks/s:
 *
 * 1. FEEDFORWARD: from rest, a step at the tau power gives the time constant (rise toward its own
 *    measured plateau); then a power sweep records settled speeds. A one-direction line gives
 *    `shooter.kS`, `shooter.kV` (and `shooter.feedforwardTuned`); `shooter.kA = tau * kV`. The highest measured speed is shown only.
 * 2. `shooter.kP` by first-order pole placement (closed loop [CLOSED_LOOP_SPEEDUP] times faster).
 * 3. Optional CURRENT KNEE: spin-ups from rest under a real `CurrentLimiter` for a sweep of limits;
 *    the knee of (limit, time to 85% of max) is `shooter.spinUpCurrentLimitAmps`, floored above
 *    the running current so it can never starve the wheel at speed.
 * 4. Optional RECOVERY (shown, not saved: no code reads a recovery time): holds a target with the
 *    tuned FF+P law, cuts power and lets the wheel coast down by the simulated shot dip, then
 *    measures the dip and the time back into a 2% band.
 *
 * Directions: the Reverse toggles start from the Shooter's saved directions (A = shooterLeft,
 * B = shooterRight preselected). With "Save directions" on, a completed run saves them as
 * `shooter.leftReversed` / `shooter.rightReversed` for whichever picked motor is `shooterLeft` /
 * `shooterRight` (by config name, not A/B order). Turn it on only after seeing the ball exit
 * outward: a clean run proves only that +power reads +speed, since REVERSE flips the motor's
 * encoder with it.
 *
 * Safety: hold-to-run, overspeed (rated motor free speed x margin, or the form value), filtered
 * overcurrent, wrong-direction and encoder-disagreement aborts, per-level timeouts.
 */
@TeleOp(name = "Flywheel Auto-Tune", group = "Tune")
class FlywheelAutoTune : AutoTuneOpMode("Flywheel Auto-Tune") {
    private enum class Phase { TAU, SWEEP, KNEE_SPINDOWN, KNEE_SPINUP, RECOVERY_SPINUP, RECOVERY_SHOT, RECOVERY_RETURN }

    /** Init-time settings, created in [buildForm] in display order. */
    private inner class Settings {
        val motorA = form.device("Motor A", hardwareMap, DcMotorEx::class.java)
        val motorB = form.device("Motor B", hardwareMap, DcMotorEx::class.java, optional = true)
        // Defaults reproduce the Shooter's saved directions for A = shooterLeft, B = shooterRight.
        val reverseA = form.toggle("Reverse A", ShooterConfig.leftReversed)
        val reverseB = form.toggle("Reverse B", ShooterConfig.rightReversed)
        val saveDirections = form.toggle("Save directions (ball exits outward)", false)
        val encoder = form.choice("Encoder", EncoderSource.labels)
        val sweepMin = form.number("Sweep min power", 0.25, 0.05, 0.05, 0.9)
        val sweepMax = form.number("Sweep max power", 1.0, 0.05, 0.1, 1.0)
        val sweepSteps = form.number("Sweep steps", 6.0, 1.0, 2.0, 12.0, "%.0f")
        val tauPower = form.number("Tau step power", 0.5, 0.05, 0.1, 1.0)
        val overspeed = form.number("Overspeed TPS (0 = rated x1.15)", 0.0, 100.0, 0.0, 10000.0, "%.0f")
        val abortCurrent = form.number("Abort current A", 30.0, 1.0, 5.0, 40.0, "%.0f")
        val knee = form.toggle("Current knee sweep", true)
        val kneeMin = form.number("Knee min A", 4.0, 1.0, 1.0, 30.0, "%.0f")
        val kneeMax = form.number("Knee max A", 16.0, 1.0, 2.0, 30.0, "%.0f")
        val kneeSteps = form.number("Knee steps", 6.0, 1.0, 3.0, 10.0, "%.0f")
        val recovery = form.toggle("Shot recovery test", true)
        val recoveryTarget = form.number("Recovery target (x max)", 0.8, 0.05, 0.3, 0.95)
        val shotDipRpm = form.number("Simulated shot dip (flywheel rpm)", 300.0, 50.0, 50.0, 1500.0, "%.0f")
        val shotMaxSec = form.number("Max coast for the dip (s)", 1.5, 0.1, 0.2, 5.0, "%.1f")
        val trials = form.number("Recovery trials", 3.0, 1.0, 1.0, 10.0, "%.0f")
    }

    private lateinit var settings: Settings

    override val setupHints = listOf(
        "Flywheel WILL spin up to full power. Keep hands and POLLEN clear.",
        "Pick the encoder that is actually plugged in (average needs both).",
    )

    private lateinit var group: MotorGroup
    private var phase = Phase.TAU

    private val settle = SettleDetector(SETTLE_BAND_TPS, SETTLE_DWELL_SEC, SETTLE_MIN_CLIMB_SEC, SETTLE_FILTER_SEC)
    private val current = LowPass(CURRENT_FILTER_SEC)
    private var velocity = 0.0
    private var signedVelocity = 0.0
    private var stallStart = Double.NaN

    // Feedforward identification.
    private var powers: List<Double> = emptyList()
    private var levelIndex = 0
    private var stepStart = 0.0
    private val rise = ArrayList<TimedVelocity>()
    private val steady = ArrayList<PowerVelocity>()
    private var tau = 0.0
    private var tauR2 = 0.0
    private var maxSteadyTps = 0.0
    private var kS = 0.0
    private var kV = 0.0
    private var kP = 0.0

    // Current knee.
    private var kneeLimits: List<Double> = emptyList()
    private var kneeIndex = 0
    private val limiter = CurrentLimiter()
    private val kneePoints = ArrayList<Pair<Double, Double>>()
    private var referenceTps = 0.0
    private var runningCurrent = 0.0
    private var spinupLimit = 0.0
    private var phaseStart = 0.0

    // Recovery.
    private var targetTps = 0.0
    private var trial = 0
    private var shotStart = 0.0
    private var dipTps = 0.0
    private var bandEntry = Double.NaN
    private val recoveryTimes = ArrayList<Double>()
    private val dips = ArrayList<Double>()

    override fun buildForm() {
        Tunables.load().error?.let { note = "tuning.json: $it" }
        settings = Settings()
        settings.motorA.preselect(HardwareNames.Shooter.LEFT_MOTOR)
        settings.motorB.preselect(HardwareNames.Shooter.RIGHT_MOTOR)
    }

    override fun configure(): String? {
        val a = settings.motorA.selected?.device ?: return "pick motor A."
        val b = settings.motorB.selected?.device
        if (b === a) return "motor B is the same as motor A."
        val source = EncoderSource.fromLabel(settings.encoder.selected)
        if (b == null && source != EncoderSource.PRIMARY) return "encoder ${source.label} needs a motor B."
        group = MotorGroup(a, b, settings.reverseA.value, settings.reverseB.value, source)
        register(group)
        // FLOAT like the Shooter: BRAKE would make spin-down and recovery behave unlike a match.
        group.configure(ZeroPowerBehavior.FLOAT)

        safety.maxSpeed = settings.overspeed.value.takeIf { it > 0.0 }
            ?: (group.ratedMaxTicksPerSecond(DEFAULT_RATED_TPS) * OVERSPEED_MARGIN)
        safety.maxCurrentAmps = settings.abortCurrent.value

        val low = min(settings.sweepMin.value, settings.sweepMax.value - 0.05)
        powers = sweepLevels(low, settings.sweepMax.value, settings.sweepSteps.intValue)
        val kneeHigh = max(settings.kneeMax.value, settings.kneeMin.value + 1.0)
        kneeLimits = sweepLevels(settings.kneeMin.value, kneeHigh, settings.kneeSteps.intValue)
        enterTau()
        return null
    }

    override fun sense() {
        signedVelocity = group.velocity()
        velocity = abs(signedVelocity)
        current.update(group.maxCurrentAmps(), dt)
    }

    override fun safetyFault(): String? {
        if (group.encoderMismatch(MISMATCH_MIN_TPS) > MISMATCH_LIMIT) {
            return "encoders disagree. Check Reverse B, or pick the one encoder that is plugged in."
        }
        if (signedVelocity < -WRONG_WAY_TPS) return "+power spins backwards. Flip Reverse A (and B)."
        return safety.check(velocity, current.value)
    }

    override fun onPause() {
        note = "PAUSED. Hold RIGHT BUMPER to continue."
    }

    override fun onResume() {
        note = ""
        stallStart = Double.NaN
        // The wheel coasted while paused, so every timing window restarts.
        when (phase) {
            Phase.TAU -> enterTau()
            Phase.SWEEP -> settle.restart(now)
            Phase.KNEE_SPINDOWN, Phase.KNEE_SPINUP -> enterKneeSpindown()
            Phase.RECOVERY_SPINUP, Phase.RECOVERY_SHOT, Phase.RECOVERY_RETURN -> enterRecoverySpinup()
        }
    }

    override fun step() {
        if (stalled()) {
            abort("powered but not spinning. Check wiring, the encoder pick, and Reverse B.")
            return
        }
        when (phase) {
            Phase.TAU -> stepTau()
            Phase.SWEEP -> stepSweep()
            Phase.KNEE_SPINDOWN -> stepKneeSpindown()
            Phase.KNEE_SPINUP -> stepKneeSpinup()
            Phase.RECOVERY_SPINUP -> stepRecoverySpinup()
            Phase.RECOVERY_SHOT -> stepRecoveryShot()
            Phase.RECOVERY_RETURN -> stepRecoveryReturn()
        }
    }

    /** True after [STALL_SEC] of open-loop sweep power with the wheel not turning. */
    private fun stalled(): Boolean {
        val driving = phase == Phase.TAU || phase == Phase.SWEEP
        if (!driving || velocity > MIN_MOVING_TPS) {
            stallStart = Double.NaN
            return false
        }
        if (stallStart.isNaN()) stallStart = now
        return now - stallStart > STALL_SEC
    }

    // ---- feedforward ----

    private fun enterTau() {
        phase = Phase.TAU
        rise.clear()
        stepStart = now
        settle.restart(now)
    }

    private fun stepTau() {
        group.setPower(settings.tauPower.value)
        rise.add(TimedVelocity(now - stepStart, velocity))
        val settled = settle.update(velocity, now, dt)
        if (!settled && settle.levelSeconds(now) < LEVEL_TIMEOUT_SEC) return
        if (settle.value < MIN_MOVING_TPS) {
            abort("flywheel did not spin at power %.2f. Check wiring and encoder.".format(settings.tauPower.value))
            return
        }
        recordSteady(settings.tauPower.value)
        // Only tau is used here; kA = tau * kV once kV is fitted, so the kV argument is a placeholder.
        Identification.fitTimeConstant(rise, settle.value, 1.0)
            .onSuccess { tau = it.tau; tauR2 = it.r2 }
            .onFailure { note = "tau fit failed (${it.message}); kA and kP skipped." }
        phase = Phase.SWEEP
        levelIndex = 0
        settle.restart(now)
    }

    private fun stepSweep() {
        val power = powers[levelIndex]
        group.setPower(power)
        val settled = settle.update(velocity, now, dt)
        if (!settled && settle.levelSeconds(now) < LEVEL_TIMEOUT_SEC) return
        if (!settled) note = "power %.2f did not fully settle; recorded %.0f TPS.".format(power, settle.value)
        recordSteady(power)
        levelIndex++
        if (levelIndex < powers.size) settle.restart(now) else finishFeedforward()
    }

    private fun recordSteady(power: Double) {
        steady.add(PowerVelocity(power, settle.value))
        maxSteadyTps = max(maxSteadyTps, settle.value)
    }

    private fun finishFeedforward() {
        val fit = Identification.fitOneWay(steady, MIN_MOVING_TPS).getOrElse {
            abort("feedforward fit failed: ${it.message}")
            return
        }
        kS = fit.kS
        kV = fit.kV
        results.put(TunerKeys.SHOOTER_KS, kS)
        results.put(TunerKeys.SHOOTER_KV, TunerKeys.perTpsToPerFlywheelRpm(kV))
        results.put(TunerKeys.SHOOTER_FEEDFORWARD_TUNED, true) // open-loop shots now use kS + kV x rpm
        results.measured("max flywheel rpm", FlywheelMath.rpmFromTicksPerSec(maxSteadyTps))
        val directions = directionResults(
            listOf(settings.motorA.selected?.key to settings.reverseA.value, settings.motorB.selected?.key to settings.reverseB.value),
            settings.saveDirections.value,
        )
        for ((key, reversed) in directions) results.put(key, reversed)
        if (tau > 0.0 && tauR2 >= MIN_TAU_R2 && kV > 0.0) {
            val kA = tau * kV
            results.put(TunerKeys.SHOOTER_KA, TunerKeys.perTpsToPerFlywheelRpm(kA))
            Identification.velocityGain(kV, kA, tau / CLOSED_LOOP_SPEEDUP)
                .onSuccess { kP = it.kP; results.put(TunerKeys.SHOOTER_KP, TunerKeys.perTpsToPerFlywheelRpm(kP)) }
                .onFailure { note = "kP placement failed: ${it.message}" }
        } else {
            note = "tau R2 %.2f below %.2f; kA and kP not saved.".format(tauR2, MIN_TAU_R2)
        }
        referenceTps = KNEE_REFERENCE_FRACTION * maxSteadyTps
        when {
            settings.knee.value -> { kneeIndex = 0; enterKneeSpindown() }
            settings.recovery.value -> enterRecoverySpinup()
            else -> finish("Done. Cross saves.")
        }
    }

    // ---- current knee ----

    private fun enterKneeSpindown() {
        phase = Phase.KNEE_SPINDOWN
        phaseStart = now
    }

    private fun stepKneeSpindown() {
        group.setPower(0.0)
        if (velocity > SPINDOWN_TPS && now - phaseStart < SPINDOWN_TIMEOUT_SEC) return
        if (velocity > SPINDOWN_TPS) note = "Coast-down timed out at %.0f TPS; that knee point starts fast.".format(velocity)
        phase = Phase.KNEE_SPINUP
        phaseStart = now
        limiter.limitAmps = kneeLimits[kneeIndex]
        limiter.reset()
    }

    private fun stepKneeSpinup() {
        // At full demand the subsystem's min(FF + P, cap) equals the cap, so drive the cap directly.
        group.setPower(limiter.update(current.value, dt))
        val elapsed = now - phaseStart
        val reached = velocity >= referenceTps
        if (!reached && elapsed < SPINUP_TIMEOUT_SEC) return
        kneePoints.add(kneeLimits[kneeIndex] to min(elapsed, SPINUP_TIMEOUT_SEC))
        if (reached) runningCurrent = max(runningCurrent, current.value)
        kneeIndex++
        if (kneeIndex < kneeLimits.size) enterKneeSpindown() else finishKnee()
    }

    private fun finishKnee() {
        Identification.knee(kneePoints)
            .onSuccess { knee ->
                spinupLimit = max(knee.x, runningCurrent * RUNNING_CURRENT_MARGIN)
                results.put(TunerKeys.SHOOTER_SPINUP_CURRENT_LIMIT_AMPS, spinupLimit)
                if (!knee.wellDefined) note = "No clear knee; using the highest limit. Widen the knee range."
            }
            .onFailure { note = "Knee search failed (${it.message}); no current limit saved." }
        if (settings.recovery.value) enterRecoverySpinup() else finish("Done. Cross saves.")
    }

    // ---- shot recovery ----

    private fun holdTarget() {
        val law = kS + kV * targetTps + kP * (targetTps - velocity)
        val cap = if (spinupLimit > 0.0) limiter.update(current.value, dt) else 1.0
        group.setPower(min(law.coerceIn(0.0, 1.0), cap))
    }

    private fun enterRecoverySpinup() {
        phase = Phase.RECOVERY_SPINUP
        targetTps = settings.recoveryTarget.value * maxSteadyTps
        limiter.limitAmps = spinupLimit
        limiter.reset()
        settle.restart(now)
    }

    private fun stepRecoverySpinup() {
        holdTarget()
        val settled = settle.update(velocity, now, dt, bandOverride = RECOVERY_BAND * targetTps)
        val near = abs(settle.value - targetTps) < RECOVERY_BAND * targetTps
        if (settled && near) {
            phase = Phase.RECOVERY_SHOT
            shotStart = now
            dipTps = velocity
        } else if (settle.levelSeconds(now) > LEVEL_TIMEOUT_SEC) {
            finish("Recovery skipped: tuned law held %.0f, not %.0f TPS. Cross saves the rest.".format(settle.value, targetTps))
        }
    }

    private fun stepRecoveryShot() {
        // Simulated shot: cut power and coast (FLOAT) until the wheel has dipped like a real shot.
        group.setPower(0.0)
        dipTps = min(dipTps, velocity)
        val dipped = targetTps - velocity >= FlywheelMath.ticksPerSecFromRpm(settings.shotDipRpm.value)
        if (!dipped && now - shotStart < settings.shotMaxSec.value) return
        phase = Phase.RECOVERY_RETURN
        bandEntry = Double.NaN
        limiter.reset()
    }

    private fun stepRecoveryReturn() {
        holdTarget()
        dipTps = min(dipTps, velocity)
        val inBand = abs(velocity - targetTps) < RECOVERY_BAND * targetTps
        if (!inBand) bandEntry = Double.NaN else if (bandEntry.isNaN()) bandEntry = now
        val recovered = !bandEntry.isNaN() && now - bandEntry >= RECOVERY_DWELL_SEC
        val timedOut = now - shotStart > RECOVERY_TIMEOUT_SEC
        if (!recovered && !timedOut) return
        recoveryTimes.add(if (recovered) bandEntry - shotStart else RECOVERY_TIMEOUT_SEC)
        dips.add((targetTps - dipTps) / targetTps)
        trial++
        if (trial < settings.trials.intValue) {
            phase = Phase.RECOVERY_SPINUP
            settle.restart(now)
            return
        }
        results.measured("recovery s", recoveryTimes.average())
        results.measured("recovery dip fraction", dips.average())
        finish("Done. Cross saves.")
    }

    override fun TelemetryMenu.body() {
        value("Phase", phase)
        value("Speed TPS (raw / filtered)", "%.0f / %.0f".format(velocity, settle.value))
        value("Current A", "%.1f".format(current.value))
        value("Overspeed limit TPS", "%.0f".format(safety.maxSpeed))
        when (phase) {
            Phase.TAU -> value("Tau step", "power %.2f, %.1f s".format(settings.tauPower.value, settle.levelSeconds(now)))
            Phase.SWEEP -> value(
                "Sweep",
                "power %.2f (%d/%d), %.1f s".format(powers[levelIndex.coerceAtMost(powers.lastIndex)], levelIndex + 1, powers.size, settle.levelSeconds(now)),
            )
            Phase.KNEE_SPINDOWN, Phase.KNEE_SPINUP -> value(
                "Knee",
                "limit %.0f A (%d/%d) to %.0f TPS".format(
                    kneeLimits[kneeIndex.coerceAtMost(kneeLimits.lastIndex)], kneeIndex + 1, kneeLimits.size, referenceTps,
                ),
            )
            else -> value("Recovery", "trial %d/%d at %.0f TPS".format(trial + 1, settings.trials.intValue, targetTps))
        }
        if (tau > 0.0) value("tau s / R2", "%.3f / %.2f".format(tau, tauR2))
        for ((limit, seconds) in kneePoints) value("  %.0f A".format(limit), "%.2f s".format(seconds))
    }

    companion object {
        /**
         * Direction keys to save from a completed run: only with [confirmed] (the operator saw the
         * ball exit outward; a clean run only proves +power reads +speed, and REVERSE flips the
         * encoder with the motor), and only for motors named shooterLeft / shooterRight.
         */
        fun directionResults(picks: List<Pair<String?, Boolean>>, confirmed: Boolean): Map<String, Boolean> {
            if (!confirmed) return emptyMap()
            val out = LinkedHashMap<String, Boolean>()
            for ((name, reversed) in picks) {
                val key = name?.let(::shooterReversedKey) ?: continue
                out[key] = reversed
            }
            return out
        }

        /** The Shooter's direction key for a motor config name, or null if it is not a shooter motor. */
        fun shooterReversedKey(motorName: String): String? =
            TunerKeys.motorReversedKey(motorName)?.takeIf { it == TunerKeys.SHOOTER_LEFT_REVERSED || it == TunerKeys.SHOOTER_RIGHT_REVERSED }

        const val DEFAULT_RATED_TPS = 2800.0
        const val OVERSPEED_MARGIN = 1.15
        const val WRONG_WAY_TPS = 150.0
        const val MISMATCH_MIN_TPS = 200.0
        const val MISMATCH_LIMIT = 0.25
        const val MIN_MOVING_TPS = 50.0
        const val STALL_SEC = 2.0

        const val SETTLE_FILTER_SEC = 0.15
        const val SETTLE_BAND_TPS = 15.0
        const val SETTLE_DWELL_SEC = 2.0
        const val SETTLE_MIN_CLIMB_SEC = 2.5
        const val LEVEL_TIMEOUT_SEC = 20.0
        const val CURRENT_FILTER_SEC = 0.03

        const val MIN_TAU_R2 = 0.9
        const val CLOSED_LOOP_SPEEDUP = 1.5

        const val KNEE_REFERENCE_FRACTION = 0.85
        const val SPINDOWN_TPS = 150.0
        /** FLOAT coast-down from full speed is slow; long enough to reach rest on a typical wheel. */
        const val SPINDOWN_TIMEOUT_SEC = 20.0
        const val SPINUP_TIMEOUT_SEC = 8.0
        const val RUNNING_CURRENT_MARGIN = 1.2

        const val RECOVERY_BAND = 0.02
        const val RECOVERY_DWELL_SEC = 0.25
        const val RECOVERY_TIMEOUT_SEC = 5.0
    }
}
