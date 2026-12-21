package org.firstinspires.ftc.teamcode.opmode.tune.auto

import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior
import com.qualcomm.robotcore.hardware.DcMotorEx
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.AutoTuneOpMode
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.EncoderSource
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.Identification
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.LowPass
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.MotorGroup
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.PowerVelocity
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.Stats
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.TimedVelocity
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.sweepLevels
import org.firstinspires.ftc.teamcode.opmode.tune.common.TelemetryMenu
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.sign

/**
 * Self-tuner for an encoder-driven position mechanism (turret, arm, slide, lift). Results, saved
 * under `<prefix>.` in encoder ticks:
 *
 * 1. LIMITS: jog (deadman + left stick) to the FIRST end and press cross, then to the SECOND end
 *    and press cross. For arms and slides the first end must be the bottom, so + is up. The jog
 *    also learns which way +power moves the encoder (LESSONS #17), so nothing closed-loop runs
 *    before the sign is known. Saves `minTicks = 0`, `maxTicks = span`, measured from the first end,
 *    and `reversedA` (`reversedB`): set REVERSE iff true, so +power moves toward the second end.
 *    Arms also mark HORIZONTAL (cross) for the cosine gravity term.
 * 2. FEEDFORWARD: open-loop ping-pong between band edges at a sweep of powers, recording settled
 *    samples away from reversals. Fits `kS`, `kV` (and `kSPositive`, `kSNegative` to expose bind).
 *    Gravity: slide `kG` from the up/down intercept split; arm `kG` from a joint fit on cos(angle).
 * 3. STEP: from-rest power steps in both directions give tau without differentiating; `kA = tau*kV`.
 * 4. GAINS: `kP`, `kD` by pole placement for the chosen settle time and damping.
 *
 * Safety: hold-to-run, hard tick window (learned limits plus margin), overspeed, overcurrent,
 * per-traverse timeouts.
 */
@TeleOp(name = "Position Mechanism Auto-Tune", group = "Tune")
class PositionMechanismAutoTune : AutoTuneOpMode("Position Mechanism Auto-Tune") {
    private enum class Phase { MARK_FIRST, MARK_SECOND, MARK_HORIZONTAL, SWEEP, STEP_MOVE, STEP_SETTLE, STEP_RUN }

    private enum class Gravity(val label: String) {
        NONE("none (turret)"),
        ARM("arm (cosine)"),
        SLIDE("slide (constant)"),
    }

    /** Init-time settings, created in [buildForm] in display order. */
    private inner class Settings {
        val motorA = form.device("Motor A", hardwareMap, DcMotorEx::class.java)
        val motorB = form.device("Motor B (paired)", hardwareMap, DcMotorEx::class.java, optional = true)
        val reverseA = form.toggle("Reverse A", false)
        val reverseB = form.toggle("Reverse B", false)
        val encoder = form.choice("Encoder", EncoderSource.labels)
        val prefix = form.choice("Key prefix", PREFIXES)
        val gravity = form.choice("Gravity", Gravity.entries.map { it.label })
        val jogPower = form.number("Jog power", 0.3, 0.05, 0.05, 0.8)
        val sweepMin = form.number("Sweep min power", 0.15, 0.01, 0.02, 0.9)
        val sweepMax = form.number("Sweep max power", 0.5, 0.01, 0.05, 1.0)
        val sweepSteps = form.number("Sweep steps", 5.0, 1.0, 2.0, 10.0, "%.0f")
        val stepPower = form.number("Step power", 0.6, 0.05, 0.1, 1.0)
        val stepTrials = form.number("Step trials", 4.0, 1.0, 2.0, 10.0, "%.0f")
        val settleSec = form.number("Target settle time (s)", 0.3, 0.05, 0.05, 2.0)
        val damping = form.number("Damping ratio", 1.0, 0.05, 0.3, 2.0)
        val edgeMargin = form.number("Band edge margin (x span)", 0.15, 0.01, 0.05, 0.4)
        val ticksPerRev = form.number("Arm ticks per output rev (0 = motor)", 0.0, 10.0, 0.0, 100000.0, "%.0f")
        val overspeed = form.number("Overspeed TPS (0 = rated x1.1)", 0.0, 100.0, 0.0, 10000.0, "%.0f")
        val abortCurrent = form.number("Abort current A", 12.0, 1.0, 2.0, 30.0, "%.0f")
    }

    override val setupHints = listOf(
        "Mark each end a little short of the hard stop.",
        "Arms and slides: mark the BOTTOM end first.",
    )

    private lateinit var settings: Settings
    private lateinit var group: MotorGroup
    private lateinit var prefix: String
    private lateinit var gravity: Gravity
    private var phase = Phase.MARK_FIRST

    // Raw encoder and the learned frame: x = (ticks - firstTicks) * frameSign runs 0..span.
    private var ticks = 0.0
    private var lastTicks = 0.0
    private var rawVelocity = 0.0
    private var signEvidence = 0.0
    private var firstTicks = 0.0
    private var frameSign = 1.0
    private var powerSign = 1.0
    private var span = 0.0
    private var frameKnown = false
    private var horizontalX = 0.0
    private var ticksPerRev = 0.0
    private var bandLow = 0.0
    private var bandHigh = 0.0

    private val velocityFilter = LowPass(VELOCITY_FILTER_SEC)
    private val accelFilter = LowPass(ACCEL_FILTER_SEC)
    private val current = LowPass(CURRENT_FILTER_SEC)
    private var lastFilteredVelocity = 0.0
    private var currentAmps = 0.0

    private val x: Double get() = (ticks - firstTicks) * frameSign
    private val v: Double get() = velocityFilter.value * frameSign

    // Sweep.
    private var powers: List<Double> = emptyList()
    private var levelIndex = 0
    private var direction = 1.0
    private var traverses = 0
    private var lastReversal = 0.0
    private var traverseStart = 0.0
    private val samples = ArrayList<PowerVelocity>()

    // Identified model.
    private var kS = 0.0
    private var kV = 0.0
    private var kG = 0.0

    // Step test.
    private var trial = 0
    private var phaseStart = 0.0
    private var stepStartX = 0.0
    private var stepVTerm = 0.0
    private val stepSamples = ArrayList<TimedVelocity>()
    private val taus = ArrayList<Double>()

    override fun buildForm() {
        settings = Settings()
    }

    override fun configure(): String? {
        val a = settings.motorA.selected?.device ?: return "pick motor A."
        val b = settings.motorB.selected?.device
        if (b === a) return "motor B is the same as motor A."
        val source = EncoderSource.fromLabel(settings.encoder.selected)
        if (b == null && source != EncoderSource.PRIMARY) return "encoder ${source.label} needs a motor B."
        group = MotorGroup(a, b, settings.reverseA.value, settings.reverseB.value, source)
        register(group)
        group.configure(ZeroPowerBehavior.BRAKE)
        prefix = settings.prefix.selected
        gravity = Gravity.entries.first { it.label == settings.gravity.selected }
        ticksPerRev = settings.ticksPerRev.value.takeIf { it > 0.0 } ?: a.motorType.ticksPerRev
        safety.maxSpeed = settings.overspeed.value.takeIf { it > 0.0 }
            ?: (group.ratedMaxTicksPerSecond(DEFAULT_RATED_TPS) * OVERSPEED_MARGIN)
        safety.maxCurrentAmps = settings.abortCurrent.value
        val low = minOf(settings.sweepMin.value, settings.sweepMax.value - 0.02)
        powers = sweepLevels(low, settings.sweepMax.value, settings.sweepSteps.intValue)
        ticks = group.position()
        lastTicks = ticks
        note = "Hold RIGHT BUMPER, jog with the left stick to the FIRST end, press cross."
        return null
    }

    override fun sense() {
        ticks = group.position()
        rawVelocity = group.velocity()
        val filtered = velocityFilter.update(rawVelocity, dt)
        if (dt > 0.0) accelFilter.update((filtered - lastFilteredVelocity) / dt, dt)
        lastFilteredVelocity = filtered
        currentAmps = current.update(group.maxCurrentAmps(), dt)
    }

    override fun safetyFault(): String? {
        if (group.encoderMismatch(MISMATCH_MIN_TPS) > MISMATCH_LIMIT) return "encoders disagree. Check Reverse B."
        return safety.check(rawVelocity, currentAmps, if (frameKnown) x else 0.0)
    }

    override fun onPause() {
        if (phase >= Phase.SWEEP) note = "PAUSED. Hold RIGHT BUMPER to continue."
    }

    override fun onResume() {
        when (phase) {
            Phase.MARK_FIRST, Phase.MARK_SECOND, Phase.MARK_HORIZONTAL -> Unit
            Phase.SWEEP -> {
                lastReversal = now
                traverseStart = now
                note = ""
            }
            Phase.STEP_MOVE, Phase.STEP_SETTLE, Phase.STEP_RUN -> enterStepMove()
        }
    }

    override fun step() {
        when (phase) {
            Phase.MARK_FIRST, Phase.MARK_SECOND, Phase.MARK_HORIZONTAL -> stepMark()
            Phase.SWEEP -> stepSweep()
            Phase.STEP_MOVE -> stepMove()
            Phase.STEP_SETTLE -> stepSettle()
            Phase.STEP_RUN -> stepRun()
        }
        lastTicks = ticks
    }

    /** Power in the learned frame: + moves toward the second end. */
    private fun drive(u: Double) = group.setPower(u * powerSign)

    private fun gravityFactor(position: Double): Double = when (gravity) {
        Gravity.NONE -> 0.0
        Gravity.SLIDE -> 1.0
        Gravity.ARM -> cos((position - horizontalX) * 2.0 * PI / ticksPerRev)
    }

    private fun holdPower(position: Double) = kG * gravityFactor(position)

    // ---- limits ----

    private fun stepMark() {
        val command = -gamepad1.left_stick_y.toDouble() * settings.jogPower.value
        if (frameKnown) drive(command) else group.setPower(command)
        if (!frameKnown && abs(command) > JOG_DEADBAND) signEvidence += sign(command) * (ticks - lastTicks)
        if (!pad.cross.pressed) return
        when (phase) {
            Phase.MARK_FIRST -> {
                firstTicks = ticks
                phase = Phase.MARK_SECOND
                note = "Now jog to the SECOND end and press cross."
            }
            Phase.MARK_SECOND -> markSecond()
            else -> {
                horizontalX = x
                startSweep()
            }
        }
    }

    private fun markSecond() {
        val travel = ticks - firstTicks
        if (abs(travel) < MIN_SPAN_TICKS) {
            note = "Only %.0f ticks from the first end. Jog farther, then cross.".format(abs(travel))
            return
        }
        if (abs(signEvidence) < MIN_SIGN_EVIDENCE_TICKS) {
            note = "Motor direction not learned yet. Jog both ways a bit, then cross."
            return
        }
        frameSign = sign(travel)
        powerSign = frameSign * sign(signEvidence)
        span = abs(travel)
        frameKnown = true
        val hardMargin = max(HARD_MARGIN_FRACTION * span, MIN_HARD_MARGIN_TICKS)
        safety.minPosition = -hardMargin
        safety.maxPosition = span + hardMargin
        bandLow = settings.edgeMargin.value * span
        bandHigh = span - bandLow
        results.put("$prefix.minTicks", 0.0)
        results.put("$prefix.maxTicks", span)
        // powerSign is relative to the form's Reverse settings, so fold them in.
        results.put("$prefix.reversedA", settings.reverseA.value xor (powerSign < 0.0))
        if (settings.motorB.selected != null) {
            results.put("$prefix.reversedB", settings.reverseB.value xor (powerSign < 0.0))
        }
        if (gravity == Gravity.ARM) {
            phase = Phase.MARK_HORIZONTAL
            note = "Jog the arm level (horizontal), then press cross."
        } else {
            startSweep()
        }
    }

    // ---- feedforward sweep ----

    private fun startSweep() {
        phase = Phase.SWEEP
        levelIndex = 0
        traverses = 0
        direction = if (x < span / 2.0) 1.0 else -1.0
        lastReversal = now
        traverseStart = now
        note = "Sweeping. Mechanism ping-pongs between the band edges."
    }

    private fun stepSweep() {
        val u = direction * powers[levelIndex]
        drive(u)
        val pastEdge = (direction > 0.0 && x >= bandHigh) || (direction < 0.0 && x <= bandLow)
        if (pastEdge) {
            direction = -direction
            lastReversal = now
            traverseStart = now
            traverses++
            if (traverses >= TRAVERSES_PER_LEVEL) nextLevel()
            return
        }
        if (now - traverseStart > TRAVERSE_TIMEOUT_SEC) {
            note = "Power %.2f too weak to traverse; skipped.".format(powers[levelIndex])
            nextLevel()
            return
        }
        val settled = abs(accelFilter.value * frameSign) < ACCEL_GATE_PER_SEC * abs(v)
        val recordable = now - lastReversal > REVERSAL_BLANK_SEC && x in bandLow..bandHigh &&
            abs(v) > MIN_SPEED_TPS && sign(v) == direction && settled
        if (recordable) samples.add(PowerVelocity(u, v, gravityFactor(x)))
    }

    private fun nextLevel() {
        levelIndex++
        traverses = 0
        traverseStart = now
        if (levelIndex >= powers.size) finishSweep()
    }

    private fun finishSweep() {
        drive(0.0)
        val fitted = when (gravity) {
            Gravity.ARM -> Identification.fitWithGravity(samples, MIN_SPEED_TPS).map {
                kS = it.kS; kV = it.kV; kG = it.kG
            }
            else -> Identification.fitTwoWay(samples, MIN_SPEED_TPS).map {
                kV = it.kV
                if (gravity == Gravity.SLIDE) {
                    kG = (it.kSPositive - it.kSNegative) / 2.0
                    kS = (it.kSPositive + it.kSNegative) / 2.0
                } else {
                    kS = it.kS
                    results.put("$prefix.kSPositive", it.kSPositive)
                    results.put("$prefix.kSNegative", it.kSNegative)
                }
            }
        }
        fitted.onFailure {
            abort("feedforward fit failed (${samples.size} samples): ${it.message}")
            return
        }
        if (kV <= 0.0) {
            abort("fitted kV %.3g is not positive; check the sweep powers.".format(kV))
            return
        }
        results.put("$prefix.kS", kS)
        results.put("$prefix.kV", kV)
        if (gravity != Gravity.NONE) results.put("$prefix.kG", kG)
        if (gravity == Gravity.ARM) {
            results.put("$prefix.horizontalTicks", horizontalX)
            results.put("$prefix.ticksPerRev", ticksPerRev)
        }
        trial = 0
        enterStepMove()
    }

    // ---- step test ----

    private val stepDirection: Double get() = if (trial % 2 == 0) 1.0 else -1.0

    private fun enterStepMove() {
        phase = Phase.STEP_MOVE
        phaseStart = now
        note = "Step %d/%d: moving to the start edge.".format(trial + 1, settings.stepTrials.intValue)
    }

    private fun stepMove() {
        val startEdge = if (stepDirection > 0.0) bandLow else bandHigh
        val error = startEdge - x
        if (abs(error) < ARRIVE_FRACTION * span) {
            phase = Phase.STEP_SETTLE
            phaseStart = now
            return
        }
        drive(sign(error) * settings.jogPower.value + holdPower(x))
        if (now - phaseStart > MOVE_TIMEOUT_SEC) finishSteps("Could not reach the step start edge.")
    }

    private fun stepSettle() {
        drive(holdPower(x))
        if (now - phaseStart < STEP_SETTLE_SEC) return
        phase = Phase.STEP_RUN
        phaseStart = now
        stepStartX = x
        stepVTerm = (settings.stepPower.value - kS - stepDirection * holdPower(stepStartX)) / kV
        stepSamples.clear()
    }

    private fun stepRun() {
        val dir = stepDirection
        drive(dir * settings.stepPower.value)
        stepSamples.add(TimedVelocity(now - phaseStart, abs(v)))
        // The tau fit only uses samples below 0.85 vTerm, so stop early and keep braking room.
        val fastEnough = stepVTerm > 0.0 && abs(v) >= STEP_END_FRACTION * stepVTerm
        val reachedEnd = (dir > 0.0 && x >= bandHigh) || (dir < 0.0 && x <= bandLow)
        if (!fastEnough && !reachedEnd && now - phaseStart < STEP_MAX_SEC) return
        drive(holdPower(x))
        if (stepVTerm > 0.0) {
            Identification.fitTimeConstant(stepSamples, stepVTerm, kV)
                .onSuccess { if (it.r2 >= MIN_TAU_R2) taus.add(it.tau) }
        }
        trial++
        if (trial < settings.stepTrials.intValue) enterStepMove() else finishSteps()
    }

    private fun finishSteps(problem: String = "") {
        if (taus.isEmpty()) {
            finish("$problem No clean step response; kA, kP, kD not found. Cross saves the rest.".trim())
            return
        }
        val kA = Stats.median(taus) * kV
        results.put("$prefix.kA", kA)
        Identification.positionGains(kV, kA, settings.settleSec.value, settings.damping.value)
            .onSuccess {
                results.put("$prefix.kP", it.kP)
                results.put("$prefix.kD", it.kD)
                finish(
                    if (it.kdClamped) "Done (kD clamped to 0: plant already well damped). Cross saves."
                    else "Done. Cross saves.",
                )
            }
            .onFailure { finish("Gain placement failed: ${it.message}. Cross saves the rest.") }
    }

    override fun TelemetryMenu.body() {
        value("Phase", phase)
        if (frameKnown) {
            value("Position (ticks from first end)", "%.0f / %.0f".format(x, span))
            value("Band", "%.0f .. %.0f".format(bandLow, bandHigh))
        } else {
            value("Encoder ticks", "%.0f".format(ticks))
            value("Direction evidence", "%.0f (need %.0f)".format(signEvidence, MIN_SIGN_EVIDENCE_TICKS))
        }
        value("Velocity TPS", "%.0f".format(if (frameKnown) v else rawVelocity))
        value("Current A", "%.1f".format(currentAmps))
        when (phase) {
            Phase.SWEEP -> value(
                "Sweep",
                "power %.2f (%d/%d), traverse %d/%d, %d samples".format(
                    powers[levelIndex.coerceAtMost(powers.lastIndex)], levelIndex + 1, powers.size,
                    traverses + 1, TRAVERSES_PER_LEVEL, samples.size,
                ),
            )
            Phase.STEP_MOVE, Phase.STEP_SETTLE, Phase.STEP_RUN -> value(
                "Step",
                "%d/%d, %d clean".format(trial + 1, settings.stepTrials.intValue, taus.size),
            )
            else -> Unit
        }
    }

    companion object {
        val PREFIXES = listOf("turret", "arm", "slide", "lift", "hood", "pivot")

        const val DEFAULT_RATED_TPS = 2800.0
        const val OVERSPEED_MARGIN = 1.1
        const val MISMATCH_MIN_TPS = 100.0
        const val MISMATCH_LIMIT = 0.3

        const val JOG_DEADBAND = 0.05
        const val MIN_SPAN_TICKS = 100.0
        const val MIN_SIGN_EVIDENCE_TICKS = 50.0
        const val HARD_MARGIN_FRACTION = 0.05
        const val MIN_HARD_MARGIN_TICKS = 30.0

        const val VELOCITY_FILTER_SEC = 0.04
        const val ACCEL_FILTER_SEC = 0.08
        const val CURRENT_FILTER_SEC = 0.05

        const val TRAVERSES_PER_LEVEL = 4
        const val TRAVERSE_TIMEOUT_SEC = 5.0
        const val REVERSAL_BLANK_SEC = 0.25
        const val ACCEL_GATE_PER_SEC = 0.5
        const val MIN_SPEED_TPS = 15.0

        const val ARRIVE_FRACTION = 0.03
        const val MOVE_TIMEOUT_SEC = 6.0
        const val STEP_SETTLE_SEC = 0.6
        const val STEP_MAX_SEC = 2.0
        const val MIN_TAU_R2 = 0.8
        const val STEP_END_FRACTION = 0.9
    }
}
