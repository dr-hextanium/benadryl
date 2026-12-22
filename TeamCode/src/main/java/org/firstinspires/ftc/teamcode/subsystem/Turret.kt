package org.firstinspires.ftc.teamcode.subsystem

import com.bylazar.configurables.annotations.Configurable
import com.qualcomm.robotcore.hardware.AnalogInput
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.control.TimeSource
import org.firstinspires.ftc.teamcode.core.Devices
import org.firstinspires.ftc.teamcode.core.HardwareNames
import org.firstinspires.ftc.teamcode.core.Robot
import org.firstinspires.ftc.teamcode.feedback.Feedback
import org.firstinspires.ftc.teamcode.feedback.FeedbackEvent
import org.firstinspires.ftc.teamcode.core.ISubsystem
import org.firstinspires.ftc.teamcode.core.Tunables
import org.firstinspires.ftc.teamcode.core.io.AnalogEncoder
import org.firstinspires.ftc.teamcode.core.io.CachedServo
import kotlin.math.abs

/** Turret tunables. Angles are TURRET degrees unless named servo. Keys `turret.<field>`. */
@Configurable
object TurretConfig {
    /** Turret degrees per servo degree (CAD 1.1478). */
    @JvmField var ratio = TurretMapping.CAD_RATIO
    /** Programmed Axon range, servo degrees (owner: 355). Configure the servos as ServoFullRange (500-2500 us). */
    @JvmField var servoRangeDeg = 355.0
    /** Servo degrees actually commanded, centered in the range, so the servo never hits its ends (owner: 350). */
    @JvmField var usableServoDeg = 350.0
    /** Servo position at turret 0 (facing robot forward). */
    @JvmField var centerPosition = 0.5
    @JvmField var inverted = false
    /** Right servo gets 1 - p (servos face each other) instead of the same PWM. */
    @JvmField var mirrored = false
    /** Trim added to every right-servo position, to remove gear-mesh fight between the two. */
    @JvmField var rightTrim = 0.0

    /**
     * Extra turret limits (cable wrap). No cable limit for now (owner), so they default wider than
     * the usable servo travel (+/-200.9) and do nothing until tuned.
     */
    @JvmField var softMinDeg = -TurretMapping.OPEN_SOFT_LIMIT_DEG
    @JvmField var softMaxDeg = TurretMapping.OPEN_SOFT_LIMIT_DEG

    /** FIXED mode angle. */
    @JvmField var fixedDeg = 0.0
    /** MANUAL nudge rate at full stick. */
    @JvmField var manualRateDegPerSec = 90.0
    /** Command slew limit, turret degrees per second. */
    @JvmField var slewDegPerSec = 360.0
    /** Modeled turret speed for the open-loop position estimate. */
    @JvmField var estimatedSpeedDegPerSec = 400.0
    /** Modeled servo lag (first-order time constant) for the open-loop estimate, ms. */
    @JvmField var estimatedLagMs = 80.0
    /**
     * Arrival (and with it tracking, jams and implausible readings) is judged only after the
     * command stayed within [toleranceDeg] of one angle this long, ms. A swing, or AIM while the
     * robot turns, is never judged: a servo lagging its command is not a jam.
     */
    @JvmField var settleMs = 300.0
    @JvmField var toleranceDeg = 2.0
    /** AIM target older than this falls back to FIXED. */
    @JvmField var aimStaleMs = 250.0

    // Axon analog feedback (owner: wired). Falls back to open loop on its own if it is not.
    @JvmField var analogEnabled = true
    @JvmField var analogMaxVoltage = 3.3
    /** Servo-degree reading at turret 0. */
    @JvmField var analogZeroServoDeg = 180.0
    @JvmField var analogInverted = false
    /**
     * With trusted feedback: aim-ready means measured within this of the goal, and the same band
     * decides tracking and jams (one tolerance, so an offset can never leave the turret stuck
     * not-ready without the sensor being rejected).
     */
    @JvmField var analogToleranceDeg = 5.0
    /** Reading this close to 0 V or the rail, while the command predicts otherwise, is a dead signal. */
    @JvmField var analogRailMarginV = 0.03
    /** NaN or rail reading held this long rejects the sensor. */
    @JvmField var analogInvalidMs = 250.0
    /** Command moved more than [analogFrozenMoveDeg] with the voltage unchanged (within [analogFrozenEpsV]) for this long: dead. */
    @JvmField var analogFrozenMs = 400.0
    @JvmField var analogFrozenMoveDeg = 10.0
    @JvmField var analogFrozenEpsV = 0.002
    /** Settled but the reading never agreed with the command for this long: implausible, use open loop. */
    @JvmField var analogMismatchMs = 500.0
    /**
     * The reading counts as tracking only after agreeing with settled commands this far apart
     * (turret degrees). A wrong analogInverted or a feedback wire on the mirrored servo agrees at
     * one angle only (usually center), and is caught as IMPLAUSIBLE off it.
     */
    @JvmField var analogTrackMinDeg = 30.0
    /** Settled, reading agreed before (not mirrored), now beyond [analogToleranceDeg] for this long: jammed. */
    @JvmField var jamMs = 300.0
    /** On a jam, hold the measured angle (stop pushing) this long, then retry. */
    @JvmField var jamHoldMs = 750.0
    /** Jams in a row that never get back on target before the feedback is rejected (open loop). */
    @JvmField var maxJams = 3

    init {
        Tunables.register("turret.ratio", ::ratio)
        Tunables.register("turret.servoRangeDeg", ::servoRangeDeg)
        Tunables.register("turret.usableServoDeg", ::usableServoDeg)
        Tunables.register("turret.centerPosition", ::centerPosition)
        Tunables.register("turret.inverted", ::inverted)
        Tunables.register("turret.mirrored", ::mirrored)
        Tunables.register("turret.rightTrim", ::rightTrim)
        Tunables.register("turret.softMinDeg", ::softMinDeg)
        Tunables.register("turret.softMaxDeg", ::softMaxDeg)
        Tunables.register("turret.fixedDeg", ::fixedDeg)
        Tunables.register("turret.manualRateDegPerSec", ::manualRateDegPerSec)
        Tunables.register("turret.slewDegPerSec", ::slewDegPerSec)
        Tunables.register("turret.estimatedSpeedDegPerSec", ::estimatedSpeedDegPerSec)
        Tunables.register("turret.estimatedLagMs", ::estimatedLagMs)
        Tunables.register("turret.settleMs", ::settleMs)
        Tunables.register("turret.toleranceDeg", ::toleranceDeg)
        Tunables.register("turret.aimStaleMs", ::aimStaleMs)
        Tunables.register("turret.analogEnabled", ::analogEnabled)
        Tunables.register("turret.analogMaxVoltage", ::analogMaxVoltage)
        Tunables.register("turret.analogZeroServoDeg", ::analogZeroServoDeg)
        Tunables.register("turret.analogInverted", ::analogInverted)
        Tunables.register("turret.analogToleranceDeg", ::analogToleranceDeg)
        Tunables.register("turret.analogRailMarginV", ::analogRailMarginV)
        Tunables.register("turret.analogInvalidMs", ::analogInvalidMs)
        Tunables.register("turret.analogFrozenMs", ::analogFrozenMs)
        Tunables.register("turret.analogFrozenMoveDeg", ::analogFrozenMoveDeg)
        Tunables.register("turret.analogFrozenEpsV", ::analogFrozenEpsV)
        Tunables.register("turret.analogMismatchMs", ::analogMismatchMs)
        Tunables.register("turret.analogTrackMinDeg", ::analogTrackMinDeg)
        Tunables.register("turret.jamMs", ::jamMs)
        Tunables.register("turret.jamHoldMs", ::jamHoldMs)
        Tunables.register("turret.maxJams", ::maxJams)
    }

    private val limits = TurretMapping()

    /** Lowest commandable turret angle from the current tunables (usable servo travel and soft limits). */
    val minDeg: Double get() = limits.also { it.loadFrom(this) }.minDeg

    /** Highest commandable turret angle from the current tunables. */
    val maxDeg: Double get() = limits.also { it.loadFrom(this) }.maxDeg

    /** True if some equivalent of [turretDeg] is commandable with the current tunables. */
    fun reachable(turretDeg: Double): Boolean = limits.also { it.loadFrom(this) }.reachable(turretDeg)
}

/** Copies the geometry tunables into this mapping (no allocation; called every loop). */
fun TurretMapping.loadFrom(config: TurretConfig) {
    ratio = config.ratio
    servoRangeDeg = config.servoRangeDeg
    usableServoDeg = config.usableServoDeg
    centerPosition = config.centerPosition
    inverted = config.inverted
    softMinDeg = config.softMinDeg
    softMaxDeg = config.softMaxDeg
}

/** Copies the feedback tunables into [into] (no allocation; called every loop). */
fun TurretConfig.feedbackParams(into: TurretFeedbackMonitor.Params) {
    into.maxVoltage = analogMaxVoltage
    into.railMarginV = analogRailMarginV
    into.invalidMs = analogInvalidMs
    into.frozenEpsV = analogFrozenEpsV
    into.frozenMoveDeg = analogFrozenMoveDeg
    into.frozenMs = analogFrozenMs
    into.mismatchMs = analogMismatchMs
    into.settledToleranceDeg = toleranceDeg
    into.settleMs = settleMs
    into.trackMinDeg = analogTrackMinDeg
    into.toleranceDeg = analogToleranceDeg
    into.jamMs = jamMs
    into.jamHoldMs = jamHoldMs
    into.maxJams = maxJams
}

/**
 * Servo turret: two ganged Axon Minis (same PWM, or mirrored), with Axon analog feedback that
 * falls back to the open-loop estimate on its own when the signal is missing or bad.
 *
 * Modes, in fallback order AIM -> FIXED -> MANUAL:
 * - AIM: hold the field angle given to [aimAt] each loop. A stale or invalid aim (no fresh call,
 *   localization lost) falls back to FIXED and signals FALLBACK_ENGAGED once.
 * - FIXED: hold [TurretConfig.fixedDeg].
 * - MANUAL: [nudge] with a stick. [forceManual] (gamepad2) forces this mode.
 *
 * Every command goes through [TurretMapping.resolve] (soft limits, no long-way unwinds, hold the
 * nearest limit for targets behind), then a slew limit, then a [0, 1] clamp.
 * Failsafes: one servo missing runs on the other ([Health.DEGRADED]); both missing
 * [Health.ABSENT]. Feedback ([TurretFeedbackMonitor]): no device, NaN, stuck at a rail, frozen
 * while commanded, never agreeing with the command, or mirroring it -> open loop from then on, FALLBACK_ENGAGED
 * once. With trusted feedback, [atTarget] (the feed gate) uses the measured angle, and a jam
 * (measured stops short of a settled command) holds the measured angle, reports [Health.FAULT],
 * signals TURRET_JAM, blocks [atTarget], and retries after [TurretConfig.jamHoldMs]; after
 * [TurretConfig.maxJams] in a row the feedback is rejected and the turret runs open loop.
 * [disabled]: PWM off (limp). No motion before [start] (also covers auto INIT, LESSONS 22).
 * The servos are limp in INIT, so the turret may sit anywhere at START: the first valid analog
 * reading after [start] seeds the open-loop estimate, so arrival is judged on the real move.
 */
class Turret(
    hardwareMap: HardwareMap,
    private val clock: TimeSource = TimeSource.SYSTEM,
) : ISubsystem, Guarded {
    private val left: CachedServo? =
        Devices.optional(hardwareMap, Servo::class.java, HardwareNames.Turret.SERVO_LEFT)?.let { CachedServo(it) }
    private val right: CachedServo? =
        Devices.optional(hardwareMap, Servo::class.java, HardwareNames.Turret.SERVO_RIGHT)?.let { CachedServo(it) }
    private val encoder: AnalogEncoder? =
        if (TurretConfig.analogEnabled) {
            Devices.optional(hardwareMap, AnalogInput::class.java, HardwareNames.Turret.ENCODER)?.let { AnalogEncoder(it) }
        } else {
            null
        }

    val mapping = TurretMapping()
    private val slew = SlewLimiter()
    private val estimator = TurretEstimator()
    private val fallbackSignal = FallbackSignal()
    private val feedbackFallbackSignal = FallbackSignal()
    private val jamSignal = FaultSignal { Feedback.signal(FeedbackEvent.TURRET_JAM) }
    val feedback = TurretFeedbackMonitor()
    private var volts = Double.NaN

    var requestedMode: TurretMode = TurretMode.FIXED
    var mode: TurretMode = TurretMode.FIXED
        private set

    override var disabled: Boolean = false
    override var forceManual: Boolean = false

    private var started = false
    private var seedPending = false
    private var pwmOn = true
    private var lastSec = Double.NaN

    // AIM input
    private var aimFieldDeg = Double.NaN
    private var aimRobotHeadingDeg = Double.NaN
    private var aimValid = false
    private var aimSetSec = Double.NEGATIVE_INFINITY

    // MANUAL state
    private var manualDeg = 0.0
    private var stick = 0.0

    /** Resolved goal before the slew limit. */
    var goalDeg: Double = 0.0
        private set

    /** Command after slew and clamps, turret degrees. */
    var commandDeg: Double = 0.0
        private set

    /** Open-loop estimate of where the turret actually is (lag-modeled, [TurretEstimator]). */
    val estimatedDeg: Double get() = estimator.estimateDeg

    /** Analog-measured angle, NaN without healthy feedback. */
    var measuredDeg: Double = Double.NaN
        private set

    val feedbackRejected: Boolean get() = feedback.rejected

    val jammed: Boolean get() = feedback.jammed

    var position: Double = 0.5
        private set

    /** Best available angle: measured if trusted, else the estimate. */
    val angleDeg: Double get() = if (measuredDeg.isFinite()) measuredDeg else estimatedDeg

    /** Aim-ready: on the goal within tolerance (measured when feedback is trusted) and not jammed. */
    val atTarget: Boolean
        get() {
            if (feedback.jammed) return false
            val tolerance = if (measuredDeg.isFinite()) TurretConfig.analogToleranceDeg else TurretConfig.toleranceDeg
            return abs(angleDeg - goalDeg) <= tolerance
        }

    override val health: Health
        get() = when {
            left == null && right == null -> Health.ABSENT
            disabled -> Health.DISABLED
            feedback.jammed -> Health.FAULT
            left == null || right == null || feedbackRejected || mode != requestedMode -> Health.DEGRADED
            else -> Health.OK
        }

    /**
     * AIM input, call every loop while aiming: the field direction to the target and the robot
     * heading, both degrees CCW. [valid] false (unknown alliance, localization lost) falls back.
     */
    fun aimAt(targetFieldDeg: Double, robotHeadingDeg: Double, valid: Boolean = true) {
        aimFieldDeg = targetFieldDeg
        aimRobotHeadingDeg = robotHeadingDeg
        aimValid = valid && targetFieldDeg.isFinite() && robotHeadingDeg.isFinite()
        aimSetSec = clock.seconds()
    }

    /** MANUAL stick input in [-1, 1], positive = counter-clockwise. */
    fun nudge(stickValue: Double) {
        stick = if (stickValue.isFinite()) stickValue.coerceIn(-1.0, 1.0) else 0.0
    }

    /** Step one level down the fallback chain (gamepad2). */
    fun fallBack() {
        requestedMode = when (requestedMode) {
            TurretMode.AIM -> TurretMode.FIXED
            TurretMode.FIXED, TurretMode.MANUAL -> TurretMode.MANUAL
        }
    }

    override fun start() {
        started = true
        seedPending = true
    }

    override fun reset() {
        refreshMapping()
        requestedMode = TurretMode.FIXED
        mode = TurretMode.FIXED
        started = false
        seedPending = false
        lastSec = Double.NaN
        aimValid = false
        aimSetSec = Double.NEGATIVE_INFINITY
        stick = 0.0
        val center = mapping.clamp(TurretConfig.fixedDeg)
        manualDeg = center
        goalDeg = center
        commandDeg = center
        estimator.reset(center)
        measuredDeg = Double.NaN
        volts = Double.NaN
        feedback.reset()
        if (encoder == null && TurretConfig.analogEnabled) feedback.markNoDevice()
        position = mapping.positionFor(center).coerceIn(0.0, 1.0)
        slew.reset(center)
        fallbackSignal.reset()
        feedbackFallbackSignal.reset()
        jamSignal.reset()
        encoder?.reset()
        left?.invalidate()
        right?.invalidate()
        pwmOn = true
    }

    override fun read() {
        val enc = encoder ?: return
        if (feedbackRejected) {
            measuredDeg = Double.NaN
            return
        }
        enc.maxVoltage = TurretConfig.analogMaxVoltage
        enc.inverted = TurretConfig.analogInverted
        enc.read()
        volts = enc.voltage
        measuredDeg = if (volts.isFinite()) {
            TurretFeedbackMonitor.measuredTurretDeg(
                enc.angleDeg, TurretConfig.analogZeroServoDeg, TurretConfig.ratio, TurretConfig.inverted, commandDeg,
            )
        } else {
            Double.NaN
        }
    }

    override fun update() {
        val now = clock.seconds()
        val dt = if (lastSec.isNaN()) 0.0 else (now - lastSec).coerceIn(0.0, 0.1)
        lastSec = now
        refreshMapping()

        val aimFresh = aimValid && now - aimSetSec <= TurretConfig.aimStaleMs / 1000.0
        mode = when {
            forceManual -> TurretMode.MANUAL
            requestedMode == TurretMode.AIM && !aimFresh -> TurretMode.FIXED
            else -> requestedMode
        }
        fallbackSignal.update(mode != requestedMode)
        feedbackFallbackSignal.update(feedbackRejected)

        if (mode != TurretMode.MANUAL) manualDeg = commandDeg
        goalDeg = when (mode) {
            TurretMode.AIM -> mapping.resolve(aimFieldDeg - aimRobotHeadingDeg, commandDeg)
            TurretMode.FIXED -> mapping.resolve(TurretConfig.fixedDeg, commandDeg)
            TurretMode.MANUAL -> {
                manualDeg = mapping.clamp(manualDeg + stick * TurretConfig.manualRateDegPerSec * dt)
                manualDeg
            }
        }
        if (!goalDeg.isFinite()) goalDeg = commandDeg

        if (!started || disabled) {
            // Hold the seeded command; nothing moves before start.
            slew.reset(commandDeg)
            feedback.pause()
            jamSignal.update(false)
            return
        }

        if (seedPending) {
            if (encoder == null || feedbackRejected) {
                seedPending = false
            } else if (measuredDeg.isFinite()) {
                // Limp in INIT: the estimate starts where the turret actually is, not at the assumed
                // center, so arrival is judged on the real move. The command is left alone: a
                // miscalibrated reading must never swing the turret.
                seedPending = false
                estimator.reset(mapping.clamp(measuredDeg))
            }
        }

        if (feedback.jammed && measuredDeg.isFinite()) {
            // Stop pushing into whatever blocks the turret: hold where it actually is.
            commandDeg = mapping.clamp(measuredDeg)
            slew.reset(commandDeg)
            estimator.reset(commandDeg)
        } else {
            slew.rate = TurretConfig.slewDegPerSec
            commandDeg = mapping.clamp(slew.step(goalDeg, dt))
            estimator.step(commandDeg, dt, TurretConfig.estimatedSpeedDegPerSec, TurretConfig.estimatedLagMs)
        }
        position = mapping.positionFor(commandDeg).coerceIn(0.0, 1.0)

        checkFeedback(now)
        jamSignal.update(feedback.jammed)
    }

    override fun write() {
        if (!started) return
        if (disabled) {
            if (pwmOn) {
                left?.disable()
                right?.disable()
                pwmOn = false
            }
            return
        }
        if (!pwmOn) {
            left?.enable()
            right?.enable()
            pwmOn = true
        }
        left?.position = position
        val r = (if (TurretConfig.mirrored) 1.0 - position else position) + TurretConfig.rightTrim
        right?.position = r.coerceIn(0.0, 1.0)
    }

    override fun telemetry(telemetry: Telemetry) {
        telemetry.addData(
            "Turret", "%s %s(req %s) goal %.1f cmd %.1f est %.1f meas %.1f fb %s%s",
            health, mode, requestedMode, goalDeg, commandDeg, estimatedDeg, measuredDeg,
            feedback.fault, if (feedback.jammed) " JAM" else "",
        )
        if (feedback.hint != TurretFeedbackHint.NONE) telemetry.addData("Turret feedback", feedback.hint.message)
    }

    private fun checkFeedback(now: Double) {
        if (encoder == null || feedbackRejected) return
        TurretConfig.feedbackParams(feedback.params)
        val expected = TurretFeedbackMonitor.expectedVolts(
            commandDeg, TurretConfig.analogZeroServoDeg, TurretConfig.ratio, TurretConfig.inverted,
            TurretConfig.analogInverted, TurretConfig.analogMaxVoltage,
        )
        val mirrored = TurretFeedbackMonitor.looksMirrored(
            encoder.angleDeg, TurretConfig.analogZeroServoDeg, TurretConfig.ratio, TurretConfig.inverted,
            commandDeg, TurretConfig.analogToleranceDeg,
        )
        feedback.update(now, volts, expected, measuredDeg, commandDeg, estimatedDeg, mirrored)
        if (feedbackRejected) {
            if (feedback.fault == TurretFeedbackFault.IMPLAUSIBLE && feedback.hint == TurretFeedbackHint.MISMATCH && mirrored) {
                feedback.hint = TurretFeedbackHint.MIRRORED
            }
            measuredDeg = Double.NaN
            val why = if (feedback.hint != TurretFeedbackHint.NONE) ": ${feedback.hint.message}" else ""
            Robot.warn("turret feedback ${feedback.fault}$why; open loop")
        }
    }

    private fun refreshMapping() = mapping.loadFrom(TurretConfig)
}
