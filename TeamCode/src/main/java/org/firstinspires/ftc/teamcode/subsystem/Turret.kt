package org.firstinspires.ftc.teamcode.subsystem

import com.bylazar.configurables.annotations.Configurable
import com.qualcomm.robotcore.hardware.AnalogInput
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.control.TimeSource
import org.firstinspires.ftc.teamcode.core.Devices
import org.firstinspires.ftc.teamcode.core.HardwareNames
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
    /** Programmed Axon range, servo degrees: 180 or 355 (unknown until the robot exists). */
    @JvmField var servoRangeDeg = 355.0
    /** Servo position at turret 0 (facing robot forward). */
    @JvmField var centerPosition = 0.5
    @JvmField var inverted = false
    /** Right servo gets 1 - p (servos face each other) instead of the same PWM. */
    @JvmField var mirrored = false
    /** Trim added to every right-servo position, to remove gear-mesh fight between the two. */
    @JvmField var rightTrim = 0.0

    @JvmField var softMinDeg = -150.0
    @JvmField var softMaxDeg = 150.0

    /** FIXED mode angle. */
    @JvmField var fixedDeg = 0.0
    /** MANUAL nudge rate at full stick. */
    @JvmField var manualRateDegPerSec = 90.0
    /** Command slew limit, turret degrees per second. */
    @JvmField var slewDegPerSec = 360.0
    /** Modeled turret speed for the open-loop position estimate. */
    @JvmField var estimatedSpeedDegPerSec = 400.0
    @JvmField var toleranceDeg = 2.0
    /** AIM target older than this falls back to FIXED. */
    @JvmField var aimStaleMs = 250.0

    // Optional Axon analog feedback (only if the wire is connected to an analog port)
    @JvmField var analogEnabled = false
    @JvmField var analogMaxVoltage = 3.3
    /** Servo-degree reading at turret 0. */
    @JvmField var analogZeroServoDeg = 180.0
    @JvmField var analogInverted = false
    /** Estimate vs feedback disagreement that, held for [analogMismatchMs], rejects the sensor. */
    @JvmField var analogMismatchDeg = 15.0
    @JvmField var analogMismatchMs = 500.0

    init {
        Tunables.register("turret.ratio", ::ratio)
        Tunables.register("turret.servoRangeDeg", ::servoRangeDeg)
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
        Tunables.register("turret.toleranceDeg", ::toleranceDeg)
        Tunables.register("turret.aimStaleMs", ::aimStaleMs)
        Tunables.register("turret.analogEnabled", ::analogEnabled)
        Tunables.register("turret.analogMaxVoltage", ::analogMaxVoltage)
        Tunables.register("turret.analogZeroServoDeg", ::analogZeroServoDeg)
        Tunables.register("turret.analogInverted", ::analogInverted)
        Tunables.register("turret.analogMismatchDeg", ::analogMismatchDeg)
        Tunables.register("turret.analogMismatchMs", ::analogMismatchMs)
    }
}

/**
 * Servo turret: two ganged Axon Minis (same PWM, or mirrored), open loop with an optional analog
 * feedback check.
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
 * [Health.ABSENT]. Analog feedback NaN or disagreeing with the estimate is ignored from then on.
 * [disabled]: PWM off (limp). No motion before [start] (also covers auto INIT, LESSONS 22).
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
    private val fallbackSignal = FallbackSignal()

    var requestedMode: TurretMode = TurretMode.FIXED
    var mode: TurretMode = TurretMode.FIXED
        private set

    override var disabled: Boolean = false
    override var forceManual: Boolean = false

    private var started = false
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

    /** Open-loop estimate of where the turret actually is. */
    var estimatedDeg: Double = 0.0
        private set

    /** Analog-measured angle, NaN without healthy feedback. */
    var measuredDeg: Double = Double.NaN
        private set

    var feedbackRejected: Boolean = false
        private set
    private var mismatchSinceSec = Double.NaN

    var position: Double = 0.5
        private set

    /** Best available angle: measured if trusted, else the estimate. */
    val angleDeg: Double get() = if (measuredDeg.isFinite()) measuredDeg else estimatedDeg

    val atTarget: Boolean get() = abs(angleDeg - goalDeg) <= TurretConfig.toleranceDeg

    override val health: Health
        get() = when {
            left == null && right == null -> Health.ABSENT
            disabled -> Health.DISABLED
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
    }

    override fun reset() {
        refreshMapping()
        requestedMode = TurretMode.FIXED
        mode = TurretMode.FIXED
        started = false
        lastSec = Double.NaN
        aimValid = false
        aimSetSec = Double.NEGATIVE_INFINITY
        stick = 0.0
        val center = mapping.clamp(TurretConfig.fixedDeg)
        manualDeg = center
        goalDeg = center
        commandDeg = center
        estimatedDeg = center
        measuredDeg = Double.NaN
        feedbackRejected = false
        mismatchSinceSec = Double.NaN
        position = mapping.positionFor(center).coerceIn(0.0, 1.0)
        slew.reset(center)
        fallbackSignal.reset()
        encoder?.reset()
        left?.invalidate()
        right?.invalidate()
        pwmOn = true
    }

    override fun read() {
        val enc = encoder ?: return
        if (feedbackRejected) return
        enc.maxVoltage = TurretConfig.analogMaxVoltage
        enc.inverted = TurretConfig.analogInverted
        enc.read()
        val servoDeg = TurretMapping.wrap180(enc.angleDeg - TurretConfig.analogZeroServoDeg)
        val turret = (if (TurretConfig.inverted) -1.0 else 1.0) * servoDeg * TurretConfig.ratio
        measuredDeg = if (enc.voltage.isFinite() && turret.isFinite()) turret else Double.NaN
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
        fallbackSignal.update(mode != requestedMode || feedbackRejected)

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
            return
        }

        slew.rate = TurretConfig.slewDegPerSec
        commandDeg = mapping.clamp(slew.step(goalDeg, dt))
        position = mapping.positionFor(commandDeg).coerceIn(0.0, 1.0)

        val maxStep = TurretConfig.estimatedSpeedDegPerSec * dt
        estimatedDeg += (commandDeg - estimatedDeg).coerceIn(-maxStep, maxStep)

        checkFeedback(now)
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
            "Turret", "%s %s(req %s) goal %.1f cmd %.1f est %.1f meas %.1f",
            health, mode, requestedMode, goalDeg, commandDeg, estimatedDeg, measuredDeg,
        )
    }

    private fun checkFeedback(now: Double) {
        if (encoder == null || feedbackRejected) return
        val settled = abs(estimatedDeg - commandDeg) < TurretConfig.toleranceDeg
        val bad = !measuredDeg.isFinite() ||
            (settled && abs(measuredDeg - estimatedDeg) > TurretConfig.analogMismatchDeg)
        if (!bad) {
            mismatchSinceSec = Double.NaN
            return
        }
        if (mismatchSinceSec.isNaN()) mismatchSinceSec = now
        if (now - mismatchSinceSec >= TurretConfig.analogMismatchMs / 1000.0) {
            feedbackRejected = true
            measuredDeg = Double.NaN
        }
    }

    private fun refreshMapping() {
        mapping.ratio = TurretConfig.ratio
        mapping.servoRangeDeg = TurretConfig.servoRangeDeg
        mapping.centerPosition = TurretConfig.centerPosition
        mapping.inverted = TurretConfig.inverted
        mapping.softMinDeg = TurretConfig.softMinDeg
        mapping.softMaxDeg = TurretConfig.softMaxDeg
    }
}
