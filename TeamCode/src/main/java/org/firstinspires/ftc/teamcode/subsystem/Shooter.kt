package org.firstinspires.ftc.teamcode.subsystem

import com.bylazar.configurables.annotations.Configurable
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.control.CurrentLimiter
import org.firstinspires.ftc.teamcode.control.ShotEnvelope
import org.firstinspires.ftc.teamcode.control.ShotModel
import org.firstinspires.ftc.teamcode.control.ShotTable
import org.firstinspires.ftc.teamcode.control.TimeSource
import org.firstinspires.ftc.teamcode.core.Devices
import org.firstinspires.ftc.teamcode.core.HardwareNames
import org.firstinspires.ftc.teamcode.core.ISubsystem
import org.firstinspires.ftc.teamcode.core.Robot
import org.firstinspires.ftc.teamcode.core.Tunables
import org.firstinspires.ftc.teamcode.core.io.CachedMotor
import org.firstinspires.ftc.teamcode.feedback.Feedback
import org.firstinspires.ftc.teamcode.feedback.FeedbackEvent
import kotlin.math.max

/**
 * Every shooter tunable. Speeds are FLYWHEEL rpm (motor rpm x 2/3, 4000 max).
 * Tunables keys are `shooter.<field>`.
 */
@Configurable
object ShooterConfig {
    // Feedforward-first velocity law (power per flywheel rpm). kV ~ 1 / MAX_FLYWHEEL_RPM to start.
    @JvmField var kS = 0.03
    @JvmField var kV = 1.0 / 4000.0
    @JvmField var kA = 0.0
    @JvmField var kP = 0.0008
    /**
     * kS and kV are measured (the Flywheel Auto Tune sets this with them). Open-loop shots then
     * use kS + kV x rpm; until then the preset powers below.
     */
    @JvmField var feedforwardTuned = false

    /** Setpoint ramp, rpm per second. 0 = step (kA then does nothing). */
    @JvmField var rampRpmPerSec = 0.0

    // Presets (distances; the rpm comes from the shot model, see [presetRpm]) and idle
    /**
     * NEAR preset distance to the CELL opening (in): the widest rpm window on our half, about
     * 3020 rpm (354 rpm window) straight on with the default shot model.
     */
    @JvmField var nearDistanceIn = 50.0
    /** FAR preset distance (in): about 3190 rpm, a 168 rpm window straight on (wider off-axis). */
    @JvmField var farDistanceIn = 90.0
    /** Idle speed while "idle" is on and no shot is requested. 0 = coast. */
    @JvmField var idleRpm = 1200.0
    /** Owner: idle on by default (shorter spin-up). Teleop also follows TeleopConfig.idleBetweenShots. */
    @JvmField var idleEnabled = true
    /** Idle cap while the battery is low. 0 (default) = idle turns off on a low battery. */
    @JvmField var lowBatteryIdleRpm = 0.0

    // Readiness and shot detection
    @JvmField var readyToleranceRpm = 80.0
    /** Once ready, stay ready within this band. Must stay below [shotDipRpm]. */
    @JvmField var readyExitToleranceRpm = 150.0
    @JvmField var readyHoldMs = 120.0
    @JvmField var minReadyRpm = 500.0
    @JvmField var shotDipRpm = 200.0
    @JvmField var shotMinIntervalMs = 150.0

    // Distance -> rpm table (measured points, inches -> flywheel rpm). Unused slots: distance <= 0.
    // While every slot is unused, the table is seeded from the physics model (ShotEnvelope, keys
    // `shot.*`) across the legal envelope, so the first real captures replace the whole seed.
    @JvmField var lutD0 = 0.0
    @JvmField var lutRpm0 = 0.0
    @JvmField var lutD1 = 0.0
    @JvmField var lutRpm1 = 0.0
    @JvmField var lutD2 = 0.0
    @JvmField var lutRpm2 = 0.0
    @JvmField var lutD3 = 0.0
    @JvmField var lutRpm3 = 0.0
    @JvmField var lutD4 = 0.0
    @JvmField var lutRpm4 = 0.0
    @JvmField var lutD5 = 0.0
    @JvmField var lutRpm5 = 0.0

    // Optional current-limited spin-up (control.CurrentLimiter). 0 = off.
    @JvmField var spinUpCurrentLimitAmps = 0.0
    @JvmField var spinUpRecoveryPerSec = 6.0

    // Current sampling: getCurrent() costs a Lynx round trip; throttled and staggered.
    @JvmField var currentPeriodMs = 100.0
    @JvmField var currentPhaseLeftMs = 0.0
    @JvmField var currentPhaseRightMs = 50.0

    // Failsafe cutoffs (<= 0 disables each)
    @JvmField var overspeedRpm = 4400.0
    /**
     * Jam (JAM): commanded at least [stallMinPower], raw encoder below [stallRpm] (or no reading),
     * and a per-motor current sample at least [jamStallFraction] x commanded power x
     * [stallCurrentAmps], held for [jamMs]. Relative to power so the NEAR preset (0.82 x 9.2 A =
     * 7.5 A jammed) trips too. A jammed wheel reads 0 rpm like a dead encoder, but its current keeps
     * it out of the dead-sensor fallback; the test also runs in open loop, and a dead encoder at
     * free-spin current (1-2 A) stays DEGRADED.
     * Spin-up surges are covered by [jamBlankingMs] plus [jamMs]. 0 in any of the three disables it.
     */
    @JvmField var jamStallFraction = 0.6
    /** One flywheel motor's stall current at full power, amps (spec sheet or measured). */
    @JvmField var stallCurrentAmps = 9.2
    /** Jam current floor, amps: above free-spin draw, so idle power (~0.33) never trips. */
    @JvmField var jamMinAmps = 2.5
    @JvmField var jamMs = 500.0
    /** Jam test ignores this long after power comes up or a fault clears (spin-up surge). */
    @JvmField var jamBlankingMs = 400.0
    /** A JAM clears itself after this long (a retry), at most [jamMaxRetries] times until gamepad2 clear. */
    @JvmField var jamCooldownMs = 2000.0
    @JvmField var jamMaxRetries = 2
    /**
     * Hard cap behind the jam test: per-motor current held above this for [overcurrentMs] cuts
     * power (OVERCURRENT) whatever the speed or power. Latches until release or gamepad2 clear.
     */
    @JvmField var overcurrentAmps = 7.0
    @JvmField var overcurrentMs = 1000.0
    @JvmField var stallMinPower = 0.3
    @JvmField var stallRpm = 150.0
    @JvmField var stallMs = 1000.0
    /** A STALL fault clears itself after this long (a retry). 0 = only on release or gamepad2 clear. */
    @JvmField var stallClearMs = 3000.0
    /** A sample more than this far from the last one is rejected as a glitch. */
    @JvmField var maxVelocityJumpRpm = 1500.0
    /** Consecutive bad velocity samples before falling back to open loop. */
    @JvmField var sensorDeadLoops = 10
    /** Spin-up longer than this sets [Shooter.spinUpTimedOut] (gamepad2 may then feed manually). */
    @JvmField var spinUpTimeoutMs = 2500.0
    /** Open-loop fallback counts as "ready" after spinning this long. */
    @JvmField var openLoopSpinUpMs = 1500.0
    /**
     * Dead encoder: commanded at least [deadSensorMinPower] while the raw speed stays within
     * [deadSensorMaxRpm] of zero for [deadSensorMs]. Keep [deadSensorMs] below [stallMs].
     */
    @JvmField var deadSensorMinPower = 0.3
    @JvmField var deadSensorMaxRpm = 30.0
    @JvmField var deadSensorMs = 500.0
    /**
     * Back to closed loop from a dead-sensor verdict: raw speed at least [sensorRecoverFraction] of
     * the feedforward speed for the applied power, (power - kS) / kV, for [sensorRecoverLoops]
     * loops in a row (a jam that read as a dead encoder, then cleared). 0 in either disables it.
     */
    @JvmField var sensorRecoverFraction = 0.5
    @JvmField var sensorRecoverLoops = 25
    /**
     * Open-loop shot power at the NEAR and FAR preset speeds while DEGRADED (dead sensor or gamepad2
     * manual), used only until [feedforwardTuned]: any target gets the line through these two
     * points. About kS + kV x the preset rpm with the default law (NEAR 50 in about 3020 rpm, FAR
     * 90 in about 3190 rpm); retune with the presets.
     */
    @JvmField var degradedNearPower = 0.785
    @JvmField var degradedFarPower = 0.83

    // Hardware directions and encoder source
    @JvmField var leftReversed = true
    @JvmField var rightReversed = false
    /** Which motor port carries the flywheel encoder. Both = average. */
    @JvmField var encoderOnLeft = true
    @JvmField var encoderOnRight = false
    /** Flip the measured speed sign so forward flywheel rotation reads positive. */
    @JvmField var encoderReversed = false

    init {
        Tunables.register("shooter.kS", ::kS)
        Tunables.register("shooter.kV", ::kV)
        Tunables.register("shooter.kA", ::kA)
        Tunables.register("shooter.kP", ::kP)
        Tunables.register("shooter.feedforwardTuned", ::feedforwardTuned)
        Tunables.register("shooter.rampRpmPerSec", ::rampRpmPerSec)
        Tunables.register("shooter.nearDistanceIn", ::nearDistanceIn)
        Tunables.register("shooter.farDistanceIn", ::farDistanceIn)
        Tunables.register("shooter.idleRpm", ::idleRpm)
        Tunables.register("shooter.idleEnabled", ::idleEnabled)
        Tunables.register("shooter.lowBatteryIdleRpm", ::lowBatteryIdleRpm)
        Tunables.register("shooter.readyToleranceRpm", ::readyToleranceRpm)
        Tunables.register("shooter.readyExitToleranceRpm", ::readyExitToleranceRpm)
        Tunables.register("shooter.readyHoldMs", ::readyHoldMs)
        Tunables.register("shooter.minReadyRpm", ::minReadyRpm)
        Tunables.register("shooter.shotDipRpm", ::shotDipRpm)
        Tunables.register("shooter.shotMinIntervalMs", ::shotMinIntervalMs)
        with(ShotEnvelope.model) {
            Tunables.register("shot.launchAngleDeg", ::launchAngleDeg)
            Tunables.register("shot.exitHeightIn", ::exitHeightIn)
            Tunables.register("shot.wheelDiameterMm", ::wheelDiameterMm)
            Tunables.register("shot.slipEfficiency", ::slipEfficiency)
            Tunables.register("shot.maxRpm", ::maxRpm)
            Tunables.register("shot.ballRadiusIn", ::ballRadiusIn)
            Tunables.register("shot.dragPerIn", ::dragPerIn)
            Tunables.register("shot.openingBottomIn", ::openingBottomIn)
            Tunables.register("shot.openingHeightIn", ::openingHeightIn)
            Tunables.register("shot.openingWidthIn", ::openingWidthIn)
            Tunables.register("shot.openingTiltDeg", ::openingTiltDeg)
            Tunables.register("shot.cellDepthIn", ::cellDepthIn)
            Tunables.register("shot.edgeMarginIn", ::edgeMarginIn)
            Tunables.register("shot.wallRestitution", ::wallRestitution)
            Tunables.register("shot.minWindowRpm", ::minWindowRpm)
        }
        Tunables.register("shooter.lutD0", ::lutD0)
        Tunables.register("shooter.lutRpm0", ::lutRpm0)
        Tunables.register("shooter.lutD1", ::lutD1)
        Tunables.register("shooter.lutRpm1", ::lutRpm1)
        Tunables.register("shooter.lutD2", ::lutD2)
        Tunables.register("shooter.lutRpm2", ::lutRpm2)
        Tunables.register("shooter.lutD3", ::lutD3)
        Tunables.register("shooter.lutRpm3", ::lutRpm3)
        Tunables.register("shooter.lutD4", ::lutD4)
        Tunables.register("shooter.lutRpm4", ::lutRpm4)
        Tunables.register("shooter.lutD5", ::lutD5)
        Tunables.register("shooter.lutRpm5", ::lutRpm5)
        Tunables.register("shooter.spinUpCurrentLimitAmps", ::spinUpCurrentLimitAmps)
        Tunables.register("shooter.spinUpRecoveryPerSec", ::spinUpRecoveryPerSec)
        Tunables.register("shooter.currentPeriodMs", ::currentPeriodMs)
        Tunables.register("shooter.currentPhaseLeftMs", ::currentPhaseLeftMs)
        Tunables.register("shooter.currentPhaseRightMs", ::currentPhaseRightMs)
        Tunables.register("shooter.overspeedRpm", ::overspeedRpm)
        Tunables.register("shooter.jamStallFraction", ::jamStallFraction)
        Tunables.register("shooter.stallCurrentAmps", ::stallCurrentAmps)
        Tunables.register("shooter.jamMinAmps", ::jamMinAmps)
        Tunables.register("shooter.jamMs", ::jamMs)
        Tunables.register("shooter.jamBlankingMs", ::jamBlankingMs)
        Tunables.register("shooter.jamCooldownMs", ::jamCooldownMs)
        Tunables.register("shooter.jamMaxRetries", ::jamMaxRetries)
        Tunables.register("shooter.overcurrentAmps", ::overcurrentAmps)
        Tunables.register("shooter.overcurrentMs", ::overcurrentMs)
        Tunables.register("shooter.stallMinPower", ::stallMinPower)
        Tunables.register("shooter.stallRpm", ::stallRpm)
        Tunables.register("shooter.stallMs", ::stallMs)
        Tunables.register("shooter.stallClearMs", ::stallClearMs)
        Tunables.register("shooter.maxVelocityJumpRpm", ::maxVelocityJumpRpm)
        Tunables.register("shooter.sensorDeadLoops", ::sensorDeadLoops)
        Tunables.register("shooter.spinUpTimeoutMs", ::spinUpTimeoutMs)
        Tunables.register("shooter.openLoopSpinUpMs", ::openLoopSpinUpMs)
        Tunables.register("shooter.deadSensorMinPower", ::deadSensorMinPower)
        Tunables.register("shooter.deadSensorMaxRpm", ::deadSensorMaxRpm)
        Tunables.register("shooter.deadSensorMs", ::deadSensorMs)
        Tunables.register("shooter.sensorRecoverFraction", ::sensorRecoverFraction)
        Tunables.register("shooter.sensorRecoverLoops", ::sensorRecoverLoops)
        Tunables.register("shooter.degradedNearPower", ::degradedNearPower)
        Tunables.register("shooter.degradedFarPower", ::degradedFarPower)
        Tunables.register("shooter.leftReversed", ::leftReversed)
        Tunables.register("shooter.rightReversed", ::rightReversed)
        Tunables.register("shooter.encoderOnLeft", ::encoderOnLeft)
        Tunables.register("shooter.encoderOnRight", ::encoderOnRight)
        Tunables.register("shooter.encoderReversed", ::encoderReversed)
    }

    /** Copies the jam settings into [into] (no allocation; called every loop). */
    fun jamParams(into: ShooterGuard.JamParams) {
        into.stallFraction = jamStallFraction
        into.stallCurrentAmps = stallCurrentAmps
        into.minAmps = jamMinAmps
        into.sec = jamMs / 1000.0
        into.blankingSec = jamBlankingMs / 1000.0
        into.rpm = stallRpm
        into.minPower = stallMinPower
        into.cooldownSec = jamCooldownMs / 1000.0
        into.maxRetries = jamMaxRetries
    }

    /** Copies the dead-sensor settings into [into] (no allocation; called every loop). */
    fun deadSensorParams(into: DeadSensorDetector.Params) {
        into.minPower = deadSensorMinPower
        into.maxRpm = deadSensorMaxRpm
        into.deadSec = deadSensorMs / 1000.0
        // Same current line as the jam test; jam test off = no gate.
        val jamOn = jamStallFraction > 0.0 && stallCurrentAmps > 0.0 && jamMs > 0.0
        into.loadedFraction = if (jamOn) jamStallFraction else 0.0
        into.stallAmps = stallCurrentAmps
        into.loadedMinAmps = jamMinAmps
        into.kS = kS
        into.kV = kV
        into.recoverFraction = sensorRecoverFraction
        into.recoverLoops = sensorRecoverLoops
    }

    /**
     * Flywheel rpm of [preset]: the center of the shot model's scoring window ([ShotEnvelope]) at
     * the preset distance, straight on, clamped into the envelope and capped at its maxRpm.
     * Follows `shot.*` retuning, no stored rpm. An unusable model (no window) gives its maxRpm, so
     * the fallback still spins. While the robot's model is still building its table in the
     * background (geometry changed), the last good value, or [DEFAULT_NEAR_RPM] / [DEFAULT_FAR_RPM].
     */
    @JvmOverloads
    fun presetRpm(preset: ShotPreset, model: ShotModel = ShotEnvelope.model): Double {
        var d = when (preset) {
            ShotPreset.NEAR -> nearDistanceIn
            ShotPreset.FAR -> farDistanceIn
        }
        val lo = model.minRangeIn
        val hi = model.maxRangeIn
        if (lo.isFinite() && hi.isFinite()) d = d.coerceIn(lo, hi)
        val rpm = model.flywheelRpm(d)
        val cap = if (model.maxRpm.isFinite() && model.maxRpm > 0.0) model.maxRpm else FlywheelMath.MAX_FLYWHEEL_RPM
        if (rpm.isFinite() && rpm > 0.0) {
            val out = minOf(rpm, cap)
            if (model === ShotEnvelope.model) lastPresetRpm[preset.ordinal] = out
            return out
        }
        if (model.isNonBlocking && (!model.isReady || model.buildFailed)) {
            val last = if (model === ShotEnvelope.model) lastPresetRpm[preset.ordinal] else Double.NaN
            if (last.isFinite()) return last
            return minOf(if (preset == ShotPreset.NEAR) DEFAULT_NEAR_RPM else DEFAULT_FAR_RPM, cap)
        }
        return cap
    }

    private val lastPresetRpm = DoubleArray(ShotPreset.values().size) { Double.NaN }

    /** NEAR preset rpm with the default shot model, used only while its table is not built yet (or cannot be built). */
    const val DEFAULT_NEAR_RPM = 3020.0
    /** FAR preset rpm with the default shot model, used only while its table is not built yet (or cannot be built). */
    const val DEFAULT_FAR_RPM = 3190.0

    /** True once any lut slot holds a measured point (the Shot Table Tuner or a hand edit). */
    fun hasMeasuredTable(): Boolean =
        slotSet(lutD0, lutRpm0) || slotSet(lutD1, lutRpm1) || slotSet(lutD2, lutRpm2) ||
            slotSet(lutD3, lutRpm3) || slotSet(lutD4, lutRpm4) || slotSet(lutD5, lutRpm5)

    private fun slotSet(d: Double, rpm: Double) = d > 0.0 && rpm > 0.0 && d.isFinite() && rpm.isFinite()

    /**
     * Flywheel rpm for [distanceIn]: [table] once a slot is measured (distance only), else the shot
     * model's window center directly, at [approachDeg] off the opening's axis (0 = straight on;
     * off-axis windows differ). The seed table's straight lines between 6 points would cut across
     * the curved rpm-vs-distance of the model at close range. NaN when neither has one.
     * Allocation-free.
     */
    @JvmOverloads
    fun rpmForDistance(table: ShotTable, distanceIn: Double, approachDeg: Double = 0.0): Double =
        if (hasMeasuredTable()) {
            table.velocityAt(distanceIn)
        } else {
            ShotEnvelope.model.flywheelRpm(distanceIn, if (approachDeg.isFinite()) approachDeg else 0.0)
        }

    /**
     * Table from the lut slots, or the physics seed ([ShotEnvelope]) while no slot is set (shown
     * on telemetry and kept for tuners; [rpmForDistance] reads the model itself while unmeasured).
     * Allocates: call at init or on a tuner apply.
     */
    fun buildShotTable(): ShotTable {
        val table = ShotTable()
        val ds = doubleArrayOf(lutD0, lutD1, lutD2, lutD3, lutD4, lutD5)
        val rs = doubleArrayOf(lutRpm0, lutRpm1, lutRpm2, lutRpm3, lutRpm4, lutRpm5)
        for (i in ds.indices) {
            if (ds[i] > 0.0 && rs[i] > 0.0 && ds[i].isFinite() && rs[i].isFinite()) table.capture(ds[i], rs[i], 0.0)
        }
        if (table.isEmpty) {
            val n = ShotEnvelope.model.seed(ds, rs)
            for (i in 0 until n) if (rs[i].isFinite() && rs[i] > 0.0) table.capture(ds[i], rs[i], 0.0)
        }
        return table
    }
}

/** Fallback shots at fixed distances ([ShooterConfig.presetRpm]) when distance is unknown or the table is empty. */
enum class ShotPreset { NEAR, FAR }

/**
 * Twin-motor flywheel (fixed hood). The small feed roller rides the flywheel shaft, so feeding is
 * only the [Feeder] gate.
 *
 * Control: [FlywheelLaw] on a ramped setpoint, optionally capped by [CurrentLimiter] during
 * spin-up. Readiness ([isReady]) and shot counting ([shotCount]) compare against the final target.
 *
 * Failsafes:
 * - Either motor missing: runs on the other one; both missing: [Health.ABSENT], does nothing.
 * - Dead speed sensor ([Health.DEGRADED], FALLBACK_ENGAGED once): velocity NaN or glitching for
 *   [ShooterConfig.sensorDeadLoops] loops, or frozen near zero while powered ([DeadSensorDetector],
 *   an unplugged encoder, never while the current says the wheel is loaded). Open loop at the
 *   feedforward power for the target, or the preset powers until it is tuned ([OpenLoopPower]); readiness becomes time based. Back to closed loop once the
 *   encoder reads a plausible speed for the applied power for [ShooterConfig.sensorRecoverLoops]
 *   loops (a cleared jam); a dead encoder stays open loop until [reset].
 * - Overspeed, jam, overcurrent hard cap, stall or reversed rotation ([ShooterGuard]): power 0,
 *   [Health.FAULT], SHOOTER_FAULT once, until the shot request is released (idle does not hold
 *   it), the whole target drops to zero, [clearFault], for a STALL [ShooterConfig.stallClearMs],
 *   or for a JAM [ShooterConfig.jamCooldownMs] up to [ShooterConfig.jamMaxRetries] times. The jam
 *   test is power-relative and runs in open loop too, so a jam that dropped the shooter into the
 *   dead-sensor fallback is still cut while a dead encoder at free-spin current keeps shooting.
 * - Low battery: idle capped at [ShooterConfig.lowBatteryIdleRpm]. Slow loops shed current reads.
 * - Speed is signed: a wheel spinning backwards never reads as ready.
 * - [forceManual]: gamepad2 open-loop mode (same as the sensor fallback). [disabled]: power 0.
 * - No motor power before [start].
 */
class Shooter(
    hardwareMap: HardwareMap,
    private val clock: TimeSource = TimeSource.SYSTEM,
) : ISubsystem, Guarded {
    private val left: CachedMotor? =
        Devices.optional(hardwareMap, DcMotorEx::class.java, HardwareNames.Shooter.LEFT_MOTOR)?.let { CachedMotor(it) }
    private val right: CachedMotor? =
        Devices.optional(hardwareMap, DcMotorEx::class.java, HardwareNames.Shooter.RIGHT_MOTOR)?.let { CachedMotor(it) }

    val isPresent: Boolean get() = left != null || right != null

    private val readiness = ShooterReadiness()
    private val shots = ShotDetector()
    private val guard = ShooterGuard()
    private val sanity = VelocitySanity()
    private val deadSensor = DeadSensorDetector()
    private val spinUpTimer = SpinUpTimer()
    private val setpoint = SlewLimiter()
    private val limiter = CurrentLimiter()
    private val leftCurrentThrottle = Throttle(0.1)
    private val rightCurrentThrottle = Throttle(0.1)
    private val fallbackSignal = FallbackSignal()
    private val faultSignal = FaultSignal { Feedback.signal(FeedbackEvent.SHOOTER_FAULT) }
    private val jamParams = ShooterGuard.JamParams()
    private val deadParams = DeadSensorDetector.Params()
    private var shotTable: ShotTable = run {
        // Shot model cache at init: the precomputed table (fast), or a background build when
        // shot.* geometry differs from it. Nothing is ever solved in the loop from here on.
        if (!ShotEnvelope.prepare()) Robot.warn("shot.* geometry differs from the shot table: building it in the background (presets until done)")
        ShooterConfig.buildShotTable()
    }

    // Requests
    /** Shot target, flywheel rpm; 0 = no shot requested (idle or coast). */
    var shotTargetRpm: Double = 0.0
        private set
    var idleEnabled: Boolean = ShooterConfig.idleEnabled

    // Latched sensors
    var measuredRpm: Double = 0.0
        private set
    private var rawRpm = Double.NaN
    private var leftAmps = Double.NaN
    private var rightAmps = Double.NaN
    private var ampsSample = Double.NaN

    // Outputs
    var power: Double = 0.0
        private set

    // State
    private var started = false
    private var lastSec = Double.NaN
    private var spinStartSec = Double.NaN
    var openLoop: Boolean = false
        private set
    override var disabled: Boolean = false
    override var forceManual: Boolean = false

    /** Final target this loop (shot, idle or 0). */
    var targetRpm: Double = 0.0
        private set

    val isReady: Boolean get() = readiness.isReady
    val shotCount: Int get() = shots.shotCount
    val fault: ShooterFault get() = guard.fault

    /**
     * A shot is requested and the wheel has not been ready for [ShooterConfig.spinUpTimeoutMs],
     * counted from the last loss of readiness (or from the request when it was never ready).
     */
    var spinUpTimedOut: Boolean = false
        private set

    /** True when the wheel may be fed: ready, or the open-loop fallback has spun long enough. */
    val canFeed: Boolean get() = shotTargetRpm > 0.0 && isReady && guard.fault == ShooterFault.NONE && !disabled

    /**
     * Spinning for a shot with no fault, at speed or not. The gamepad2 manual-feed precondition.
     * In open loop (DEGRADED mode) it does not need power > 0: the operator decides by ear.
     */
    val isSpinningForShot: Boolean
        get() = shotTargetRpm > 0.0 && guard.fault == ShooterFault.NONE && !disabled &&
            (power > 0.0 || openLoop)

    override val health: Health
        get() = when {
            !isPresent -> Health.ABSENT
            disabled -> Health.DISABLED
            guard.fault != ShooterFault.NONE -> Health.FAULT
            openLoop || left == null || right == null -> Health.DEGRADED
            else -> Health.OK
        }

    // ---- Requests ----------------------------------------------------------------------------

    fun spinTo(rpm: Double) {
        shotTargetRpm = if (rpm.isFinite()) rpm.coerceIn(0.0, FlywheelMath.MAX_FLYWHEEL_RPM) else 0.0
    }

    fun spinTo(preset: ShotPreset) = spinTo(rpmFor(preset))

    /** Speed for [distanceIn] ([ShooterConfig.rpmForDistance]); [fallback]'s when there is none. */
    fun spinForDistance(distanceIn: Double, fallback: ShotPreset = ShotPreset.NEAR, approachDeg: Double = 0.0) =
        spinTo(rpmForDistance(distanceIn, fallback, approachDeg))

    /**
     * Speed for [distanceIn] at [approachDeg] off the opening's axis ([ShooterConfig.rpmForDistance]),
     * or [fallback]'s speed when there is none.
     */
    fun rpmForDistance(distanceIn: Double, fallback: ShotPreset = ShotPreset.NEAR, approachDeg: Double = 0.0): Double {
        val rpm = if (distanceIn.isFinite() && distanceIn > 0.0) {
            ShooterConfig.rpmForDistance(shotTable, distanceIn, approachDeg)
        } else {
            Double.NaN
        }
        return if (rpm.isFinite() && rpm > 0.0) rpm else rpmFor(fallback)
    }

    fun stopShot() {
        shotTargetRpm = 0.0
    }

    fun rpmFor(preset: ShotPreset): Double = when (preset) {
        ShotPreset.NEAR -> ShooterConfig.presetRpm(ShotPreset.NEAR)
        ShotPreset.FAR -> ShooterConfig.presetRpm(ShotPreset.FAR)
    }

    /** Rebuild the distance table from [ShooterConfig] (after a tuner changes it). Allocates. */
    fun reloadShotTable() {
        shotTable = ShooterConfig.buildShotTable()
    }

    fun resetShotCount() = shots.resetCount()

    /**
     * Drop a latched fault without dropping the spin request (gamepad2 "retry") and refill the
     * jam retries. A dead speed sensor is a mode, not a fault: it leaves open loop only when the
     * encoder reads plausibly again (see [DeadSensorDetector]) or on [reset].
     */
    fun clearFault() = guard.clear()

    override fun start() {
        started = true
    }

    // ---- Loop phases -------------------------------------------------------------------------

    override fun reset() {
        shotTargetRpm = 0.0
        targetRpm = 0.0
        power = 0.0
        measuredRpm = 0.0
        rawRpm = Double.NaN
        leftAmps = Double.NaN
        rightAmps = Double.NaN
        ampsSample = Double.NaN
        started = false
        openLoop = false
        spinUpTimedOut = false
        lastSec = Double.NaN
        spinStartSec = Double.NaN
        idleEnabled = ShooterConfig.idleEnabled
        readiness.reset()
        shots.reset()
        guard.clear()
        sanity.reset()
        deadSensor.reset()
        spinUpTimer.reset()
        setpoint.reset(0.0)
        limiter.reset()
        leftCurrentThrottle.reset()
        rightCurrentThrottle.reset()
        fallbackSignal.reset()
        faultSignal.reset()
        shotTable = ShooterConfig.buildShotTable()
        for (m in arrayOf(left, right)) {
            if (m == null) continue
            m.invalidate()
            m.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
            m.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.FLOAT // coast: braking a flywheel wastes energy
            m.power = 0.0
        }
        left?.direction = if (ShooterConfig.leftReversed) DcMotorSimple.Direction.REVERSE else DcMotorSimple.Direction.FORWARD
        right?.direction = if (ShooterConfig.rightReversed) DcMotorSimple.Direction.REVERSE else DcMotorSimple.Direction.FORWARD
    }

    override fun read() {
        if (!isPresent) return
        left?.read()
        right?.read()
        val useLeft = left != null && (ShooterConfig.encoderOnLeft || right == null)
        val useRight = right != null && (ShooterConfig.encoderOnRight || left == null)
        var sum = 0.0
        var n = 0
        if (useLeft) { sum += left.velocity; n++ }
        if (useRight) { sum += right.velocity; n++ }
        val sign = if (ShooterConfig.encoderReversed) -1.0 else 1.0
        val raw = if (n > 0) sign * FlywheelMath.rpmFromTicksPerSec(sum / n) else Double.NaN
        rawRpm = raw
        measuredRpm = sanity.accept(raw, ShooterConfig.maxVelocityJumpRpm)

        // Current only when a feature needs it, throttled and staggered (not in the bulk packet),
        // and shed on slow loops.
        ampsSample = Double.NaN
        val jamOn = ShooterConfig.jamStallFraction > 0.0 && ShooterConfig.stallCurrentAmps > 0.0 && ShooterConfig.jamMs > 0.0
        val wantCurrent = ShooterConfig.spinUpCurrentLimitAmps > 0.0 || ShooterConfig.overcurrentAmps > 0.0 || jamOn
        if (wantCurrent && !Robot.shed.skipCurrent) {
            val now = clock.seconds()
            leftCurrentThrottle.periodSec = ShooterConfig.currentPeriodMs / 1000.0
            leftCurrentThrottle.phaseSec = ShooterConfig.currentPhaseLeftMs / 1000.0
            rightCurrentThrottle.periodSec = ShooterConfig.currentPeriodMs / 1000.0
            rightCurrentThrottle.phaseSec = ShooterConfig.currentPhaseRightMs / 1000.0
            if (left != null && leftCurrentThrottle.ready(now)) {
                leftAmps = left.readCurrentAmps()
                ampsSample = leftAmps
            }
            if (right != null && rightCurrentThrottle.ready(now)) {
                rightAmps = right.readCurrentAmps()
                ampsSample = if (ampsSample.isFinite()) max(ampsSample, rightAmps) else rightAmps
            }
        }
    }

    override fun update() {
        val now = clock.seconds()
        val dt = if (lastSec.isNaN()) 0.0 else (now - lastSec).coerceIn(0.0, MAX_DT_SEC)
        lastSec = now

        targetRpm = when {
            shotTargetRpm > 0.0 -> shotTargetRpm
            idleEnabled && ShooterConfig.idleRpm > 0.0 ->
                ShooterTargets.idleRpm(ShooterConfig.idleRpm, Robot.battery.isLow, ShooterConfig.lowBatteryIdleRpm)
            else -> 0.0
        }
        if (disabled || !started || !isPresent) {
            power = 0.0
            setpoint.reset(0.0)
            readiness.reset()
            spinStartSec = Double.NaN
            spinUpTimedOut = false
            spinUpTimer.reset()
            fallbackSignal.update(false)
            return
        }

        // Last loop's applied power vs this loop's raw speed; runs before the guard so a dead
        // encoder falls back to open loop before the stall check would cut power.
        ShooterConfig.deadSensorParams(deadParams)
        deadSensor.update(now, power, rawRpm, ampsSample, deadParams)
        val sensorDead = sanity.deadStreak >= ShooterConfig.sensorDeadLoops || deadSensor.isDead
        openLoop = forceManual || sensorDead
        fallbackSignal.update(openLoop)

        if (shotTargetRpm > 0.0) {
            if (spinStartSec.isNaN()) spinStartSec = now
        } else {
            spinStartSec = Double.NaN
        }
        val spinningSec = if (spinStartSec.isNaN()) 0.0 else now - spinStartSec

        setpoint.rate = ShooterConfig.rampRpmPerSec
        val sp = setpoint.step(targetRpm, dt)

        if (openLoop) {
            power = if (shotTargetRpm > 0.0) {
                OpenLoopPower.forTarget(
                    shotTargetRpm, ShooterConfig.presetRpm(ShotPreset.NEAR), ShooterConfig.presetRpm(ShotPreset.FAR),
                    ShooterConfig.degradedNearPower, ShooterConfig.degradedFarPower,
                    ShooterConfig.kS, ShooterConfig.kV, ShooterConfig.feedforwardTuned,
                )
            } else {
                FlywheelLaw.power(sp, 0.0, Double.NaN, ShooterConfig.kS, ShooterConfig.kV, 0.0, 0.0)
            }
            // Time-based readiness: no trustworthy speed to compare against.
            readiness.reset()
            if (shotTargetRpm > 0.0 && spinningSec * 1000.0 >= ShooterConfig.openLoopSpinUpMs) {
                readiness.update(now, 1.0, 1.0, 1.0, 0.0, 0.0)
            }
        } else {
            power = FlywheelLaw.power(
                sp, setpoint.lastRate, measuredRpm,
                ShooterConfig.kS, ShooterConfig.kV, ShooterConfig.kA, ShooterConfig.kP,
            )
            limiter.limitAmps = ShooterConfig.spinUpCurrentLimitAmps
            limiter.recoveryPerSecond = ShooterConfig.spinUpRecoveryPerSec
            val cap = if (ampsSample.isFinite()) limiter.update(ampsSample, dt) else limiter.powerCap
            power = minOf(power, if (limiter.limitAmps > 0.0) cap else 1.0)
            readiness.update(
                now, shotTargetRpm, measuredRpm,
                ShooterConfig.readyToleranceRpm, ShooterConfig.readyHoldMs / 1000.0, ShooterConfig.minReadyRpm,
                ShooterConfig.readyExitToleranceRpm,
            )
        }

        spinUpTimedOut = spinUpTimer.update(
            now, shotTargetRpm > 0.0, readiness.isReady, ShooterConfig.spinUpTimeoutMs / 1000.0,
        )

        ShooterConfig.jamParams(jamParams)
        guard.update(
            now, targetRpm > 0.0, power, if (openLoop) Double.NaN else measuredRpm, ampsSample,
            ShooterConfig.overspeedRpm, ShooterConfig.overcurrentAmps, ShooterConfig.overcurrentMs / 1000.0,
            ShooterConfig.stallMinPower, ShooterConfig.stallRpm,
            // Stall needs a trusted speed; in open loop only overspeed, jam and the hard cap trip.
            if (openLoop) 0.0 else ShooterConfig.stallMs / 1000.0,
            shotRequested = shotTargetRpm > 0.0,
            stallClearSec = ShooterConfig.stallClearMs / 1000.0,
            // The jam test reads the raw encoder even in open loop: a working encoder under
            // gamepad2 manual still vetoes a spin-up surge, a dead or jammed one reads ~0.
            jamRpm = rawRpm,
            jam = jamParams,
        )
        faultSignal.update(guard.fault != ShooterFault.NONE)
        if (guard.fault != ShooterFault.NONE) {
            power = 0.0
            readiness.reset()
        }

        if (!openLoop) {
            shots.update(
                now, shotTargetRpm, measuredRpm, readiness.isReady,
                ShooterConfig.shotDipRpm, ShooterConfig.shotMinIntervalMs / 1000.0,
                ShooterConfig.readyToleranceRpm,
            )
        }
    }

    override fun write() {
        left?.power = power
        right?.power = power
    }

    override fun telemetry(telemetry: Telemetry) {
        telemetry.addData(
            "Shooter",
            "%s tgt %.0f meas %.0f pwr %.2f %s shots %d %s",
            health, targetRpm, measuredRpm, power,
            if (isReady) "READY" else "-", shotCount,
            if (guard.fault != ShooterFault.NONE) guard.fault.name else "",
        )
    }

    private companion object {
        const val MAX_DT_SEC = 0.1
    }
}
