package org.firstinspires.ftc.teamcode.subsystem

import com.bylazar.configurables.annotations.Configurable
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.control.TimeSource
import org.firstinspires.ftc.teamcode.core.BatteryLoad
import org.firstinspires.ftc.teamcode.core.Devices
import org.firstinspires.ftc.teamcode.core.HardwareNames
import org.firstinspires.ftc.teamcode.core.ISubsystem
import org.firstinspires.ftc.teamcode.core.Robot
import org.firstinspires.ftc.teamcode.core.Tunables
import org.firstinspires.ftc.teamcode.core.io.CachedMotor
import org.firstinspires.ftc.teamcode.feedback.Feedback
import org.firstinspires.ftc.teamcode.feedback.FeedbackEvent

/** Intake tunables. Keys `intake.<field>`. */
@Configurable
object IntakeConfig {
    @JvmField var inPower = 1.0
    @JvmField var outPower = -0.8
    @JvmField var reversed = false
    /** Intake/outtake power multiplier while the battery is low (1 = no scaling). */
    @JvmField var lowBatteryPowerScale = 0.8

    /** Jam detection on/off (also off automatically if current reads fail). */
    @JvmField var jamDetectionEnabled = true
    @JvmField var jamThresholdAmps = 6.0
    @JvmField var jamStallMs = 300.0
    @JvmField var jamBlankingMs = 400.0
    @JvmField var unjamPower = -0.8
    @JvmField var unjamMs = 250.0
    @JvmField var unjamCooldownMs = 500.0
    @JvmField var jamMaxRetries = 3
    @JvmField var jamRetryWindowMs = 5000.0

    /** Current sample period and phase (stagger against the shooter's reads). */
    @JvmField var currentPeriodMs = 100.0
    @JvmField var currentPhaseMs = 25.0

    init {
        Tunables.register("intake.inPower", ::inPower)
        Tunables.register("intake.outPower", ::outPower)
        Tunables.register("intake.reversed", ::reversed)
        Tunables.register("intake.lowBatteryPowerScale", ::lowBatteryPowerScale)
        Tunables.register("intake.jamDetectionEnabled", ::jamDetectionEnabled)
        Tunables.register("intake.jamThresholdAmps", ::jamThresholdAmps)
        Tunables.register("intake.jamStallMs", ::jamStallMs)
        Tunables.register("intake.jamBlankingMs", ::jamBlankingMs)
        Tunables.register("intake.unjamPower", ::unjamPower)
        Tunables.register("intake.unjamMs", ::unjamMs)
        Tunables.register("intake.unjamCooldownMs", ::unjamCooldownMs)
        Tunables.register("intake.jamMaxRetries", ::jamMaxRetries)
        Tunables.register("intake.jamRetryWindowMs", ::jamRetryWindowMs)
        Tunables.register("intake.currentPeriodMs", ::currentPeriodMs)
        Tunables.register("intake.currentPhaseMs", ::currentPhaseMs)
    }
}

enum class IntakeMode { STOP, IN, OUT }

/**
 * Belted compliant-roller intake on one motor.
 *
 * Jam handling via [JamDetector] (throttled, staggered current reads). Signals INTAKE_JAM when it
 * gives up after the retry limit. Possession is not enforced: [possession] defaults to
 * [NoOpPossessionCounter] because the robot has no element sensors.
 *
 * Failsafes: motor missing -> [Health.ABSENT]. Current read NaN or throwing -> jam detection off,
 * [Health.DEGRADED], FALLBACK_ENGAGED once. [forceManual] (gamepad2): raw power, no jam logic.
 * [disabled]: power 0. No power before [start]. Low battery: power scaled by
 * [IntakeConfig.lowBatteryPowerScale]. Slow loops shed current reads ([Robot.shed]).
 */
class Intake(
    hardwareMap: HardwareMap,
    private val clock: TimeSource = TimeSource.SYSTEM,
    var possession: PossessionCounter = NoOpPossessionCounter,
) : ISubsystem, Guarded {
    private val motor: CachedMotor? =
        Devices.optional(hardwareMap, DcMotorEx::class.java, HardwareNames.Intake.MOTOR)?.let { CachedMotor(it) }

    private val jam = JamDetector()
    private val jamParams = JamDetector.Params()
    private val currentThrottle = Throttle(0.1, 0.025)
    private val fallbackSignal = FallbackSignal()
    private var started = false
    private var amps = Double.NaN
    private var currentBroken = false
    private var wasGaveUp = false

    var mode: IntakeMode = IntakeMode.STOP

    var power: Double = 0.0
        private set

    override var disabled: Boolean = false
    override var forceManual: Boolean = false

    val jamState: JamState get() = jam.state
    val isJammed: Boolean get() = jam.gaveUp
    val jamCount: Int get() = jam.jamCount

    override val health: Health
        get() = when {
            motor == null -> Health.ABSENT
            disabled -> Health.DISABLED
            jam.gaveUp -> Health.FAULT
            forceManual || currentBroken -> Health.DEGRADED
            else -> Health.OK
        }

    fun intake() { mode = IntakeMode.IN }
    fun outtake() { mode = IntakeMode.OUT }
    fun stop() { mode = IntakeMode.STOP }

    /** Drop a jam give-up (gamepad2 "clear faults") so the intake runs again. */
    fun clearFault() {
        jam.reset()
        wasGaveUp = false
    }

    override fun start() {
        started = true
    }

    override fun reset() {
        mode = IntakeMode.STOP
        power = 0.0
        started = false
        amps = Double.NaN
        currentBroken = false
        wasGaveUp = false
        jam.reset()
        currentThrottle.reset()
        fallbackSignal.reset()
        possession.reset()
        motor?.let {
            it.invalidate()
            it.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
            it.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
            it.direction = if (IntakeConfig.reversed) DcMotorSimple.Direction.REVERSE else DcMotorSimple.Direction.FORWARD
            it.power = 0.0
        }
    }

    override fun read() {
        amps = Double.NaN
        val m = motor ?: return
        if (!IntakeConfig.jamDetectionEnabled || currentBroken || forceManual || mode != IntakeMode.IN) return
        if (Robot.shed.skipCurrent) return
        currentThrottle.periodSec = IntakeConfig.currentPeriodMs / 1000.0
        currentThrottle.phaseSec = IntakeConfig.currentPhaseMs / 1000.0
        if (!currentThrottle.ready(clock.seconds())) return
        amps = try {
            m.readCurrentAmps()
        } catch (e: Exception) {
            Double.NaN
        }
        if (!amps.isFinite() || amps < 0.0) {
            currentBroken = true
            amps = Double.NaN
        }
    }

    override fun update() {
        val now = clock.seconds()
        fallbackSignal.update(currentBroken || forceManual)
        val requested = BatteryLoad.scale(
            when (mode) {
                IntakeMode.STOP -> 0.0
                IntakeMode.IN -> IntakeConfig.inPower
                IntakeMode.OUT -> IntakeConfig.outPower
            },
            Robot.battery.isLow, IntakeConfig.lowBatteryPowerScale,
        )
        if (motor == null || disabled || !started) {
            power = 0.0
            return
        }
        if (forceManual || currentBroken || !IntakeConfig.jamDetectionEnabled) {
            power = requested
            return
        }
        jamParams.thresholdAmps = IntakeConfig.jamThresholdAmps
        jamParams.stallSec = IntakeConfig.jamStallMs / 1000.0
        jamParams.blankingSec = IntakeConfig.jamBlankingMs / 1000.0
        jamParams.unjamPower = IntakeConfig.unjamPower
        jamParams.unjamSec = IntakeConfig.unjamMs / 1000.0
        jamParams.cooldownSec = IntakeConfig.unjamCooldownMs / 1000.0
        jamParams.maxRetries = IntakeConfig.jamMaxRetries
        jamParams.retryWindowSec = IntakeConfig.jamRetryWindowMs / 1000.0
        power = jam.update(now, requested, amps, jamParams)
        if (amps.isFinite()) possession.onIntakeSample(now, power, amps)

        if (jam.gaveUp && !wasGaveUp) Feedback.signal(FeedbackEvent.INTAKE_JAM)
        wasGaveUp = jam.gaveUp
    }

    override fun write() {
        if (!started) return
        motor?.power = power
    }

    override fun telemetry(telemetry: Telemetry) {
        telemetry.addData("Intake", "%s %s pwr %.2f jam %s (%d)", health, mode, power, jam.state, jam.jamCount)
    }
}
