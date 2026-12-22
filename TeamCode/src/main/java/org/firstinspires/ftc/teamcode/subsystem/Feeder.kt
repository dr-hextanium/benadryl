package org.firstinspires.ftc.teamcode.subsystem

import com.bylazar.configurables.annotations.Configurable
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.control.TimeSource
import org.firstinspires.ftc.teamcode.core.Devices
import org.firstinspires.ftc.teamcode.core.HardwareNames
import org.firstinspires.ftc.teamcode.core.ISubsystem
import org.firstinspires.ftc.teamcode.core.Tunables
import org.firstinspires.ftc.teamcode.core.io.CachedServo
import kotlin.math.abs

/** Feed gate (intake stopper Axon, the metering gate into the turret chute) tunables. Keys `feeder.<field>`. */
@Configurable
object FeederConfig {
    @JvmField var closedPosition = 0.30
    @JvmField var openPosition = 0.60
    /** Soft limits: every command is clamped inside these. */
    @JvmField var minPosition = 0.05
    @JvmField var maxPosition = 0.95
    /** Seconds for a closed-to-open swing (Servo Timing Tune); the gate reports open/closed after this. */
    @JvmField var travelSec = 0.15
    /** Servo slew limit, position units per second. 0 = unlimited. */
    @JvmField var slewPerSec = 0.0

    init {
        Tunables.register("feeder.closedPosition", ::closedPosition)
        Tunables.register("feeder.openPosition", ::openPosition)
        Tunables.register("feeder.minPosition", ::minPosition)
        Tunables.register("feeder.maxPosition", ::maxPosition)
        Tunables.register("feeder.travelSec", ::travelSec)
        Tunables.register("feeder.slewPerSec", ::slewPerSec)
    }
}

/**
 * Feed gate: the intake stopper Axon, a metering gate that lets POLLEN into the turret chute
 * (owner, Dec 21). The feed roller rides the flywheel shaft (no actuator of its own), so a ball is
 * fed exactly when this gate opens while the flywheel spins.
 *
 * Never feeds below speed: an open request only opens the gate while [shooter] reports
 * [Shooter.canFeed]. Overrides (gamepad2):
 * - [forceManual]: open on request whenever the shooter spins for a shot without a fault
 *   ([Shooter.isSpinningForShot]), even if not at speed. Teleop sets it only after
 *   [Shooter.spinUpTimedOut], with the shooter DEGRADED, or with the FEEDER override on.
 * - [disabled]: gate held closed.
 * Gate missing: [Health.ABSENT]. No servo motion before [start].
 */
class Feeder(
    hardwareMap: HardwareMap,
    private val shooter: Shooter?,
    private val clock: TimeSource = TimeSource.SYSTEM,
) : ISubsystem, Guarded {
    private val servo: CachedServo? =
        Devices.optional(hardwareMap, Servo::class.java, HardwareNames.Gate.SERVO)?.let { CachedServo(it) }

    private val slew = SlewLimiter()
    private var started = false
    private var lastSec = Double.NaN
    private var targetChangedSec = Double.NEGATIVE_INFINITY

    /** Driver or command wants the gate open. */
    var openRequested: Boolean = false

    /** Whether the gate is commanded open this loop (after the speed interlock). */
    var commandedOpen: Boolean = false
        private set

    /** Position actually sent this loop. */
    var position: Double = FeederConfig.closedPosition
        private set

    override var disabled: Boolean = false
    override var forceManual: Boolean = false

    /** Commanded open and the travel time has elapsed. */
    var isOpen: Boolean = false
        private set

    /** Commanded closed and the travel time has elapsed. */
    var isClosed: Boolean = true
        private set

    override val health: Health
        get() = when {
            servo == null -> Health.ABSENT
            disabled -> Health.DISABLED
            forceManual -> Health.DEGRADED
            else -> Health.OK
        }

    fun open() {
        openRequested = true
    }

    fun close() {
        openRequested = false
    }

    override fun start() {
        started = true
        targetChangedSec = clock.seconds()
    }

    override fun reset() {
        openRequested = false
        commandedOpen = false
        started = false
        isOpen = false
        isClosed = true
        lastSec = Double.NaN
        position = clamp(FeederConfig.closedPosition)
        slew.reset(position)
        servo?.invalidate()
    }

    override fun read() {}

    override fun update() {
        val now = clock.seconds()
        val dt = if (lastSec.isNaN()) 0.0 else now - lastSec
        lastSec = now

        val allowed = when {
            disabled || !started -> false
            forceManual -> shooter?.isSpinningForShot == true
            else -> shooter?.canFeed == true
        }
        val wantOpen = openRequested && allowed
        if (wantOpen != commandedOpen) targetChangedSec = now
        commandedOpen = wantOpen

        val goal = clamp(if (wantOpen) FeederConfig.openPosition else FeederConfig.closedPosition)
        slew.rate = FeederConfig.slewPerSec
        position = clamp(slew.step(goal, dt))

        val settled = abs(position - goal) < 1e-6 && now - targetChangedSec >= FeederConfig.travelSec
        isOpen = commandedOpen && settled
        isClosed = !commandedOpen && settled
    }

    override fun write() {
        if (!started) return
        servo?.position = position
    }

    override fun telemetry(telemetry: Telemetry) {
        telemetry.addData(
            "Feeder", "%s %s req %b pos %.3f", health,
            if (isOpen) "OPEN" else if (isClosed) "CLOSED" else "MOVING", openRequested, position,
        )
    }

    private fun clamp(p: Double): Double {
        val lo = minOf(FeederConfig.minPosition, FeederConfig.maxPosition)
        val hi = maxOf(FeederConfig.minPosition, FeederConfig.maxPosition)
        return p.coerceIn(lo, hi).coerceIn(0.0, 1.0)
    }
}
