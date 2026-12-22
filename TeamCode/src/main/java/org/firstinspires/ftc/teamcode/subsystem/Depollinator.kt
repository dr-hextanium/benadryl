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

/** Depollinator arm tunables (left-servo positions; the right follows). Keys `depollinator.<field>`. */
@Configurable
object DepollinatorConfig {
    /**
     * Stowed: the arm swung to the end of its travel ([minPosition]). CAD follow-up (Dec 21): the
     * 100 deg swing as modeled leaves the robot 18.3 in long, so stow needs about 105 to 110 deg
     * from deploy. Full travel gives the most room for that; confirm the 18 in sizing box at INIT.
     */
    @JvmField var stowPosition = 0.05
    /**
     * Deployed: the foot flat on the floor. About 110 deg from stow (110 / 355 = 0.31 of a 355 deg
     * Axon on the full-range PWM, 1:1 belts). Tune on the robot with ServoTuner.
     */
    @JvmField var deployPosition = 0.36
    /** Placeholder middle position until the arm's role is known. */
    @JvmField var midPosition = 0.20
    @JvmField var minPosition = 0.05
    @JvmField var maxPosition = 0.95
    /** Right servo gets 1 - p (servos face each other). */
    @JvmField var mirrored = true
    @JvmField var rightTrim = 0.0
    /** Slew limit, position units per second. 0 = unlimited. */
    @JvmField var slewPerSec = 1.5
    /**
     * Seconds the servos need to physically reach the commanded position once the slew is done
     * (Servo Timing Tune). [Depollinator.arrived] waits this long; [SetArm] finishes on it.
     */
    @JvmField var travelSec = 0.3

    init {
        Tunables.register("depollinator.stowPosition", ::stowPosition)
        Tunables.register("depollinator.deployPosition", ::deployPosition)
        Tunables.register("depollinator.midPosition", ::midPosition)
        Tunables.register("depollinator.minPosition", ::minPosition)
        Tunables.register("depollinator.maxPosition", ::maxPosition)
        Tunables.register("depollinator.mirrored", ::mirrored)
        Tunables.register("depollinator.rightTrim", ::rightTrim)
        Tunables.register("depollinator.slewPerSec", ::slewPerSec)
        Tunables.register("depollinator.travelSec", ::travelSec)
    }
}

enum class ArmPosition { STOW, MID, DEPLOY }

/**
 * Front Depollinator arm: two Axon Minis, 1:1 belts, about 105 to 110 degrees from stow to deploy. Its game role is
 * unknown (docs/CAD.md open question 4), so this is a generic two-servo arm with named positions.
 *
 * INIT safety (G403): nothing is written before [start], even the stow position; the first
 * command lands on START. Commands are slew limited and clamped to the soft limits.
 * Failsafes: one servo missing -> runs on the other, [Health.DEGRADED]; both -> [Health.ABSENT].
 * [disabled] cuts PWM (limp). [forceManual] lets [nudge] move the arm freely inside the limits.
 */
class Depollinator(
    hardwareMap: HardwareMap,
    private val clock: TimeSource = TimeSource.SYSTEM,
) : ISubsystem, Guarded {
    private val left: CachedServo? =
        Devices.optional(hardwareMap, Servo::class.java, HardwareNames.Depollinator.ARM_LEFT)?.let { CachedServo(it) }
    private val right: CachedServo? =
        Devices.optional(hardwareMap, Servo::class.java, HardwareNames.Depollinator.ARM_RIGHT)?.let { CachedServo(it) }

    private val slew = SlewLimiter()
    private var started = false
    private var pwmOn = true
    private var lastSec = Double.NaN
    private var manualGoal = 0.0
    private var stick = 0.0

    var target: ArmPosition = ArmPosition.STOW
        set(value) {
            if (value != field) travel.restart() // not arrived until update() sees the move through
            field = value
        }

    override var disabled: Boolean = false
    override var forceManual: Boolean = false

    /** Commanded left-servo position this loop. */
    var position: Double = DepollinatorConfig.stowPosition
        private set

    /**
     * The arm has been at its goal for [DepollinatorConfig.travelSec] since the commanded position
     * last changed. Also true when there is nothing to wait for (absent, disabled, manual).
     */
    val arrived: Boolean get() = travel.arrived
    private val travel = TravelTracker()

    override val health: Health
        get() = when {
            left == null && right == null -> Health.ABSENT
            disabled -> Health.DISABLED
            left == null || right == null || forceManual -> Health.DEGRADED
            else -> Health.OK
        }

    fun stow() { target = ArmPosition.STOW }
    fun deploy() { target = ArmPosition.DEPLOY }
    fun mid() { target = ArmPosition.MID }

    /** Manual nudge, position units per second at full stick; only in [forceManual]. */
    fun nudge(stickValue: Double) {
        stick = if (stickValue.isFinite()) stickValue.coerceIn(-1.0, 1.0) else 0.0
    }

    override fun start() {
        started = true
    }

    override fun reset() {
        target = ArmPosition.STOW
        started = false
        lastSec = Double.NaN
        stick = 0.0
        position = clamp(DepollinatorConfig.stowPosition)
        manualGoal = position
        slew.reset(position)
        travel.reset()
        left?.invalidate()
        right?.invalidate()
        pwmOn = true
    }

    override fun read() {}

    override fun update() {
        val now = clock.seconds()
        val dt = if (lastSec.isNaN()) 0.0 else (now - lastSec).coerceIn(0.0, 0.1)
        lastSec = now
        if (!started || disabled || health == Health.ABSENT) {
            travel.reset()
            return
        }

        val goal = if (forceManual) {
            manualGoal = clamp(manualGoal + stick * MANUAL_RATE_PER_SEC * dt)
            manualGoal
        } else {
            manualGoal = position
            clamp(
                when (target) {
                    ArmPosition.STOW -> DepollinatorConfig.stowPosition
                    ArmPosition.MID -> DepollinatorConfig.midPosition
                    ArmPosition.DEPLOY -> DepollinatorConfig.deployPosition
                },
            )
        }
        slew.rate = DepollinatorConfig.slewPerSec
        position = clamp(slew.step(goal, dt))
        if (forceManual) travel.reset() else travel.update(now, position, goal, DepollinatorConfig.travelSec)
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
        val r = (if (DepollinatorConfig.mirrored) 1.0 - position else position) + DepollinatorConfig.rightTrim
        right?.position = r.coerceIn(0.0, 1.0)
    }

    override fun telemetry(telemetry: Telemetry) {
        telemetry.addData("Depollinator", "%s %s pos %.3f%s", health, target, position, if (arrived) "" else " MOVING")
    }

    private fun clamp(p: Double): Double {
        val lo = minOf(DepollinatorConfig.minPosition, DepollinatorConfig.maxPosition)
        val hi = maxOf(DepollinatorConfig.minPosition, DepollinatorConfig.maxPosition)
        return if (p.isFinite()) p.coerceIn(lo, hi).coerceIn(0.0, 1.0) else lo
    }

    private companion object {
        const val MANUAL_RATE_PER_SEC = 0.5
    }
}

/**
 * Servo arrival without feedback: arrived once the commanded position has sat on its goal for
 * the tuned travel time. [restart] on a new target; [reset] when there is nothing to wait for.
 */
class TravelTracker {
    var arrived: Boolean = true
        private set
    private var lastPosition = Double.NaN
    private var changedSec = Double.NaN

    fun restart() {
        arrived = false
        changedSec = Double.NaN
    }

    fun reset() {
        arrived = true
        lastPosition = Double.NaN
        changedSec = Double.NaN
    }

    fun update(nowSec: Double, position: Double, goal: Double, travelSec: Double): Boolean {
        if (position != lastPosition || changedSec.isNaN()) changedSec = nowSec
        lastPosition = position
        arrived = kotlin.math.abs(position - goal) < 1e-6 && nowSec - changedSec >= travelSec
        return arrived
    }
}
