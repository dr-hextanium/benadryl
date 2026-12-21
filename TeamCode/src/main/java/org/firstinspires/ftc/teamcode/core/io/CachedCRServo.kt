package org.firstinspires.ftc.teamcode.core.io

import com.qualcomm.robotcore.hardware.CRServo
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.PwmControl
import org.firstinspires.ftc.teamcode.control.TimeSource

/**
 * [CRServo] wrapper with the same write rules as [CachedMotor] (see [PowerGate]) plus PWM
 * enable/disable. A disabled continuous servo coasts; [enable] invalidates the cache so the next
 * power command always lands. An unchanged power is re-sent every [IoConfig.keepaliveMs].
 */
class CachedCRServo @JvmOverloads constructor(
    val servo: CRServo,
    powerThreshold: Double = CachedMotor.DEFAULT_POWER_THRESHOLD,
    clock: TimeSource = TimeSource.SYSTEM,
) {
    private val gate = PowerGate(powerThreshold, clock, keepalive = true)
    private var cachedDirection: DcMotorSimple.Direction? = null

    var powerThreshold: Double
        get() = gate.threshold
        set(value) {
            gate.threshold = value
        }

    /** Last power sent to hardware. Setting it writes through the gate. */
    var power: Double
        get() = gate.lastSent
        set(value) {
            val out = gate.filter(value)
            if (!out.isNaN()) servo.power = out
        }

    var direction: DcMotorSimple.Direction
        get() = cachedDirection ?: servo.direction
        set(value) {
            if (value == cachedDirection) return
            servo.direction = value
            cachedDirection = value
        }

    var isEnabled: Boolean = true
        private set

    fun enable() {
        (servo as? PwmControl)?.setPwmEnable()
        isEnabled = true
        gate.invalidate()
    }

    fun disable() {
        (servo as? PwmControl)?.setPwmDisable()
        isEnabled = false
        gate.invalidate()
    }

    fun invalidate() {
        gate.invalidate()
        cachedDirection = null
    }
}
