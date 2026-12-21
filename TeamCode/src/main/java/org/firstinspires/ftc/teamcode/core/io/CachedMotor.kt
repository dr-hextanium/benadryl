package org.firstinspires.ftc.teamcode.core.io

import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit

/**
 * [DcMotorEx] wrapper that skips redundant writes and latches reads once per loop.
 *
 * Writes: [power] goes through [PowerGate] (threshold, NaN guard, stops always land).
 * [direction], [zeroPowerBehavior] and [mode] are written only when they change.
 *
 * Reads: call [read] once per loop in the subsystem's read phase. Position and velocity come from
 * the hub's bulk packet when bulk caching is MANUAL (see [org.firstinspires.ftc.teamcode.core.Robot]),
 * so they cost nothing after the first device on that hub. Motor current is NOT in the bulk packet;
 * [readCurrentAmps] is a separate blocking Lynx command, so call it only when a feature needs it.
 *
 * [zeroPosition] re-zeroes in software, avoiding the STOP_AND_RESET_ENCODER mode change and its
 * extra round trips.
 */
class CachedMotor @JvmOverloads constructor(
    val motor: DcMotorEx,
    powerThreshold: Double = DEFAULT_POWER_THRESHOLD,
) {
    private val gate = PowerGate(powerThreshold)

    /** Minimum power change that triggers a write. */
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
            if (!out.isNaN()) motor.power = out
        }

    /** Encoder position at the last [read], ticks, relative to the last [zeroPosition]. */
    var position: Int = 0
        private set

    /** Raw encoder position at the last [read], ticks. */
    var rawPosition: Int = 0
        private set

    /** Encoder velocity at the last [read], ticks per second. */
    var velocity: Double = 0.0
        private set

    private var zeroOffset = 0

    private var cachedDirection: DcMotorSimple.Direction? = null
    private var cachedZeroPower: DcMotor.ZeroPowerBehavior? = null
    private var cachedMode: DcMotor.RunMode? = null

    var direction: DcMotorSimple.Direction
        get() = cachedDirection ?: motor.direction
        set(value) {
            if (value == cachedDirection) return
            motor.direction = value
            cachedDirection = value
        }

    var zeroPowerBehavior: DcMotor.ZeroPowerBehavior
        get() = cachedZeroPower ?: motor.zeroPowerBehavior
        set(value) {
            if (value == cachedZeroPower) return
            motor.zeroPowerBehavior = value
            cachedZeroPower = value
        }

    var mode: DcMotor.RunMode
        get() = cachedMode ?: motor.mode
        set(value) {
            if (value == cachedMode) return
            motor.mode = value
            cachedMode = value
            gate.invalidate() // the SDK may drop power across a mode change; resend the next command
        }

    /** Latch position and velocity. Call once per loop from the read phase. */
    fun read() {
        rawPosition = motor.currentPosition
        position = rawPosition - zeroOffset
        velocity = motor.velocity
    }

    /** Make the current latched raw position read as [at]. Software only, no hardware command. */
    @JvmOverloads
    fun zeroPosition(at: Int = 0) {
        zeroOffset = rawPosition - at
        position = at
    }

    /** Motor current in amps. Blocking Lynx command outside the bulk packet: use sparingly. */
    fun readCurrentAmps(): Double = motor.getCurrent(CurrentUnit.AMPS)

    /** Forget every cached output so the next write of each always reaches hardware. */
    fun invalidate() {
        gate.invalidate()
        cachedDirection = null
        cachedZeroPower = null
        cachedMode = null
    }

    companion object {
        /** About 1/400 of full scale: below what a drivetrain or flywheel can feel. */
        const val DEFAULT_POWER_THRESHOLD = 0.0025
    }
}
