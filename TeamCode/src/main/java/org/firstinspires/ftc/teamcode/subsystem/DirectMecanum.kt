package org.firstinspires.ftc.teamcode.subsystem

import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.teamcode.core.Devices
import org.firstinspires.ftc.teamcode.core.HardwareNames
import org.firstinspires.ftc.teamcode.core.io.CachedMotor
import org.firstinspires.ftc.teamcode.pedroPathing.Constants

/**
 * The four drive motors driven without Pedro, for [DriveFallback.Mode.DIRECT]: robot-centric
 * [MecanumMix] powers, written through [CachedMotor] so unchanged powers cost nothing. Same
 * motor names and directions as the Pedro follower (pedroPathing/Constants). A missing motor is
 * skipped; the other wheels still drive.
 */
class DirectMecanum(
    frontLeft: DcMotorEx?,
    backLeft: DcMotorEx?,
    frontRight: DcMotorEx?,
    backRight: DcMotorEx?,
    directions: Array<DcMotorSimple.Direction> = Array(4) { DcMotorSimple.Direction.FORWARD },
) {
    /** Indexed like [MecanumMix]: FL, BL, FR, BR. */
    private val motors: Array<CachedMotor?> = arrayOf(frontLeft, backLeft, frontRight, backRight)
        .map { it?.let { m -> CachedMotor(m) } }.toTypedArray()
    private val directions = directions.copyOf()
    private val mix = DoubleArray(4)

    /** Last powers written, FL, BL, FR, BR. */
    val powers = DoubleArray(4)

    /** Zero-power mode each motor had at [engage] (Pedro's cached mode), restored by [release]. */
    private val found = arrayOfNulls<DcMotor.ZeroPowerBehavior>(4)

    /**
     * Take over the wheels: Pedro's directions, brake, invalidate caches so the first write lands.
     * Remembers the zero-power mode it found, so [release] can hand Pedro back the mode its own
     * motor cache believes is set (Pedro never rewrites a mode it thinks is current).
     */
    fun engage() {
        for (i in motors.indices) {
            val m = motors[i] ?: continue
            if (found[i] == null) found[i] = m.motor.zeroPowerBehavior
            m.invalidate()
            m.direction = directions[i]
            m.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
        }
    }

    /** Robot-centric drive, Pedro teleop signs. */
    fun drive(forward: Double, strafeLeft: Double, turnCcw: Double) {
        MecanumMix.robotCentric(forward, strafeLeft, turnCcw, mix)
        for (i in motors.indices) {
            powers[i] = mix[i]
            motors[i]?.power = mix[i]
        }
    }

    /** All wheels to 0, always written (hand back to Pedro, whose cache assumes 0). */
    fun stop() {
        for (i in motors.indices) {
            powers[i] = 0.0
            val m = motors[i] ?: continue
            m.invalidate()
            m.power = 0.0
        }
    }

    /** Hand back to Pedro: all wheels to 0 ([stop]) and the zero-power mode [engage] found. */
    fun release() {
        stop()
        for (i in motors.indices) {
            val m = motors[i] ?: continue
            val z = found[i] ?: continue
            found[i] = null
            if (z != DcMotor.ZeroPowerBehavior.UNKNOWN) m.zeroPowerBehavior = z
        }
    }

    companion object {
        private val NAMES = arrayOf(
            HardwareNames.Drive.FRONT_LEFT,
            HardwareNames.Drive.BACK_LEFT,
            HardwareNames.Drive.FRONT_RIGHT,
            HardwareNames.Drive.BACK_RIGHT,
        )

        fun create(hardwareMap: HardwareMap): DirectMecanum {
            val m = NAMES.map { Devices.optional(hardwareMap, DcMotorEx::class.java, it) }
            return DirectMecanum(m[0], m[1], m[2], m[3], Array(4) { Constants.driveMotorDirection(NAMES[it]) })
        }
    }
}
