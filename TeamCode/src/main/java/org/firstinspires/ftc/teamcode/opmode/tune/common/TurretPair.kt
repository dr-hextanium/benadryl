package org.firstinspires.ftc.teamcode.opmode.tune.common

import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.teamcode.core.HardwareNames
import org.firstinspires.ftc.teamcode.subsystem.TurretConfig

/**
 * The two ganged turret servos, when both are in the active config. Starts from the Turret's own
 * mirror and trim ([TurretConfig], so load Tunables first); the tuner can change both live.
 */
class TurretPair(val left: NamedDevice<Servo>, val right: NamedDevice<Servo>) {
    var mirrored = TurretConfig.mirrored
    var trim = TurretConfig.rightTrim
        private set

    fun nudgeTrim(delta: Double) {
        trim = (trim + delta).coerceIn(-MAX_TRIM, MAX_TRIM)
    }

    val label: String get() = "PAIR ${left.key} + ${right.key}"

    companion object {
        const val TRIM_STEP = 0.002
        const val MAX_TRIM = 0.1

        fun find(devices: List<NamedDevice<Servo>>): TurretPair? {
            fun named(name: String) = devices.firstOrNull { name in it.name.split('/') }
            val left = named(HardwareNames.Turret.SERVO_LEFT) ?: return null
            val right = named(HardwareNames.Turret.SERVO_RIGHT) ?: return null
            return TurretPair(left, right)
        }
    }
}
