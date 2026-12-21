package org.firstinspires.ftc.teamcode.core

import com.qualcomm.robotcore.hardware.HardwareDevice
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.util.RobotLog

/**
 * The one optional hardware lookup. A missing or broken device returns null instead of throwing,
 * is logged, and adds a [Robot.warn] line for the Driver Station, so the OpMode still runs and
 * only that feature turns off. [OpModeBase] calls [clear] before subsystems are built.
 */
object Devices {
    private val missingNames = LinkedHashSet<String>()

    /** Configuration names that failed to resolve since the last [clear]. */
    val missing: Set<String> get() = missingNames

    fun <T : HardwareDevice> optional(hardwareMap: HardwareMap, type: Class<T>, name: String): T? {
        val device = try {
            hardwareMap.tryGet(type, name)
        } catch (e: Exception) {
            RobotLog.ww("Devices", "lookup of '$name' threw: ${e.message}")
            null
        }
        if (device == null) {
            missingNames.add(name)
            RobotLog.ww("Devices", "'$name' (${type.simpleName}) not found; feature disabled")
            Robot.warn("missing ${type.simpleName} '$name'")
        }
        return device
    }

    inline fun <reified T : HardwareDevice> optional(hardwareMap: HardwareMap, name: String): T? =
        optional(hardwareMap, T::class.java, name)

    fun clear() = missingNames.clear()
}
