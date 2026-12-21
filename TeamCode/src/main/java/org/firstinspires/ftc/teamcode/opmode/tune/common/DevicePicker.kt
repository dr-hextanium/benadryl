package org.firstinspires.ftc.teamcode.opmode.tune.common

import com.qualcomm.robotcore.hardware.HardwareDevice
import com.qualcomm.robotcore.hardware.HardwareMap
import java.util.IdentityHashMap

/**
 * A device with its config names. [key] is the first config name alphabetically; use it for
 * tuning-file keys. [name] joins every alias with "/" and is for telemetry only.
 */
class NamedDevice<T>(val key: String, val name: String, val device: T)

/**
 * Lists every device of [type] in the active robot config, independent of `HardwareNames`, so
 * these tools work on any config. A device registered under several names appears once.
 * Sorted by name. Selection wraps.
 */
class DevicePicker<T : HardwareDevice>(hardwareMap: HardwareMap, type: Class<T>) {
    val devices: List<NamedDevice<T>>
    private val selector: MenuSelector

    init {
        val seen = IdentityHashMap<T, Unit>()
        val found = ArrayList<NamedDevice<T>>()
        for (device in hardwareMap.getAll(type)) {
            if (seen.put(device, Unit) != null) continue
            val names = hardwareMap.getNamesOf(device).sorted()
            val key = names.firstOrNull() ?: "unnamed"
            found.add(NamedDevice(key, names.joinToString("/").ifEmpty { key }, device))
        }
        devices = found.sortedBy { it.name }
        selector = MenuSelector(devices.size)
    }

    val isEmpty: Boolean get() = devices.isEmpty()

    val index: Int get() = selector.index

    /** Selected device, or null when the config has none of [type]. */
    val current: NamedDevice<T>? get() = devices.getOrNull(selector.index)

    fun next() = selector.next()

    fun previous() = selector.previous()

    /** "2/5" style position for telemetry. */
    fun position(): String = if (isEmpty) "0/0" else "${index + 1}/${devices.size}"
}
