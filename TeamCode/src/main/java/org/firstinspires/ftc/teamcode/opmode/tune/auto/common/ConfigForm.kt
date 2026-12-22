package org.firstinspires.ftc.teamcode.opmode.tune.auto.common

import com.qualcomm.robotcore.hardware.HardwareDevice
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.teamcode.opmode.tune.common.DevicePicker
import org.firstinspires.ftc.teamcode.opmode.tune.common.MenuSelector
import org.firstinspires.ftc.teamcode.opmode.tune.common.NamedDevice
import org.firstinspires.ftc.teamcode.opmode.tune.common.PadEdges
import org.firstinspires.ftc.teamcode.opmode.tune.common.TelemetryMenu

/**
 * A gamepad-editable settings list shown during init, so nothing moves before START.
 * Dpad up/down picks a row, dpad left/right changes it, holding square makes number steps 10x.
 *
 * Rows are created through [choice], [toggle], [number] and [device], which return the row so the
 * opmode keeps a typed handle and reads `.value` / `.selected` in `start()`.
 */
class ConfigForm {
    abstract class Row(val label: String) {
        abstract val display: String

        abstract fun adjust(direction: Int, coarse: Boolean)
    }

    class Choice(label: String, private val options: List<String>, initial: Int = 0) : Row(label) {
        private val selector = MenuSelector(options.size).also { it.move(initial) }

        val selected: String get() = options[selector.index]
        override val display: String get() = selected

        override fun adjust(direction: Int, coarse: Boolean) = selector.move(direction)
    }

    class Toggle(label: String, initial: Boolean) : Row(label) {
        var value = initial
            private set
        override val display: String get() = if (value) "ON" else "off"

        override fun adjust(direction: Int, coarse: Boolean) {
            value = !value
        }
    }

    class Number(
        label: String,
        initial: Double,
        private val step: Double,
        private val min: Double,
        private val max: Double,
        private val format: String = "%.2f",
    ) : Row(label) {
        var value = initial.coerceIn(min, max)
            private set
        val intValue: Int get() = Math.round(value).toInt()
        override val display: String get() = format.format(value)

        override fun adjust(direction: Int, coarse: Boolean) {
            val delta = direction * step * if (coarse) COARSE_FACTOR else 1.0
            // Round to the step grid so repeated float steps do not drift (0.30000000004).
            val next = Math.round((value + delta) / step) * step
            value = next.coerceIn(min, max)
        }
    }

    /** Picks one device of a type from the config. An [optional] row also offers "(none)". */
    class Device<T>(label: String, private val devices: List<NamedDevice<T>>, private val optional: Boolean) :
        Row(label) {
        private val selector = MenuSelector(devices.size + if (optional) 1 else 0)

        /** Selected device, or null for "(none)" or an empty config. */
        val selected: NamedDevice<T>?
            get() = if (optional) devices.getOrNull(selector.index - 1) else devices.getOrNull(selector.index)

        override val display: String
            get() = selected?.name ?: if (devices.isEmpty() && !optional) "(none in config)" else "(none)"

        override fun adjust(direction: Int, coarse: Boolean) = selector.move(direction)

        /** Pre-selects the device whose config key is [key], if there is one. */
        fun preselect(key: String) = preselect(devices.indexOfFirst { it.key == key })

        /** Pre-selects the device at [index] in the sorted list, if it exists. */
        fun preselect(index: Int) {
            if (index in devices.indices) selector.move(index + (if (optional) 1 else 0) - selector.index)
        }
    }

    private val rows = ArrayList<Row>()
    private val cursor = MenuSelector(0)

    fun <R : Row> add(row: R): R {
        rows.add(row)
        cursor.resize(rows.size)
        return row
    }

    fun choice(label: String, options: List<String>, initial: Int = 0) = add(Choice(label, options, initial))

    fun toggle(label: String, initial: Boolean) = add(Toggle(label, initial))

    fun number(label: String, initial: Double, step: Double, min: Double, max: Double, format: String = "%.2f") =
        add(Number(label, initial, step, min, max, format))

    fun <T : HardwareDevice> device(
        label: String,
        hardwareMap: HardwareMap,
        type: Class<T>,
        optional: Boolean = false,
    ) = add(Device(label, DevicePicker(hardwareMap, type).devices, optional))

    /** Call once per init loop, after `pad.update()`. */
    fun update(pad: PadEdges) {
        if (pad.dpadDown.pressed) cursor.next()
        if (pad.dpadUp.pressed) cursor.previous()
        val row = rows.getOrNull(cursor.index) ?: return
        if (pad.dpadRight.pressed) row.adjust(1, pad.square.held)
        if (pad.dpadLeft.pressed) row.adjust(-1, pad.square.held)
    }

    fun render(menu: TelemetryMenu) {
        rows.forEachIndexed { i, row -> menu.row("${row.label}: ${row.display}", i == cursor.index) }
    }

    companion object {
        const val COARSE_FACTOR = 10.0
    }
}
