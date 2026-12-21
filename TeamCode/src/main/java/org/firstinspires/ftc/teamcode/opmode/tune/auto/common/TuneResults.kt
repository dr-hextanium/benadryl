package org.firstinspires.ftc.teamcode.opmode.tune.auto.common

import org.firstinspires.ftc.teamcode.opmode.tune.common.TuningStore

/**
 * Results of one tuning run, keyed `"<prefix>.<field>"`. Nothing touches the file until [save],
 * which merges every value in one atomic write.
 */
class TuneResults {
    private val values = LinkedHashMap<String, Any>()
    private val measured = LinkedHashMap<String, Double>()

    val isEmpty: Boolean get() = values.isEmpty()

    fun put(key: String, value: Double) {
        values[key] = value
    }

    fun put(key: String, value: Boolean) {
        values[key] = value
    }

    /** A measurement shown with the results but never saved (no subsystem reads it). */
    fun measured(label: String, value: Double) {
        measured[label] = value
    }

    /** One telemetry line per value. */
    fun lines(): List<String> = values.map { (key, value) ->
        if (value is Double) "%s = %.6g".format(key, value) else "$key = $value"
    } + measured.map { (label, value) -> "%s = %.6g (not saved)".format(label, value) }

    fun save(): TuningStore.SaveResult =
        if (values.isEmpty()) TuningStore.SaveResult(false, "Nothing to save yet.") else TuningStore.putAll(values)
}
