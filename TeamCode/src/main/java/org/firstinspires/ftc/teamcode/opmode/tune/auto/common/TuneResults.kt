package org.firstinspires.ftc.teamcode.opmode.tune.auto.common

import org.firstinspires.ftc.teamcode.opmode.tune.common.TuningStore

/**
 * Results of one tuning run, keyed `"<prefix>.<field>"`. Nothing touches the file until [save],
 * which merges every value in one atomic write.
 */
class TuneResults {
    private val values = LinkedHashMap<String, Any>()

    val isEmpty: Boolean get() = values.isEmpty()

    fun put(key: String, value: Double) {
        values[key] = value
    }

    fun put(key: String, value: Boolean) {
        values[key] = value
    }

    /** One telemetry line per value. */
    fun lines(): List<String> = values.map { (key, value) ->
        if (value is Double) "%s = %.6g".format(key, value) else "$key = $value"
    }

    fun save(): TuningStore.SaveResult =
        if (values.isEmpty()) TuningStore.SaveResult(false, "Nothing to save yet.") else TuningStore.putAll(values)
}
