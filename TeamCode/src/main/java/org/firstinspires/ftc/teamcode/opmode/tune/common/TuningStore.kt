package org.firstinspires.ftc.teamcode.opmode.tune.common

import org.firstinspires.ftc.teamcode.core.Tunables

/**
 * Tuner-facing view of the one tuning file. Every read and write goes through [Tunables] (same
 * file, same format, same atomic merge), so a tuner save is live in the running process and loads
 * at the next init. This object only adds tuner-friendly results.
 *
 * Rules (enforced by [Tunables]):
 * - Writes merge: keys not being written are kept exactly as they were.
 * - Writes are atomic: a temp file is written, then renamed over the real one.
 * - A file that exists but does not parse is never overwritten. The save fails and says why, so a
 *   teammate can fix or delete the file by hand instead of losing every tuned value.
 */
object TuningStore {
    const val PATH = Tunables.DEFAULT_PATH

    /** Outcome of a save. [message] is short enough for one telemetry line. */
    class SaveResult(val ok: Boolean, val message: String)

    /** Every stored value (Double or Boolean), or null when the file exists but is corrupt. */
    fun load(): Map<String, Any>? = Tunables.snapshot()

    fun getDouble(key: String): Double? = load()?.get(key) as? Double

    fun getBoolean(key: String): Boolean? = load()?.get(key) as? Boolean

    fun put(key: String, value: Double): SaveResult = putAll(mapOf(key to value))

    fun put(key: String, value: Boolean): SaveResult = putAll(mapOf(key to value))

    /** Merges [values] into the file. Each value must be a Double or a Boolean. */
    fun putAll(values: Map<String, Any>): SaveResult {
        val path = Tunables.file.path
        if (Tunables.snapshot() == null) return SaveResult(false, "NOT SAVED: $path is corrupt, fix or delete it")
        for ((key, value) in values) {
            if (!Tunables.isValidKey(key)) return SaveResult(false, "NOT SAVED: bad key '$key' (want subsystem.name)")
            when (value) {
                is Double -> if (!value.isFinite()) return SaveResult(false, "NOT SAVED: $key is $value")
                is Boolean -> {}
                else -> return SaveResult(false, "NOT SAVED: $key must be a Double or Boolean")
            }
        }
        return if (Tunables.save(values)) {
            SaveResult(true, "saved ${values.keys.joinToString()}")
        } else {
            SaveResult(false, "NOT SAVED: could not write $path")
        }
    }
}
