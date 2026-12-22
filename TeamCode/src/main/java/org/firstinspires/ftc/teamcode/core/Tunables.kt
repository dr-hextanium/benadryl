package org.firstinspires.ftc.teamcode.core

import java.io.File
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import kotlin.reflect.KMutableProperty0

/**
 * Persistent tuned values. Tuners write `/sdcard/FIRST/benadryl/tuning.json`; every OpMode
 * loads it at init over the Kotlin defaults, so nobody copies numbers by hand.
 *
 * Usage, in a subsystem's `@Configurable` constants object:
 * ```
 * @Configurable
 * object LauncherConfig {
 *     @JvmField var kV = 0.0004
 *     init { Tunables.register("launcher.kV", ::kV) }
 * }
 * ```
 * and in a tuner: `Tunables.save("launcher.kV", fitted.kV)`.
 *
 * Rules:
 * - Keys are `subsystem.name` (at least one dot, letters, digits and underscores).
 * - File format is one flat JSON object of numbers and booleans, shared with the tuners'
 *   `opmode/tune` store. Unknown keys are kept, so values for code that is not loaded survive.
 * - Values load whenever they become available: [load] applies to every registered key, and a key
 *   registered after [load] gets its stored value at registration.
 * - Nothing here throws during init. A missing file means defaults. A corrupt file (including an
 *   empty or blank one) never blocks a save: the first [load] or save that finds it moves it aside
 *   as `tuning.corrupt-<timestamp>.json` (kept for a human to inspect), restores the `.bak` copy of
 *   the last good write if that parses, else starts empty. That happens once and is reported once:
 *   in the [LoadReport] error, or by [takeNotice] for tuners that never call [load].
 * - Writes are read-modify-write through a temp file, fsync and a rename, so a power cut mid-write
 *   leaves the previous file intact. Every good write also refreshes the `.bak` copy.
 *
 * Not for the hot loop: every call here may touch the filesystem or allocate.
 */
object Tunables {
    const val DEFAULT_PATH = RobotFiles.TUNING

    /** Backing file. Tests point this at a temp file. */
    @Volatile
    var file: File = File(DEFAULT_PATH)

    /** Result of [load]. [error] is null on success or when the file does not exist yet. */
    data class LoadReport(val applied: Int, val stored: Int, val rejected: List<String>, val error: String?)

    private val KEY_PATTERN = Regex("""[A-Za-z0-9_]+(\.[A-Za-z0-9_]+)+""")

    private sealed class Entry {
        abstract fun apply(value: Any): Boolean
        abstract fun current(): Any

        class OfDouble(val property: KMutableProperty0<Double>) : Entry() {
            override fun apply(value: Any): Boolean {
                if (value !is Double || !value.isFinite()) return false
                property.set(value)
                return true
            }
            override fun current(): Any = property.get()
        }

        class OfInt(val property: KMutableProperty0<Int>) : Entry() {
            override fun apply(value: Any): Boolean {
                if (value !is Double || !value.isFinite() || value != Math.rint(value)) return false
                property.set(value.toInt())
                return true
            }
            override fun current(): Any = property.get()
        }

        class OfBoolean(val property: KMutableProperty0<Boolean>) : Entry() {
            override fun apply(value: Any): Boolean {
                if (value !is Boolean) return false
                property.set(value)
                return true
            }
            override fun current(): Any = property.get()
        }
    }

    private val entries = LinkedHashMap<String, Entry>()
    private val everRegistered = LinkedHashSet<String>()
    private val stored = LinkedHashMap<String, Any>()

    fun register(key: String, property: KMutableProperty0<Double>) = put(key, Entry.OfDouble(property))

    @JvmName("registerInt")
    fun register(key: String, property: KMutableProperty0<Int>) = put(key, Entry.OfInt(property))

    @JvmName("registerBoolean")
    fun register(key: String, property: KMutableProperty0<Boolean>) = put(key, Entry.OfBoolean(property))

    @Synchronized
    private fun put(key: String, entry: Entry) {
        requireKey(key)
        entries[key] = entry
        everRegistered.add(key)
        stored[key]?.let { entry.apply(it) }
    }

    /** Read [file] and apply every stored value to its registered property. Never throws. */
    @Synchronized
    fun load(): LoadReport {
        var error: String? = null
        val parsed = try {
            if (!file.exists() && backupFile.exists()) {
                error = "${file.path}: missing, loaded backup ${backupFile.name}"
                parse(backupFile)
            } else {
                readOrRecover()
            }
        } catch (e: Exception) {
            // Missing file with a corrupt backup, or a corrupt file that could not be moved aside.
            return LoadReport(0, stored.size, emptyList(), "${file.path}: ${e.message}")
        }
        takeNotice()?.let { error = it }
        stored.clear()
        stored.putAll(parsed)

        var applied = 0
        val rejected = ArrayList<String>()
        for ((key, value) in stored) {
            val entry = entries[key] ?: continue
            if (entry.apply(value)) applied++ else rejected.add(key)
        }
        return LoadReport(applied, stored.size, rejected, error)
    }

    fun save(key: String, value: Double): Boolean = store(key, value)

    fun save(key: String, value: Int): Boolean = store(key, value.toDouble())

    fun save(key: String, value: Boolean): Boolean = store(key, value)

    /**
     * Merge several values into the file in one atomic write and apply them to registered keys.
     * Each value must be a finite [Double], an [Int] or a [Boolean]; any invalid key or value
     * rejects the whole batch (returns false, file untouched).
     */
    @Synchronized
    fun save(values: Map<String, Any>): Boolean {
        val normalized = LinkedHashMap<String, Any>()
        for ((key, value) in values) {
            if (!KEY_PATTERN.matches(key)) return false
            normalized[key] = when (value) {
                is Double -> if (value.isFinite()) value else return false
                is Int -> value.toDouble()
                is Boolean -> value
                else -> return false
            }
        }
        if (!write(normalized)) return false
        for ((key, value) in normalized) entries[key]?.apply(value)
        return true
    }

    /** True if [key] is a valid tunable key (`subsystem.name`). */
    fun isValidKey(key: String): Boolean = KEY_PATTERN.matches(key)

    /**
     * Fresh read of the file without applying anything (so live Panels edits survive). Empty when
     * there is no file yet, null when the file exists but cannot be read or parsed.
     */
    @Synchronized
    fun snapshot(): Map<String, Any>? = try {
        readFile()
    } catch (e: Exception) {
        null
    }

    /** Persist the current value of every registered key. */
    @Synchronized
    fun saveAll(): Boolean {
        val values = LinkedHashMap<String, Any>()
        for ((key, entry) in entries) {
            val v = entry.current()
            values[key] = if (v is Int) v.toDouble() else v
        }
        return write(values)
    }

    /**
     * The one-time report of a corrupt file that was moved aside (see the class rules), or null.
     * Cleared by this call and by [load], which returns it as its error, so it is shown once.
     */
    @Synchronized
    fun takeNotice(): String? = notice.also { notice = null }

    /** Value stored in the file for [key] as of the last [load] or [save], or null. */
    @Synchronized
    fun stored(key: String): Any? = stored[key]

    /** Keys with a registered property. */
    @Synchronized
    fun registeredKeys(): Set<String> = LinkedHashSet(entries.keys)

    /**
     * Every key registered since the process started, kept through [clear]. For the key-catalog
     * test: registrations come from object init blocks that run once per JVM.
     */
    @Synchronized
    fun everRegisteredKeys(): Set<String> = LinkedHashSet(everRegistered)

    /**
     * Drop every registration and stored value. Tests only: registrations come from object init
     * blocks that run once per process, so clearing between OpModes would lose them for good.
     */
    @Synchronized
    fun clear() {
        entries.clear()
        stored.clear()
    }

    @Synchronized
    private fun store(key: String, value: Any): Boolean {
        requireKey(key)
        if (value is Double && !value.isFinite()) return false
        val ok = write(mapOf(key to value))
        if (ok) entries[key]?.apply(value)
        return ok
    }

    /** Merge [updates] into the file on disk and write it atomically. False on any I/O error. */
    private fun write(updates: Map<String, Any>): Boolean {
        val merged = try {
            readOrRecover()
        } catch (e: Exception) {
            return false // a corrupt file that could not be moved aside is never overwritten
        }
        if (!file.exists()) {
            // Lost main file (cut between delete and rename): keep the backup's values.
            try {
                if (backupFile.exists()) merged.putAll(parse(backupFile))
            } catch (ignored: Exception) {
            }
        }
        merged.putAll(updates)
        val text = FlatJson.write(merged)
        if (!RobotFiles.writeAtomically(file, text)) return false
        RobotFiles.writeAtomically(backupFile, text) // best effort: the main file is already good
        stored.clear()
        stored.putAll(merged)
        return true
    }

    /** Copy of the last good write, used by [load] when [file] is missing or corrupt. */
    private val backupFile: File get() = File(file.path + ".bak")

    @Volatile
    private var notice: String? = null

    /**
     * Parsed [file]; empty when it does not exist. A file that exists but does not parse is moved
     * aside and replaced by the backup's values (or nothing), see the class rules. Throws only when
     * the corrupt file cannot be moved, so it is never overwritten without a copy.
     */
    private fun readOrRecover(): LinkedHashMap<String, Any> {
        val error = try {
            return readFile()
        } catch (e: Exception) {
            e.message ?: e.toString()
        }
        val moved = quarantine() ?: throw IllegalStateException("corrupt ($error) and could not be moved aside")
        val backup = try {
            if (backupFile.exists()) parse(backupFile) else null
        } catch (ignored: Exception) {
            null
        }
        notice = if (backup != null && RobotFiles.writeAtomically(file, FlatJson.write(backup))) {
            "${file.name} was corrupt ($error): moved to ${moved.name}, restored ${backupFile.name}"
        } else {
            "${file.name} was corrupt ($error): moved to ${moved.name}, starting empty"
        }
        return backup ?: LinkedHashMap()
    }

    /** Move the corrupt [file] to `<name>.corrupt-<timestamp>.json`. Null if it could not be moved. */
    private fun quarantine(): File? {
        val dir = file.absoluteFile.parentFile ?: return null
        val stamp = SimpleDateFormat("yyyyMMdd-HHmmss-SSS", Locale.US).format(Date())
        var dest = File(dir, "${file.nameWithoutExtension}.corrupt-$stamp.json")
        var n = 1
        while (dest.exists()) dest = File(dir, "${file.nameWithoutExtension}.corrupt-$stamp-${n++}.json")
        return try {
            if (file.renameTo(dest)) return dest
            file.copyTo(dest)
            if (file.delete()) dest else null
        } catch (e: Exception) {
            null
        }
    }

    /** Parsed [file]; empty when it does not exist. Throws when it exists but is blank or bad. */
    private fun readFile(): LinkedHashMap<String, Any> = if (file.exists()) parse(file) else LinkedHashMap()

    private fun parse(f: File): LinkedHashMap<String, Any> {
        val text = f.readText()
        // A blank file is what a power cut before fsync leaves behind: corrupt, not "no values".
        require(text.isNotBlank()) { "file is empty" }
        return FlatJson.parse(text)
    }

    private fun requireKey(key: String) {
        require(KEY_PATTERN.matches(key)) { "Tunable key must look like subsystem.name, was '$key'" }
    }
}

/**
 * Minimal reader and writer for one flat JSON object of numbers and booleans. Hand-rolled so it
 * behaves identically on the robot and in JVM tests (android.jar's org.json is a stub there).
 * Numbers parse as [Double]; `null` values are dropped.
 */
internal object FlatJson {
    fun write(values: Map<String, Any>): String {
        val sb = StringBuilder("{\n")
        val keys = values.keys.sorted()
        keys.forEachIndexed { i, key ->
            sb.append("  \"").append(escape(key)).append("\": ")
            when (val v = values.getValue(key)) {
                is Boolean -> sb.append(v)
                is Double -> sb.append(if (v == Math.rint(v) && kotlin.math.abs(v) < 1e15) v.toLong().toString() else v.toString())
                else -> throw IllegalArgumentException("Unsupported value for $key: $v")
            }
            if (i < keys.size - 1) sb.append(',')
            sb.append('\n')
        }
        return sb.append("}\n").toString()
    }

    fun parse(text: String): LinkedHashMap<String, Any> = Parser(text).parseObject()

    private fun escape(s: String): String = s.replace("\\", "\\\\").replace("\"", "\\\"")

    private class Parser(private val s: String) {
        private var i = 0

        fun parseObject(): LinkedHashMap<String, Any> {
            val out = LinkedHashMap<String, Any>()
            skipWs()
            expect('{')
            skipWs()
            if (peek() == '}') {
                i++
                return finish(out)
            }
            while (true) {
                skipWs()
                val key = parseString()
                skipWs()
                expect(':')
                skipWs()
                val value = parseValue()
                if (value != null) out[key] = value
                skipWs()
                when (next()) {
                    ',' -> continue
                    '}' -> return finish(out)
                    else -> fail("expected ',' or '}'")
                }
            }
        }

        private fun finish(out: LinkedHashMap<String, Any>): LinkedHashMap<String, Any> {
            skipWs()
            if (i != s.length) fail("trailing content")
            return out
        }

        private fun parseValue(): Any? = when {
            s.startsWith("true", i) -> { i += 4; true }
            s.startsWith("false", i) -> { i += 5; false }
            s.startsWith("null", i) -> { i += 4; null }
            else -> parseNumber()
        }

        private fun parseNumber(): Double {
            val start = i
            while (i < s.length && s[i] in "+-0123456789.eE") i++
            if (start == i) fail("expected a number, boolean or null")
            return s.substring(start, i).toDoubleOrNull() ?: fail("bad number")
        }

        private fun parseString(): String {
            expect('"')
            val sb = StringBuilder()
            while (true) {
                val c = next()
                when (c) {
                    '"' -> return sb.toString()
                    '\\' -> when (val e = next()) {
                        '"', '\\', '/' -> sb.append(e)
                        'n' -> sb.append('\n')
                        't' -> sb.append('\t')
                        'u' -> {
                            if (i + 4 > s.length) fail("bad escape")
                            sb.append(s.substring(i, i + 4).toInt(16).toChar())
                            i += 4
                        }
                        else -> fail("bad escape")
                    }
                    else -> sb.append(c)
                }
            }
        }

        private fun skipWs() {
            while (i < s.length && s[i].isWhitespace()) i++
        }

        private fun peek(): Char = if (i < s.length) s[i] else fail("unexpected end")

        private fun next(): Char = if (i < s.length) s[i++] else fail("unexpected end")

        private fun expect(c: Char) {
            if (next() != c) fail("expected '$c'")
        }

        private fun fail(msg: String): Nothing = throw IllegalArgumentException("$msg at offset $i")
    }
}
