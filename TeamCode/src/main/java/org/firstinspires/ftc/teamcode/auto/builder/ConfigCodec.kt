package org.firstinspires.ftc.teamcode.auto.builder

import org.firstinspires.ftc.teamcode.core.Alliance

/**
 * Hand-rolled JSON for the saved builder state. org.json is stubbed in JVM unit tests, so it is
 * not used. Decoding never throws: anything unreadable falls back to defaults plus a warning.
 */
object ConfigCodec {
    const val VERSION = 1

    data class Decoded(val alliance: Alliance, val config: AutoConfig, val warnings: List<String>)

    fun encode(alliance: Alliance, config: AutoConfig): String = buildString {
        append("{\n")
        append("  \"version\": ").append(VERSION).append(",\n")
        append("  \"alliance\": ").appendString(alliance.name).append(",\n")
        append("  \"startPosition\": ").appendString(config.startPosition.name).append(",\n")
        append("  \"startDelaySec\": ").appendNumber(config.startDelaySec).append(",\n")
        append("  \"preset\": ").appendString(config.preset.name).append(",\n")
        append("  \"steps\": [")
        config.steps.forEachIndexed { i, step ->
            if (i > 0) append(',')
            append("\n    ")
            appendStep(step)
        }
        if (config.steps.isNotEmpty()) append("\n  ")
        append("]\n}\n")
    }

    fun decode(text: String?): Decoded {
        val warnings = ArrayList<String>()
        val default = AutoConfig()
        if (text.isNullOrBlank()) {
            return Decoded(Alliance.RED, default, listOf("No saved config, using defaults"))
        }
        val root = JsonParser(text).parseDocument() as? Map<*, *>
            ?: return Decoded(Alliance.RED, default, listOf("Saved config is unreadable, using defaults"))

        val version = (root["version"] as? Double)?.toInt()
        if (version == null) warnings += "Saved config has no version"
        else if (version > VERSION) warnings += "Saved config is version $version, newer than $VERSION"

        val alliance = enumOr(root["alliance"], Alliance.RED, "alliance", warnings)
        val start = enumOr(root["startPosition"], default.startPosition, "startPosition", warnings)
        val delay = (root["startDelaySec"] as? Double)
            ?.takeIf { it.isFinite() }
            ?.coerceIn(0.0, AutoConfig.MAX_START_DELAY_SEC)
            ?: default.startDelaySec
        val preset = enumOr(root["preset"], default.preset, "preset", warnings)

        val rawSteps = root["steps"] as? List<*>
        val steps = if (rawSteps == null) {
            warnings += "Saved config has no steps, using preset"
            Presets.stepsFor(preset)
        } else {
            rawSteps.mapNotNull { decodeStep(it, warnings) }
        }

        return Decoded(alliance, AutoConfig(start, delay, preset, steps), warnings)
    }

    private fun StringBuilder.appendStep(step: AutoStep) {
        append("{\"type\": ")
        when (step) {
            is AutoStep.Wait -> appendString("Wait").append(", \"sec\": ").appendNumber(step.sec)
            AutoStep.Leave -> appendString("Leave")
            is AutoStep.ScorePreload ->
                appendString("ScorePreload").append(", \"target\": ").appendString(step.target.name)
            is AutoStep.Collect ->
                appendString("Collect").append(", \"spot\": ").appendString(step.spot.name)
            is AutoStep.TipHive ->
                appendString("TipHive").append(", \"target\": ").appendString(step.target.name)
            AutoStep.Park -> appendString("Park")
        }
        append('}')
    }

    private fun decodeStep(raw: Any?, warnings: MutableList<String>): AutoStep? {
        val obj = raw as? Map<*, *>
        if (obj == null) {
            warnings += "Skipped a step that is not an object"
            return null
        }
        return when (val type = obj["type"] as? String) {
            "Wait" -> {
                val sec = (obj["sec"] as? Double)?.takeIf { it.isFinite() && it > 0.0 }
                if (sec == null) {
                    warnings += "Skipped a Wait with no valid sec"
                    null
                } else AutoStep.Wait(sec)
            }
            "Leave" -> AutoStep.Leave
            "ScorePreload" -> AutoStep.ScorePreload(enumOr(obj["target"], HiveTarget.AUTO, "target", warnings))
            "Collect" -> AutoStep.Collect(enumOr(obj["spot"], PickupSpot.GARDEN, "spot", warnings))
            "TipHive" -> AutoStep.TipHive(enumOr(obj["target"], HiveTarget.AUTO, "target", warnings))
            "Park" -> AutoStep.Park
            else -> {
                warnings += "Skipped unknown step type ${type ?: "(none)"}"
                null
            }
        }
    }

    private inline fun <reified E : Enum<E>> enumOr(
        raw: Any?,
        fallback: E,
        key: String,
        warnings: MutableList<String>,
    ): E {
        val name = raw as? String
        if (name == null) {
            warnings += "Missing $key, using ${fallback.name}"
            return fallback
        }
        return enumValues<E>().firstOrNull { it.name == name } ?: run {
            warnings += "Unknown $key $name, using ${fallback.name}"
            fallback
        }
    }

    private fun StringBuilder.appendNumber(value: Double): StringBuilder =
        append(if (value.isFinite()) value.toString() else "0.0")

    private fun StringBuilder.appendString(value: String): StringBuilder {
        append('"')
        for (c in value) {
            when (c) {
                '"' -> append("\\\"")
                '\\' -> append("\\\\")
                '\n' -> append("\\n")
                '\r' -> append("\\r")
                '\t' -> append("\\t")
                else -> if (c < ' ') append("\\u%04x".format(c.code)) else append(c)
            }
        }
        append('"')
        return this
    }
}

/**
 * Minimal JSON reader: objects become Map<String, Any?>, arrays List<Any?>, numbers Double.
 * Returns null from [parseDocument] on any syntax error.
 */
internal class JsonParser(private val text: String) {
    private var pos = 0

    private class Malformed : RuntimeException()

    fun parseDocument(): Any? = try {
        val value = parseValue()
        skipWhitespace()
        if (pos != text.length) null else value
    } catch (e: Malformed) {
        null
    } catch (e: NumberFormatException) {
        null
    } catch (e: StackOverflowError) {
        null
    }

    private fun parseValue(): Any? {
        skipWhitespace()
        if (pos >= text.length) throw Malformed()
        return when (val c = text[pos]) {
            '{' -> parseObject()
            '[' -> parseArray()
            '"' -> parseString()
            't' -> literal("true", true)
            'f' -> literal("false", false)
            'n' -> literal("null", null)
            else -> if (c == '-' || c.isDigit()) parseNumber() else throw Malformed()
        }
    }

    private fun parseObject(): Map<String, Any?> {
        pos++ // {
        val map = LinkedHashMap<String, Any?>()
        skipWhitespace()
        if (peek() == '}') {
            pos++
            return map
        }
        while (true) {
            skipWhitespace()
            if (peek() != '"') throw Malformed()
            val key = parseString()
            skipWhitespace()
            expect(':')
            map[key] = parseValue()
            skipWhitespace()
            when (next()) {
                ',' -> continue
                '}' -> return map
                else -> throw Malformed()
            }
        }
    }

    private fun parseArray(): List<Any?> {
        pos++ // [
        val list = ArrayList<Any?>()
        skipWhitespace()
        if (peek() == ']') {
            pos++
            return list
        }
        while (true) {
            list += parseValue()
            skipWhitespace()
            when (next()) {
                ',' -> continue
                ']' -> return list
                else -> throw Malformed()
            }
        }
    }

    private fun parseString(): String {
        pos++ // opening quote
        val sb = StringBuilder()
        while (true) {
            val c = next()
            when (c) {
                '"' -> return sb.toString()
                '\\' -> when (next()) {
                    '"' -> sb.append('"')
                    '\\' -> sb.append('\\')
                    '/' -> sb.append('/')
                    'b' -> sb.append('\b')
                    'f' -> sb.append('\u000C')
                    'n' -> sb.append('\n')
                    'r' -> sb.append('\r')
                    't' -> sb.append('\t')
                    'u' -> {
                        if (pos + 4 > text.length) throw Malformed()
                        sb.append(text.substring(pos, pos + 4).toInt(16).toChar())
                        pos += 4
                    }
                    else -> throw Malformed()
                }
                else -> sb.append(c)
            }
        }
    }

    private fun parseNumber(): Double {
        val start = pos
        while (pos < text.length && text[pos] in "+-0123456789.eE") pos++
        return text.substring(start, pos).toDouble()
    }

    private fun literal(word: String, value: Any?): Any? {
        if (!text.startsWith(word, pos)) throw Malformed()
        pos += word.length
        return value
    }

    private fun skipWhitespace() {
        while (pos < text.length && text[pos].isWhitespace()) pos++
    }

    private fun peek(): Char = if (pos < text.length) text[pos] else throw Malformed()

    private fun next(): Char = peek().also { pos++ }

    private fun expect(c: Char) {
        if (next() != c) throw Malformed()
    }
}
