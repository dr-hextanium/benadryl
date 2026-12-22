package org.firstinspires.ftc.teamcode.auto.builder

import org.firstinspires.ftc.teamcode.core.Alliance
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class ConfigCodecTest {
    private val allSteps = listOf(
        AutoStep.Wait(1.5),
        AutoStep.ScorePreload(HiveTarget.NEAR_CELL),
        AutoStep.Leave,
        AutoStep.Collect(PickupSpot.SPILL_FIRST_TIP),
        AutoStep.TipHive(HiveTarget.FAR_CELL),
        AutoStep.Park,
    )

    @Test
    fun roundTripKeepsEverything() {
        val config = AutoConfig(StartPosition.NEAR_WALL_FAR, 3.5, Preset.CUSTOM, allSteps)
        val decoded = ConfigCodec.decode(ConfigCodec.encode(Alliance.BLUE, config))
        assertEquals(Alliance.BLUE, decoded.alliance)
        assertEquals(config, decoded.config)
        assertTrue(decoded.warnings.toString(), decoded.warnings.isEmpty())
    }

    @Test
    fun roundTripEveryPreset() {
        for (preset in Preset.values()) {
            val config = AutoConfig(preset = preset, steps = Presets.stepsFor(preset, allSteps))
            assertEquals(config, ConfigCodec.decode(ConfigCodec.encode(Alliance.RED, config)).config)
        }
    }

    @Test
    fun ignoresUnknownKeysAndSkipsUnknownSteps() {
        val json = """
            {"version": 1, "extra": {"a": [1, 2, null, true]}, "alliance": "BLUE",
             "startPosition": "NEAR_WALL_FAR", "startDelaySec": 2.0, "preset": "CUSTOM",
             "steps": [{"type": "Leave", "speed": 9}, {"type": "Teleport"}, {"type": "Park"}]}
        """.trimIndent()
        val decoded = ConfigCodec.decode(json)
        assertEquals(Alliance.BLUE, decoded.alliance)
        assertEquals(listOf(AutoStep.Leave, AutoStep.Park), decoded.config.steps)
        assertTrue(decoded.warnings.any { it.contains("Teleport") })
    }

    @Test
    fun missingKeysFallBackToDefaults() {
        val decoded = ConfigCodec.decode("""{"preset": "GARDEN_LZ_CYCLE"}""")
        val default = AutoConfig()
        assertEquals(Alliance.RED, decoded.alliance)
        assertEquals(default.startPosition, decoded.config.startPosition)
        assertEquals(0.0, decoded.config.startDelaySec, 0.0)
        assertEquals(Presets.gardenLzCycle(), decoded.config.steps)
        assertTrue(decoded.warnings.isNotEmpty())
    }

    @Test
    fun retiredPresetAndSpotNamesFallBackWithWarnings() {
        val decoded = ConfigCodec.decode(
            """{"version":1,"preset":"MAX_TIPS","steps":[{"type":"Collect","spot":"SPIKE_1"}]}""",
        )
        assertEquals(AutoConfig().preset, decoded.config.preset)
        assertEquals(listOf(AutoStep.Collect(PickupSpot.GARDEN)), decoded.config.steps)
        assertTrue(decoded.warnings.any { "MAX_TIPS" in it })
        assertTrue(decoded.warnings.any { "SPIKE_1" in it })
    }

    @Test
    fun unknownEnumFallsBack() {
        val decoded = ConfigCodec.decode(
            """{"version":1,"alliance":"GREEN","steps":[{"type":"Collect","spot":"MOON"}]}""",
        )
        assertEquals(Alliance.RED, decoded.alliance)
        assertEquals(listOf(AutoStep.Collect(PickupSpot.GARDEN)), decoded.config.steps)
    }

    @Test
    fun malformedInputNeverThrows() {
        for (bad in listOf(null, "", "{", "[1,2]", "{\"steps\": [}", "nope", "{\"a\":1} trailing", "\"\\u12\"")) {
            val decoded = ConfigCodec.decode(bad)
            assertEquals(AutoConfig(), decoded.config)
            assertTrue(decoded.warnings.isNotEmpty())
        }
    }

    @Test
    fun clampsDelayAndWarnsOnNewerVersion() {
        val decoded = ConfigCodec.decode("""{"version": 99, "startDelaySec": 500, "steps": []}""")
        assertEquals(AutoConfig.MAX_START_DELAY_SEC, decoded.config.startDelaySec, 0.0)
        assertTrue(decoded.warnings.any { it.contains("newer") })
    }
}
