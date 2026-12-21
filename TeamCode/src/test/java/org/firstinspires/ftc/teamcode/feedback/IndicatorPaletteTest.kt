package org.firstinspires.ftc.teamcode.feedback

import org.junit.Assert.assertEquals
import org.junit.Test

class IndicatorPaletteTest {
    @Test
    fun exactColorsMapToThemselves() {
        assertEquals(IndicatorPalette.OFF, IndicatorPalette.nearest(0x000000))
        assertEquals(IndicatorPalette.RED, IndicatorPalette.nearest(0xFF0000))
        assertEquals(IndicatorPalette.GREEN, IndicatorPalette.nearest(0x00FF00))
        assertEquals(IndicatorPalette.BLUE, IndicatorPalette.nearest(0x0000FF))
        assertEquals(IndicatorPalette.WHITE, IndicatorPalette.nearest(0xFFFFFF))
    }

    @Test
    fun nearbyColorsSnap() {
        assertEquals(IndicatorPalette.AMBER, IndicatorPalette.nearest(0xFF9000))
        assertEquals(IndicatorPalette.BLUE, IndicatorPalette.nearest(0x1010E0))
        assertEquals(IndicatorPalette.OFF, IndicatorPalette.nearest(0x101010))
    }

    @Test
    fun allianceSteadyColorsLightTheAllianceColor() {
        assertEquals(IndicatorPalette.RED, IndicatorPalette.nearest(IndicatorPalette.ALLIANCE_RED_RGB))
        assertEquals(IndicatorPalette.BLUE, IndicatorPalette.nearest(IndicatorPalette.ALLIANCE_BLUE_RGB))
    }

    @Test
    fun configuredCueDurationCoversBlipsAndMinimum() {
        val cue = Cue(0, 0, listOf(Blip(1.0, 100), Blip(0.0, 100)), minShowSec = 0.5)
        assertEquals(0.5, cue.durationSec, 1e-9)
        assertEquals(1.2, Cue(0, 0, listOf(Blip(1.0, 1200))).durationSec, 1e-9)
    }
}
