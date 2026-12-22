package org.firstinspires.ftc.teamcode.auto.sim

import org.firstinspires.ftc.teamcode.auto.AutoTiming
import org.firstinspires.ftc.teamcode.control.ShotEnvelope
import org.firstinspires.ftc.teamcode.control.ShotModel
import org.firstinspires.ftc.teamcode.auto.builder.AutoConfig
import org.firstinspires.ftc.teamcode.auto.builder.Preset
import org.firstinspires.ftc.teamcode.auto.builder.Presets
import org.firstinspires.ftc.teamcode.auto.builder.StartPosition
import org.firstinspires.ftc.teamcode.core.Alliance
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.random.Random

/**
 * CI gate: every preset, both alliances, from its default start and from the other start, through
 * the offline simulator at the timing corners (-20, 0, +20 percent) and seeded random noise. Any
 * rule violation fails the build. T0/T1 run on the untuned drive profile (what the robot has
 * today), T2/T3 on the tuned one (they stay NEEDS TUNING until then).
 *
 * Also runs with a slip so low the wheel cannot reach the CELL (no envelope), so the no-shot paths
 * (shooting steps skipped, dry feed) stay legal too.
 */
class AutoSimCiTest {
    private val presets = Preset.values().filter { it != Preset.CUSTOM }
    private val noises = listOf(Noise.FAST, Noise.NOMINAL, Noise.SLOW) + List(6) { Noise.random(Random(77L + it)) }

    private fun params(p: Preset) = if (p.needsTuning) SimParams.TUNED else SimParams.UNTUNED

    private fun runAll(tag: String) {
        val failures = ArrayList<String>()
        for (preset in presets) {
            for (alliance in Alliance.values()) {
                for (start in StartPosition.values()) {
                    val config = AutoConfig(start, 0.0, preset, Presets.stepsFor(preset))
                    noises.forEachIndexed { i, noise ->
                        val r = AutoSim(alliance, config, params(preset), noise, seed = 500L + i).run()
                        if (r.violations.isNotEmpty()) failures += "$tag $preset $alliance $start noise#$i: ${r.violations.take(3)}"
                        if (start == preset.defaultStart(alliance) && config.hasPark && !r.park) {
                            failures += "$tag $preset $alliance noise#$i: no PARK"
                        }
                    }
                }
            }
        }
        assertTrue(failures.take(10).joinToString("\n"), failures.isEmpty())
    }

    @Test
    fun everyPresetIsLegalOnBothAlliancesUnderTimingNoise() = runAll("default envelope")

    @Test
    fun everyPresetIsLegalWhenNoShotIsReachable() = withModel({ slipEfficiency = 0.35 }) { runAll("no envelope") }

    @Test
    fun blueIsRedRotated() {
        for (preset in presets) {
            val red = AutoSim(Alliance.RED, AutoConfig(preset.defaultStart(Alliance.RED)!!, 0.0, preset, Presets.stepsFor(preset)), seed = 9).run()
            val blue = AutoSim(Alliance.BLUE, AutoConfig(preset.defaultStart(Alliance.BLUE)!!, 0.0, preset, Presets.stepsFor(preset)), seed = 9).run()
            assertEquals("$preset points", red.points, blue.points, 1e-9)
            assertEquals("$preset finish", red.finishSec, blue.finishSec, 1e-6)
        }
    }

    @Test
    fun simulatorCatchesALaunchOutsideTheEnvelopeAsZeroTipChance() {
        // Without an envelope (wheel too slow) every shooting preset scores no TIP and never launches.
        withModel({ slipEfficiency = 0.35 }) {
            for (preset in listOf(Preset.PRELOAD_TIP_PARK, Preset.GARDEN_TIP_PARK, Preset.GARDEN_LZ_CYCLE)) {
                val r = AutoSim(Alliance.RED, AutoConfig(preset.defaultStart(Alliance.RED)!!, 0.0, preset, Presets.stepsFor(preset))).run()
                assertEquals(0, r.tips)
                assertTrue(r.violations.isEmpty())
            }
        }
    }

    @Test
    fun theDefaultModelTipsFromOurHalf() {
        val r = SimEval.evaluate(
            Alliance.RED, AutoConfig(Preset.PRELOAD_TIP_PARK.defaultStart(Alliance.RED)!!, 0.0, Preset.PRELOAD_TIP_PARK, Presets.preloadTipPark()),
            Scenario.of(Alliance.RED, AutoConfig(Preset.PRELOAD_TIP_PARK.defaultStart(Alliance.RED)!!, 0.0, Preset.PRELOAD_TIP_PARK, Presets.preloadTipPark())),
            SimParams.UNTUNED, 60, AutoTiming.firstTipShots,
        )
        assertTrue("TIP rate ${r.tipRate}", r.tipRate > 0.5)
    }

    companion object {
        /** Runs [body] with the shared shot model changed by [change], then restores every field. */
        fun <T> withModel(change: ShotModel.() -> Unit, body: () -> T): T {
            val m = ShotEnvelope.model
            val saved = ShotModel().also { it.copyFrom(m) }
            try {
                m.change()
                return body()
            } finally {
                m.copyFrom(saved)
            }
        }
    }
}
