package org.firstinspires.ftc.teamcode.subsystem

import org.firstinspires.ftc.teamcode.control.ShotEnvelope
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs

class ShotTableSeedTest {
    private val savedD0 = ShooterConfig.lutD0
    private val savedRpm0 = ShooterConfig.lutRpm0

    @After fun restore() {
        ShooterConfig.lutD0 = savedD0
        ShooterConfig.lutRpm0 = savedRpm0
    }

    @Test fun emptySlotsSeedFromThePhysicsModel() {
        val table = ShooterConfig.buildShotTable()
        assertEquals(6, table.size)
        val model = ShotEnvelope.model
        assertEquals(model.minRangeIn, table.shots.first().distance, 1e-9)
        assertEquals(model.maxRangeIn, table.shots.last().distance, 1e-9)
        for (shot in table.shots) assertEquals(model.flywheelRpm(shot.distance), shot.velocity, 1e-9)
    }

    @Test fun unmeasuredRpmStaysNearTheWindowCenterOnOurHalf() {
        // The seed table's straight segments would cut across the curved window at close range;
        // until a slot is measured the shooter asks the model directly.
        val model = ShotEnvelope.model
        val table = ShooterConfig.buildShotTable()
        var d = 38.0
        while (d <= 64.0) {
            val lo = model.windowLowRpm(d)
            val hi = model.windowHighRpm(d)
            val rpm = ShooterConfig.rpmForDistance(table, d)
            assertTrue("$d in: $rpm vs $lo-$hi", abs(rpm - 0.5 * (lo + hi)) <= 0.25 * (hi - lo))
            d += 1.0
        }
    }

    @Test fun unmeasuredRpmUsesTheOffAxisWindow() {
        val model = ShotEnvelope.model
        val table = ShooterConfig.buildShotTable()
        val d = 70.0
        val offAxis = model.flywheelRpm(d, 40.0)
        assertTrue(offAxis.isFinite())
        assertTrue(abs(offAxis - model.flywheelRpm(d, 0.0)) > 1.0)
        assertEquals(offAxis, ShooterConfig.rpmForDistance(table, d, 40.0), 1e-9)
    }

    @Test fun measuredSlotsDriveTheRpm() {
        ShooterConfig.lutD0 = 50.0
        ShooterConfig.lutRpm0 = 2777.0
        assertEquals(2777.0, ShooterConfig.rpmForDistance(ShooterConfig.buildShotTable(), 60.0), 0.0)
    }

    @Test fun anyMeasuredSlotReplacesTheSeed() {
        ShooterConfig.lutD0 = 90.0
        ShooterConfig.lutRpm0 = 3000.0
        val table = ShooterConfig.buildShotTable()
        assertEquals(1, table.size)
        assertEquals(3000.0, table.velocityAt(120.0), 0.0)
    }
}
