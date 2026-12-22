package org.firstinspires.ftc.teamcode.subsystem

import org.firstinspires.ftc.teamcode.control.ShotEnvelope
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Test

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

    @Test fun anyMeasuredSlotReplacesTheSeed() {
        ShooterConfig.lutD0 = 90.0
        ShooterConfig.lutRpm0 = 3000.0
        val table = ShooterConfig.buildShotTable()
        assertEquals(1, table.size)
        assertEquals(3000.0, table.velocityAt(120.0), 0.0)
    }
}
