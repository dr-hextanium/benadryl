package org.firstinspires.ftc.teamcode.auto

import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.field.CellRole
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

/** AUTO INIT searches both CELLs' shot poses, so a TIP never runs the grid search in the loop. */
class ShotPoseWarmTest {
    @Test fun warmSearchesBothCells() {
        val n = ShotEnvelope.warm()
        assertTrue(ShotEnvelope.isWarm(CellRole.START_UP))
        assertTrue(ShotEnvelope.isWarm(CellRole.START_DOWN))
        assertEquals(CellRole.values().count { ShotEnvelope.bestPose(Alliance.RED, it) != null }, n)
    }

    @Test fun warmPoseIsServedFromTheCacheForEitherAlliance() {
        ShotEnvelope.warm()
        for (alliance in Alliance.values()) {
            for (role in CellRole.values()) {
                val t0 = System.nanoTime()
                AutoTargets.shoot(alliance, role)
                assertTrue("$alliance $role took ${(System.nanoTime() - t0) / 1e6} ms", System.nanoTime() - t0 < 5_000_000L)
            }
        }
    }
}
