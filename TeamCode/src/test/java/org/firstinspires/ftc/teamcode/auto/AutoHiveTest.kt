package org.firstinspires.ftc.teamcode.auto

import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.field.CellRole
import org.junit.Assert.assertEquals
import org.junit.Test

class AutoHiveTest {
    @Test
    fun autoTrackerFlipsOnCountWithoutVision() {
        val t = autoHiveTracker(Alliance.RED)
        repeat(3) { t.onShotLanded(0.0) }
        t.update(AutoTiming.countFlipDelaySec - 0.01)
        assertEquals(CellRole.START_UP, t.upRole)
        t.update(AutoTiming.countFlipDelaySec + 0.01)
        assertEquals(CellRole.START_DOWN, t.upRole)
    }

    @Test
    fun shotsAreCappedAtWhatTheCellNeedsToTip() {
        val t = autoHiveTracker(Alliance.RED)
        assertEquals(3, shotsToFire(4, t)) // first TIP needs 3 (NECTAR preloaded)
        assertEquals(2, shotsToFire(2, t))
        t.onShotLanded(0.0)
        assertEquals(2, shotsToFire(4, t))
        repeat(2) { t.onShotLanded(0.0) }
        assertEquals(0, shotsToFire(4, t)) // TIP expected: never feed a tipping CELL
        t.update(10.0) // count flip
        assertEquals(4, shotsToFire(4, t)) // empty CELL needs 8
    }
}
