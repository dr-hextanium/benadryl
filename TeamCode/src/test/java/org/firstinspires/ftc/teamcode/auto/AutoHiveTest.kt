package org.firstinspires.ftc.teamcode.auto

import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.field.CellRole
import org.junit.Assert.assertEquals
import org.junit.Test

class AutoHiveTest {
    @Test
    fun dryFeedEndsAfterTheGateIsOpenWithNoShot() {
        val w = DryFeedWatch()
        w.reset(0.0)
        w.update(0.5, gateOpen = false, shotCounted = false, limitSec = 0.8) // closed time does not count
        w.update(1.0, gateOpen = true, shotCounted = false, limitSec = 0.8)
        w.update(1.5, gateOpen = true, shotCounted = true, limitSec = 0.8) // a shot resets it
        w.update(2.0, gateOpen = true, shotCounted = false, limitSec = 0.8)
        assertEquals(false, w.dry)
        w.update(2.4, gateOpen = true, shotCounted = false, limitSec = 0.8)
        assertEquals(true, w.dry)
    }

    @Test
    fun autoTrackerFlipsOnCountWithoutVision() {
        val t = autoHiveTracker(Alliance.RED)
        repeat(AutoTiming.firstTipShots) { t.onShotLanded(0.0) }
        t.update(AutoTiming.countFlipDelaySec - 0.01)
        assertEquals(CellRole.START_UP, t.upRole)
        t.update(AutoTiming.countFlipDelaySec + 0.01)
        assertEquals(CellRole.START_DOWN, t.upRole)
    }

    @Test
    fun shotsAreCappedAtWhatTheCellNeedsToTip() {
        val t = autoHiveTracker(Alliance.RED)
        // First TIP: every preload is fired (AutoTiming.firstTipShots = 4), not just the 3 that tip it.
        assertEquals(4, shotsToFire(4, t))
        assertEquals(2, shotsToFire(2, t))
        t.onShotLanded(0.0)
        assertEquals(3, shotsToFire(4, t))
        repeat(3) { t.onShotLanded(0.0) }
        assertEquals(0, shotsToFire(4, t)) // TIP expected: never feed a tipping CELL
        t.update(10.0) // count flip
        assertEquals(4, shotsToFire(4, t)) // empty CELL needs 8
    }

    @Test
    fun collectIsSkippedWhileAnythingMayBeOnBoard() {
        val h = HeldEstimate()
        val g1 = h.collectGate("Collect")
        g1.initialize()
        assertEquals("Collect skipped: may still hold 4 POLLEN (G407)", g1.abortReason)
        h.afterCollect(g1)
        h.afterShoot(counted = 3, ranDry = false)
        assertEquals(1, h.count)
        h.afterShoot(counted = 0, ranDry = true) // gate open, nothing came: empty
        val g2 = h.collectGate("Collect")
        g2.initialize()
        assertEquals(null, g2.abortReason)
        h.afterCollect(g2)
        assertEquals(4, h.count) // a collect is assumed to fill the robot
    }
}
