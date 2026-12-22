package org.firstinspires.ftc.teamcode.auto

import com.arcrobotics.ftclib.command.CommandBase
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.field.FieldPose
import org.firstinspires.ftc.teamcode.testfakes.FakeTimeSource
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI

class AutoStepTimingTest {
    private class FakeFollower(var x0: Double, var y0: Double, var h0: Double) : PathFollower {
        var valid = true
        var speed = 0.0
        var followed: PlannedPath? = null
        var stops = 0
        override val poseValid: Boolean get() = valid
        override val x: Double get() = x0
        override val y: Double get() = y0
        override val headingRad: Double get() = h0
        override val speedInPerSec: Double get() = speed
        override val turnRateRadPerSec: Double get() = 0.0
        override fun follow(path: PlannedPath, maxPower: Double) {
            followed = path
        }
        override fun stop() {
            stops++
        }
        override fun setPose(pose: FieldPose) {
            x0 = pose.x
            y0 = pose.y
            h0 = pose.headingRad
        }
    }

    /** Never finishes on its own. */
    private class Forever : CommandBase() {
        var ended = false
        var interrupted = false
        override fun end(interrupted: Boolean) {
            ended = true
            this.interrupted = interrupted
        }
    }

    private fun run(cmd: CommandBase, clock: FakeTimeSource, dt: Double, maxTicks: Int, tick: () -> Unit = {}): Int {
        cmd.initialize()
        var n = 0
        while (!cmd.isFinished() && n < maxTicks) {
            clock.advance(dt)
            tick()
            cmd.execute()
            n++
        }
        cmd.end(!cmd.isFinished())
        return n
    }

    // ---- Deadline / TimedStep ----

    @Test
    fun stepTimesOutAndInterruptsRunningPhase() {
        val clock = FakeTimeSource()
        val phase = Forever()
        val logs = ArrayList<String>()
        var cleaned = false
        val step = TimedStep("s", { 1.0 }, listOf(phase), clock, { logs += it }) { cleaned = true }
        val ticks = run(step, clock, 0.02, 1000)
        assertEquals(TimedStep.Outcome.TIMED_OUT, step.outcome)
        assertEquals(50, ticks)
        assertTrue(phase.ended && phase.interrupted)
        assertTrue(cleaned)
        assertTrue(logs.any { "timed out" in it })
    }

    @Test
    fun badTimeoutExpiresImmediately() {
        val d = Deadline()
        d.start(5.0, Double.NaN)
        assertTrue(d.expired(5.0))
        d.start(5.0, -1.0)
        assertTrue(d.expired(5.0))
        d.start(5.0, 2.0)
        assertFalse(d.expired(6.9))
        assertTrue(d.expired(7.0))
    }

    @Test
    fun stepRunsPhasesInOrderThenDone() {
        val clock = FakeTimeSource()
        val order = ArrayList<Int>()
        val step = TimedStep("s", { 5.0 }, listOf(RunOnce { order += 1 }, RunOnce { order += 2 }), clock, {})
        run(step, clock, 0.02, 100)
        assertEquals(listOf(1, 2), order)
        assertEquals(TimedStep.Outcome.DONE, step.outcome)
    }

    @Test
    fun abortedPhaseSkipsTheRestOfTheStep() {
        val clock = FakeTimeSource()
        val follower = FakeFollower(40.0, 32.0, PI / 2).apply { valid = false }
        var ranAfter = false
        val drive = DriveTo("go", follower, AutoPlanner(Alliance.RED), { FieldPose(30.0, 40.0, PI / 2) }, { 1.0 }, clock)
        val step = TimedStep("s", { 5.0 }, listOf(drive, RunOnce { ranAfter = true }), clock, {})
        run(step, clock, 0.02, 100)
        assertEquals(TimedStep.Outcome.ABORTED, step.outcome)
        assertFalse(ranAfter)
        assertNull(follower.followed)
    }

    // ---- DriveTo ----

    @Test
    fun stuckRobotAbortsAndStops() {
        val clock = FakeTimeSource()
        val follower = FakeFollower(40.0, 32.0, PI / 2)
        val drive = DriveTo("go", follower, AutoPlanner(Alliance.RED), { FieldPose(30.0, 40.0, PI / 2) }, { 1.0 }, clock)
        val ticks = run(drive, clock, 0.02, 1000) // robot never moves
        assertNotNull(follower.followed)
        assertTrue("stuck" in drive.abortReason!!)
        assertTrue(ticks * 0.02 >= AutoTiming.stuckWindowSec - 1e-9)
        assertTrue(ticks * 0.02 < AutoTiming.stuckWindowSec + 0.1)
        assertEquals(1, follower.stops)
    }

    @Test
    fun poseLostMidDriveAbortsAndStopsOnTheFirstBadLoop() {
        val clock = FakeTimeSource()
        val follower = FakeFollower(40.0, 32.0, PI / 2)
        val drive = DriveTo("go", follower, AutoPlanner(Alliance.RED), { FieldPose(30.0, 40.0, PI / 2) }, { 1.0 }, clock)
        drive.initialize()
        assertNotNull(follower.followed)
        clock.advance(0.02)
        drive.execute()
        assertFalse(drive.isFinished())
        follower.valid = false
        clock.advance(0.02)
        drive.execute()
        assertTrue(drive.isFinished())
        assertTrue("pose lost" in drive.abortReason!!)
        drive.end(false)
        assertEquals(1, follower.stops)
    }

    @Test
    fun movingRobotIsNotStuckAndArrivesOnMeasuredState() {
        val clock = FakeTimeSource()
        val follower = FakeFollower(40.0, 32.0, PI / 2)
        val goal = FieldPose(30.0, 40.0, PI / 2)
        val drive = DriveTo("go", follower, AutoPlanner(Alliance.RED), { goal }, { 1.0 }, clock)
        run(drive, clock, 0.02, 1000) {
            // Approach the goal at 30 in/s, then report still.
            val dx = goal.x - follower.x0
            val dy = goal.y - follower.y0
            val d = Math.hypot(dx, dy)
            val step = minOf(d, 0.6)
            if (d > 1e-9) {
                follower.x0 += dx / d * step
                follower.y0 += dy / d * step
            }
            follower.speed = if (step > 0.0) 30.0 else 0.0
        }
        assertNull(drive.abortReason)
        assertTrue(drive.isFinished())
        assertEquals(0, follower.stops)
    }

    @Test
    fun arrivalNeedsLowSpeedNotJustPosition() {
        val gate = ArrivalGate()
        // In position but still moving fast: not arrived.
        assertFalse(gate.update(0.0, 0.5, 0.0, 10.0, 0.0, 1.5, 0.07, 3.0, 0.5, 0.06))
        assertFalse(gate.update(0.1, 0.5, 0.0, 10.0, 0.0, 1.5, 0.07, 3.0, 0.5, 0.06))
        // Slow, but must hold for the settle time.
        assertFalse(gate.update(0.2, 0.5, 0.0, 1.0, 0.0, 1.5, 0.07, 3.0, 0.5, 0.06))
        assertTrue(gate.update(0.27, 0.5, 0.0, 1.0, 0.0, 1.5, 0.07, 3.0, 0.5, 0.06))
        // NaN never counts.
        assertFalse(gate.update(0.3, Double.NaN, 0.0, 1.0, 0.0, 1.5, 0.07, 3.0, 0.5, 0.06))
    }

    @Test
    fun progressWatchIgnoresSlowCreepNearTheEnd() {
        val w = ProgressWatch(windowSec = 0.5, minMoveIn = 1.0, nearEndIn = 3.0)
        w.reset(0.0, 0.0, 0.0)
        for (i in 1..100) assertFalse(w.update(i * 0.02, 0.0, 0.0, 2.0))
        w.reset(0.0, 0.0, 0.0)
        assertFalse(w.update(0.4, 0.0, 0.0, 20.0))
        assertTrue(w.update(0.5, 0.0, 0.0, 20.0))
        // NaN pose is no progress.
        w.reset(0.0, 0.0, 0.0)
        assertTrue(w.update(0.6, Double.NaN, Double.NaN, Double.NaN))
    }

    @Test
    fun doneWhenFinishesWithoutDriving() {
        val clock = FakeTimeSource()
        val follower = FakeFollower(40.0, 32.0, PI / 2)
        val planner = AutoPlanner(Alliance.RED)
        val leave = DriveTo("Leave", follower, planner, { FieldPose(60.0, 26.0, PI / 2) }, { 1.0 }, clock, planner::isOffWall)
        leave.initialize()
        assertTrue(leave.isFinished())
        assertNull(leave.abortReason)
        assertNull(follower.followed)
    }

    @Test
    fun noSafeRouteAborts() {
        val clock = FakeTimeSource()
        val follower = FakeFollower(40.0, 32.0, PI / 2)
        val drive = DriveTo("x", follower, AutoPlanner(Alliance.RED), { FieldPose(100.0, 32.0, PI / 2) }, { 1.0 }, clock)
        drive.initialize()
        assertTrue("no safe route" in drive.abortReason!!)
        assertNull(follower.followed)
    }
}
