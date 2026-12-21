package org.firstinspires.ftc.teamcode.auto

import org.firstinspires.ftc.teamcode.auto.builder.PickupSpot
import org.firstinspires.ftc.teamcode.auto.builder.StartPosition
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.Field
import org.firstinspires.ftc.teamcode.field.AimSolver
import org.firstinspires.ftc.teamcode.field.CellRole
import org.firstinspires.ftc.teamcode.field.FieldMap
import org.firstinspires.ftc.teamcode.field.FieldPose
import org.firstinspires.ftc.teamcode.field.SideGuard
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI
import kotlin.math.abs

class AutoPlannerTest {
    /** Every named target for [a], in a plausible plan order. */
    private fun targets(a: Alliance): List<Pair<String, FieldPose>> {
        val out = ArrayList<Pair<String, FieldPose>>()
        for (p in StartPosition.values()) out += "leave $p" to AutoTargets.leave(a, p)
        for (r in CellRole.values()) out += "shoot $r" to AutoTargets.shoot(a, r)
        for (s in PickupSpot.values()) {
            out += "approach $s" to AutoTargets.collectApproach(a, s)
            out += "pickup $s" to AutoTargets.collectPickup(a, s)
        }
        out += "park" to AutoTargets.park(a)
        return out
    }

    private fun starts(a: Alliance) = StartPosition.values().map { "start $it" to AutoTargets.start(a, it) }

    @Test
    fun everyTargetIsReachableFromEveryStartAndTargetOnBothAlliances() {
        for (a in Alliance.values()) {
            val planner = AutoPlanner(a)
            val froms = starts(a) + targets(a)
            for ((fromName, from) in froms) {
                for ((toName, to) in targets(a)) {
                    val path = planner.route("$fromName -> $toName", from, to)
                    assertNotNull("$a $fromName -> $toName has no safe route", path)
                    assertNull("$a $fromName -> $toName", planner.check(path!!))
                }
            }
        }
    }

    @Test
    fun everyPlannedPointStaysOnOwnHalfWithFootprint() {
        for (a in Alliance.values()) {
            val planner = AutoPlanner(a)
            val guard = SideGuard(a)
            for ((_, from) in starts(a) + targets(a)) {
                for ((_, to) in targets(a)) {
                    val path = planner.route("x", from, to)!!
                    for (s in 0 until path.segmentCount) {
                        val p0 = path.waypoints[s]
                        val p1 = path.waypoints[s + 1]
                        for (k in 0..50) {
                            val t = k / 50.0
                            val x = p0.x + (p1.x - p0.x) * t
                            // Worst case over the turn: footprint edge never reaches the center line.
                            val ext = if (path.isTurning(s)) guard.maxExtent else guard.xExtent(p0.headingRad)
                            assertTrue("$a ${path.label} reaches x=$x", FieldMap.depthIntoOwnHalf(a, x) >= ext)
                        }
                    }
                }
            }
        }
    }

    @Test
    fun blueRoutesAreRedRoutesRotated() {
        val red = AutoPlanner(Alliance.RED)
        val blue = AutoPlanner(Alliance.BLUE)
        for ((_, from) in starts(Alliance.RED) + targets(Alliance.RED)) {
            for ((_, to) in targets(Alliance.RED)) {
                val r = red.route("r", from, to)!!
                val b = blue.route("b", from.rotated(), to.rotated())!!
                assertEquals(r.waypoints.size, b.waypoints.size)
                for (i in r.waypoints.indices) {
                    val expected = r.waypoints[i].rotated()
                    val actual = b.waypoints[i]
                    assertEquals(expected.x, actual.x, 1e-9)
                    assertEquals(expected.y, actual.y, 1e-9)
                    assertEquals(0.0, Angle.wrap(expected.headingRad - actual.headingRad), 1e-9)
                }
            }
        }
    }

    @Test
    fun targetsRotateBetweenAlliances() {
        for (r in CellRole.values()) assertRotated(AutoTargets.shoot(Alliance.RED, r), AutoTargets.shoot(Alliance.BLUE, r))
        assertRotated(AutoTargets.park(Alliance.RED), AutoTargets.park(Alliance.BLUE))
        // Start positions are absolute sides: blue at the audience wall is red's far start rotated.
        assertRotated(
            AutoTargets.start(Alliance.RED, StartPosition.NEAR_WALL_FAR),
            AutoTargets.start(Alliance.BLUE, StartPosition.NEAR_WALL_AUDIENCE),
        )
        assertTrue(AutoTargets.start(Alliance.BLUE, StartPosition.NEAR_WALL_AUDIENCE).y < 72.0)
        assertTrue(AutoTargets.start(Alliance.RED, StartPosition.NEAR_WALL_AUDIENCE).y < 72.0)
    }

    @Test
    fun rejectsPathIntoOpponentHalf() {
        val planner = AutoPlanner(Alliance.RED)
        val from = FieldPose(40.0, 30.0, PI / 2)
        assertNull(planner.route("cross", from, FieldPose(90.0, 30.0, PI / 2)))
        val bad = PlannedPath("bad", listOf(from, FieldPose(66.0, 30.0, PI / 2)))
        assertTrue(planner.check(bad) != null)
        val blue = AutoPlanner(Alliance.BLUE)
        assertNull(blue.route("cross", from.rotated(), FieldPose(54.0, 114.0, 3 * PI / 2)))
    }

    @Test
    fun turningNearCenterLineIsRejected() {
        val planner = AutoPlanner(Alliance.RED)
        // Heading-aware this is safe going straight, but a turn sweeps the 15 in half-diagonal.
        val straight = PlannedPath("s", listOf(FieldPose(60.0, 20.0, PI / 2), FieldPose(60.0, 30.0, PI / 2)))
        val turning = PlannedPath("t", listOf(FieldPose(60.0, 20.0, PI / 2), FieldPose(60.0, 30.0, 0.0)))
        assertNull(planner.check(straight))
        assertTrue(planner.check(turning) != null)
    }

    @Test
    fun rejectsPathThroughHive() {
        val planner = AutoPlanner(Alliance.RED)
        val through = PlannedPath("h", listOf(FieldPose(40.0, 32.0, PI / 2), FieldPose(40.0, 112.0, PI / 2)))
        assertTrue(planner.check(through) != null)
        // The planner goes round through the west lane instead.
        val path = planner.route("h", through.waypoints[0], through.end)!!
        assertTrue(path.segmentCount > 1)
    }

    @Test
    fun parkIsInLoadingZoneAndOffTheWall() {
        for (a in Alliance.values()) {
            val planner = AutoPlanner(a)
            val p = AutoTargets.park(a)
            assertTrue("$a park overlap", planner.loadingZoneOverlap(p.x, p.y, p.headingRad) >= AutoTiming.parkMinOverlapIn)
            assertTrue("$a park wall", planner.wallClearance(p.x, p.y, p.headingRad) >= AutoTiming.parkWallClearanceIn)
            assertTrue(planner.isParked(p.x, p.y, p.headingRad))
            // Flush on the wall would be PARK without LEAVE: not accepted.
            val lz = FieldMap.loadingZone(a)
            val wallX = if (a == Alliance.RED) Field.WALL_INNER_MIN + 9.0 else Field.WALL_INNER_MAX - 9.0
            assertTrue(!planner.isParked(wallX, lz.centerY, PI / 2))
        }
    }

    @Test
    fun leavePosesAreOffTheWallAndStartsAreOnIt() {
        for (a in Alliance.values()) {
            val planner = AutoPlanner(a)
            for (p in StartPosition.values()) {
                val leave = AutoTargets.leave(a, p)
                assertTrue("$a $p leave", planner.isOffWall(leave.x, leave.y, leave.headingRad))
                val start = AutoTargets.start(a, p)
                // 18 in start size: half 9 to the wall face.
                val wallGap = minOf(abs(start.y - Field.WALL_INNER_MIN), abs(Field.WALL_INNER_MAX - start.y)) - 9.0
                assertEquals("$a $p start touches the wall", 0.0, wallGap, 1e-6)
                assertTrue(SideGuard(a).isPoseSafe(start))
            }
        }
    }

    @Test
    fun shootingPosesHaveValidAim() {
        val solver = AimSolver()
        for (a in Alliance.values()) {
            for (r in CellRole.values()) {
                val sol = solver.solve(AutoTargets.shoot(a, r), FieldMap.cellOpening(a, r))
                assertTrue("$a $r aim ${sol.status}", sol.valid)
            }
        }
    }

    private fun assertRotated(red: FieldPose, blue: FieldPose) {
        val e = red.rotated()
        assertEquals(e.x, blue.x, 1e-9)
        assertEquals(e.y, blue.y, 1e-9)
        assertEquals(0.0, Angle.wrap(e.headingRad - blue.headingRad), 1e-9)
    }
}
