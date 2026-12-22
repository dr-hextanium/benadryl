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
    /**
     * Every target a step may drive to from anywhere, for [a]. Pickup poses are not in it: Collect
     * only ever drives to a pickup from its approach ([pickups]), often facing a wall where a turn
     * would not fit.
     */
    private fun targets(a: Alliance): List<Pair<String, FieldPose>> {
        val out = ArrayList<Pair<String, FieldPose>>()
        for (p in StartPosition.values()) out += "leave $p" to AutoTargets.leave(a, p)
        for (r in CellRole.values()) AutoTargets.shoot(a, r)?.let { out += "shoot $r" to it }
        for (s in PickupSpot.values()) out += "approach $s" to AutoTargets.collectApproach(a, s)
        out += "park" to AutoTargets.park(a)
        return out
    }

    private fun pickups(a: Alliance) = PickupSpot.values().map { "pickup $it" to AutoTargets.collectPickup(a, it) }

    @Test
    fun everyPickupIsReachableFromItsApproachAndLeadsEverywhere() {
        for (a in Alliance.values()) {
            val planner = AutoPlanner(a)
            for (s in PickupSpot.values()) {
                val path = planner.route("approach $s -> pickup", AutoTargets.collectApproach(a, s), AutoTargets.collectPickup(a, s))
                assertNotNull("$a approach $s -> pickup has no safe route", path)
                assertTrue("$a pickup $s must not turn near the wall", (0 until path!!.segmentCount).none { path.isTurning(it) })
            }
            for ((fromName, from) in pickups(a)) {
                for ((toName, to) in targets(a)) {
                    assertNotNull("$a $fromName -> $toName has no safe route", planner.route("x", from, to))
                }
            }
        }
    }

    @Test
    fun turningNextToAWallIsRejected() {
        val planner = AutoPlanner(Alliance.RED)
        // 180 deg turn ending 9 in off the audience wall: the long side sweeps through it.
        val turn = PlannedPath("t", listOf(FieldPose(30.0, 30.0, PI / 2), FieldPose(30.0, 13.6, 3 * PI / 2)))
        assertEquals("segment 0 turns too close to a wall", planner.check(turn))
        val straight = PlannedPath("s", listOf(FieldPose(30.0, 30.0, 3 * PI / 2), FieldPose(30.0, 13.5, 3 * PI / 2)))
        assertNull(planner.check(straight))
    }

    private fun starts(a: Alliance) = StartPosition.values().map { "start $it" to AutoTargets.start(a, it) }

    @Test
    fun everyTargetIsReachableFromEveryStartAndTargetOnBothAlliances() {
        for (a in Alliance.values()) {
            val planner = AutoPlanner(a)
            val froms = starts(a) + targets(a) + pickups(a)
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
                val wallGap = minOf(
                    minOf(abs(start.y - Field.WALL_INNER_MIN), abs(Field.WALL_INNER_MAX - start.y)),
                    minOf(abs(start.x - Field.WALL_INNER_MIN), abs(Field.WALL_INNER_MAX - start.x)),
                ) - 9.0
                assertEquals("$a $p start touches the wall", 0.0, wallGap, 1e-6)
                assertTrue(SideGuard(a).isPoseSafe(start))
            }
        }
    }

    @Test
    fun shootingPosesAreInsideTheEnvelopeAndSafeOrAbsent() {
        val solver = AimSolver()
        for (a in Alliance.values()) {
            for (r in CellRole.values()) {
                val pose = AutoTargets.shoot(a, r) ?: continue
                val cell = FieldMap.cellOpening(a, r)
                assertTrue("$a $r in envelope", ShotEnvelope.contains(pose.x, pose.y, cell))
                assertNull(AutoPlanner(a).poseProblem(pose))
                assertTrue("$a $r aim", solver.solve(pose, cell).valid)
            }
        }
    }

    @Test
    fun noShotPoseExistsOnOurHalfWithTheDefaultEnvelope() {
        // The shooter model's 80 in minimum is farther than any safe pose on our half gets from
        // either of our CELLS on the side it faces (about 64 in): AUTO cannot launch.
        for (a in Alliance.values()) {
            for (r in CellRole.values()) {
                assertNull("$a $r", AutoTargets.shoot(a, r))
                assertTrue(ShotEnvelope.farthestSafeDistance(a, r) < AutoPaths.shotDistanceMinIn)
            }
        }
    }

    @Test
    fun shotPoseIsFoundWhenTheEnvelopeAllowsIt() {
        val saved = Triple(AutoPaths.shotDistanceIn, AutoPaths.shotDistanceMinIn, AutoPaths.shotDistanceMaxIn)
        try {
            AutoPaths.shotDistanceIn = 40.0
            AutoPaths.shotDistanceMinIn = 30.0
            AutoPaths.shotDistanceMaxIn = 60.0
            for (a in Alliance.values()) {
                val pose = AutoTargets.shoot(a, CellRole.START_UP)
                assertNotNull("$a", pose)
                val d = ShotEnvelope.distanceIn(pose!!.x, pose.y, FieldMap.cellOpening(a, CellRole.START_UP))
                assertEquals(40.0, d, 2.0)
                assertNull(AutoPlanner(a).poseProblem(pose))
            }
        } finally {
            AutoPaths.shotDistanceIn = saved.first
            AutoPaths.shotDistanceMinIn = saved.second
            AutoPaths.shotDistanceMaxIn = saved.third
        }
    }

    @Test
    fun segmentClippingKeepOutCornerBetweenSamplesIsRejected() {
        val planner = AutoPlanner(Alliance.RED)
        // Heading +y: footprint half-extents 9 (x) and 12 (y). The center line x + y = 77.2 cuts the
        // grown HIVE corner by about 0.4 in, between the old fixed 24 samples.
        val a = FieldPose(18.0, 59.2, PI / 2)
        val b = FieldPose(58.0, 19.2, PI / 2)
        val m = AutoTiming.keepOutMarginIn
        val hive = FieldMap.hiveFrame
        val missedBySamples = (0..24).none { k ->
            val t = k / 24.0
            val x = a.x + (b.x - a.x) * t
            val y = a.y + (b.y - a.y) * t
            x + 9.0 > hive.xMin - m && x - 9.0 < hive.xMax + m && y + 12.0 > hive.yMin - m && y - 12.0 < hive.yMax + m
        }
        assertTrue("test geometry must fall between samples", missedBySamples)
        assertEquals("segment 0 hits a keep-out", planner.check(PlannedPath("clip", listOf(a, b))))
    }

    @Test
    fun segmentGrazingKeepOutCornerOutsideIsAllowed() {
        val planner = AutoPlanner(Alliance.RED)
        // Same line moved 1 in outward: passes the grown corner without touching it.
        assertNull(planner.check(PlannedPath("graze", listOf(FieldPose(18.0, 57.8, PI / 2), FieldPose(56.6, 19.2, PI / 2)))))
    }

    @Test
    fun firstSegmentStartingInsideMarginMayNotGoDeeper() {
        val planner = AutoPlanner(Alliance.RED)
        // Front edge at y = 52.0: inside the 1 in HIVE margin, short of the frame itself.
        val start = FieldPose(50.0, 40.0, PI / 2)
        assertEquals("segment 0 hits a keep-out", planner.check(PlannedPath("in", listOf(start, FieldPose(50.0, 45.0, PI / 2)))))
        assertNull(planner.check(PlannedPath("out", listOf(start, FieldPose(50.0, 30.0, PI / 2)))))
        // Sliding along the face keeps the same depth: allowed.
        assertNull(planner.check(PlannedPath("along", listOf(start, FieldPose(44.0, 40.0, PI / 2)))))
        // Backing out then turning back in on a later segment is still checked.
        val back = PlannedPath("back", listOf(start, FieldPose(50.0, 30.0, PI / 2), FieldPose(50.0, 41.0, PI / 2)))
        assertEquals("segment 1 hits a keep-out", planner.check(back))
    }

    @Test
    fun routeFromInsideMarginNeverEntersKeepOut() {
        val planner = AutoPlanner(Alliance.RED)
        val start = FieldPose(50.0, 40.0, PI / 2)
        val path = planner.route("in", start, AutoTargets.park(Alliance.RED))
        if (path != null) assertNull(planner.check(path))
    }

    private fun assertRotated(red: FieldPose, blue: FieldPose) {
        val e = red.rotated()
        assertEquals(e.x, blue.x, 1e-9)
        assertEquals(e.y, blue.y, 1e-9)
        assertEquals(0.0, Angle.wrap(e.headingRad - blue.headingRad), 1e-9)
    }
}
