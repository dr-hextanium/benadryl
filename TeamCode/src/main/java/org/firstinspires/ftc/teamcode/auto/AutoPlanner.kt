package org.firstinspires.ftc.teamcode.auto

import org.firstinspires.ftc.teamcode.auto.builder.PickupSpot
import org.firstinspires.ftc.teamcode.auto.builder.StartPosition
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.Field
import org.firstinspires.ftc.teamcode.field.CellRole
import org.firstinspires.ftc.teamcode.field.FieldMap
import org.firstinspires.ftc.teamcode.field.FieldPose
import org.firstinspires.ftc.teamcode.field.FieldSide
import org.firstinspires.ftc.teamcode.field.Rect
import org.firstinspires.ftc.teamcode.field.SideGuard
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin

/**
 * A planned drive as straight segments through [waypoints] (alliance frame, final). Segment i runs
 * from waypoint i to i + 1; its heading is constant when both headings are equal, else a plain
 * 2-point linear interpolation. Waypoint 0 is where the robot was when the path was planned.
 */
data class PlannedPath(val label: String, val waypoints: List<FieldPose>) {
    init {
        require(waypoints.size >= 2) { "a path needs at least 2 waypoints" }
    }

    val end: FieldPose get() = waypoints.last()
    val segmentCount: Int get() = waypoints.size - 1

    fun isTurning(segment: Int): Boolean =
        !sameHeading(waypoints[segment].headingRad, waypoints[segment + 1].headingRad)

    val lengthIn: Double
        get() {
            var sum = 0.0
            for (i in 0 until segmentCount) {
                sum += hypot(waypoints[i + 1].x - waypoints[i].x, waypoints[i + 1].y - waypoints[i].y)
            }
            return sum
        }

    /** The same path for the other alliance (180 degree rotation about the field center). */
    fun rotated(): PlannedPath = copy(waypoints = waypoints.map { it.rotated() })

    internal companion object {
        fun sameHeading(a: Double, b: Double): Boolean = abs(Angle.wrap(a - b)) < 1e-6
    }
}

/** Named auto targets in the alliance frame, read from [AutoPaths] at call time (tunable live). */
object AutoTargets {
    /**
     * Start pose for [position], an ABSOLUTE field side. Blue at the audience wall is the rotation
     * of red's far start, since rotation swaps audience and far.
     */
    fun start(alliance: Alliance, position: StartPosition): FieldPose {
        val p = AutoPaths
        val red = when (redFrameSide(alliance, position)) {
            FieldSide.AUDIENCE -> pose(p.audStartX, p.audStartY, p.audStartHeadingDeg)
            FieldSide.FAR -> pose(p.farStartX, p.farStartY, p.farStartHeadingDeg)
        }
        return FieldMap.forAlliance(alliance, red)
    }

    fun leave(alliance: Alliance, position: StartPosition): FieldPose {
        val p = AutoPaths
        val red = when (redFrameSide(alliance, position)) {
            FieldSide.AUDIENCE -> pose(p.audLeaveX, p.audLeaveY, p.audLeaveHeadingDeg)
            FieldSide.FAR -> pose(p.farLeaveX, p.farLeaveY, p.farLeaveHeadingDeg)
        }
        return FieldMap.forAlliance(alliance, red)
    }

    /**
     * Where to launch from at [alliance]'s [role] CELL (only ever the up CELL): the safe pose on our
     * half nearest [AutoPaths.shotDistanceIn] inside the shot envelope, or null when none exists
     * (the shooting step then aborts without launching). See [ShotEnvelope].
     */
    fun shoot(alliance: Alliance, role: CellRole): FieldPose? = ShotEnvelope.bestPose(alliance, role)

    /** [shoot] for the match loop: the warmed pose only, never a search ([ShotEnvelope.cachedPose]). */
    fun shootCached(alliance: Alliance, role: CellRole): FieldPose? = ShotEnvelope.cachedPose(alliance, role)

    fun collectApproach(alliance: Alliance, spot: PickupSpot): FieldPose {
        val p = AutoPaths
        val red = when (spot) {
            PickupSpot.GARDEN -> pose(p.gardenApproachX, p.gardenApproachY, p.gardenHeadingDeg)
            PickupSpot.LOADING_ZONE -> pose(p.loadingApproachX, p.loadingApproachY, p.loadingHeadingDeg)
            PickupSpot.SPILL_FIRST_TIP -> pose(p.spillFirstApproachX, p.spillFirstApproachY, p.spillFirstHeadingDeg)
            PickupSpot.SPILL_SECOND_TIP -> pose(p.spillSecondApproachX, p.spillSecondApproachY, p.spillSecondHeadingDeg)
        }
        return FieldMap.forAlliance(alliance, red)
    }

    fun collectPickup(alliance: Alliance, spot: PickupSpot): FieldPose {
        val p = AutoPaths
        val red = when (spot) {
            PickupSpot.GARDEN -> pose(p.gardenPickupX, p.gardenPickupY, p.gardenHeadingDeg)
            PickupSpot.LOADING_ZONE -> pose(p.loadingPickupX, p.loadingPickupY, p.loadingHeadingDeg)
            PickupSpot.SPILL_FIRST_TIP -> pose(p.spillFirstPickupX, p.spillFirstPickupY, p.spillFirstHeadingDeg)
            PickupSpot.SPILL_SECOND_TIP -> pose(p.spillSecondPickupX, p.spillSecondPickupY, p.spillSecondHeadingDeg)
        }
        return FieldMap.forAlliance(alliance, red)
    }

    fun park(alliance: Alliance): FieldPose =
        FieldMap.forAlliance(alliance, pose(AutoPaths.parkX, AutoPaths.parkY, AutoPaths.parkHeadingDeg))

    /** Red-frame hubs in the west lane, audience then far. */
    internal fun redHubs(): List<FieldPose> = listOf(
        FieldPose(AutoPaths.hubAudX, AutoPaths.hubAudY, 0.0),
        FieldPose(AutoPaths.hubFarX, AutoPaths.hubFarY, 0.0),
    )

    /** Absolute start side as seen in the red-authored frame. */
    fun redFrameSide(alliance: Alliance, position: StartPosition): FieldSide {
        val absolute = absoluteSide(position)
        return when {
            alliance == Alliance.RED -> absolute
            absolute == FieldSide.AUDIENCE -> FieldSide.FAR
            else -> FieldSide.AUDIENCE
        }
    }

    /** Absolute field side of a start, for picking the near CELL. */
    fun absoluteSide(position: StartPosition): FieldSide =
        if (position == StartPosition.NEAR_WALL_AUDIENCE) FieldSide.AUDIENCE else FieldSide.FAR

    private fun pose(x: Double, y: Double, headingDeg: Double) =
        FieldPose(x, y, Field.normalizeAngle(Math.toRadians(headingDeg)))
}

/**
 * Pure path planner and safety checker. Plans in the red-authored frame and rotates the result,
 * so red and blue paths are exact 180 degree rotations of each other.
 *
 * Routes tried, first safe one wins: direct; via the hub nearest the start; via the hub nearest
 * the goal; via both hubs. For each route the turn (if any) is tried on each segment in turn.
 *
 * Safety ([check]) is exact per segment (no sampling), for the 24 x 18 in footprint:
 * - G402 via [SideGuard]: heading-aware on straight-heading segments; a turning segment is checked
 *   at the worst-case heading (any direction of turn, so Pedro's turn direction does not matter).
 * - HIVE frame feet and FLOWER footprints, grown by [AutoTiming.keepOutMarginIn], then by the
 *   footprint's half-extents at the segment's heading (half-diagonal when turning); the center
 *   segment is slab-tested against that rectangle. On the first segment, a keep-out the robot
 *   already overlaps where it stands may only get shallower (never deeper) along the segment.
 * - Every waypoint after the first keeps the footprint inside the walls; a turning segment keeps
 *   the footprint inside them at every heading it sweeps, in either turn direction.
 */
class AutoPlanner(val alliance: Alliance, val guard: SideGuard = SideGuard(alliance)) {
    /** Plan from [from] to [to] (both alliance frame). Null if no safe route exists. */
    fun route(label: String, from: FieldPose, to: FieldPose): PlannedPath? {
        if (!finite(from) || !finite(to)) return null
        val redFrom = toRed(from)
        val redTo = toRed(to)
        val hubs = AutoTargets.redHubs()
        val hubFrom = nearestHub(hubs, redFrom)
        val hubTo = nearestHub(hubs, redTo)
        val routes = listOf(
            emptyList(),
            listOf(hubFrom),
            listOf(hubTo),
            if (hubFrom == hubTo) listOf(hubFrom) else listOf(hubFrom, hubTo),
        ).distinct()
        val exit = wallExit(redFrom)
        for (via in routes) {
            val points = ArrayList<FieldPose>(via.size + 3)
            points += redFrom
            if (exit != null) points += exit
            points += via
            points += redTo
            dropNearDuplicates(points)
            for (turnSegment in 0 until points.size - 1) {
                val candidate = PlannedPath(label, withHeadings(points, redFrom.headingRad, redTo.headingRad, turnSegment))
                val inAlliance = if (alliance == Alliance.RED) candidate else candidate.rotated()
                if (check(inAlliance) == null) return inAlliance
                if (!candidate.isTurning(turnSegment)) break // no turn: other turn slots are the same path
            }
        }
        return null
    }

    /** Null when [path] is safe, else the first violation found. */
    fun check(path: PlannedPath): String? {
        val margin = AutoTiming.keepOutMarginIn
        val keepOuts = keepOuts(margin)
        for (i in 1 until path.waypoints.size) {
            val w = path.waypoints[i]
            if (wallClearance(w.x, w.y, w.headingRad) < 0.0) return "waypoint $i outside the walls"
        }
        for (s in 0 until path.segmentCount) {
            val a = path.waypoints[s]
            val b = path.waypoints[s + 1]
            val turning = path.isTurning(s)
            val ex: Double
            val ey: Double
            if (turning) {
                if (!guard.isSegmentSafe(a.x, a.y, b.x, b.y)) return "segment $s turns too close to the center line"
                if (!turnClearsWalls(a, b)) return "segment $s turns too close to a wall"
                ex = guard.maxExtent
                ey = guard.maxExtent
            } else {
                // Heading is constant and x is linear along the segment, so the endpoints bound it.
                if (!guard.isPoseSafe(a.x, a.y, a.headingRad) || !guard.isPoseSafe(b.x, b.y, a.headingRad)) {
                    return "segment $s crosses toward the opponent half"
                }
                ex = xExtent(a.headingRad)
                ey = yExtent(a.headingRad)
            }
            for (r in keepOuts) {
                val grown = Rect(r.xMin - ex, r.xMax + ex, r.yMin - ey, r.yMax + ey)
                if (s == 0 && depth(grown, a.x, a.y) > 0.0) {
                    // Starts inside this keep-out's margin: it may only get shallower, never deeper.
                    if (depthSlope(grown, a.x, a.y, b.x - a.x, b.y - a.y) > DEPTH_EPS) return "segment $s hits a keep-out"
                } else if (segmentHitsOpenRect(grown, a.x, a.y, b.x, b.y)) {
                    return "segment $s hits a keep-out"
                }
            }
        }
        return null
    }

    /**
     * Null when the robot may stand at [p]: footprint inside the walls, on our half with the
     * SideGuard margin, clear of the grown HIVE and FLOWER keep-outs. Else the reason.
     */
    fun poseProblem(p: FieldPose): String? {
        if (!finite(p)) return "pose not finite"
        if (wallClearance(p.x, p.y, p.headingRad) < 0.0) return "outside the walls"
        if (!guard.isPoseSafe(p)) return "too close to the center line"
        val ex = xExtent(p.headingRad)
        val ey = yExtent(p.headingRad)
        for (r in keepOuts(AutoTiming.keepOutMarginIn)) {
            if (p.x > r.xMin - ex && p.x < r.xMax + ex && p.y > r.yMin - ey && p.y < r.yMax + ey) return "in a keep-out"
        }
        return null
    }

    /** Penetration (in) of point (x, y) into [r]: the smallest distance to an edge; <= 0 is outside. */
    private fun depth(r: Rect, x: Double, y: Double): Double =
        min(min(x - r.xMin, r.xMax - x), min(y - r.yMin, r.yMax - y))

    /**
     * Rate of change of [depth] when moving from (x, y) along (dx, dy). Depth is a min of linear
     * terms, so it is concave along a line: if it does not rise at the start it never rises.
     */
    private fun depthSlope(r: Rect, x: Double, y: Double, dx: Double, dy: Double): Double {
        val terms = doubleArrayOf(x - r.xMin, r.xMax - x, y - r.yMin, r.yMax - y)
        val slopes = doubleArrayOf(dx, -dx, dy, -dy)
        val d = terms.minOrNull()!!
        var slope = Double.POSITIVE_INFINITY
        for (i in terms.indices) if (terms[i] <= d + DEPTH_EPS) slope = min(slope, slopes[i])
        return slope
    }

    /**
     * Exact slab test: true if the closed segment (x0, y0)-(x1, y1) passes through the open
     * rectangle [r] (touching an edge is not a hit, matching the strict footprint overlap).
     */
    internal fun segmentHitsOpenRect(r: Rect, x0: Double, y0: Double, x1: Double, y1: Double): Boolean {
        var lo = Double.NEGATIVE_INFINITY
        var hi = Double.POSITIVE_INFINITY
        val dx = x1 - x0
        val dy = y1 - y0
        if (dx == 0.0) {
            if (x0 <= r.xMin || x0 >= r.xMax) return false
        } else {
            val ta = (r.xMin - x0) / dx
            val tb = (r.xMax - x0) / dx
            lo = max(lo, min(ta, tb))
            hi = min(hi, max(ta, tb))
        }
        if (dy == 0.0) {
            if (y0 <= r.yMin || y0 >= r.yMax) return false
        } else {
            val ta = (r.yMin - y0) / dy
            val tb = (r.yMax - y0) / dy
            lo = max(lo, min(ta, tb))
            hi = min(hi, max(ta, tb))
        }
        // Open interval (lo, hi) of inside parameters must meet [0, 1].
        return lo < hi && lo < 1.0 && hi > 0.0
    }

    /** Smallest gap (in) from the footprint to any wall; negative when through a wall. */
    fun wallClearance(x: Double, y: Double, headingRad: Double): Double {
        val ex = xExtent(headingRad)
        val ey = yExtent(headingRad)
        return min(
            min(x - ex - Field.WALL_INNER_MIN, Field.WALL_INNER_MAX - (x + ex)),
            min(y - ey - Field.WALL_INNER_MIN, Field.WALL_INNER_MAX - (y + ey)),
        )
    }

    /**
     * True if the footprint stays inside the walls while turning from [a] to [b], heading linear in
     * path progress (Pedro's linear interpolation), for BOTH turn directions. Sampled with a slack
     * that covers the most any corner moves between samples, so it is conservative.
     */
    private fun turnClearsWalls(a: FieldPose, b: FieldPose): Boolean {
        val short = Angle.wrap(b.headingRad - a.headingRad)
        val long = if (short > 0.0) short - 2.0 * Math.PI else short + 2.0 * Math.PI
        val len = hypot(b.x - a.x, b.y - a.y)
        for (sweep in doubleArrayOf(short, long)) {
            val slack = (guard.maxExtent * abs(sweep) + len) / TURN_SAMPLES
            for (k in 0..TURN_SAMPLES) {
                val t = k.toDouble() / TURN_SAMPLES
                val x = a.x + (b.x - a.x) * t
                val y = a.y + (b.y - a.y) * t
                if (wallClearance(x, y, a.headingRad + sweep * t) < slack) return false
            }
        }
        return true
    }

    /** Overlap depth (in, the smaller of x and y) of the footprint with our LOADING ZONE; <= 0 is none. */
    fun loadingZoneOverlap(x: Double, y: Double, headingRad: Double): Double {
        val lz = FieldMap.loadingZone(alliance)
        val ex = xExtent(headingRad)
        val ey = yExtent(headingRad)
        val ox = min(x + ex, lz.xMax) - max(x - ex, lz.xMin)
        val oy = min(y + ey, lz.yMax) - max(y - ey, lz.yMin)
        return min(ox, oy)
    }

    /** PARK done: partly in the LOADING ZONE and clear of the wall (so LEAVE still scores). */
    fun isParked(x: Double, y: Double, headingRad: Double): Boolean =
        loadingZoneOverlap(x, y, headingRad) >= AutoTiming.parkMinOverlapIn &&
            wallClearance(x, y, headingRad) >= AutoTiming.parkWallClearanceIn

    /** LEAVE done: footprint clear of every wall. */
    fun isOffWall(x: Double, y: Double, headingRad: Double): Boolean =
        wallClearance(x, y, headingRad) >= AutoTiming.leaveWallClearanceIn

    fun xExtent(headingRad: Double): Double = guard.xExtent(headingRad)

    fun yExtent(headingRad: Double): Double =
        abs(guard.halfLengthIn * sin(headingRad)) + abs(guard.halfWidthIn * cos(headingRad))

    private fun keepOuts(margin: Double): List<Rect> {
        val hive = FieldMap.hiveFrame
        return listOf(Rect(hive.xMin - margin, hive.xMax + margin, hive.yMin - margin, hive.yMax + margin)) +
            FieldMap.flowerKeepOuts(margin)
    }

    /**
     * From a pose touching (or close to) a wall, a point straight off the nearest wall, heading
     * kept, so the expanded footprint never sweeps along the wall (FLOWERS sit there). Null when
     * already clear. Red frame.
     */
    private fun wallExit(p: FieldPose): FieldPose? {
        val need = EXIT_CLEARANCE_IN
        val ex = xExtent(p.headingRad)
        val ey = yExtent(p.headingRad)
        val left = p.x - ex - Field.WALL_INNER_MIN
        val right = Field.WALL_INNER_MAX - (p.x + ex)
        val bottom = p.y - ey - Field.WALL_INNER_MIN
        val top = Field.WALL_INNER_MAX - (p.y + ey)
        if (min(min(left, right), min(bottom, top)) >= need) return null
        var x = p.x
        var y = p.y
        if (left < need) x += need - left
        if (right < need) x -= need - right
        if (bottom < need) y += need - bottom
        if (top < need) y -= need - top
        return FieldPose(x, y, p.headingRad)
    }

    /** Remove interior points within [MIN_SEGMENT_IN] of their predecessor, and a last point too close. */
    private fun dropNearDuplicates(points: ArrayList<FieldPose>) {
        var i = 1
        while (i < points.size) {
            val a = points[i - 1]
            val b = points[i]
            if (hypot(b.x - a.x, b.y - a.y) < MIN_SEGMENT_IN && points.size > 2) {
                points.removeAt(if (i == points.size - 1) i - 1 else i)
                i = 1
            } else {
                i++
            }
        }
    }

    private fun toRed(p: FieldPose): FieldPose = if (alliance == Alliance.RED) p else p.rotated()

    private fun nearestHub(hubs: List<FieldPose>, p: FieldPose): FieldPose = hubs.minByOrNull { abs(it.y - p.y) }!!

    private fun withHeadings(points: List<FieldPose>, h0: Double, h1: Double, turnSegment: Int): List<FieldPose> =
        points.mapIndexed { i, p -> FieldPose(p.x, p.y, if (i <= turnSegment) h0 else h1) }

    private fun finite(p: FieldPose) = p.x.isFinite() && p.y.isFinite() && p.headingRad.isFinite()

    companion object {
        const val MIN_SEGMENT_IN = 0.5

        /** Wall exit distance: clears the FLOWER keep-out margin on the far and side walls. */
        const val EXIT_CLEARANCE_IN = 6.0

        /** Samples per turning segment for the wall check. */
        private const val TURN_SAMPLES = 72

        /** Tolerance (in) for depth ties and slopes, so float noise does not flag sliding along a face. */
        private const val DEPTH_EPS = 1e-9
    }
}

internal object Angle {
    /** Wrap radians to (-PI, PI]. */
    fun wrap(rad: Double): Double {
        var a = rad % (2.0 * Math.PI)
        if (a <= -Math.PI) a += 2.0 * Math.PI else if (a > Math.PI) a -= 2.0 * Math.PI
        return a
    }
}
