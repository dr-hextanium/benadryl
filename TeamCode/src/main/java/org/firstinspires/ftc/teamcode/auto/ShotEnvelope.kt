package org.firstinspires.ftc.teamcode.auto

import org.firstinspires.ftc.teamcode.control.ShotModel
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.Field
import org.firstinspires.ftc.teamcode.field.CellOpening
import org.firstinspires.ftc.teamcode.field.CellRole
import org.firstinspires.ftc.teamcode.field.FieldMap
import org.firstinspires.ftc.teamcode.field.FieldPose
import kotlin.math.abs
import kotlin.math.acos
import kotlin.math.hypot
import org.firstinspires.ftc.teamcode.control.ShotEnvelope as Shot

/**
 * Where a shot can score, from the shooter's aperture model ([ShotModel], `shot.*`): a launch
 * from (x, y) scores when it faces the opening (within [MAX_APPROACH_DEG] of its outward normal,
 * as AimSolver) and the model has a robust rpm window at that horizontal distance and approach
 * angle. A ball may still be rising when it enters, so the envelope reaches our half (docs/AUTO.md).
 *
 * [bestPose] picks, among the poses on our half the planner accepts, the one whose distance is
 * nearest [AutoPaths.shotDistanceIn], preferring the most forgiving shot ([quality]) on ties.
 */
object ShotEnvelope {
    const val MAX_APPROACH_DEG = 65.0
    private const val GRID_IN = 2.0

    private class Key(val alliance: Alliance, val role: CellRole, val want: Double, val margin: Double, val model: List<Double>) {
        override fun equals(other: Any?): Boolean = other is Key && other.alliance == alliance && other.role == role &&
            other.want == want && other.margin == margin && other.model == model
        override fun hashCode(): Int = ((alliance.hashCode() * 31 + role.hashCode()) * 31 + want.hashCode()) * 31 + model.hashCode()
    }

    private val cache = HashMap<Key, FieldPose?>()

    /** Last pose found per CELL (red frame) under any settings: the match fallback until re-warmed. */
    private val lastPose = HashMap<CellRole, FieldPose>()

    init {
        // A background shot table build warms the poses on its own thread when it finishes.
        Shot.model.onBuildDone = { built -> warmFrom(built) }
    }

    val model: ShotModel get() = Shot.model

    fun distanceIn(x: Double, y: Double, cell: CellOpening): Double = hypot(x - cell.center.x, y - cell.center.y)

    /** Angle between the shot's horizontal direction and the opening's outward normal, degrees. */
    fun approachDeg(x: Double, y: Double, cell: CellOpening): Double {
        val d = distanceIn(x, y, cell)
        val nh = hypot(cell.normal.x, cell.normal.y)
        if (d < 1e-9 || nh < 1e-9) return Double.NaN
        val c = ((x - cell.center.x) * cell.normal.x + (y - cell.center.y) * cell.normal.y) / (d * nh)
        return Math.toDegrees(acos(c.coerceIn(-1.0, 1.0)))
    }

    /** True if a launch from (x, y) can score in [cell]: on the side it faces and in the model's envelope. */
    fun contains(x: Double, y: Double, cell: CellOpening): Boolean = quality(x, y, cell) > 0.0

    /** The model's [ShotModel.quality] for a launch from (x, y); 0 outside the envelope or facing. */
    fun quality(x: Double, y: Double, cell: CellOpening): Double = quality(x, y, cell, model)

    private fun quality(x: Double, y: Double, cell: CellOpening, m: ShotModel): Double {
        val a = approachDeg(x, y, cell)
        if (!(a <= MAX_APPROACH_DEG)) return 0.0
        return m.quality(distanceIn(x, y, cell), a)
    }

    /**
     * The pose on our half, safe for the planner ([AutoPlanner.poseProblem]) and inside the
     * envelope, whose distance is nearest [AutoPaths.shotDistanceIn]; null if there is none.
     * Searched once per setting on a [GRID_IN] grid, headings 0/90/180/270 (the turret aims).
     */
    @Synchronized
    fun bestPose(alliance: Alliance, role: CellRole): FieldPose? {
        // Searched in the red frame and rotated, so blue is exactly red rotated (the field is).
        // The robot's model may still be building its table in the background: then nothing is in
        // range yet, so do not search (or cache a wrong "no pose").
        if (!model.isReady) return null
        val key = key(role)
        // A null result is cached too: without that every call would re-run the grid search.
        val red = if (cache.containsKey(key)) cache[key] else search(Alliance.RED, role, model).also { store(key, role, it) }
        return forAlliance(alliance, red)
    }

    /**
     * The match path (a shooting step, on the loop thread): never searches. The warmed pose for
     * the current settings; if those were never searched, the last pose found for [role] under
     * earlier settings (the shooting phase still only feeds inside the current envelope); else
     * null and the step is skipped.
     */
    @Synchronized
    fun cachedPose(alliance: Alliance, role: CellRole): FieldPose? {
        val key = key(role)
        val red = if (cache.containsKey(key)) cache[key] else lastPose[role]
        return forAlliance(alliance, red)
    }

    /**
     * Warms both CELLs from [built], a fully built model the caller owns (the shot table build
     * thread's copy). The search runs outside the lock, so the loop's [cachedPose] never waits on it.
     */
    fun warmFrom(built: ShotModel): Int {
        var found = 0
        for (role in CellRole.values()) {
            val key = key(role, built)
            val known = synchronized(this) { if (cache.containsKey(key)) cache[key] else MISSING }
            val red = if (known !== MISSING) known else search(Alliance.RED, role, built)
            if (known === MISSING) synchronized(this) { store(key, role, red) }
            if (red != null) found++
        }
        return found
    }

    @Synchronized
    internal fun clearForTest() {
        cache.clear()
        lastPose.clear()
    }

    private val MISSING = FieldPose(Double.NaN, Double.NaN, Double.NaN)

    private fun store(key: Key, role: CellRole, red: FieldPose?) {
        cache[key] = red
        if (red != null) lastPose[role] = red
    }

    private fun forAlliance(alliance: Alliance, red: FieldPose?): FieldPose? {
        if (red == null) return null
        return if (alliance == Alliance.RED) red else FieldMap.forAlliance(alliance, red)
    }

    /**
     * Searches the shot pose of BOTH CELLs now (AUTO INIT, or tests), so a TIP mid-match never
     * runs the grid search in the loop ([cachedPose]). Blue is red rotated, so this covers both alliances. Returns how
     * many CELLs have a pose.
     */
    fun warm(): Int = CellRole.values().count { bestPose(Alliance.RED, it) != null }

    /** True if [role]'s shot pose for the current settings is already searched (cached). */
    @Synchronized
    fun isWarm(role: CellRole): Boolean = cache.containsKey(key(role))

    private fun key(role: CellRole, m: ShotModel = model) =
        Key(Alliance.RED, role, AutoPaths.shotDistanceIn, AutoTiming.keepOutMarginIn, modelKey(m))

    private fun modelKey(m: ShotModel): List<Double> = with(m) {
        listOf(
            launchAngleDeg, exitHeightIn, wheelDiameterMm, slipEfficiency, maxRpm, ballRadiusIn, dragPerIn,
            openingBottomIn, openingHeightIn, openingWidthIn, openingTiltDeg, cellDepthIn, edgeMarginIn,
            wallRestitution, minWindowRpm,
        )
    }

    private fun search(alliance: Alliance, role: CellRole, m: ShotModel): FieldPose? {
        val planner = AutoPlanner(alliance)
        val cell = FieldMap.cellOpening(alliance, role)
        var best: FieldPose? = null
        var bestErr = Double.POSITIVE_INFINITY
        var bestQ = 0.0
        var x = Field.WALL_INNER_MIN
        while (x <= Field.WALL_INNER_MAX) {
            var y = Field.WALL_INNER_MIN
            while (y <= Field.WALL_INNER_MAX) {
                val q = quality(x, y, cell, m)
                if (q > 0.0) {
                    val err = abs(distanceIn(x, y, cell) - AutoPaths.shotDistanceIn)
                    // Distance first (to within 1 in), then the more forgiving shot.
                    val better = err < bestErr - 1.0 || (err < bestErr + 1.0 && q > bestQ) || best == null
                    if (better) {
                        for (deg in intArrayOf(90, 270, 0, 180)) {
                            val pose = FieldPose(x, y, Math.toRadians(deg.toDouble()))
                            if (planner.poseProblem(pose) == null) {
                                best = pose
                                bestErr = err
                                bestQ = q
                                break
                            }
                        }
                    }
                }
                y += GRID_IN
            }
            x += GRID_IN
        }
        return best
    }

    /** Farthest facing distance any safe pose on our half reaches from [role]'s opening (in). */
    fun farthestSafeDistance(alliance: Alliance, role: CellRole): Double {
        var far = 0.0
        forEachSafeFacing(alliance, role, 0.5) { d, _ -> if (d > far) far = d }
        return far
    }

    /**
     * Shortest and longest distances at which some safe pose on our half (facing the opening)
     * is inside the envelope, and the robust middle between them; NaN when none is.
     */
    fun reachableEnvelope(alliance: Alliance, role: CellRole, stepIn: Double = 1.0): DoubleArray =
        reachableEnvelope(safeFacingPoints(alliance, role, stepIn))

    /** [reachableEnvelope] over precomputed [safeFacingPoints] (distance, approach deg) pairs. */
    fun reachableEnvelope(points: List<DoubleArray>): DoubleArray {
        var lo = Double.NaN
        var hi = Double.NaN
        for (p in points) {
            if (model.quality(p[0], p[1]) <= 0.0) continue
            if (lo.isNaN() || p[0] < lo) lo = p[0]
            if (hi.isNaN() || p[0] > hi) hi = p[0]
        }
        return doubleArrayOf(lo, hi, 0.5 * (lo + hi))
    }

    /** (distance, approach deg) of every safe pose on our half facing [role]'s opening, on a [stepIn] grid. */
    fun safeFacingPoints(alliance: Alliance, role: CellRole, stepIn: Double = 1.0): List<DoubleArray> {
        val cell = FieldMap.cellOpening(alliance, role)
        val out = ArrayList<DoubleArray>()
        forEachSafeFacing(alliance, role, stepIn) { d, xy -> out += doubleArrayOf(d, approachDeg(xy[0], xy[1], cell)) }
        return out
    }

    private inline fun forEachSafeFacing(alliance: Alliance, role: CellRole, step: Double, body: (Double, DoubleArray) -> Unit) {
        val planner = AutoPlanner(alliance)
        val cell = FieldMap.cellOpening(alliance, role)
        val xy = DoubleArray(2)
        var x = Field.WALL_INNER_MIN
        while (x <= Field.WALL_INNER_MAX) {
            var y = Field.WALL_INNER_MIN
            while (y <= Field.WALL_INNER_MAX) {
                val a = approachDeg(x, y, cell)
                if (a <= MAX_APPROACH_DEG &&
                    intArrayOf(0, 90).any { planner.poseProblem(FieldPose(x, y, Math.toRadians(it.toDouble()))) == null }
                ) {
                    xy[0] = x
                    xy[1] = y
                    body(distanceIn(x, y, cell), xy)
                }
                y += step
            }
            x += step
        }
    }
}
