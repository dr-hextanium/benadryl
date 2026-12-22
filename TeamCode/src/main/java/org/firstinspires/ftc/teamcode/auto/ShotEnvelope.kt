package org.firstinspires.ftc.teamcode.auto

import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.Field
import org.firstinspires.ftc.teamcode.field.CellOpening
import org.firstinspires.ftc.teamcode.field.CellRole
import org.firstinspires.ftc.teamcode.field.FieldMap
import org.firstinspires.ftc.teamcode.field.FieldPose
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.hypot

/**
 * Where a shot can score. Shooter model (fixed 58 deg launch, 13.8 in exit height, 4000 rpm max):
 * the ball arrives DESCENDING into the up CELL only from [AutoPaths.shotDistanceMinIn] to
 * [AutoPaths.shotDistanceMaxIn] horizontal inches from the opening center, and only from the side
 * the opening faces (within [MAX_APPROACH_DEG] of its outward normal, as AimSolver). Closer than
 * that the ball is still rising.
 *
 * Geometry note (docs/AUTO.md): the farthest a robot center on our half can get from either of
 * our CELL openings, on the side it faces, is about 64 in (our corner), so with the default
 * envelope [bestPose] finds nothing and AUTO cannot launch. That is the shooter model's verdict,
 * not a planner limit.
 */
object ShotEnvelope {
    const val MAX_APPROACH_DEG = 65.0
    private const val GRID_IN = 2.0

    private data class Key(val alliance: Alliance, val role: CellRole, val want: Double, val lo: Double, val hi: Double, val margin: Double)

    private val cache = HashMap<Key, FieldPose?>()

    fun distanceIn(x: Double, y: Double, cell: CellOpening): Double = hypot(x - cell.center.x, y - cell.center.y)

    /** True if a launch from (x, y) can score in [cell]: in range and on the side it faces. */
    fun contains(x: Double, y: Double, cell: CellOpening): Boolean {
        val d = distanceIn(x, y, cell)
        if (d < AutoPaths.shotDistanceMinIn || d > AutoPaths.shotDistanceMaxIn) return false
        val nx = cell.normal.x
        val ny = cell.normal.y
        val nh = hypot(nx, ny)
        val facing = ((x - cell.center.x) * nx + (y - cell.center.y) * ny) / (d * nh)
        return facing >= cos(Math.toRadians(MAX_APPROACH_DEG))
    }

    /**
     * The pose on our half, safe for the planner ([AutoPlanner.poseProblem]) and inside the
     * envelope, whose distance is nearest [AutoPaths.shotDistanceIn]; null if there is none.
     * Searched once per envelope setting on a [GRID_IN] grid, headings 0/90/180/270 (the turret aims).
     */
    @Synchronized
    fun bestPose(alliance: Alliance, role: CellRole): FieldPose? {
        val p = AutoPaths
        val key = Key(alliance, role, p.shotDistanceIn, p.shotDistanceMinIn, p.shotDistanceMaxIn, AutoTiming.keepOutMarginIn)
        return cache.getOrPut(key) { search(alliance, role) }
    }

    private fun search(alliance: Alliance, role: CellRole): FieldPose? {
        val planner = AutoPlanner(alliance)
        val cell = FieldMap.cellOpening(alliance, role)
        var best: FieldPose? = null
        var bestErr = Double.POSITIVE_INFINITY
        var x = Field.WALL_INNER_MIN
        while (x <= Field.WALL_INNER_MAX) {
            var y = Field.WALL_INNER_MIN
            while (y <= Field.WALL_INNER_MAX) {
                if (contains(x, y, cell)) {
                    val err = abs(distanceIn(x, y, cell) - AutoPaths.shotDistanceIn)
                    if (err < bestErr) {
                        for (deg in intArrayOf(90, 270, 0, 180)) {
                            val pose = FieldPose(x, y, Math.toRadians(deg.toDouble()))
                            if (planner.poseProblem(pose) == null) {
                                best = pose
                                bestErr = err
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

    /** Farthest in-facing distance any safe pose on our half reaches from [role]'s opening (in). */
    fun farthestSafeDistance(alliance: Alliance, role: CellRole): Double {
        val planner = AutoPlanner(alliance)
        val cell = FieldMap.cellOpening(alliance, role)
        var far = 0.0
        var x = Field.WALL_INNER_MIN
        while (x <= Field.WALL_INNER_MAX) {
            var y = Field.WALL_INNER_MIN
            while (y <= Field.WALL_INNER_MAX) {
                val d = distanceIn(x, y, cell)
                val facing = ((x - cell.center.x) * cell.normal.x + (y - cell.center.y) * cell.normal.y) /
                    (d * hypot(cell.normal.x, cell.normal.y))
                if (d > far && facing >= cos(Math.toRadians(MAX_APPROACH_DEG)) &&
                    intArrayOf(0, 90).any { planner.poseProblem(FieldPose(x, y, Math.toRadians(it.toDouble()))) == null }
                ) {
                    far = d
                }
                y += 0.5
            }
            x += 0.5
        }
        return far
    }
}
