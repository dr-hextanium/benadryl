package org.firstinspires.ftc.teamcode.field

import org.firstinspires.ftc.teamcode.core.Alliance
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

/**
 * G402 guard for AUTO: the whole robot must stay on its own half (red x < 72, blue x > 72).
 *
 * The robot is a rectangle [halfLengthIn] along its heading by [halfWidthIn] across, centered on
 * the pose. Defaults are the R105 expanded envelope (24 x 18 in). [marginIn] is extra clearance
 * kept from the center line for path-following error.
 */
class SideGuard @JvmOverloads constructor(
    val alliance: Alliance,
    @JvmField var halfLengthIn: Double = 12.0,
    @JvmField var halfWidthIn: Double = 9.0,
    @JvmField var marginIn: Double = 2.0,
) {
    /** Half-extent of the footprint along field x at [headingRad]. */
    fun xExtent(headingRad: Double): Double =
        abs(halfLengthIn * cos(headingRad)) + abs(halfWidthIn * sin(headingRad))

    /** Worst case over all headings: the half-diagonal. */
    val maxExtent: Double get() = hypot(halfLengthIn, halfWidthIn)

    /** True if the robot at this pose stays on its own half with [marginIn] to spare. */
    fun isPoseSafe(x: Double, y: Double, headingRad: Double): Boolean {
        if (!x.isFinite() || !y.isFinite() || !headingRad.isFinite()) return false
        return FieldMap.depthIntoOwnHalf(alliance, x) >= xExtent(headingRad) + marginIn
    }

    fun isPoseSafe(pose: FieldPose): Boolean = isPoseSafe(pose.x, pose.y, pose.headingRad)

    /**
     * True if a straight segment is safe at any heading along it. Uses the half-diagonal because
     * heading interpolation along a path is not known here. x is linear along a segment, so the
     * endpoints bound it.
     */
    fun isSegmentSafe(x0: Double, y0: Double, x1: Double, y1: Double): Boolean {
        if (!x0.isFinite() || !y0.isFinite() || !x1.isFinite() || !y1.isFinite()) return false
        val need = maxExtent + marginIn
        return FieldMap.depthIntoOwnHalf(alliance, x0) >= need && FieldMap.depthIntoOwnHalf(alliance, x1) >= need
    }

    /**
     * True if a Bezier curve given by its control points (x, y pairs) is safe at any heading. A
     * Bezier lies inside the convex hull of its control points, so checking each one is sufficient
     * (conservative).
     */
    fun isCurveSafe(controlXs: DoubleArray, controlYs: DoubleArray): Boolean {
        if (controlXs.isEmpty() || controlXs.size != controlYs.size) return false
        val need = maxExtent + marginIn
        for (i in controlXs.indices) {
            if (!controlXs[i].isFinite() || !controlYs[i].isFinite()) return false
            if (FieldMap.depthIntoOwnHalf(alliance, controlXs[i]) < need) return false
        }
        return true
    }

    /** Clamp an x target onto the safe side at the worst-case heading. */
    fun clampX(x: Double): Double {
        val need = maxExtent + marginIn
        return if (alliance == Alliance.RED) minOf(x, FieldMap.CENTER - need) else maxOf(x, FieldMap.CENTER + need)
    }
}
