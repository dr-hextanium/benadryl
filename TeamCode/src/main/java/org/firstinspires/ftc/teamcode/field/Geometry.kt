package org.firstinspires.ftc.teamcode.field

import org.firstinspires.ftc.teamcode.core.Field
import kotlin.math.PI
import kotlin.math.abs

/** A point or direction in the Pedro field frame, inches; z is height above the TILE top. */
data class Vec3(val x: Double, val y: Double, val z: Double) {
    /** This point rotated 180 degrees about the field center axis (x, y change, z does not). */
    fun rotatedAsPoint(): Vec3 = Vec3(Field.rotateX(x), Field.rotateY(y), z)

    /** This direction rotated 180 degrees about the vertical axis. */
    fun rotatedAsDirection(): Vec3 = Vec3(-x, -y, z)
}

/** A planar pose in the Pedro frame: inches, heading in radians (0 = +x, CCW positive). */
data class FieldPose(val x: Double, val y: Double, val headingRad: Double) {
    fun rotated(): FieldPose = FieldPose(Field.rotateX(x), Field.rotateY(y), Field.rotateHeading(headingRad))
}

/** Axis-aligned rectangle in the Pedro frame, inches. */
data class Rect(val xMin: Double, val xMax: Double, val yMin: Double, val yMax: Double) {
    init {
        require(xMin <= xMax && yMin <= yMax) { "inverted rect $this" }
    }

    val centerX: Double get() = (xMin + xMax) / 2.0
    val centerY: Double get() = (yMin + yMax) / 2.0

    /** True if (x, y) is inside the rect grown by [margin] on every side. */
    @JvmOverloads
    fun contains(x: Double, y: Double, margin: Double = 0.0): Boolean =
        x >= xMin - margin && x <= xMax + margin && y >= yMin - margin && y <= yMax + margin

    /** Rotated 180 degrees about the field center; min and max swap. */
    fun rotated(): Rect = Rect(Field.rotateX(xMax), Field.rotateX(xMin), Field.rotateY(yMax), Field.rotateY(yMin))
}

/**
 * Which CELL of a HIVE, named by its match-start state so the name survives the 180 degree
 * rotation between alliances. Red's START_UP CELL is on the audience side, blue's on the far side.
 */
enum class CellRole {
    START_UP,
    START_DOWN;

    val other: CellRole get() = if (this == START_UP) START_DOWN else START_UP
}

/** Absolute field side of a CELL, for driver display only. */
enum class FieldSide { AUDIENCE, FAR }

internal object Angles {
    /** Wrap radians to (-PI, PI]. */
    fun wrapPi(rad: Double): Double {
        var a = rad % (2.0 * PI)
        if (a <= -PI) a += 2.0 * PI else if (a > PI) a -= 2.0 * PI
        return a
    }

    /** Wrap degrees to (-180, 180]. */
    fun wrap180(deg: Double): Double {
        var d = deg % 360.0
        if (d <= -180.0) d += 360.0 else if (d > 180.0) d -= 360.0
        return d
    }

    fun near(a: Double, b: Double, tol: Double): Boolean = abs(a - b) <= tol
}

/**
 * FTC standard field frame (origin at the field center, inches) to and from the Pedro frame
 * (origin at a corner). Replaces Pedro 2.1.2's FTCCoordinates, which 3.x dropped.
 *
 * FTC to Pedro is 2.1.2's convertToPedro, unchanged: rotate -90 deg, then shift by (72, 72), so
 * (x, y, h) -> (y + 72, 72 - x, h - pi/2). [pedroToFtcHeading] is its exact inverse. 2.1.2's
 * convertFromPedro also rotated by -90 deg, so it was NOT the inverse: an FTC -> Pedro -> FTC round
 * trip came back as (-x, -y, h - pi), and the MT2 yaw seed was 180 deg off (latent: useMt2 is off).
 */
object FtcFieldFrame {
    const val HALF_FIELD_IN = 72.0

    fun toPedroX(ftcX: Double, ftcY: Double): Double = ftcY + HALF_FIELD_IN

    fun toPedroY(ftcX: Double, ftcY: Double): Double = HALF_FIELD_IN - ftcX

    fun toPedroHeading(ftcHeadingRad: Double): Double = ftcHeadingRad - PI / 2

    fun toFtcX(pedroX: Double, pedroY: Double): Double = HALF_FIELD_IN - pedroY

    fun toFtcY(pedroX: Double, pedroY: Double): Double = pedroX - HALF_FIELD_IN

    fun pedroToFtcHeading(pedroHeadingRad: Double): Double = pedroHeadingRad + PI / 2
}
