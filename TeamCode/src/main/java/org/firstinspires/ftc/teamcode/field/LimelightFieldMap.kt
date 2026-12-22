package org.firstinspires.ftc.teamcode.field

import java.util.Locale
import kotlin.math.sqrt

/**
 * Limelight field map (.fmap) for HIVE tags 30 to 45 in their UP poses, built from [FieldMap].
 * The checked-in copy is `config/biobuzz.fmap`; a unit test keeps the two identical.
 *
 * Format (docs.limelightvision.io, AprilTag Map Specification): `{"fiducials": [...], "type": "ftc"}`,
 * each fiducial `{family, id, size (mm), transform (4x4 row-major, meters), unique}`. The transform
 * is the tag's pose in the field frame, WPILib convention (checked against Limelight's FRC 2024
 * example map): tag +X points out of the printed face toward the viewer, +Z is the printed "up"
 * edge, +Y = Z x X (the viewer's right).
 *
 * Field frame: the FTC frame of [FtcFieldFrame] (origin at the field center, meters), so the
 * botpose Vision reads converts back to Pedro with the same [FtcFieldFrame] functions.
 *
 * UP poses only: a HIVE always has one CELL down, so a DOWN tag in view gives a wrong MegaTag1
 * pose. Vision relocalizes only from frames where every HIVE tag classifies UP
 * ([HiveTagClassifier.allMappedTagsUp]).
 */
object LimelightFieldMap {
    const val FAMILY = "apriltag3_36h11_classic"
    const val TAG_SIZE_MM = 82.55 // 3.25 in
    const val TYPE = "ftc"
    private const val IN_TO_M = 0.0254

    /** 16 row-major numbers: the field-from-tag transform of [tag] in its UP pose, meters. */
    fun transform(tag: TagPose): DoubleArray {
        // Pedro-frame axes of the tag.
        val n = tag.upNormal
        val xAxis = unit(n.x, n.y, n.z)
        // Printed "up" points away from the field center line (y = 72), in the tag plane (GAME.md 3.6).
        val away = if (tag.up.y > FieldMap.PIVOT_Y) 1.0 else -1.0
        val dot = away * xAxis[1]
        val zAxis = unit(-dot * xAxis[0], away - dot * xAxis[1], -dot * xAxis[2])
        val yAxis = cross(zAxis, xAxis)
        // Pedro to FTC: point (x, y, z) -> (72 - y, x - 72, z); direction (dx, dy, dz) -> (-dy, dx, dz).
        val cx = ftcDir(xAxis)
        val cy = ftcDir(yAxis)
        val cz = ftcDir(zAxis)
        val tx = FtcFieldFrame.toFtcX(tag.up.x, tag.up.y) * IN_TO_M
        val ty = FtcFieldFrame.toFtcY(tag.up.x, tag.up.y) * IN_TO_M
        val tz = tag.up.z * IN_TO_M
        return doubleArrayOf(
            cx[0], cy[0], cz[0], tx,
            cx[1], cy[1], cz[1], ty,
            cx[2], cy[2], cz[2], tz,
            0.0, 0.0, 0.0, 1.0,
        )
    }

    /** The whole map as .fmap JSON (stable formatting, one fiducial per line). */
    fun json(): String {
        val sb = StringBuilder()
        sb.append("{\n  \"fiducials\": [\n")
        val tags = FieldMap.tags
        for ((i, tag) in tags.withIndex()) {
            val t = transform(tag).joinToString(", ") { fmt(it) }
            sb.append("    {\"family\": \"").append(FAMILY).append("\", \"id\": ").append(tag.id)
                .append(", \"size\": ").append(fmt(TAG_SIZE_MM)).append(", \"transform\": [").append(t)
                .append("], \"unique\": 1}")
            sb.append(if (i < tags.size - 1) ",\n" else "\n")
        }
        sb.append("  ],\n  \"type\": \"").append(TYPE).append("\"\n}\n")
        return sb.toString()
    }

    private fun fmt(v: Double): String {
        val r = if (kotlin.math.abs(v) < 5e-7) 0.0 else v
        return String.format(Locale.ROOT, "%.6f", r)
    }

    private fun ftcDir(v: DoubleArray): DoubleArray = doubleArrayOf(-v[1], v[0], v[2])

    private fun unit(x: Double, y: Double, z: Double): DoubleArray {
        val l = sqrt(x * x + y * y + z * z)
        return doubleArrayOf(x / l, y / l, z / l)
    }

    private fun cross(a: DoubleArray, b: DoubleArray): DoubleArray = doubleArrayOf(
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )
}
