package org.firstinspires.ftc.teamcode.core

import com.pedropathing.math.Pose
import kotlin.math.PI

/**
 * Field geometry shared by every alliance-dependent computation. Pedro coordinates, inches,
 * heading in radians. Detailed game geometry lives in field.FieldMap.
 *
 * BIOBUZZ is 180 degree rotationally symmetric about ([CENTER], [CENTER]), NOT mirror symmetric
 * (docs/GAME.md 3.2): the other alliance's pose is (144 - x, 144 - y, h + PI). Every caller goes
 * through [rotate] and its helpers.
 */
object Field {
    /** Nominal Pedro frame size (GAME.md 3.3): keep 0..144 as the coordinate frame. */
    const val SIZE_IN = 144.0

    const val CENTER = SIZE_IN / 2.0

    /** Inner wall faces from CAD (GAME.md 3.3). A robot touching a wall has its edge here. */
    const val WALL_INNER_MIN = 1.47
    const val WALL_INNER_MAX = 142.53

    /** Clear interior between inner wall faces: 141.06 in, not 144. */
    const val INTERIOR_IN = WALL_INNER_MAX - WALL_INNER_MIN

    /** x of the point rotated 180 degrees about the field center. */
    fun rotateX(x: Double): Double = SIZE_IN - x

    /** y of the point rotated 180 degrees about the field center. */
    fun rotateY(y: Double): Double = SIZE_IN - y

    /** Heading (rad) rotated 180 degrees, wrapped into [0, 2*PI). */
    fun rotateHeading(headingRad: Double): Double = normalizeAngle(headingRad + PI)

    fun rotate(pose: Pose): Pose = Pose(rotateX(pose.x()), rotateY(pose.y()), rotateHeading(pose.heading()))

    @Deprecated("Field is rotationally symmetric", ReplaceWith("rotateX(x)"))
    fun mirrorX(x: Double): Double = rotateX(x)

    @Deprecated("Field is rotationally symmetric", ReplaceWith("rotateHeading(headingRad)"))
    fun mirrorHeading(headingRad: Double): Double = rotateHeading(headingRad)

    @Deprecated("Field is rotationally symmetric", ReplaceWith("rotate(pose)"))
    fun mirror(pose: Pose): Pose = rotate(pose)

    /** Wrap an angle into [0, 2*PI). */
    fun normalizeAngle(rad: Double): Double {
        val wrapped = rad % (2.0 * PI)
        return if (wrapped < 0.0) wrapped + 2.0 * PI else wrapped
    }
}

/**
 * Alliance color. All field poses, paths and aim points are authored once for [AUTHORED] and
 * converted with [pose], [x], [y] and [heading] (180 degree rotation about the field center);
 * nothing else in the codebase branches on color for geometry.
 */
enum class Alliance {
    RED,
    BLUE;

    val isAuthored: Boolean get() = this == AUTHORED

    /** x coordinate authored for [AUTHORED], converted to this alliance. */
    fun x(authoredX: Double): Double = if (isAuthored) authoredX else Field.rotateX(authoredX)

    /** y coordinate authored for [AUTHORED], converted to this alliance. */
    fun y(authoredY: Double): Double = if (isAuthored) authoredY else Field.rotateY(authoredY)

    /** Heading (rad) authored for [AUTHORED], converted to this alliance. */
    fun heading(authoredHeadingRad: Double): Double =
        if (isAuthored) authoredHeadingRad else Field.rotateHeading(authoredHeadingRad)

    /** Pose authored for [AUTHORED], converted to this alliance. Allocates; call at init, not per loop. */
    fun pose(authored: Pose): Pose = if (isAuthored) authored else Field.rotate(authored)

    val opposite: Alliance get() = if (this == RED) BLUE else RED

    companion object {
        /** The alliance every constant pose in the codebase is written for. */
        val AUTHORED = RED
    }
}

/**
 * Process-lifetime state that must survive the autonomous to teleop OpMode boundary. The app
 * process keeps this object alive between OpModes; a robot controller restart clears it, which
 * is why the handoff pose is also written to [RobotFiles.POSE].
 */
object Globals {
    /**
     * Alliance chosen in the current or most recent OpMode. Null means unknown: code that needs it
     * must fail safe (hold position, skip auto-aim), never guess a color. Never read this in a
     * field initializer; pass it into constructors at init.
     */
    @JvmField
    var alliance: Alliance? = null

    /** True while an autonomous OpMode is running. */
    @JvmField
    var isAuto: Boolean = false

    /** A pose handed from one OpMode to the next, with when it was taken. */
    data class HandoffPose(val pose: Pose, val timeMs: Long)

    /**
     * Last valid localized pose, written by every OpMode's stop() through [Robot.stop]. Null until
     * a valid pose has been saved this power cycle (or restored from file).
     */
    var handoff: HandoffPose? = null
        private set

    val handoffPose: Pose? get() = handoff?.pose

    /** File backing the handoff; tests point this at a temp file. */
    @Volatile
    var poseFile: java.io.File = java.io.File(RobotFiles.POSE)

    /**
     * Save [pose] for the next OpMode, in memory and to [poseFile]. Rejected (returns false, the
     * previous handoff kept) when [isPlausible] fails: Pedro reports exactly (0, 0, 0) when the
     * localizer was reset or never initialized, and that must never overwrite a good pose.
     */
    @JvmOverloads
    fun saveHandoffPose(pose: Pose, nowMs: Long = System.currentTimeMillis()): Boolean {
        if (!isPlausible(pose)) return false
        handoff = HandoffPose(pose, nowMs)
        RobotFiles.writeAtomically(
            poseFile,
            FlatJson.write(
                mapOf(
                    "pose.x" to pose.x(),
                    "pose.y" to pose.y(),
                    "pose.heading" to pose.heading(),
                    "pose.timeMs" to nowMs.toDouble(),
                    "pose.valid" to true,
                ),
            ),
        )
        return true
    }

    /**
     * The pose to start teleop from: the in-memory handoff if present, else the file (after an
     * app restart), as long as it is valid and younger than [maxAgeMs]. Null means "use a known
     * fallback pose". Never throws.
     */
    @JvmOverloads
    fun restoreHandoffPose(maxAgeMs: Long, nowMs: Long = System.currentTimeMillis()): Pose? {
        val candidate = handoff ?: readPoseFile()?.also { handoff = it } ?: return null
        val age = nowMs - candidate.timeMs
        return if (age in 0..maxAgeMs) candidate.pose else null
    }

    /** Forget the handoff and mark the file invalid. */
    fun clearHandoffPose() {
        handoff = null
        RobotFiles.writeAtomically(poseFile, FlatJson.write(mapOf("pose.valid" to false)))
    }

    /**
     * Finite, inside the inner wall faces (GAME.md 3.3) plus [POSE_FIELD_MARGIN_IN] of slack for
     * localizer drift, and not Pedro's exact origin placeholder.
     */
    fun isPlausible(pose: Pose): Boolean {
        val x = pose.x()
        val y = pose.y()
        val h = pose.heading()
        if (!x.isFinite() || !y.isFinite() || !h.isFinite()) return false
        if (x == 0.0 && y == 0.0 && h == 0.0) return false
        val margin = POSE_FIELD_MARGIN_IN
        val lo = Field.WALL_INNER_MIN - margin
        val hi = Field.WALL_INNER_MAX + margin
        return x in lo..hi && y in lo..hi
    }

    private const val POSE_FIELD_MARGIN_IN = 6.0

    private fun readPoseFile(): HandoffPose? = try {
        if (!poseFile.exists()) {
            null
        } else {
            val v = FlatJson.parse(poseFile.readText())
            val x = v["pose.x"] as? Double
            val y = v["pose.y"] as? Double
            val h = v["pose.heading"] as? Double
            val t = v["pose.timeMs"] as? Double
            if (v["pose.valid"] != true || x == null || y == null || h == null || t == null) {
                null
            } else {
                Pose(x, y, h).takeIf { isPlausible(it) }?.let { HandoffPose(it, t.toLong()) }
            }
        }
    } catch (e: Exception) {
        null
    }

    /**
     * HIVE state handed from auto to teleop, next to the pose: which of our CELLs is up (true =
     * the CELL that started up) and how many TIPs were tracked. Kept as primitives so core does
     * not depend on `field`; `field.HiveTracker.restore` takes them back.
     */
    data class HiveHandoff(val startCellUp: Boolean, val flips: Int, val timeMs: Long)

    var hiveHandoff: HiveHandoff? = null
        private set

    /** File backing [hiveHandoff]; tests point this at a temp file. */
    @Volatile
    var hiveFile: java.io.File = java.io.File(RobotFiles.HIVE)

    /** Save the HIVE state at the end of an OpMode (auto stop, teleop stop). Never throws. */
    @JvmOverloads
    fun saveHiveState(startCellUp: Boolean, flips: Int, nowMs: Long = System.currentTimeMillis()) {
        val state = HiveHandoff(startCellUp, flips.coerceAtLeast(0), nowMs)
        hiveHandoff = state
        RobotFiles.writeAtomically(
            hiveFile,
            FlatJson.write(
                mapOf(
                    "hive.startCellUp" to state.startCellUp,
                    "hive.flips" to state.flips.toDouble(),
                    "hive.timeMs" to nowMs.toDouble(),
                ),
            ),
        )
    }

    /** The HIVE state to resume from if younger than [maxAgeMs] (memory, then file), else null. */
    @JvmOverloads
    fun restoreHiveState(maxAgeMs: Long, nowMs: Long = System.currentTimeMillis()): HiveHandoff? {
        val candidate = hiveHandoff ?: readHiveFile()?.also { hiveHandoff = it } ?: return null
        return candidate.takeIf { nowMs - it.timeMs in 0..maxAgeMs }
    }

    private fun readHiveFile(): HiveHandoff? = try {
        if (!hiveFile.exists()) {
            null
        } else {
            val v = FlatJson.parse(hiveFile.readText())
            val up = v["hive.startCellUp"] as? Boolean
            val flips = v["hive.flips"] as? Double
            val t = v["hive.timeMs"] as? Double
            if (up == null || flips == null || t == null) null else HiveHandoff(up, flips.toInt(), t.toLong())
        }
    } catch (e: Exception) {
        null
    }

    /** Drop in-memory state only; the files are untouched. For tests. */
    internal fun forgetInMemory() {
        handoff = null
        hiveHandoff = null
    }
}
