package org.firstinspires.ftc.teamcode.field

import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.Field

/** One CELL opening of a HIVE in one state (UP or DOWN). Normal is the unit outward normal. */
data class CellOpening(
    val alliance: Alliance,
    val role: CellRole,
    val center: Vec3,
    val normal: Vec3,
    val xMin: Double,
    val xMax: Double,
) {
    val fieldSide: FieldSide get() = FieldMap.fieldSide(alliance, role)

    internal fun rotated(to: Alliance): CellOpening = CellOpening(
        to,
        role,
        center.rotatedAsPoint(),
        normal.rotatedAsDirection(),
        Field.rotateX(xMax),
        Field.rotateX(xMin),
    )
}

/** One AprilTag on a CELL sticker. Tags move with the HIVE, so each has an UP and a DOWN pose. */
data class TagPose(
    val id: Int,
    val alliance: Alliance,
    val role: CellRole,
    val up: Vec3,
    val down: Vec3,
    val upNormal: Vec3,
    val downNormal: Vec3,
) {
    internal fun rotated(to: Alliance, newId: Int): TagPose = TagPose(
        newId,
        to,
        role,
        up.rotatedAsPoint(),
        down.rotatedAsPoint(),
        upNormal.rotatedAsDirection(),
        downNormal.rotatedAsDirection(),
    )
}

/** A FLOWER on the perimeter wall: ring center and wall footprint. */
data class Flower(val name: String, val half: Alliance, val ring: Vec3, val footprint: Rect)

/** Named start poses (robot center). */
enum class StartSpot { AUDIENCE_WALL, SIDE_WALL, FAR_WALL }

/**
 * All BIOBUZZ field geometry from docs/GAME.md in the Pedro frame (inches, z above TILE top,
 * heading rad). Everything is authored for RED and derived for BLUE by the 180 degree rotation
 * about (72, 72) (GAME.md 3.2), never by a mirror. Values marked INFERRED in GAME.md carry
 * +/- 1 in CAD tolerance. Tables are built once at class load; lookups do not allocate.
 */
object FieldMap {
    const val CENTER = Field.CENTER

    /** Tag z when its CELL is up vs down (GAME.md 3.6). */
    const val TAG_Z_UP = 49.80
    const val TAG_Z_DOWN = 35.53

    /** HIVE pivot axis: parallel to x at y = 72, z = 43.95. */
    const val PIVOT_Y = 72.0
    const val PIVOT_Z = 43.95

    /** Lowest point of a down CELL; robots are at most 29 in tall. */
    const val DOWN_CELL_CLEARANCE_Z = 30.6

    /** Half of the 18 in starting size (R102), for wall-touching start poses. */
    const val START_HALF_IN = 9.0

    /** Offset from a red tag id to the blue tag with the same role and position. */
    const val BLUE_TAG_OFFSET = 8

    // ---- HIVE ----

    /** Frame feet footprint, shared by both HIVES. Drive keep-out (G417). */
    val hiveFrame = Rect(47.27, 96.73, 52.52, 91.48)

    /** CELL body overhang above 30.6 in. A robot may pass under a down CELL only. */
    val hiveOverhang = Rect(48.73, 95.27, 46.9, 97.1)

    private const val RED_HIVE_X = 59.26
    private const val OPENING_HALF_WIDTH = 10.0
    private const val NORMAL_H = 0.866
    private const val NORMAL_V = 0.5

    private val redUp = mapOf(
        CellRole.START_UP to CellOpening(
            Alliance.RED, CellRole.START_UP, Vec3(RED_HIVE_X, 56.2, 59.5), Vec3(0.0, -NORMAL_H, NORMAL_V),
            RED_HIVE_X - OPENING_HALF_WIDTH, RED_HIVE_X + OPENING_HALF_WIDTH,
        ),
        CellRole.START_DOWN to CellOpening(
            Alliance.RED, CellRole.START_DOWN, Vec3(RED_HIVE_X, 87.8, 59.5), Vec3(0.0, NORMAL_H, NORMAL_V),
            RED_HIVE_X - OPENING_HALF_WIDTH, RED_HIVE_X + OPENING_HALF_WIDTH,
        ),
    )

    /** DOWN state, INFERRED by rotating the UP pose 60 deg about the pivot axis. */
    private val redDown = mapOf(
        CellRole.START_UP to CellOpening(
            Alliance.RED, CellRole.START_UP, Vec3(RED_HIVE_X, 50.7, 38.0), Vec3(0.0, -NORMAL_H, -NORMAL_V),
            RED_HIVE_X - OPENING_HALF_WIDTH, RED_HIVE_X + OPENING_HALF_WIDTH,
        ),
        CellRole.START_DOWN to CellOpening(
            Alliance.RED, CellRole.START_DOWN, Vec3(RED_HIVE_X, 93.3, 38.0), Vec3(0.0, NORMAL_H, -NORMAL_V),
            RED_HIVE_X - OPENING_HALF_WIDTH, RED_HIVE_X + OPENING_HALF_WIDTH,
        ),
    )

    private val upOpenings: Map<Alliance, Map<CellRole, CellOpening>> = mapOf(
        Alliance.RED to redUp,
        Alliance.BLUE to redUp.mapValues { it.value.rotated(Alliance.BLUE) },
    )
    private val downOpenings: Map<Alliance, Map<CellRole, CellOpening>> = mapOf(
        Alliance.RED to redDown,
        Alliance.BLUE to redDown.mapValues { it.value.rotated(Alliance.BLUE) },
    )

    /** Opening of [alliance]'s [role] CELL when that CELL is UP. This is the aim target. */
    fun cellOpening(alliance: Alliance, role: CellRole): CellOpening = upOpenings.getValue(alliance).getValue(role)

    /** Opening of the CELL when it is DOWN (cannot be scored; do not launch at it). */
    fun cellOpeningDown(alliance: Alliance, role: CellRole): CellOpening =
        downOpenings.getValue(alliance).getValue(role)

    /** Red START_UP faces the audience; blue START_UP faces the far wall (GAME.md 2.3). */
    fun fieldSide(alliance: Alliance, role: CellRole): FieldSide {
        val redAudience = role == CellRole.START_UP
        val audience = if (alliance == Alliance.RED) redAudience else !redAudience
        return if (audience) FieldSide.AUDIENCE else FieldSide.FAR
    }

    /** Constant start orientation, set by field staff every reset (GAME.md 2.3). */
    val INITIAL_UP: CellRole = CellRole.START_UP

    // ---- AprilTags 30 to 45 ----

    private val redTagXs = mapOf(
        30 to 65.76, 31 to 62.01, 32 to 56.51, 33 to 52.76,
        34 to 52.76, 35 to 56.51, 36 to 62.01, 37 to 65.76,
    )

    private fun redTag(id: Int): TagPose {
        val x = redTagXs.getValue(id)
        return if (id <= 33) {
            TagPose(
                id, Alliance.RED, CellRole.START_DOWN,
                up = Vec3(x, 85.10, TAG_Z_UP), down = Vec3(x, 83.61, TAG_Z_DOWN),
                upNormal = Vec3(0.0, 0.5, -0.866), downNormal = Vec3(0.0, -0.5, -0.866),
            )
        } else {
            TagPose(
                id, Alliance.RED, CellRole.START_UP,
                up = Vec3(x, 58.90, TAG_Z_UP), down = Vec3(x, 60.39, TAG_Z_DOWN),
                upNormal = Vec3(0.0, -0.5, -0.866), downNormal = Vec3(0.0, 0.5, -0.866),
            )
        }
    }

    const val TAG_ID_MIN = 30
    const val TAG_ID_MAX = 45

    private val tagArray: Array<TagPose> = Array(TAG_ID_MAX - TAG_ID_MIN + 1) { i ->
        val id = TAG_ID_MIN + i
        if (id < TAG_ID_MIN + BLUE_TAG_OFFSET) redTag(id) else redTag(id - BLUE_TAG_OFFSET).rotated(Alliance.BLUE, id)
    }

    val tags: List<TagPose> = tagArray.toList()

    /** Tag pose for [id], or null for any id outside 30 to 45. */
    fun tag(id: Int): TagPose? = if (id in TAG_ID_MIN..TAG_ID_MAX) tagArray[id - TAG_ID_MIN] else null

    fun tagsFor(alliance: Alliance, role: CellRole): List<TagPose> =
        tags.filter { it.alliance == alliance && it.role == role }

    // ---- zones ----

    private val redLoadingZone = Rect(1.9, 12.9, 95.9, 118.6)
    private val redGarden = Rect(1.9, 24.6, 1.9, 3.9)

    /** LOADING ZONE: PARK target, robot must be at least partially inside (10.5.4). */
    fun loadingZone(alliance: Alliance): Rect = forAlliance(alliance, redLoadingZone)

    fun garden(alliance: Alliance): Rect = forAlliance(alliance, redGarden)

    private val redFlowers = listOf(
        Flower("F1", Alliance.RED, Vec3(48.6, 140.1, 21.5), Rect(45.7, 51.5, 137.6, 142.5)),
        Flower("F3", Alliance.RED, Vec3(3.9, 48.6, 21.5), Rect(1.4, 6.4, 45.7, 51.5)),
    )

    /** All four FLOWERS: F1, F3 on the red half; F2, F4 are their rotations on the blue half. */
    val flowers: List<Flower> = redFlowers + listOf(
        Flower("F2", Alliance.BLUE, redFlowers[0].ring.rotatedAsPoint(), redFlowers[0].footprint.rotated()),
        Flower("F4", Alliance.BLUE, redFlowers[1].ring.rotatedAsPoint(), redFlowers[1].footprint.rotated()),
    )

    /** FLOWER footprints grown by [margin] (G304.D at start, G418 contact). */
    fun flowerKeepOuts(margin: Double): List<Rect> = flowers.map {
        Rect(it.footprint.xMin - margin, it.footprint.xMax + margin, it.footprint.yMin - margin, it.footprint.yMax + margin)
    }

    // ---- POLLEN pickup spots on our half (AUTO). Element centers, red-authored; robot poses for
    // them live in auto.AutoPaths. Spacing and spill extents are INFERRED, see docs/AUTO.md. ----

    /** POLLEN diameter (manual 9.8). */
    const val POLLEN_DIAMETER_IN = 2.8

    /** NECTAR diameter (manual 9.8). */
    const val NECTAR_DIAMETER_IN = 3.6

    private const val POLLEN_R = POLLEN_DIAMETER_IN / 2.0

    /**
     * The 4 GARDEN POLLEN: in a line against the audience wall, starting in the corner nearest the
     * ALLIANCE AREA (10.3.1.A.ii, iii). Touching spacing is INFERRED (no spacing in the manual).
     */
    private val redGardenPollen: List<Vec3> = List(4) { i ->
        Vec3(Field.WALL_INNER_MIN + POLLEN_R + i * POLLEN_DIAMETER_IN, Field.WALL_INNER_MIN + POLLEN_R, POLLEN_R)
    }

    fun gardenPollen(alliance: Alliance): List<Vec3> = redGardenPollen.map { forAlliancePoint(alliance, it) }

    /**
     * Tiles where [role]'s CELL contents land after it tips DOWN (G409 note: they spill out of the
     * down CELL onto the TILES). INFERRED: the CELL's x span, from the down opening (21.3 in off the
     * pivot line) out 22 in toward its wall; POLLEN roll, so expect some outside it. For red,
     * START_UP spills on our first TIP (audience side), START_DOWN on the second (far side).
     */
    fun spillZone(alliance: Alliance, role: CellRole): Rect {
        val near = if (role == CellRole.START_UP) 50.7 else Field.SIZE_IN - 50.7
        val red = if (role == CellRole.START_UP) {
            Rect(RED_HIVE_X - OPENING_HALF_WIDTH, RED_HIVE_X + OPENING_HALF_WIDTH, near - SPILL_REACH_IN, near)
        } else {
            Rect(RED_HIVE_X - OPENING_HALF_WIDTH, RED_HIVE_X + OPENING_HALF_WIDTH, near, near + SPILL_REACH_IN)
        }
        return forAlliance(alliance, red)
    }

    /** How far out from the down opening spilled elements are expected to land (in). INFERRED. */
    const val SPILL_REACH_IN = 22.0

    /**
     * A no-show partner's 4 preloads, placed in our LOADING ZONE (10.3.1). Exact spots are up to
     * field staff; INFERRED as a line down the middle of the zone.
     */
    private val redLoadingZonePreloads: List<Vec3> = List(4) { i ->
        Vec3(redLoadingZone.centerX, 101.0 + i * 4.5, POLLEN_R)
    }

    fun loadingZonePreloads(alliance: Alliance): List<Vec3> = redLoadingZonePreloads.map { forAlliancePoint(alliance, it) }

    /**
     * FLOWER bottom retrieval openings on our half (3.55 in tall, G418: remove from the bottom only).
     * Listed for completeness; AUTO does not use them (docs/AUTO.md: the Depollinator sits ahead of
     * the intake and the FLOWER keep-out keeps the intake away).
     */
    fun flowerRetrieval(alliance: Alliance): List<Vec3> =
        flowers.filter { it.half == alliance }.map { Vec3(it.ring.x, it.ring.y, POLLEN_R) }

    // ---- alliance half (G402) ----

    /** True if x is strictly on [alliance]'s half: red x < 72, blue x > 72. */
    fun isOwnHalf(alliance: Alliance, x: Double): Boolean =
        if (alliance == Alliance.RED) x < CENTER else x > CENTER

    /** Signed distance (in) from x to the center line, positive on [alliance]'s own half. */
    fun depthIntoOwnHalf(alliance: Alliance, x: Double): Double =
        if (alliance == Alliance.RED) CENTER - x else x - CENTER

    // ---- starts (INFERRED from G304: touching a wall, fully own half, clear of FLOWERS and LZ) ----

    private val redStarts = mapOf(
        StartSpot.AUDIENCE_WALL to FieldPose(60.0, Field.WALL_INNER_MIN + START_HALF_IN, Math.toRadians(90.0)),
        StartSpot.SIDE_WALL to FieldPose(Field.WALL_INNER_MIN + START_HALF_IN, 72.0, 0.0),
        StartSpot.FAR_WALL to FieldPose(62.0, Field.WALL_INNER_MAX - START_HALF_IN, Math.toRadians(270.0)),
    )

    fun start(alliance: Alliance, spot: StartSpot): FieldPose = forAlliance(alliance, redStarts.getValue(spot))

    // ---- alliance transforms (red-authored to any alliance) ----

    fun forAlliance(alliance: Alliance, redPose: FieldPose): FieldPose =
        if (alliance == Alliance.RED) redPose else redPose.rotated()

    fun forAlliance(alliance: Alliance, redRect: Rect): Rect =
        if (alliance == Alliance.RED) redRect else redRect.rotated()

    fun forAlliancePoint(alliance: Alliance, redPoint: Vec3): Vec3 =
        if (alliance == Alliance.RED) redPoint else redPoint.rotatedAsPoint()

    fun forAllianceX(alliance: Alliance, redX: Double): Double =
        if (alliance == Alliance.RED) redX else Field.rotateX(redX)

    fun forAllianceY(alliance: Alliance, redY: Double): Double =
        if (alliance == Alliance.RED) redY else Field.rotateY(redY)

    fun forAllianceHeading(alliance: Alliance, redHeadingRad: Double): Double =
        if (alliance == Alliance.RED) redHeadingRad else Field.rotateHeading(redHeadingRad)
}
