package org.firstinspires.ftc.teamcode.auto

import com.bylazar.configurables.annotations.Configurable
import org.firstinspires.ftc.teamcode.core.Tunables

/**
 * Every auto pose, authored for RED in the Pedro frame (inches, headings in DEGREES, 0 = +x toward
 * blue, 90 = away from the audience). Blue is derived by the 180 degree rotation about (72, 72)
 * (docs/GAME.md 3.2), never by a mirror. Tunable live from Panels and persisted as `auto.<name>`.
 *
 * Every path between these poses is checked by [AutoPlanner] before it is driven: the 24 x 18 in
 * footprint stays on our half with margin (G402, SideGuard), clear of the HIVE frame feet and the
 * FLOWERS. A pose edited into an unsafe spot makes its step abort, not foul.
 *
 * Start positions are named by ABSOLUTE field side, as the drive team sees them: for blue, the
 * audience-side start is the rotation of the red far-side start ([AutoTargets.start]).
 */
@Configurable
object AutoPaths {
    // ---- Start: audience wall (red half). Touching the audience wall, 18 in start size. ----
    @JvmField var audStartX = 60.0
    @JvmField var audStartY = 10.47
    @JvmField var audStartHeadingDeg = 90.0

    /** LEAVE from the audience start: straight off the wall, heading kept (no turn near x = 72). */
    @JvmField var audLeaveX = 60.0
    @JvmField var audLeaveY = 26.0
    @JvmField var audLeaveHeadingDeg = 90.0

    // ---- Start: far wall (red half). x clears FLOWER F1 (x <= 51.5) and keeps SideGuard margin. ----
    /**
     * Legal window is tight: x >= 60.5 clears F1 (18 in start size), x <= 61 keeps the 2 in SideGuard
     * margin. FieldMap.start uses 62, which is legal but inside the SideGuard margin.
     */
    @JvmField var farStartX = 60.75
    @JvmField var farStartY = 133.53
    @JvmField var farStartHeadingDeg = 270.0

    @JvmField var farLeaveX = 60.0
    @JvmField var farLeaveY = 118.0
    @JvmField var farLeaveHeadingDeg = 270.0

    // ---- Shooting poses, one per CELL (by match-start role). Must aim (AimSolver OK). ----
    /** Red START_UP CELL faces the audience (-y): shoot from below y 56, west of the HIVE feet. */
    @JvmField var shootStartUpX = 40.0
    @JvmField var shootStartUpY = 32.0
    @JvmField var shootStartUpHeadingDeg = 90.0

    /** Red START_DOWN CELL faces the far wall (+y). */
    @JvmField var shootStartDownX = 40.0
    @JvmField var shootStartDownY = 112.0
    @JvmField var shootStartDownHeadingDeg = 270.0

    // ---- Collect: approach pose, then a slow drive to the pickup pose with the intake on. ----
    @JvmField var gardenApproachX = 20.0
    @JvmField var gardenApproachY = 26.0
    @JvmField var gardenPickupX = 16.0
    @JvmField var gardenPickupY = 14.0
    @JvmField var gardenHeadingDeg = 270.0

    @JvmField var loadingApproachX = 30.0
    @JvmField var loadingApproachY = 108.0
    @JvmField var loadingPickupX = 16.0
    @JvmField var loadingPickupY = 108.0
    @JvmField var loadingHeadingDeg = 180.0

    /** Spike spots are PLACEHOLDERS until the field drawings are final. */
    @JvmField var spike1ApproachX = 30.0
    @JvmField var spike1ApproachY = 36.0
    @JvmField var spike1PickupX = 24.0
    @JvmField var spike1PickupY = 36.0
    @JvmField var spike1HeadingDeg = 180.0

    @JvmField var spike2ApproachX = 30.0
    @JvmField var spike2ApproachY = 72.0
    @JvmField var spike2PickupX = 22.0
    @JvmField var spike2PickupY = 72.0
    @JvmField var spike2HeadingDeg = 180.0

    @JvmField var spike3ApproachX = 30.0
    @JvmField var spike3ApproachY = 90.0
    @JvmField var spike3PickupX = 22.0
    @JvmField var spike3PickupY = 90.0
    @JvmField var spike3HeadingDeg = 180.0

    // ---- PARK: partially in our LOADING ZONE (x 1.9 to 12.9, y 95.9 to 118.6), NOT touching the wall,
    // so LEAVE still counts (GAME.md 5.1). Heading 90 puts the 18 in side across x: edge at x = 6. ----
    @JvmField var parkX = 15.0
    @JvmField var parkY = 107.0
    @JvmField var parkHeadingDeg = 90.0

    // ---- Transit hubs in the west lane, clear of the HIVE feet (x >= 47.3) with the footprint
    // at any heading. Used when a direct line is not safe. ----
    @JvmField var hubAudX = 30.0
    @JvmField var hubAudY = 30.0
    @JvmField var hubFarX = 30.0
    @JvmField var hubFarY = 114.0

    init {
        listOf(
            "audStartX" to ::audStartX, "audStartY" to ::audStartY, "audStartHeadingDeg" to ::audStartHeadingDeg,
            "audLeaveX" to ::audLeaveX, "audLeaveY" to ::audLeaveY, "audLeaveHeadingDeg" to ::audLeaveHeadingDeg,
            "farStartX" to ::farStartX, "farStartY" to ::farStartY, "farStartHeadingDeg" to ::farStartHeadingDeg,
            "farLeaveX" to ::farLeaveX, "farLeaveY" to ::farLeaveY, "farLeaveHeadingDeg" to ::farLeaveHeadingDeg,
            "shootStartUpX" to ::shootStartUpX, "shootStartUpY" to ::shootStartUpY,
            "shootStartUpHeadingDeg" to ::shootStartUpHeadingDeg,
            "shootStartDownX" to ::shootStartDownX, "shootStartDownY" to ::shootStartDownY,
            "shootStartDownHeadingDeg" to ::shootStartDownHeadingDeg,
            "gardenApproachX" to ::gardenApproachX, "gardenApproachY" to ::gardenApproachY,
            "gardenPickupX" to ::gardenPickupX, "gardenPickupY" to ::gardenPickupY, "gardenHeadingDeg" to ::gardenHeadingDeg,
            "loadingApproachX" to ::loadingApproachX, "loadingApproachY" to ::loadingApproachY,
            "loadingPickupX" to ::loadingPickupX, "loadingPickupY" to ::loadingPickupY,
            "loadingHeadingDeg" to ::loadingHeadingDeg,
            "spike1ApproachX" to ::spike1ApproachX, "spike1ApproachY" to ::spike1ApproachY,
            "spike1PickupX" to ::spike1PickupX, "spike1PickupY" to ::spike1PickupY, "spike1HeadingDeg" to ::spike1HeadingDeg,
            "spike2ApproachX" to ::spike2ApproachX, "spike2ApproachY" to ::spike2ApproachY,
            "spike2PickupX" to ::spike2PickupX, "spike2PickupY" to ::spike2PickupY, "spike2HeadingDeg" to ::spike2HeadingDeg,
            "spike3ApproachX" to ::spike3ApproachX, "spike3ApproachY" to ::spike3ApproachY,
            "spike3PickupX" to ::spike3PickupX, "spike3PickupY" to ::spike3PickupY, "spike3HeadingDeg" to ::spike3HeadingDeg,
            "parkX" to ::parkX, "parkY" to ::parkY, "parkHeadingDeg" to ::parkHeadingDeg,
            "hubAudX" to ::hubAudX, "hubAudY" to ::hubAudY, "hubFarX" to ::hubFarX, "hubFarY" to ::hubFarY,
        ).forEach { (name, prop) -> Tunables.register("auto.$name", prop) }
    }
}

/** Auto step timing, path-end gates and safety margins. Keys `autoTiming.<name>`. */
@Configurable
object AutoTiming {
    // Per-step timeouts (s). A step that runs out is cut and the plan moves on.
    @JvmField var leaveTimeoutSec = 3.5
    @JvmField var shootDriveTimeoutSec = 4.0
    @JvmField var shootFeedTimeoutSec = 3.5
    @JvmField var collectTimeoutSec = 6.0
    @JvmField var parkTimeoutSec = 6.0

    /** Seconds kept back at the end of AUTO so Park never runs past 30 s. */
    @JvmField var parkEndMarginSec = 0.3

    // Shots
    @JvmField var preloadShots = 4
    @JvmField var tipShots = 4
    /** Feed only below this robot speed (in/s) and turn rate (deg/s). */
    @JvmField var shootMaxSpeedInPerSec = 3.0
    @JvmField var shootMaxTurnDegPerSec = 20.0
    /** After the last shot, wait this long for HiveTracker to confirm the TIP. */
    @JvmField var tipConfirmSec = 1.5
    /** Auto HiveTracker: a counted TIP with no vision flips the tracked CELL after this delay. */
    @JvmField var countFlipDelaySec = 0.8

    // Path following
    @JvmField var travelMaxPower = 1.0
    @JvmField var collectMaxPower = 0.45
    @JvmField var parkMaxPower = 0.9

    // Path-end gate: measured pose and velocity, held for settleSec. isBusy() alone is not trusted.
    @JvmField var arrivePosTolIn = 1.5
    @JvmField var arriveHeadingTolDeg = 4.0
    @JvmField var arriveSpeedTolInPerSec = 3.0
    @JvmField var arriveTurnTolDegPerSec = 30.0
    @JvmField var arriveSettleSec = 0.06

    /** Park counts as done once this much of the footprint is inside the LOADING ZONE (in). */
    @JvmField var parkMinOverlapIn = 2.0
    @JvmField var parkWallClearanceIn = 2.0
    /** LEAVE: ending clearance from every wall (in). */
    @JvmField var leaveWallClearanceIn = 2.0

    // Stuck detection: moved less than stuckMinMoveIn in stuckWindowSec while not near the end.
    @JvmField var stuckWindowSec = 0.7
    @JvmField var stuckMinMoveIn = 1.0
    @JvmField var stuckNearEndIn = 3.0

    /** Clearance kept from the HIVE feet and FLOWERS, on top of the footprint (in). */
    @JvmField var keepOutMarginIn = 1.0

    init {
        listOf(
            "leaveTimeoutSec" to ::leaveTimeoutSec, "shootDriveTimeoutSec" to ::shootDriveTimeoutSec,
            "shootFeedTimeoutSec" to ::shootFeedTimeoutSec, "collectTimeoutSec" to ::collectTimeoutSec,
            "parkTimeoutSec" to ::parkTimeoutSec, "parkEndMarginSec" to ::parkEndMarginSec,
            "shootMaxSpeedInPerSec" to ::shootMaxSpeedInPerSec, "shootMaxTurnDegPerSec" to ::shootMaxTurnDegPerSec,
            "tipConfirmSec" to ::tipConfirmSec, "countFlipDelaySec" to ::countFlipDelaySec,
            "travelMaxPower" to ::travelMaxPower, "collectMaxPower" to ::collectMaxPower, "parkMaxPower" to ::parkMaxPower,
            "arrivePosTolIn" to ::arrivePosTolIn, "arriveHeadingTolDeg" to ::arriveHeadingTolDeg,
            "arriveSpeedTolInPerSec" to ::arriveSpeedTolInPerSec, "arriveTurnTolDegPerSec" to ::arriveTurnTolDegPerSec,
            "arriveSettleSec" to ::arriveSettleSec, "parkMinOverlapIn" to ::parkMinOverlapIn,
            "parkWallClearanceIn" to ::parkWallClearanceIn, "leaveWallClearanceIn" to ::leaveWallClearanceIn,
            "stuckWindowSec" to ::stuckWindowSec, "stuckMinMoveIn" to ::stuckMinMoveIn, "stuckNearEndIn" to ::stuckNearEndIn,
            "keepOutMarginIn" to ::keepOutMarginIn,
        ).forEach { (name, prop) -> Tunables.register("autoTiming.$name", prop) }
        Tunables.register("autoTiming.preloadShots", ::preloadShots)
        Tunables.register("autoTiming.tipShots", ::tipShots)
    }
}
