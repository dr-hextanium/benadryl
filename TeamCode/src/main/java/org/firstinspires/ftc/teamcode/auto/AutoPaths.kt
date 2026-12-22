package org.firstinspires.ftc.teamcode.auto

import com.bylazar.configurables.annotations.Configurable
import org.firstinspires.ftc.teamcode.auto.builder.StepTimes
import org.firstinspires.ftc.teamcode.core.Tunables
import org.firstinspires.ftc.teamcode.field.HiveTracker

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
    // ---- Start, audience half (red frame): optimizer pick (docs/AUTO.md). Red side wall, below
    // FLOWER F3, clear of the GARDEN; the T1-T3 default. 18 in start cube touching the wall. ----
    @JvmField var audStartX = 10.47
    @JvmField var audStartY = 20.47
    @JvmField var audStartHeadingDeg = 90.0

    /** LEAVE from the audience start: 14 in straight off the wall, heading kept. */
    @JvmField var audLeaveX = 24.47
    @JvmField var audLeaveY = 20.47
    @JvmField var audLeaveHeadingDeg = 90.0

    // ---- Start, far half (red frame): optimizer pick. Far wall between the red corner and FLOWER
    // F1, right above the LOADING ZONE; the T0 default (LEAVE + PARK in under 1 s of driving). ----
    @JvmField var farStartX = 14.47
    @JvmField var farStartY = 133.53
    @JvmField var farStartHeadingDeg = 270.0

    @JvmField var farLeaveX = 14.47
    @JvmField var farLeaveY = 119.53
    @JvmField var farLeaveHeadingDeg = 270.0

    // ---- Shot distance (shooter aperture model, control.ShotModel, `shot.*`). ----
    /**
     * Horizontal distance (in) from the up-CELL opening center to shoot from. The envelope itself
     * comes from the shot model ([ShotEnvelope]); this only says where in it to stand. Default:
     * the robust middle of the envelope reachable from our half (docs/AUTO.md section 1).
     * Shooting poses are searched ([ShotEnvelope]), never hand-placed.
     */
    @JvmField var shotDistanceIn = 50.0

    // ---- Collect: approach pose, then a slow drive to the pickup pose with the intake on. ----
    // Element positions: field.FieldMap (gardenPollen, spillZone, loadingZonePreloads).

    /**
     * GARDEN: face the audience wall over the POLLEN row (x 1.5 to 12.7). x 10.6 is as far into the
     * corner as the 18 in envelope allows; the intake (13.6 in wide) then spans x 3.8 to 17.4.
     * y 14.5: the front standoffs (13 in ahead of center) stop at the wall. The approach is clear
     * of the walls and of FLOWER F3 for the turn to face the wall.
     */
    @JvmField var gardenApproachX = 20.0
    @JvmField var gardenApproachY = 26.0
    @JvmField var gardenPickupX = 10.6
    @JvmField var gardenPickupY = 14.5
    @JvmField var gardenHeadingDeg = 270.0

    /** LOADING ZONE: a no-show partner's preloads. Facing the red wall. */
    @JvmField var loadingApproachX = 30.0
    @JvmField var loadingApproachY = 108.0
    @JvmField var loadingPickupX = 16.0
    @JvmField var loadingPickupY = 108.0
    @JvmField var loadingHeadingDeg = 180.0

    /**
     * Spill of our first TIP (START_UP CELL, audience side for red): sweep toward the HIVE from
     * below. x 56 keeps the envelope 2 in off the center line; y 38 stops the real front (13 in
     * ahead of center, 1 in past the planner envelope) 1.5 in short of the feet. The approach
     * waits outside the landing zone (G409: never under a tipping CELL).
     */
    @JvmField var spillFirstApproachX = 56.0
    @JvmField var spillFirstApproachY = 14.0
    @JvmField var spillFirstPickupX = 56.0
    @JvmField var spillFirstPickupY = 38.0
    @JvmField var spillFirstHeadingDeg = 90.0

    /**
     * Spill of our second TIP (START_DOWN CELL, far side for red): the mirror sweep from above. The
     * approach stays at y 122 (FLOWER F1's keep-out starts at 124.6), inside the outer edge of the
     * landing zone, so only sweep it once that spill has landed.
     */
    @JvmField var spillSecondApproachX = 56.0
    @JvmField var spillSecondApproachY = 122.0
    @JvmField var spillSecondPickupX = 56.0
    @JvmField var spillSecondPickupY = 106.0
    @JvmField var spillSecondHeadingDeg = 270.0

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
            "shotDistanceIn" to ::shotDistanceIn,
            "gardenApproachX" to ::gardenApproachX, "gardenApproachY" to ::gardenApproachY,
            "gardenPickupX" to ::gardenPickupX, "gardenPickupY" to ::gardenPickupY, "gardenHeadingDeg" to ::gardenHeadingDeg,
            "loadingApproachX" to ::loadingApproachX, "loadingApproachY" to ::loadingApproachY,
            "loadingPickupX" to ::loadingPickupX, "loadingPickupY" to ::loadingPickupY,
            "loadingHeadingDeg" to ::loadingHeadingDeg,
            "spillFirstApproachX" to ::spillFirstApproachX, "spillFirstApproachY" to ::spillFirstApproachY,
            "spillFirstPickupX" to ::spillFirstPickupX, "spillFirstPickupY" to ::spillFirstPickupY,
            "spillFirstHeadingDeg" to ::spillFirstHeadingDeg,
            "spillSecondApproachX" to ::spillSecondApproachX, "spillSecondApproachY" to ::spillSecondApproachY,
            "spillSecondPickupX" to ::spillSecondPickupX, "spillSecondPickupY" to ::spillSecondPickupY,
            "spillSecondHeadingDeg" to ::spillSecondHeadingDeg,
            "parkX" to ::parkX, "parkY" to ::parkY, "parkHeadingDeg" to ::parkHeadingDeg,
            "hubAudX" to ::hubAudX, "hubAudY" to ::hubAudY, "hubFarX" to ::hubFarX, "hubFarY" to ::hubFarY,
        ).forEach { (name, prop) -> Tunables.register("auto.$name", prop) }
    }
}

/** Auto step timing, path-end gates and safety margins. Keys `autoTiming.<name>`. */
@Configurable
object AutoTiming {
    // Per-step deadlines live in auto/builder StepTimes (one source for the runner and the builder
    // budget); their keys stay `autoTiming.<name>` and are registered below.

    /** Seconds kept back at the end of AUTO so Park never runs past 30 s. */
    @JvmField var parkEndMarginSec = 0.3

    // Shots
    @JvmField var preloadShots = 4
    @JvmField var tipShots = 4
    /**
     * Shots the AUTO HiveTracker expects to TIP the starting CELL (3 NECTAR preloaded). Shots are
     * counted fired, not made, so this is the shots launched before the CELL is treated as tipping.
     * 4 (every preload) beats 3: TIP chance about 0.79 vs 0.53 at an 85 percent make rate, and
     * fewer later launches at a CELL the tracker wrongly believes is up (docs/AUTO.md).
     */
    @JvmField var firstTipShots = 4
    /** End a feed once the gate has been open this long with no shot: the robot is empty (s). */
    @JvmField var dryFeedSec = 0.8
    /** Feed only below this robot speed (in/s) and turn rate (deg/s). */
    @JvmField var shootMaxSpeedInPerSec = 3.0
    @JvmField var shootMaxTurnDegPerSec = 20.0
    /** Auto HiveTracker: a counted TIP with no vision flips the tracked CELL after this delay. */
    @JvmField var countFlipDelaySec = 0.8
    /**
     * Auto HiveTracker: vision still seeing the up CELL up this long after the last counted shot
     * means the TIP failed; the next shooting step re-targets the same CELL (s). Only sightings
     * after this time count, so a slow TIP is not denied.
     */
    @JvmField var tipSettleSec = 1.8
    /** Auto HiveTracker: a counted TIP waits for a watching vision at most this long past countFlipDelaySec (s). */
    @JvmField var visionLookMaxBlockSec = 3.0
    /** Slack on top of tipSettleSec + the tracker's vote window in [tipConfirmVisionMaxSec] (s). */
    @JvmField var tipConfirmVisionMarginSec = 0.3

    /**
     * ConfirmTip may wait past tipConfirmSec, up to this, while vision is watching our HIVE (s).
     * Derived, so it always outlasts a denial: votes count only after [tipSettleSec] and are
     * gathered over the tracker's vote window.
     */
    fun tipConfirmVisionMaxSec(config: HiveTracker.Config): Double =
        config.tipSettleSec + config.voteWindowSec + maxOf(0.1, tipConfirmVisionMarginSec)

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
            "leaveTimeoutSec" to StepTimes::leaveTimeoutSec, "shootDriveTimeoutSec" to StepTimes::shootDriveTimeoutSec,
            "shootFeedTimeoutSec" to StepTimes::shootFeedTimeoutSec, "collectTimeoutSec" to StepTimes::collectTimeoutSec,
            "parkTimeoutSec" to StepTimes::parkTimeoutSec, "parkEndMarginSec" to ::parkEndMarginSec,
            "shootMaxSpeedInPerSec" to ::shootMaxSpeedInPerSec, "shootMaxTurnDegPerSec" to ::shootMaxTurnDegPerSec,
            "tipConfirmSec" to StepTimes::tipConfirmSec, "countFlipDelaySec" to ::countFlipDelaySec,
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
        Tunables.register("autoTiming.firstTipShots", ::firstTipShots)
        Tunables.register("autoTiming.dryFeedSec", ::dryFeedSec)
        Tunables.register("autoTiming.tipSettleSec", ::tipSettleSec)
        Tunables.register("autoTiming.visionLookMaxBlockSec", ::visionLookMaxBlockSec)
        Tunables.register("autoTiming.tipConfirmVisionMarginSec", ::tipConfirmVisionMarginSec)
    }
}
