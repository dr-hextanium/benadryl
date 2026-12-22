/*
 * PEDRO VERSION: com.pedropathing:core:3.0.2 + revhub:3.0.2 (+ tuning:1.0.3 for AutoTune), Maven
 * Central, declared in TeamCode/build.gradle. Migrated from 2.1.2 per docs/PEDRO.md section 8.
 *
 * 3.0.2 rules this file and auto/PathFactory.kt follow (PEDRO.md 8.3):
 * - Never the 3-arg Path.linear(a, b, endT) or Interpolator.piecewise(): PiecewiseInterpolator
 *   NPEs at t slightly above 1 (#207, fixed only on main).
 * - Never ManualDrive.headingLock (#199). Drive has its own heading lock.
 *
 * Everything that touches a Pedro config class lives in this file and Tuning.kt.
 */
package org.firstinspires.ftc.teamcode.pedroPathing

import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.algorithm.Foresight
import com.pedropathing.algorithm.ForesightConfig
import com.pedropathing.config.ConfigVar
import com.pedropathing.controllers.Controller
import com.pedropathing.follower.Follower
import com.pedropathing.math.Matrix
import com.pedropathing.math.Vector2D
import com.pedropathing.revhub.drivetrains.Mecanum
import com.pedropathing.revhub.drivetrains.MecanumConfig
import com.pedropathing.revhub.localizers.PinpointConfig
import com.pedropathing.revhub.localizers.PinpointLocalizer
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.teamcode.core.HardwareNames
import org.firstinspires.ftc.teamcode.core.Tunables
import java.util.OptionalDouble

/**
 * Pedro Pathing 3.0.2 configuration for Benadryl: mecanum drive, goBILDA Pinpoint, two swingarm pods,
 * Foresight follower.
 *
 * How values flow:
 * - Every number is a `@JvmField var` here, registered with [Tunables] as `pedro.<name>`, so a value
 *   a tuner saves to tuning.json wins over the Kotlin default at the next init. Panels can edit them.
 * - [createFollower] builds NEW MecanumConfig, PinpointConfig and ForesightConfig objects on every
 *   call. Per-path `maxPathSpeed.at(x)` modifiers mutate the ForesightConfig and only revert on the
 *   next segment or release, so a shared config could leak a speed cap into the next OpMode.
 * - Every ConfigVar is read once in [createFollower] ([requireComplete]), so a missing or invalid
 *   value fails at init (Drive.create turns that into an ABSENT drive), not at the first path.
 * - Drive motor directions come from [DriveMotorDirections] (`frontLeft.reversed` and so on),
 *   written by the Motor Direction Wizard and the Mecanum Tuner.
 *
 * FORESIGHT VALUES ARE PLACEHOLDERS (docs example robot) until AutoTune's Foresight procedure has
 * been run and saved ([foresightTuned]). Until then every auto path is capped at
 * [untunedMaxPathSpeed] of top speed.
 */
@Configurable
object Constants {

    // =============================================================== Foresight: model (AutoTune output)
    /**
     * Set true by the Foresight procedure when it saves. While false, the values below are the docs'
     * example robot and auto paths run at most [untunedMaxPathSpeed] of top speed.
     */
    @JvmField var foresightTuned = false

    /** Speed cap (fraction of max achievable velocity) for auto paths while [foresightTuned] is false. */
    @JvmField var untunedMaxPathSpeed = 0.5

    /**
     * Top speeds (in/s) forward and sideways, from the Foresight procedure's velocity steps.
     * PLACEHOLDER. Drive motors are goBILDA 6000 rpm bare motors, 28 CPR (owner, Dec 21), 14:1 belts
     * to 104 mm wheels: free speed about 92 in/s.
     */
    @JvmField var maxForwardVelocity = 72.73
    @JvmField var maxStrafeVelocity = 52.34

    /** Coasting deceleration magnitude (in/s^2), from the deceleration steps. PLACEHOLDER. */
    @JvmField var naturalForwardDeceleration = 85.01
    @JvmField var naturalStrafeDeceleration = 104.50

    /**
     * Body-frame braking distance model: d = linear * v + quadratic * v * |v|, per axis.
     * From the forward/strafe braking steps. PLACEHOLDER.
     */
    @JvmField var forwardBrakeLinear = 0.10606
    @JvmField var forwardBrakeQuadratic = 0.0014664
    @JvmField var strafeBrakeLinear = 0.08719
    @JvmField var strafeBrakeQuadratic = 0.0013837

    /** Heading braking model: d = linear * w + quadratic * w * |w| (rad). PLACEHOLDER. */
    @JvmField var headingBrakeLinear = 0.05642
    @JvmField var headingBrakeQuadratic = 0.006383

    // =============================================================== Foresight: controllers
    /**
     * Heading feedback kP (power per rad of projected heading error). Heading tuner step. PLACEHOLDER.
     * Key `pedro.foresightHeadingP`, not 2.x's `pedro.headingP` (a heading PIDF P with another
     * meaning), so an old tuning.json value is never loaded into Foresight.
     */
    @JvmField var foresightHeadingP = 5.2587

    /** Static heading kick in the turn direction. Keep at or near 0, or the robot creeps at the target. */
    @JvmField var headingStaticFF = 0.0

    /**
     * Translational kP per axis: "primary" applies above [translationalSwitchIn] of cross-track
     * error, "secondary" below it. Translational steps. PLACEHOLDER.
     */
    @JvmField var forwardTranslationalPrimaryP = 0.3
    @JvmField var forwardTranslationalSecondaryP = 0.1
    @JvmField var strafeTranslationalPrimaryP = 0.3
    @JvmField var strafeTranslationalSecondaryP = 0.1
    @JvmField var translationalSwitchIn = 2.5

    /** Velocity feedforward kV for coasting and braking. Foresight procedure. PLACEHOLDER. */
    @JvmField var coastKV = 0.010978
    @JvmField var brakeKV = 0.008732

    // =============================================================== Foresight: behavior
    /**
     * Largest power Foresight applies against the current motion (Pedro default 0.2). This also caps
     * how hard a HOLD resists a push (PEDRO.md 8.2 item 4). Higher stops harder and heats the hub.
     */
    @JvmField var maxBrakingPower = 0.2

    /** 1 = brake for the exact end. Below 1 undershoots (safer), above 1 overshoots. */
    @JvmField var brakeAggression = 1.0

    /** How much heading correction is prioritized over drive (0..1). Pedro default 0.5. */
    @JvmField var headingDriveRatio = 0.5

    /** Above these errors correction is prioritized over drive (in, deg). Pedro defaults. */
    @JvmField var translationalDeviationToleranceIn = 2.5
    @JvmField var headingDeviationToleranceDeg = 11.25

    /** true: segments of one chain hand momentum on instead of stopping at each join. */
    @JvmField var pathSkip = true

    /**
     * Hold-point multipliers. In 3.x they apply only to hold(pose, true): the automatic end-of-path
     * hold is full strength. Kept at the raised 2.x values for explicit scaled holds.
     */
    @JvmField var holdPointTranslationalScaling = 0.6
    @JvmField var holdPointHeadingScaling = 0.5

    /** true: a finished path holds its end pose (Follower.holdEnd). */
    @JvmField var automaticHoldEnd = true

    // =============================================================== Path end constraints
    // A path is at its end once closest-t >= tValueConstraint. isBusy() then clears on the timeout OR
    // (velocity AND translational AND heading) under their limits. Gate actions on measured pose and
    // velocity (AutoCommands DriveTo), not on isBusy() alone.

    /** Closest-t at which a path counts as at its end (3.x stores 1 - this as parametricTConstraint). */
    @JvmField var tValueConstraint = 0.97

    /** HYPER-OPT (PEDRO.md 4.2b): Pedro's 0.1 in/s is almost never met. */
    @JvmField var velocityConstraint = 2.0
    @JvmField var translationalConstraint = 0.5

    /** HYPER-OPT (PEDRO.md 4.2b): rad, about 1.7 deg. Pedro default 0.007. */
    @JvmField var headingConstraint = 0.03

    /** Maximum dwell (ms) after the end hold starts. Pedro default 100. */
    @JvmField var timeoutConstraintMs = 100.0

    // =============================================================== Mecanum drivetrain
    /**
     * A wheel power is re-sent only if it changed by at least this (CachedMotor).
     * HYPER-OPT (PEDRO.md 4.12): Pedro's 0.01 quantizes small hold powers coarsely. If the loop goes
     * over budget, check LoopBenchmark and return to 0.01.
     */
    @JvmField var motorCachingThreshold = 0.005

    /** BRAKE zero-power mode in manual (teleop) driving. Autos run FLOAT and brake with active power. */
    @JvmField var useBrakeModeInTeleOp = true

    // =============================================================== Pinpoint localizer
    /**
     * Y offset of the FORWARD (X) pod from the turning center, inches, left positive.
     * CAD: 2.52 in left (docs/CAD.md Localization). 3.x PinpointConfig.xPodOffset.
     */
    @JvmField var forwardPodY = 2.52

    /**
     * X offset of the STRAFE (Y) pod from the turning center, inches, forward positive.
     * CAD: 5.69 in behind (docs/CAD.md Localization). 3.x PinpointConfig.yPodOffset.
     */
    @JvmField var strafePodX = -5.69

    /**
     * TODO(robot): Pinpoint procedure or Odometry Test. Push forward and x must increase. Push left
     * and y must increase. Both unverified on the real robot. 3.x issue #185 was a tuner bug that
     * reversed the strafe pod; re-check both after porting.
     */
    @JvmField var forwardEncoderReversed = false
    @JvmField var strafeEncoderReversed = false

    /**
     * Ticks per mm override. 0 means the goBILDA swingarm pod constant (13.26291 ticks/mm). Set it
     * only if a 96 in tape-measure push reads off by a ratio: new = old * reported / actual.
     */
    @JvmField var customEncoderResolutionTicksPerMm = 0.0

    /**
     * HYPER-OPT (docs/LOOP_TIME.md 6): narrow the Pinpoint I2C bulk read to the six registers
     * PinpointLocalizer.update() uses. Tuning skips this (the pod tuners read raw encoders).
     * Firmware v1/v2 throws on setBulkReadScope; that is caught and the full read stays.
     */
    @JvmField var narrowPinpointBulkRead = true

    init {
        listOf(
            "maxForwardVelocity" to ::maxForwardVelocity, "maxStrafeVelocity" to ::maxStrafeVelocity,
            "naturalForwardDeceleration" to ::naturalForwardDeceleration,
            "naturalStrafeDeceleration" to ::naturalStrafeDeceleration,
            "forwardBrakeLinear" to ::forwardBrakeLinear, "forwardBrakeQuadratic" to ::forwardBrakeQuadratic,
            "strafeBrakeLinear" to ::strafeBrakeLinear, "strafeBrakeQuadratic" to ::strafeBrakeQuadratic,
            "headingBrakeLinear" to ::headingBrakeLinear, "headingBrakeQuadratic" to ::headingBrakeQuadratic,
            "foresightHeadingP" to ::foresightHeadingP, "headingStaticFF" to ::headingStaticFF,
            "forwardTranslationalPrimaryP" to ::forwardTranslationalPrimaryP,
            "forwardTranslationalSecondaryP" to ::forwardTranslationalSecondaryP,
            "strafeTranslationalPrimaryP" to ::strafeTranslationalPrimaryP,
            "strafeTranslationalSecondaryP" to ::strafeTranslationalSecondaryP,
            "translationalSwitchIn" to ::translationalSwitchIn,
            "coastKV" to ::coastKV, "brakeKV" to ::brakeKV,
            "untunedMaxPathSpeed" to ::untunedMaxPathSpeed,
            "maxBrakingPower" to ::maxBrakingPower, "brakeAggression" to ::brakeAggression,
            "headingDriveRatio" to ::headingDriveRatio,
            "translationalDeviationToleranceIn" to ::translationalDeviationToleranceIn,
            "headingDeviationToleranceDeg" to ::headingDeviationToleranceDeg,
            "holdPointTranslationalScaling" to ::holdPointTranslationalScaling,
            "holdPointHeadingScaling" to ::holdPointHeadingScaling,
            "tValueConstraint" to ::tValueConstraint, "velocityConstraint" to ::velocityConstraint,
            "translationalConstraint" to ::translationalConstraint, "headingConstraint" to ::headingConstraint,
            "timeoutConstraintMs" to ::timeoutConstraintMs,
            "motorCachingThreshold" to ::motorCachingThreshold,
            "forwardPodY" to ::forwardPodY, "strafePodX" to ::strafePodX,
            "customEncoderResolutionTicksPerMm" to ::customEncoderResolutionTicksPerMm,
        ).forEach { (name, prop) -> Tunables.register("pedro.$name", prop) }
        listOf(
            "foresightTuned" to ::foresightTuned, "pathSkip" to ::pathSkip,
            "automaticHoldEnd" to ::automaticHoldEnd, "useBrakeModeInTeleOp" to ::useBrakeModeInTeleOp,
            "forwardEncoderReversed" to ::forwardEncoderReversed, "strafeEncoderReversed" to ::strafeEncoderReversed,
            "narrowPinpointBulkRead" to ::narrowPinpointBulkRead,
        ).forEach { (name, prop) -> Tunables.register("pedro.$name", prop) }
    }

    /**
     * Competition entry point. Call after Tunables.load() (OpModeBase does this). Blocks about 500 ms
     * (Pinpoint reset sleep in PinpointLocalizer).
     *
     * The localizer is wrapped in [LatchedLocalizer], so core/Robot can read the pose, let the
     * subsystems validate it, and only then let the follower drive on it.
     */
    @JvmStatic
    fun createFollower(hardwareMap: HardwareMap): Follower = createFollower(hardwareMap, forTuning = false)

    /** @param forTuning keeps the full Pinpoint bulk read, because the pod tuners read raw encoders. */
    @JvmStatic
    fun createFollower(hardwareMap: HardwareMap, forTuning: Boolean): Follower {
        val foresight = foresightConfig()
        requireComplete(foresight)
        val drivetrain = Mecanum(hardwareMap, mecanumConfig())
        val localizer = LatchedLocalizer(PinpointLocalizer(hardwareMap, pinpointConfig(zeroPodOffsets = false)))
        val follower = Follower(localizer, drivetrain, Foresight(foresight))
        follower.holdEnd.set(automaticHoldEnd)
        if (narrowPinpointBulkRead && !forTuning) narrowPinpointRead(hardwareMap)
        return follower
    }

    /** Speed cap (fraction of top speed) for an auto path that asked for [requested]. */
    @JvmStatic
    fun pathSpeed(requested: Double): Double =
        if (foresightTuned) requested else minOf(requested, untunedMaxPathSpeed)

    // ------------------------------------------------------------------ config builders

    @JvmStatic
    fun mecanumConfig(): MecanumConfig = MecanumConfig { c ->
        c.frontLeftName.set(HardwareNames.Drive.FRONT_LEFT)
        c.backLeftName.set(HardwareNames.Drive.BACK_LEFT)
        c.frontRightName.set(HardwareNames.Drive.FRONT_RIGHT)
        c.backRightName.set(HardwareNames.Drive.BACK_RIGHT)
        c.frontLeftDirection.set(driveMotorDirection(HardwareNames.Drive.FRONT_LEFT))
        c.backLeftDirection.set(driveMotorDirection(HardwareNames.Drive.BACK_LEFT))
        c.frontRightDirection.set(driveMotorDirection(HardwareNames.Drive.FRONT_RIGHT))
        c.backRightDirection.set(driveMotorDirection(HardwareNames.Drive.BACK_RIGHT))
        c.manualBrakeMode.set(useBrakeModeInTeleOp)
        c.powerThreshold.set(motorCachingThreshold)
    }

    /** @param zeroPodOffsets both offsets 0, for the pod-offset procedure. */
    @JvmStatic
    fun pinpointConfig(zeroPodOffsets: Boolean): PinpointConfig = PinpointConfig { c ->
        c.name.set(HardwareNames.Odometry.PINPOINT)
        // Same convention as 2.x: setOffsets(forwardPodY, strafePodX) (PEDRO.md 8.3).
        c.xPodOffset.set(if (zeroPodOffsets) 0.0 else forwardPodY)
        c.yPodOffset.set(if (zeroPodOffsets) 0.0 else strafePodX)
        c.offsetUnits.set(DistanceUnit.INCH)
        c.globalDistanceUnit.set(DistanceUnit.INCH)
        c.xPodDirection.set(encoderDirection(forwardEncoderReversed))
        c.yPodDirection.set(encoderDirection(strafeEncoderReversed))
        // 3.x defaults to the 4-bar pod; Benadryl has swingarm pods.
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD)
        if (customEncoderResolutionTicksPerMm > 0.0) {
            c.encoderResolutionUnit.set(DistanceUnit.MM)
            c.ticksPerUnit.set(OptionalDouble.of(customEncoderResolutionTicksPerMm))
        }
        // 2.1.2 called resetPosAndIMU at construction; keep that. The start pose is set right after.
        c.resetMode.set(PinpointLocalizer.ResetMode.RESET_AND_RECALIBRATE_IMU)
    }

    @JvmStatic
    fun foresightConfig(): ForesightConfig = ForesightConfig { c -> applyTo(c) }

    /**
     * Writes every var into [c]. Allocates controllers, so tuning OpModes only (live Panels edits).
     * maxPathSpeed is left alone: it belongs to per-path modifiers.
     */
    @JvmStatic
    fun applyTo(c: ForesightConfig) {
        c.headingFeedback.set(Controller.proportional(foresightHeadingP))
        c.headingStaticFF.set(Controller.staticFeedforward(headingStaticFF))
        c.forwardTranslational.set(
            Controller.piecewise(Controller.proportional(forwardTranslationalSecondaryP))
                .put(translationalSwitchIn, Controller.proportional(forwardTranslationalPrimaryP)),
        )
        c.strafeTranslational.set(
            Controller.piecewise(Controller.proportional(strafeTranslationalSecondaryP))
                .put(translationalSwitchIn, Controller.proportional(strafeTranslationalPrimaryP)),
        )
        c.coast.set(Controller.proportionalFeedforward(coastKV))
        c.brake.set(Controller.proportionalFeedforward(brakeKV))
        c.linearBrakeCoefficients.set(Matrix.diag(forwardBrakeLinear, strafeBrakeLinear))
        c.quadraticBrakeCoefficients.set(Matrix.diag(forwardBrakeQuadratic, strafeBrakeQuadratic))
        c.headingBrakeCoefficients.set(Vector2D.cartesian(headingBrakeLinear, headingBrakeQuadratic))
        c.maxAchievableForwardVelocity.set(maxForwardVelocity)
        c.maxAchievableStrafeVelocity.set(maxStrafeVelocity)
        c.naturalForwardDeceleration.set(naturalForwardDeceleration)
        c.naturalStrafeDeceleration.set(naturalStrafeDeceleration)
        c.maxBrakingPower.set(maxBrakingPower)
        c.brakeAggression.set(brakeAggression)
        c.headingDriveRatio.set(headingDriveRatio)
        c.translationalDeviationTolerance.set(translationalDeviationToleranceIn)
        c.headingDeviationTolerance.set(Math.toRadians(headingDeviationToleranceDeg))
        c.pathSkip.set(pathSkip)
        c.holdPointTranslationalScaling.set(holdPointTranslationalScaling)
        c.holdPointHeadingScaling.set(holdPointHeadingScaling)
        c.parametricTConstraint.set(1.0 - tValueConstraint)
        c.velocityConstraint.set(velocityConstraint)
        c.translationalConstraint.set(translationalConstraint)
        c.headingConstraint.set(headingConstraint)
        c.timeoutConstraint.set(timeoutConstraintMs)
    }

    /**
     * Reads every ConfigVar field of [config] once. ConfigVar.set() does not validate; get() does,
     * and throws on a missing required value. Init is the place to find out.
     */
    @JvmStatic
    fun requireComplete(config: Any) {
        for (field in config.javaClass.fields) {
            if (ConfigVar::class.java.isAssignableFrom(field.type)) {
                (field.get(config) as ConfigVar<*>).get()
            }
        }
    }

    private fun narrowPinpointRead(hardwareMap: HardwareMap) {
        try {
            hardwareMap.get(GoBildaPinpointDriver::class.java, HardwareNames.Odometry.PINPOINT).setBulkReadScope(
                GoBildaPinpointDriver.Register.X_POSITION,
                GoBildaPinpointDriver.Register.Y_POSITION,
                GoBildaPinpointDriver.Register.H_ORIENTATION,
                GoBildaPinpointDriver.Register.X_VELOCITY,
                GoBildaPinpointDriver.Register.Y_VELOCITY,
                GoBildaPinpointDriver.Register.H_VELOCITY,
            )
        } catch (e: RuntimeException) {
            // Old firmware or a missing device: keep the full bulk read.
        }
    }

    /**
     * Drive motor direction exactly as handed to Pedro, for code that drives the wheels without
     * the follower (subsystem.DirectMecanum, SafeLeavePark). Unknown names get FORWARD.
     */
    fun driveMotorDirection(motorName: String): DcMotorSimple.Direction {
        val reversed = when (motorName) {
            HardwareNames.Drive.FRONT_LEFT -> DriveMotorDirections.frontLeftReversed
            HardwareNames.Drive.FRONT_RIGHT -> DriveMotorDirections.frontRightReversed
            HardwareNames.Drive.BACK_LEFT -> DriveMotorDirections.backLeftReversed
            HardwareNames.Drive.BACK_RIGHT -> DriveMotorDirections.backRightReversed
            else -> false
        }
        return if (reversed) DcMotorSimple.Direction.REVERSE else DcMotorSimple.Direction.FORWARD
    }

    private fun encoderDirection(reversed: Boolean): GoBildaPinpointDriver.EncoderDirection =
        if (reversed) GoBildaPinpointDriver.EncoderDirection.REVERSED else GoBildaPinpointDriver.EncoderDirection.FORWARD
}

/**
 * Drive motor directions, keys `<motor config name>.reversed`, written by the Motor Direction
 * Wizard and the Mecanum Tuner. Left side reversed by default.
 */
@Configurable
object DriveMotorDirections {
    @JvmField var frontLeftReversed = true
    @JvmField var backLeftReversed = true
    @JvmField var frontRightReversed = false
    @JvmField var backRightReversed = false

    init {
        Tunables.register("${HardwareNames.Drive.FRONT_LEFT}.reversed", ::frontLeftReversed)
        Tunables.register("${HardwareNames.Drive.BACK_LEFT}.reversed", ::backLeftReversed)
        Tunables.register("${HardwareNames.Drive.FRONT_RIGHT}.reversed", ::frontRightReversed)
        Tunables.register("${HardwareNames.Drive.BACK_RIGHT}.reversed", ::backRightReversed)
    }
}
