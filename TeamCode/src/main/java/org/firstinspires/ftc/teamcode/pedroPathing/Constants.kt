/*
 * PEDRO VERSION: com.pedropathing:ftc:2.1.2 + com.pedropathing:telemetry:1.0.0 (Maven Central),
 * declared in TeamCode/build.gradle.
 *
 * Why 2.1.2 and not 3.0.2:
 * - 2.1.2 is the last 2.x release. The team's jimmy-2 robot runs it in competition.
 * - Every GoBildaPinpointDriver call inside Pedro's PinpointLocalizer was checked at the bytecode
 *   level against FTC SDK Hardware 12.0.0, and all of them resolve. 2.1.2 is SDK 12 compatible.
 * - 3.x is a full rewrite: Foresight instead of predictive braking, ForesightConfig, MecanumConfig,
 *   and PinpointConfig. FollowerConstants, MecanumConstants, PinpointConstants and
 *   PathConstraints do not exist there. The 3.x Quickstart's Constants.create() is a stub that
 *   returns null, and about 20 3.x issues are open (docs/PEDRO.md sections 5.2 and 7).
 *
 * Everything that touches a Pedro constant class lives in this file and Tuning.kt, so a
 * version switch rewrites only these two files.
 */
package org.firstinspires.ftc.teamcode.pedroPathing

import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.follower.Follower
import com.pedropathing.follower.FollowerConstants
import com.pedropathing.ftc.FollowerBuilder
import com.pedropathing.ftc.drivetrains.MecanumConstants
import com.pedropathing.ftc.localization.constants.PinpointConstants
import com.pedropathing.geometry.Pose
import com.pedropathing.math.Vector
import com.pedropathing.paths.PathConstraints
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.teamcode.core.HardwareNames
import org.firstinspires.ftc.teamcode.core.Tunables

/**
 * Pedro Pathing 2.1.2 configuration for Benadryl: mecanum drive with a goBILDA Pinpoint and two
 * swingarm pods.
 *
 * How values flow:
 * - Every number is a `@JvmField var` here. Panels can edit it live in tuning OpModes, and it is
 *   registered with [Tunables] as `pedro.<name>`, so a value a tuner saves to tuning.json wins
 *   over the Kotlin default at the next init.
 * - [createFollower] builds new Pedro constant objects from these vars on every call. Nothing
 *   Pedro-owned is shared between OpModes. This also avoids the 2.1.2 leak where
 *   `setGlobalDeceleration(x)` and `setBrakingStart` mutate the static default PathConstraints
 *   (PEDRO.md 5.3.3).
 * - Drive motor directions come from the MotorDirectionWizard keys (`fl.reversed` and so on). They
 *   are read with [Tunables.stored], not registered, so a Drive subsystem can register the same
 *   key without either side clobbering the other.
 *
 * The control algorithm is PREDICTIVE BRAKING (PEDRO.md 2.1). While it is on, these are inert:
 * drive PIDF, translational PIDF, the drive Kalman filter, brakingStrength, brakingStart, the
 * zero power accelerations, xVelocity and yVelocity (unless [useMeasuredWheelVector]), and
 * PredictiveBrakingCoefficients.maximumBrakingPower, which 2.1.2 never reads. Those values are
 * kept here only so that switching [usePredictiveBraking] off gives a working PIDF follower.
 */
@Configurable
object Constants {

    // =============================================================== Robot
    /**
     * Robot mass in KILOGRAMS. Pedro uses it only for centripetal correction, which is 0 under
     * predictive braking, so the value has no effect right now. CAD has no usable mass (materials
     * unset). Weigh the finished robot on a bathroom scale and enter it.
     * PLACEHOLDER: 13.0 kg is a typical full FTC robot.
     */
    @JvmField var massKg = 13.0

    // =============================================================== Algorithm choice
    /**
     * true: predictive braking (the recommended 2.1.x algorithm, PEDRO.md 3). false: the classic
     * PIDF follower (drive and translational PIDF plus zero power acceleration, PEDRO.md 3.1).
     */
    @JvmField var usePredictiveBraking = true

    // =============================================================== Predictive braking
    // Output power = kP * (remainingDistance - brakingDistance(v)), where
    // brakingDistance(v) = kQuadratic * v * |v| + kLinear * v (PredictiveBrakingController.java:41-51).
    // kP is the only translational gain. It sets both how hard the robot approaches the end and
    // how stiffly it holds there.

    /**
     * Approach and hold gain. Tune with Tests > Line: raise it until the robot jitters at the stop,
     * then back off. Typical range 0.05 to 0.3. A lower kP with a higher kQuadratic brakes earlier
     * and more smoothly.
     */
    @JvmField var brakingKP = 0.1

    /** Velocity-proportional braking distance (in per in/s). Comes from the Predictive Braking Tuner. PLACEHOLDER. */
    @JvmField var brakingKLinear = 0.05

    /** v^2 braking distance (in per (in/s)^2). Comes from the Predictive Braking Tuner. PLACEHOLDER. */
    @JvmField var brakingKQuadratic = 0.0017

    // =============================================================== Heading PIDF (live in both algorithms)
    // Error is in radians and output is in power. Tune with Manual > Heading Tuner: push the robot,
    // raise P until it returns fast without oscillating, then add D for damping.
    // F is a stiction kick in the turn direction that is added at ANY nonzero error
    // (VectorCalculator.java:243). Keep it at or below 0.02, or the robot creeps at the target.
    // Docs reference values are (1.5, 0, 0.1, 0).
    @JvmField var headingP = 1.0
    @JvmField var headingI = 0.0
    @JvmField var headingD = 0.05
    @JvmField var headingF = 0.01

    /**
     * Secondary heading PIDF, used when |heading error| < [headingPIDFSwitch]. Off by default.
     * jimmy-2's secondary P sat 50x below its primary (0.02 vs 1.0). That gives a hard power drop
     * at 9 deg and an F-only creep at the target (PEDRO.md 4.1). If you enable it, tune it with the
     * Heading Tuner and keep its P near the primary's, not orders of magnitude lower.
     */
    @JvmField var useSecondaryHeadingPIDF = false
    @JvmField var secondaryHeadingP = 0.8
    @JvmField var secondaryHeadingI = 0.0
    @JvmField var secondaryHeadingD = 0.05
    @JvmField var secondaryHeadingF = 0.01

    /** Heading error (rad) below which the secondary heading PIDF takes over. Default pi/20 (9 deg). */
    @JvmField var headingPIDFSwitch = Math.PI / 20

    // =============================================================== PIDF mode only (inert under predictive braking)
    /** Translational PIDF on cross-track error. Manual > Translational Tuner. Pedro defaults. */
    @JvmField var translationalP = 0.1
    @JvmField var translationalI = 0.0
    @JvmField var translationalD = 0.0
    @JvmField var translationalF = 0.015

    /** Drive filtered PIDF (P, I, D, T = filter time constant, F). Manual > Drive Tuner. Pedro defaults. */
    @JvmField var driveP = 0.025
    @JvmField var driveI = 0.0
    @JvmField var driveD = 0.00001
    @JvmField var driveT = 0.6
    @JvmField var driveF = 0.01

    /**
     * Coasting deceleration in in/s^2 (negative). Comes from the Automatic > Zero Power Acceleration
     * tuners. Average several runs at full battery. Pedro defaults, PLACEHOLDER.
     */
    @JvmField var forwardZeroPowerAcceleration = -41.278
    @JvmField var lateralZeroPowerAcceleration = -59.7819

    /**
     * Centripetal correction = scaling * mass * v^2 * curvature. Keep it 0 for predictive braking
     * (docs2 predictive/configuration.mdx step 3). In PIDF mode, start at 0.0005 and use the
     * Centripetal Tuner: if the robot corrects toward the inside of the curve, lower it. If it
     * drifts outward, raise it.
     */
    @JvmField var centripetalScaling = 0.0

    // =============================================================== Hold, turn, stuck
    /**
     * Multipliers on correction while holding the end point (Pedro defaults 0.45 and 0.35).
     * HYPER-OPT (PEDRO.md 4.3): the default hold is a weakened controller, and shots are fired from
     * a held pose. These are raised for a stiffer hold. If the robot jitters or the motors heat
     * while holding, lower them back toward the defaults.
     */
    @JvmField var holdPointTranslationalScaling = 0.6
    @JvmField var holdPointHeadingScaling = 0.5

    /** true: followPath(path) holds the end pose by default (Follower.java:276-278). */
    @JvmField var automaticHoldEnd = true

    /** turn() and turnTo() count as done below this heading error (rad). */
    @JvmField var turnHeadingErrorThreshold = 0.01

    /**
     * Stuck detector: if speed stays below stuckVelocity (in/s) for stuckTimeoutMs while closest-t
     * is between the low and high t values, the path ends (Follower.java:528-541). Lower the timeout
     * per OpMode for deliberate wall or gate pushes (PEDRO.md 4.9). Pedro defaults.
     */
    @JvmField var stuckVelocity = 1.0
    @JvmField var stuckTValueLow = 0.1
    @JvmField var stuckTValueHigh = 0.8
    @JvmField var stuckTimeoutMs = 500.0

    // =============================================================== Path end constraints
    // A path finishes once closest-t >= tValue, and then EITHER timeoutMs has elapsed OR velocity,
    // translational and heading error are ALL under their limits (Follower.java:563-586).
    // These are built with the full 8-argument PathConstraints constructor. The 4-argument form
    // silently sets velocity 0.1, translational 0.1 and heading 0.007, which are almost never met,
    // so every path would end on the timeout (PEDRO.md 4.2 and 5.3.4).

    /**
     * Closest-t at which a path counts as at its end, and at which a chain advances. Lower values
     * let actions fire sooner. Use 0.95 to 0.97 for predictive braking. Below 0.9, braking gets cut
     * short (PEDRO.md 4.13).
     */
    @JvmField var tValueConstraint = 0.97

    // These looser velocity and heading limits let isBusy() go false while the robot is still
    // creeping. Gate shots on follower velocity and pose error, not on isBusy() alone (PEDRO.md 4.2).
    // Chain building (HYPER-OPT, PEDRO.md 4.1): chain segments that do not need a full stop. When a
    // chain's last segment is short, add the no-arg .setGlobalDeceleration() so braking starts on the
    // segment before it. Never use the 1-arg form, which mutates the shared static constraints.

    /**
     * End early when slower than this (in/s). HYPER-OPT (PEDRO.md 4.2b): Pedro's default is 0.1,
     * which is almost never met.
     */
    @JvmField var velocityConstraint = 2.0

    /** End early when cross-track error to the closest path point is under this (in). */
    @JvmField var translationalConstraint = 0.5

    /** End early when heading error is under this (rad, about 1.7 deg). HYPER-OPT (PEDRO.md 4.2b): the default is 0.007. */
    @JvmField var headingConstraint = 0.03

    /**
     * Maximum dwell (ms) after reaching tValue. The timer starts at the t crossing, while the robot
     * is still braking. Lowering this lets isBusy() go false while the robot is still moving
     * (PEDRO.md 4.2 caveat). Kept at Pedro's 100. Shorten it per path only when the next action
     * gates on velocity and pose error.
     */
    @JvmField var timeoutConstraintMs = 100.0

    /** PIDF mode only: multiplies zero power acceleration * 4 for the braking target. Inert under predictive braking. */
    @JvmField var brakingStrength = 1.0

    /** PIDF mode with 1-arg global deceleration only. Inert under predictive braking. */
    @JvmField var brakingStart = 1.0

    /** Newton iterations for the closest-point search on curves. 10 is plenty. Lower it only if CPU-bound. */
    @JvmField var bezierCurveSearchLimit = 10

    // =============================================================== Mecanum drivetrain
    /** Cap on every wheel power from the follower, 0..1. Lower it to slow the whole robot. Use follower.setMaxPower for one path. */
    @JvmField var maxPower = 1.0

    /**
     * Full-power cruise speeds (in/s) from the Automatic > Forward/Lateral Velocity tuners.
     * Placeholders are Pedro's defaults (81.34, 65.43). CAD free speed is about 92 in/s for 6000 rpm
     * motors at 14:1 on 104 mm wheels. In 2.1.2 these are read only by the PIDF drive path, and
     * the setters do not update the wheel mix (PEDRO.md 5.3.1). See [useMeasuredWheelVector].
     */
    @JvmField var xVelocity = 81.34187
    @JvmField var yVelocity = 65.43028

    /**
     * Opt-in fix for PEDRO.md 5.3.1: rebuild the mecanum frontLeftVector from the measured
     * [xVelocity]/[yVelocity] ratio, using the same expression as MecanumConstants.java:16-22.
     * Off by default, because Pedro marks that vector "should not be changed" and the effect is a few
     * percent. Turn it on only if a diagonal path shows steady cross-track error, and keep it on only
     * if that error shrinks.
     */
    @JvmField var useMeasuredWheelVector = false

    /**
     * A wheel power is re-sent only if it changed by more than this (Mecanum.java:226-230).
     * HYPER-OPT (PEDRO.md 4.12): Pedro's 0.01 quantizes the small hold-at-end powers coarsely, so
     * it is lowered to 0.005. That costs more hub writes per loop. If the loop goes over budget,
     * check LoopBenchmark and return to 0.01.
     */
    @JvmField var motorCachingThreshold = 0.005

    /** Brake mode for startTeleopDrive() only. Autos run in FLOAT and brake with active power. */
    @JvmField var useBrakeModeInTeleOp = true

    /**
     * Battery sag compensation: powers *= (V0 - V0*k) / (V - V0^2*k/V) (Mecanum.java:177-182). It
     * adds one hub voltage read per loop. If you turn it on, run the Predictive Braking Tuner again
     * with it on, because the braking fit depends on voltage (PEDRO.md 4.6). Off until measured.
     */
    @JvmField var useVoltageCompensation = false
    @JvmField var nominalVoltage = 12.0
    @JvmField var staticFrictionCoefficient = 0.1

    // Directions read from MotorDirectionWizard keys; these are the fallbacks when no key is saved.
    // Pedro expects positive power to drive each wheel forward.
    private const val DEFAULT_LEFT_REVERSED = true
    private const val DEFAULT_RIGHT_REVERSED = false

    // =============================================================== Pinpoint localizer
    /**
     * Y offset of the FORWARD (parallel) pod from the turning center, inches, left positive.
     * CAD: 2.52 in left (docs/CAD.md Localization). Check it with Localization > Offsets Tuner.
     */
    @JvmField var forwardPodY = 2.52

    /**
     * X offset of the STRAFE (perpendicular) pod from the turning center, inches, forward positive.
     * CAD: 5.69 in behind (docs/CAD.md Localization).
     */
    @JvmField var strafePodX = -5.69

    /**
     * TODO(robot): run Localization Test. Push forward and x must increase. Push left and y must
     * increase. If one does not, flip that flag. Both are unverified on the real robot.
     */
    @JvmField var forwardEncoderReversed = false
    @JvmField var strafeEncoderReversed = false

    /**
     * Ticks per mm override. 0 means use the goBILDA swingarm pod constant, 13.26291 ticks/mm
     * (SDK 12). Set it only if a 96 in tape-measure push reads off by a ratio:
     * new = old * reported / actual, with old = 13.26291 the first time (PEDRO.md 3 step 2c).
     */
    @JvmField var customEncoderResolutionTicksPerMm = 0.0

    /**
     * HYPER-OPT (docs/LOOP_TIME.md 6): narrow the Pinpoint I2C bulk read to the six registers
     * Pedro's PinpointLocalizer.update() uses: position x/y/h and velocity x/y/h. Tuning OpModes
     * skip this, because the multiplier tuners read the raw encoder registers. Firmware v1/v2
     * throws on setBulkReadScope. That is caught, and the full read stays in place.
     */
    @JvmField var narrowPinpointBulkRead = true

    // The Pinpoint's yawScalar is deliberately not exposed. Setting it overrides the factory IMU
    // calibration (docs2 pinpoint.mdx).

    init {
        Tunables.register("pedro.massKg", ::massKg)
        Tunables.register("pedro.usePredictiveBraking", ::usePredictiveBraking)
        Tunables.register("pedro.brakingKP", ::brakingKP)
        Tunables.register("pedro.brakingKLinear", ::brakingKLinear)
        Tunables.register("pedro.brakingKQuadratic", ::brakingKQuadratic)
        Tunables.register("pedro.headingP", ::headingP)
        Tunables.register("pedro.headingI", ::headingI)
        Tunables.register("pedro.headingD", ::headingD)
        Tunables.register("pedro.headingF", ::headingF)
        Tunables.register("pedro.useSecondaryHeadingPIDF", ::useSecondaryHeadingPIDF)
        Tunables.register("pedro.secondaryHeadingP", ::secondaryHeadingP)
        Tunables.register("pedro.secondaryHeadingI", ::secondaryHeadingI)
        Tunables.register("pedro.secondaryHeadingD", ::secondaryHeadingD)
        Tunables.register("pedro.secondaryHeadingF", ::secondaryHeadingF)
        Tunables.register("pedro.headingPIDFSwitch", ::headingPIDFSwitch)
        Tunables.register("pedro.translationalP", ::translationalP)
        Tunables.register("pedro.translationalI", ::translationalI)
        Tunables.register("pedro.translationalD", ::translationalD)
        Tunables.register("pedro.translationalF", ::translationalF)
        Tunables.register("pedro.driveP", ::driveP)
        Tunables.register("pedro.driveI", ::driveI)
        Tunables.register("pedro.driveD", ::driveD)
        Tunables.register("pedro.driveT", ::driveT)
        Tunables.register("pedro.driveF", ::driveF)
        Tunables.register("pedro.forwardZeroPowerAcceleration", ::forwardZeroPowerAcceleration)
        Tunables.register("pedro.lateralZeroPowerAcceleration", ::lateralZeroPowerAcceleration)
        Tunables.register("pedro.centripetalScaling", ::centripetalScaling)
        Tunables.register("pedro.holdPointTranslationalScaling", ::holdPointTranslationalScaling)
        Tunables.register("pedro.holdPointHeadingScaling", ::holdPointHeadingScaling)
        Tunables.register("pedro.automaticHoldEnd", ::automaticHoldEnd)
        Tunables.register("pedro.turnHeadingErrorThreshold", ::turnHeadingErrorThreshold)
        Tunables.register("pedro.stuckVelocity", ::stuckVelocity)
        Tunables.register("pedro.stuckTValueLow", ::stuckTValueLow)
        Tunables.register("pedro.stuckTValueHigh", ::stuckTValueHigh)
        Tunables.register("pedro.stuckTimeoutMs", ::stuckTimeoutMs)
        Tunables.register("pedro.tValueConstraint", ::tValueConstraint)
        Tunables.register("pedro.velocityConstraint", ::velocityConstraint)
        Tunables.register("pedro.translationalConstraint", ::translationalConstraint)
        Tunables.register("pedro.headingConstraint", ::headingConstraint)
        Tunables.register("pedro.timeoutConstraintMs", ::timeoutConstraintMs)
        Tunables.register("pedro.brakingStrength", ::brakingStrength)
        Tunables.register("pedro.brakingStart", ::brakingStart)
        Tunables.register("pedro.bezierCurveSearchLimit", ::bezierCurveSearchLimit)
        Tunables.register("pedro.maxPower", ::maxPower)
        Tunables.register("pedro.xVelocity", ::xVelocity)
        Tunables.register("pedro.yVelocity", ::yVelocity)
        Tunables.register("pedro.useMeasuredWheelVector", ::useMeasuredWheelVector)
        Tunables.register("pedro.motorCachingThreshold", ::motorCachingThreshold)
        Tunables.register("pedro.useBrakeModeInTeleOp", ::useBrakeModeInTeleOp)
        Tunables.register("pedro.useVoltageCompensation", ::useVoltageCompensation)
        Tunables.register("pedro.nominalVoltage", ::nominalVoltage)
        Tunables.register("pedro.staticFrictionCoefficient", ::staticFrictionCoefficient)
        Tunables.register("pedro.forwardPodY", ::forwardPodY)
        Tunables.register("pedro.strafePodX", ::strafePodX)
        Tunables.register("pedro.forwardEncoderReversed", ::forwardEncoderReversed)
        Tunables.register("pedro.strafeEncoderReversed", ::strafeEncoderReversed)
        Tunables.register("pedro.customEncoderResolutionTicksPerMm", ::customEncoderResolutionTicksPerMm)
        Tunables.register("pedro.narrowPinpointBulkRead", ::narrowPinpointBulkRead)
    }

    /** Competition entry point. Call after Tunables.load() (OpModeBase does this). Blocks ~300 ms (Pinpoint reset). */
    @JvmStatic
    fun createFollower(hardwareMap: HardwareMap): Follower = createFollower(hardwareMap, forTuning = false)

    /**
     * @param forTuning keeps the full Pinpoint bulk read, because the tuners read the raw encoders.
     * @param zeroPodOffsets builds the localizer with both pod offsets at 0, for the Offsets Tuner.
     */
    @JvmStatic
    fun createFollower(hardwareMap: HardwareMap, forTuning: Boolean, zeroPodOffsets: Boolean = false): Follower {
        val follower = FollowerBuilder(followerConstants(), hardwareMap)
            // Required. It also installs these as the static default constraints for pathBuilder().
            .pathConstraints(pathConstraints())
            .mecanumDrivetrain(mecanumConstants())
            .pinpointLocalizer(pinpointConstants(zeroPodOffsets))
            .build()
        if (narrowPinpointBulkRead && !forTuning) narrowPinpointRead(hardwareMap)
        return follower
    }

    /**
     * Copies the current vars into an existing FollowerConstants without allocating. Pedro re-reads
     * its constants on every update() (Follower.java:488, VectorCalculator.java:110), so tuning
     * OpModes call this each loop to make Panels edits take effect live.
     */
    @JvmStatic
    fun applyTo(c: FollowerConstants) {
        c.usePredictiveBraking = usePredictiveBraking
        // setCoefficients keeps the 2.1.2 default maximumBrakingPower, which is never read (PEDRO.md 5.3.2).
        c.predictiveBrakingCoefficients.setCoefficients(
            brakingKP, brakingKLinear, brakingKQuadratic, c.predictiveBrakingCoefficients.maximumBrakingPower,
        )
        c.coefficientsHeadingPIDF.setCoefficients(headingP, headingI, headingD, headingF)
        c.useSecondaryHeadingPIDF = useSecondaryHeadingPIDF
        c.coefficientsSecondaryHeadingPIDF.setCoefficients(
            secondaryHeadingP, secondaryHeadingI, secondaryHeadingD, secondaryHeadingF,
        )
        c.headingPIDFSwitch = headingPIDFSwitch
        c.coefficientsTranslationalPIDF.setCoefficients(translationalP, translationalI, translationalD, translationalF)
        c.coefficientsDrivePIDF.setCoefficients(driveP, driveI, driveD, driveT, driveF)
        // Secondary translational and drive PIDFs stay off. They are PIDF-mode only, and tuning
        // them is not worth it with predictive braking as the main algorithm.
        c.useSecondaryTranslationalPIDF = false
        c.useSecondaryDrivePIDF = false
        c.forwardZeroPowerAcceleration = forwardZeroPowerAcceleration
        c.lateralZeroPowerAcceleration = lateralZeroPowerAcceleration
        c.centripetalScaling = centripetalScaling
        c.mass = massKg
        c.holdPointTranslationalScaling = holdPointTranslationalScaling
        c.holdPointHeadingScaling = holdPointHeadingScaling
        c.automaticHoldEnd = automaticHoldEnd
        c.turnHeadingErrorThreshold = turnHeadingErrorThreshold
        c.BEZIER_CURVE_SEARCH_LIMIT = bezierCurveSearchLimit
        c.stuckVelocity = stuckVelocity
        c.stuckTValueLow = stuckTValueLow
        c.stuckTValueHigh = stuckTValueHigh
        c.stuckTimeout = stuckTimeoutMs
    }

    private fun followerConstants(): FollowerConstants = FollowerConstants().also { applyTo(it) }

    private fun pathConstraints(): PathConstraints = PathConstraints(
        tValueConstraint,
        velocityConstraint,
        translationalConstraint,
        headingConstraint,
        timeoutConstraintMs,
        brakingStrength,
        bezierCurveSearchLimit,
        brakingStart,
    )

    private fun mecanumConstants(): MecanumConstants {
        val drive = MecanumConstants()
            .maxPower(maxPower)
            .xVelocity(xVelocity)
            .yVelocity(yVelocity)
            .leftFrontMotorName(HardwareNames.Drive.FRONT_LEFT)
            .leftRearMotorName(HardwareNames.Drive.BACK_LEFT)
            .rightFrontMotorName(HardwareNames.Drive.FRONT_RIGHT)
            .rightRearMotorName(HardwareNames.Drive.BACK_RIGHT)
            .leftFrontMotorDirection(direction(HardwareNames.Drive.FRONT_LEFT, DEFAULT_LEFT_REVERSED))
            .leftRearMotorDirection(direction(HardwareNames.Drive.BACK_LEFT, DEFAULT_LEFT_REVERSED))
            .rightFrontMotorDirection(direction(HardwareNames.Drive.FRONT_RIGHT, DEFAULT_RIGHT_REVERSED))
            .rightRearMotorDirection(direction(HardwareNames.Drive.BACK_RIGHT, DEFAULT_RIGHT_REVERSED))
            .motorCachingThreshold(motorCachingThreshold)
            .useBrakeModeInTeleOp(useBrakeModeInTeleOp)
            .useVoltageCompensation(useVoltageCompensation)
            .nominalVoltage(nominalVoltage)
            .staticFrictionCoefficient(staticFrictionCoefficient)
        if (useMeasuredWheelVector) {
            // Same expression as MecanumConstants.java:16-22. It must be set before the Mecanum is
            // built, because the Mecanum copies the vector at construction.
            val polar = Pose.cartesianToPolar(xVelocity, -yVelocity)
            drive.frontLeftVector = Vector(polar[0], polar[1]).normalize()
        }
        return drive
    }

    private fun pinpointConstants(zeroPodOffsets: Boolean): PinpointConstants {
        val pinpoint = PinpointConstants()
            .forwardPodY(if (zeroPodOffsets) 0.0 else forwardPodY)
            .strafePodX(if (zeroPodOffsets) 0.0 else strafePodX)
            .distanceUnit(DistanceUnit.INCH)
            .hardwareMapName(HardwareNames.Odometry.PINPOINT)
            .encoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD)
            .forwardEncoderDirection(encoderDirection(forwardEncoderReversed))
            .strafeEncoderDirection(encoderDirection(strafeEncoderReversed))
        if (customEncoderResolutionTicksPerMm > 0.0) {
            // Pedro passes this with distanceUnit (INCH), so convert ticks/mm to ticks/in.
            pinpoint.customEncoderResolution(customEncoderResolutionTicksPerMm * 25.4)
        }
        return pinpoint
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
     * the follower (subsystem.DirectMecanum). Unknown names get the right-side default.
     */
    fun driveMotorDirection(motorName: String): DcMotorSimple.Direction = direction(
        motorName,
        if (motorName == HardwareNames.Drive.FRONT_LEFT || motorName == HardwareNames.Drive.BACK_LEFT) {
            DEFAULT_LEFT_REVERSED
        } else {
            DEFAULT_RIGHT_REVERSED
        },
    )

    private fun direction(motorName: String, defaultReversed: Boolean): DcMotorSimple.Direction {
        val reversed = Tunables.stored("$motorName.reversed") as? Boolean ?: defaultReversed
        return if (reversed) DcMotorSimple.Direction.REVERSE else DcMotorSimple.Direction.FORWARD
    }

    private fun encoderDirection(reversed: Boolean): GoBildaPinpointDriver.EncoderDirection =
        if (reversed) GoBildaPinpointDriver.EncoderDirection.REVERSED else GoBildaPinpointDriver.EncoderDirection.FORWARD
}
