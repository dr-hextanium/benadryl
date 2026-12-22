package org.firstinspires.ftc.teamcode.pedroPathing.tuning

import com.pedropathing.drivetrain.DrivePowers
import com.pedropathing.drivetrain.Drivetrain
import com.pedropathing.localization.Localizer
import com.pedropathing.math.Pose
import com.pedropathing.math.Vector2D
import com.pedropathing.revhub.localizers.PinpointConfig
import com.pedropathing.revhub.localizers.PinpointLocalizer
import com.pedropathing.tuning.autotune.Procedure
import com.pedropathing.tuning.autotune.TuningOpMode
import com.pedropathing.utils.Angle
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.teamcode.core.HardwareNames
import org.firstinspires.ftc.teamcode.pedroPathing.Constants
import java.util.OptionalDouble
import java.util.function.Function
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.roundToLong
import kotlin.math.sin
import kotlin.math.sqrt
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.TunerKeys

internal enum class PodType { SWING_ARM, FOUR_BAR, CUSTOM }

internal enum class OffsetsMethod { MANUAL, AUTOMATIC }

/**
 * Kotlin port of Quickstart master (d06a187) procedures/PinpointTuner.java and AutoOffsets.java:
 * custom pod scalar (optional), forward and strafe pod direction, then pod offsets (automatic spin
 * or 180 deg by hand).
 *
 * Changes: name and pod type default to Benadryl's (HardwareNames.Odometry.PINPOINT, swingarm);
 * the result is saved to tuning.json as `pedro.forwardEncoderReversed`, `pedro.strafeEncoderReversed`,
 * `pedro.forwardPodY` (= xPodOffset), `pedro.strafePodX` (= yPodOffset) and, for custom pods,
 * `pedro.customEncoderResolutionTicksPerMm`. Check the offsets against CAD: forwardPodY +2.52,
 * strafePodX -5.69.
 */
class PinpointTuner() : Procedure("Pinpoint Tuner", "A procedure for tuning the Pinpoint localizer.") {
    private var drivetrainFunction: Function<HardwareMap, Drivetrain>? = null

    constructor(drivetrainFunction: Function<HardwareMap, Drivetrain>) : this() {
        this.drivetrainFunction = drivetrainFunction
    }

    override fun run() {
        TuningResults.begin()
        val inputs = inputs("Setup", "Set Pinpoint HardwareMap Name and Odometry Pod Type")
        val pinpointName = inputs.s("HardwareMap Name").withDefault(HardwareNames.Odometry.PINPOINT)
        val podType = inputs.e("Odometry Pod Type", PodType::class.java).withDefault(PodType.SWING_ARM)
        awaitInputs(inputs)

        var customPodScalar = OptionalDouble.empty()
        if (podType.get() == PodType.CUSTOM) {
            val inputsCustom = inputs("Custom Scalar Identification Push Distance", "Set the distance you will push your robot forward in inches")
            val distance = inputsCustom.d("Distance").withDefault(48.0)
            awaitInputs(inputsCustom)
            customPodScalar = OptionalDouble.of(runOpMode(PinpointCustomPodScalar(distance.get(), pinpointName.get())))
        }

        val forwardPodReversed = runOpMode(PinpointForwardDirection(pinpointName.get(), podType.get(), customPodScalar))
        val strafePodReversed = runOpMode(PinpointStrafeDirection(pinpointName.get(), podType.get(), customPodScalar))

        var automaticOffsets = false
        val drivetrain = drivetrainFunction
        if (drivetrain != null) {
            val inputsOffsets = inputs("Offsets Method", "Spin the robot automatically or rotate it by hand")
            val offsetsMethod = inputsOffsets.e("Method", OffsetsMethod::class.java).withDefault(OffsetsMethod.AUTOMATIC)
            awaitInputs(inputsOffsets)
            automaticOffsets = offsetsMethod.get() == OffsetsMethod.AUTOMATIC
        }

        val localizer = offsetsLocalizer(pinpointName.get(), podType.get(), customPodScalar, forwardPodReversed, strafePodReversed)
        val offsets: List<Double> = if (automaticOffsets && drivetrain != null) {
            val center = runOpMode(AutoOffsets(localizer, drivetrain))
            listOf(-center.y(), -center.x())
        } else {
            runOpMode(PinpointOffsets(localizer))
        }

        result("name", pinpointName.get())
        if (customPodScalar.isPresent) {
            result("podType", "Custom")
            result("ticksPerUnit", customPodScalar.asDouble)
        } else {
            result("podType", podTypeOf(podType.get()))
        }
        result("xPodDirection", encoderDirection(forwardPodReversed))
        result("yPodDirection", encoderDirection(strafePodReversed))
        result("xPodOffset", offsets[0])
        result("yPodOffset", offsets[1])

        val values = linkedMapOf<String, Any>(
            TunerKeys.PEDRO_FORWARD_ENCODER_REVERSED to forwardPodReversed,
            TunerKeys.PEDRO_STRAFE_ENCODER_REVERSED to strafePodReversed,
            TunerKeys.PEDRO_FORWARD_POD_Y to offsets[0],
            TunerKeys.PEDRO_STRAFE_POD_X to offsets[1],
        )
        // Constants takes ticks per mm; the procedure measures ticks per inch.
        if (customPodScalar.isPresent) values[TunerKeys.PEDRO_CUSTOM_ENCODER_RESOLUTION_TICKS_PER_MM] = customPodScalar.asDouble / 25.4
        result("tuning.json", TuningResults.status(TuningResults.save(values)))
        if (podType.get() == PodType.FOUR_BAR) {
            result("WARNING", "Constants.kt is set up for swingarm pods; change podType there for 4-bar pods.")
        }

        code(
            Language.JAVA,
            "public static PinpointConfig localizerConfig = new PinpointConfig(c -> {\n" +
                "    c.name.set(\"" + pinpointName.get() + "\");\n" +
                (
                    if (customPodScalar.isPresent) {
                        "    c.ticksPerUnit.set(OptionalDouble.of(" + customPodScalar.asDouble + "));\n"
                    } else {
                        "    c.podType.set(" + (if (podType.get() == PodType.SWING_ARM) "GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD" else "GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD") + ");\n"
                    }
                    ) +
                "    c.xPodOffset.set(" + offsets[0] + ");\n" +
                "    c.yPodOffset.set(" + offsets[1] + ");\n" +
                "    c.xPodDirection.set(" + (if (forwardPodReversed) "GoBildaPinpointDriver.EncoderDirection.REVERSED" else "GoBildaPinpointDriver.EncoderDirection.FORWARD") + ");\n" +
                "    c.yPodDirection.set(" + (if (strafePodReversed) "GoBildaPinpointDriver.EncoderDirection.REVERSED" else "GoBildaPinpointDriver.EncoderDirection.FORWARD") + ");\n" +
                "    c.globalDistanceUnit.set(DistanceUnit.INCH);\n" +
                "    c.offsetUnits.set(DistanceUnit.INCH);\n" +
                "});",
        )
    }

    companion object {
        /** Localizer with zero offsets and the found directions, for the offset steps. */
        internal fun offsetsLocalizer(
            name: String,
            podType: PodType,
            customPodScalar: OptionalDouble,
            forwardPodReversed: Boolean,
            strafePodReversed: Boolean,
        ): Function<HardwareMap, Localizer> = Function { hardwareMap ->
            val config = PinpointConfig { c ->
                c.name.set(name)
                c.xPodDirection.set(encoderDirection(forwardPodReversed))
                c.yPodDirection.set(encoderDirection(strafePodReversed))
                if (customPodScalar.isPresent) {
                    c.encoderResolutionUnit.set(DistanceUnit.INCH)
                    c.ticksPerUnit.set(OptionalDouble.of(customPodScalar.asDouble))
                    c.resetMode.set(PinpointLocalizer.ResetMode.RESET_AND_RECALIBRATE_IMU)
                } else {
                    c.podType.set(podTypeOf(podType))
                }
                c.xPodOffset.set(0.0)
                c.yPodOffset.set(0.0)
                c.globalDistanceUnit.set(DistanceUnit.INCH)
                c.offsetUnits.set(DistanceUnit.INCH)
            }
            val localizer = PinpointLocalizer(hardwareMap, config)
            if (customPodScalar.isPresent) localizer.reset()
            localizer
        }

        /** setPose, then update until the Pinpoint reports it (at most 100 ms). */
        internal fun zeroPose(localizer: Localizer) {
            localizer.setPose(Pose.zero())
            val start = System.nanoTime()
            do {
                localizer.update()
            } while ((
                    abs(localizer.pose().x()) > 0.5 ||
                        abs(localizer.pose().y()) > 0.5 ||
                        abs(localizer.pose().heading()) > 0.05
                    ) &&
                System.nanoTime() - start < 100_000_000L
            )
        }

        /** The default tuning localizer factory: Benadryl's Pinpoint with the offsets zeroed. */
        @JvmStatic
        fun benadrylZeroOffsets(): Function<HardwareMap, Localizer> =
            Function { hardwareMap -> PinpointLocalizer(hardwareMap, Constants.pinpointConfig(zeroPodOffsets = true)) }

        internal fun podTypeOf(podType: PodType): GoBildaPinpointDriver.GoBildaOdometryPods =
            if (podType == PodType.SWING_ARM) {
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD
            } else {
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
            }

        internal fun encoderDirection(reversed: Boolean): GoBildaPinpointDriver.EncoderDirection =
            if (reversed) GoBildaPinpointDriver.EncoderDirection.REVERSED else GoBildaPinpointDriver.EncoderDirection.FORWARD

        /** Pinpoint config with zero offsets and forward directions, for the scalar and direction steps. */
        internal fun probeConfig(name: String, podType: PodType, customPodScalar: OptionalDouble): PinpointConfig =
            PinpointConfig { c ->
                c.name.set(name)
                c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD)
                c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD)
                c.xPodOffset.set(0.0)
                c.yPodOffset.set(0.0)
                if (customPodScalar.isPresent) {
                    c.encoderResolutionUnit.set(DistanceUnit.INCH)
                    c.ticksPerUnit.set(OptionalDouble.of(customPodScalar.asDouble))
                } else {
                    c.podType.set(podTypeOf(podType))
                }
            }
    }
}

private class PinpointCustomPodScalar(private val distance: Double, private val name: String) : TuningOpMode<Double>(
    "Custom Scalar Identification",
    "Determines the scalar for the custom pods of the Pinpoint localizer. \n" +
        "Push your robot forward " + distance + " inches exactly and then stop the Opmode",
    true,
) {
    override fun runTuningOpMode(): Double {
        val config = PinpointConfig { c ->
            c.name.set(name)
            c.ticksPerUnit.set(OptionalDouble.of(1.0))
            c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD)
            c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD)
            c.xPodOffset.set(0.0)
            c.yPodOffset.set(0.0)
        }
        val localizer = PinpointLocalizer(hardwareMap, config)
        localizer.setPose(Pose(0.0, 0.0))
        Thread.sleep(1000)
        waitForStart()
        PinpointTuner.zeroPose(localizer)
        var x = 0.0
        while (!isStopRequested) {
            localizer.update()
            if (!isStopRequested) x = localizer.pose().x()
        }
        check(abs(x) >= 100) { "Push the robot forward $distance inches (${x.roundToLong()} ticks)." }
        val scalar = abs(x / distance)
        check(scalar.isFinite()) { "Scalar $scalar is not valid, check the push distance." }
        return scalar
    }
}

/**
 * Pod direction step. Keeps the last reading taken before Stop: after Stop the Pinpoint reports a
 * reset pose, so reading afterwards always says "not reversed".
 */
private abstract class PinpointDirection(
    title: String,
    description: String,
    private val name: String,
    private val podType: PodType,
    private val customPodScalar: OptionalDouble,
) : TuningOpMode<Boolean>(title, description, true) {
    abstract fun read(pose: Pose): Double
    abstract fun tooShort(value: Double): String

    override fun runTuningOpMode(): Boolean {
        val localizer = PinpointLocalizer(hardwareMap, PinpointTuner.probeConfig(name, podType, customPodScalar))
        localizer.setPose(Pose(0.0, 0.0))
        Thread.sleep(1000)
        waitForStart()
        PinpointTuner.zeroPose(localizer)
        var value = 0.0
        while (!isStopRequested) {
            localizer.update()
            if (!isStopRequested) value = read(localizer.pose())
        }
        check(abs(value) >= 5) { tooShort(value) }
        return value < 0
    }
}

private class PinpointForwardDirection(name: String, podType: PodType, customPodScalar: OptionalDouble) : PinpointDirection(
    "Forward Direction Identification",
    "Determines if your forward pod needs to be reversed. \nPush your robot forward and then stop the Opmode",
    name, podType, customPodScalar,
) {
    override fun read(pose: Pose): Double = pose.x()
    override fun tooShort(value: Double): String = "Push the robot forward at least 5 inches ($value in)."
}

private class PinpointStrafeDirection(name: String, podType: PodType, customPodScalar: OptionalDouble) : PinpointDirection(
    "Strafe Direction Identification",
    "Determines if your strafe pod needs to be reversed. \nPush your robot to the left and then stop the Opmode",
    name, podType, customPodScalar,
) {
    override fun read(pose: Pose): Double = pose.y()
    override fun tooShort(value: Double): String = "Push the robot left at least 5 inches ($value in)."
}

private class PinpointOffsets(private val localizerFunction: Function<HardwareMap, Localizer>) : TuningOpMode<List<Double>>(
    "Offsets Identification",
    "Automatically identifies the offsets for your Pinpoint localizer. \n" +
        "Spin your robot in place 180 degrees counterclockwise and then stop the Opmode",
    true,
) {
    override fun runTuningOpMode(): List<Double> {
        val localizer = localizerFunction.apply(hardwareMap)
        localizer.setPose(Pose.zero())
        localizer.update()
        Thread.sleep(1000)
        waitForStart()
        PinpointTuner.zeroPose(localizer)

        var position = Pose.zero()
        while (!isStopRequested) {
            localizer.update()
            if (!isStopRequested) position = localizer.pose()
            telemetry.addData("heading", localizer.pose().heading())
            telemetry.addData("pose", localizer.pose())
            telemetry.update()
        }
        val offset = AutoOffsets.turnOffset(position)
        return listOf(offset.y(), offset.x())
    }
}

/** Spins the robot in place and fits a circle to the pod-frame track: the center is minus the offsets. */
internal class AutoOffsets(
    private val localizerFunction: Function<HardwareMap, Localizer>,
    private val drivetrainFunction: Function<HardwareMap, Drivetrain>,
) : TuningOpMode<Vector2D>(
    "Automatic Offsets Identification",
    "Automatically identifies the offsets by spinning your robot in place for " + RUNTIME + " seconds.\n" +
        "Make sure the robot has room to turn.",
    true,
) {
    private val timer = ElapsedTime()

    override fun runTuningOpMode(): Vector2D {
        val localizer = localizerFunction.apply(hardwareMap)
        val drivetrain = drivetrainFunction.apply(hardwareMap)
        localizer.setPose(Pose.zero())
        localizer.update()
        Thread.sleep(1000)
        waitForStart()
        PinpointTuner.zeroPose(localizer)

        val points = ArrayList<Vector2D>()
        var totalHeading = 0.0
        var prevHeading = localizer.pose().heading()
        timer.reset()
        try {
            while (!isStopRequested && timer.seconds() < RUNTIME) {
                drivetrain.drive(DrivePowers(0.0, 0.0, POWER), true)
                localizer.update()
                if (!isStopRequested) {
                    val pose = localizer.pose()
                    points.add(pose.toVector2D())
                    totalHeading += Angle.normalizeSigned(pose.heading() - prevHeading)
                    prevHeading = pose.heading()
                }
                telemetry.addData("samples", points.size)
                telemetry.addData("turned", Math.toDegrees(totalHeading))
                telemetry.update()
            }
        } finally {
            drivetrain.stop()
        }
        return center(points, totalHeading)
    }

    companion object {
        @JvmField var POWER = 0.5
        @JvmField var RUNTIME = 5.0

        fun center(points: List<Vector2D>, totalHeading: Double): Vector2D {
            check(!(totalHeading.isNaN() || abs(totalHeading) < 2 * Math.PI)) { "Robot turned less than one rotation, increase POWER." }
            check(points.size >= 50) { "Only ${points.size} samples recorded, let the robot finish spinning." }
            val circle = fitCircle(points)
            check(circle[2] <= 24) { "Offset over 24 inches, check pod directions." }
            check(!(circle[2].isNaN() || circle[3] > 0.5)) { "Robot didn't spin in place, try lower POWER." }
            return Vector2D.cartesian(circle[0], circle[1])
        }

        private fun fitCircle(points: List<Vector2D>): DoubleArray {
            val n = points.size
            var meanX = 0.0
            var meanY = 0.0
            for (p in points) {
                meanX += p.x()
                meanY += p.y()
            }
            meanX /= n
            meanY /= n

            var suu = 0.0
            var suv = 0.0
            var svv = 0.0
            var su = 0.0
            var sv = 0.0
            for (p in points) {
                val u = p.x() - meanX
                val v = p.y() - meanY
                val r = u * u + v * v
                suu += u * u
                suv += u * v
                svv += v * v
                su += u * r
                sv += v * r
            }
            val det = 2 * (suu * svv - suv * suv)
            val uc = (su * svv - sv * suv) / det
            val vc = (sv * suu - su * suv) / det
            val radius = sqrt(uc * uc + vc * vc + (suu + svv) / n)

            var sum = 0.0
            for (p in points) {
                val residual = hypot(p.x() - meanX - uc, p.y() - meanY - vc) - radius
                sum += residual * residual
            }
            return doubleArrayOf(meanX + uc, meanY + vc, radius, sqrt(sum / n))
        }

        /** Pod offset from a pose read after turning about 180 deg in place with zero offsets. */
        fun turnOffset(position: Pose): Vector2D {
            val heading = Angle.normalizeSigned(position.heading())
            check(!(heading.isNaN() || abs(heading) < Math.PI / 2)) {
                "Turn about 180 degrees, only turned ${Math.round(Math.toDegrees(heading))}."
            }
            val c = cos(heading)
            val s = sin(heading)
            val k = (c - 1) * (c - 1) + s * s
            return Vector2D.cartesian(((c - 1) * position.x() + s * position.y()) / k, (-s * position.x() + (c - 1) * position.y()) / k)
        }
    }
}
