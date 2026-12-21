package org.firstinspires.ftc.teamcode.pedroPathing.tuning

import com.pedropathing.algorithm.Algorithm
import com.pedropathing.api.Paths.curve
import com.pedropathing.api.Paths.line
import com.pedropathing.drivetrain.DrivePowers
import com.pedropathing.drivetrain.Drivetrain
import com.pedropathing.follower.Follower
import com.pedropathing.localization.Localizer
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import com.pedropathing.tuning.autotune.DisplayName
import com.pedropathing.tuning.autotune.Procedure
import com.pedropathing.tuning.autotune.TuningOpMode
import com.pedropathing.utils.Angle
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.util.ElapsedTime
import java.util.function.Function
import java.util.function.Supplier
import kotlin.math.abs

internal enum class TestKind {
    @DisplayName("Hold Test") HOLD,
    @DisplayName("Line Test") LINE,
    @DisplayName("Curve Test") CURVED,
    @DisplayName("Interpolation Test") INTERPOLATION_CURVED,
    @DisplayName("Localization Test") LOCALIZATION,
    @DisplayName("Odometry Test") ODOMETRY,
    @DisplayName("Driving Test") DRIVING,
    @DisplayName("Pose Test") POSE,
}

/**
 * Kotlin port of Quickstart master (d06a187) procedures/Tests.java.
 *
 * Change: the Interpolation Test's second path used `Interpolator.piecewise()`, which NPEs on
 * 3.0.2 at t slightly above 1 (#207, fixed only on main). It uses a 2-argument linear heading here.
 */
class Tests(
    private val drivetrainFunction: Function<HardwareMap, Drivetrain>?,
    private val localizerFunction: Function<HardwareMap, Localizer>?,
    private val algorithmSupplier: Supplier<Algorithm>?,
) : Procedure("Tests", "A procedure for testing the Follower.") {
    override fun run() {
        TuningResults.begin()
        val followerFunction: Function<HardwareMap, Follower>? =
            if (drivetrainFunction != null && localizerFunction != null && algorithmSupplier != null) {
                Function { hw -> Follower(localizerFunction.apply(hw), drivetrainFunction.apply(hw), algorithmSupplier.get()) }
            } else {
                null
            }

        val inputs = inputs("Select", "Select")
        val selectedTest = inputs.e("Test", TestKind::class.java).withDefault(TestKind.LINE)
        val distance = inputs.d("Distance").withDefault(48.0)
        awaitInputs(inputs)

        fun follower(test: String): Function<HardwareMap, Follower> =
            requireNotNull(followerFunction) { "Drivetrain, localizer and algorithm are required for $test." }
        fun drivetrain(test: String) = requireNotNull(drivetrainFunction) { "Drivetrain is required for $test." }
        fun localizer(test: String) = requireNotNull(localizerFunction) { "Localizer is required for $test." }

        val completed = when (selectedTest.get()) {
            TestKind.HOLD -> runOpMode(TestsHold(follower("Hold Test")))
            TestKind.LINE -> runOpMode(TestsBackAndForth(follower("Line Test"), "Line Test", "Tests the Follower's ability to follow a line.", lineTest(distance.get())))
            TestKind.CURVED -> runOpMode(TestsBackAndForth(follower("Curve Test"), "Curve Test", "Tests the Follower's ability to follow a curve.", curveTest(distance.get())))
            TestKind.INTERPOLATION_CURVED -> runOpMode(
                TestsBackAndForth(
                    follower("Interpolation Test"), "Interpolation Curve Test",
                    "Tests the Follower's ability to follow a curve with several interpolations.", interpolationTest(distance.get()),
                ),
            )
            TestKind.LOCALIZATION -> runOpMode(TestsLocalization(drivetrain("Localization Test"), localizer("Localization Test")))
            TestKind.ODOMETRY -> {
                val passed = runOpMode(TestsOdometry(drivetrain("Odometry Test"), localizer("Odometry Test")))
                if (!passed) abort("Failed odometry test. Please check your odometry pods and ensure they are functioning correctly.")
                passed
            }
            TestKind.POSE -> runOpMode(TestsPose(localizer("Pose Test")))
            TestKind.DRIVING -> runOpMode(TestsDriving(drivetrain("Driving Test")))
            null -> false
        }
        result("Completed", completed)
    }

    private companion object {
        fun lineTest(d: Double): Pair<Path, Path> =
            line(Pose.zero(), Pose(d, 0.0, 0.0)).constant(0.0) to line(Pose(d, 0.0, 0.0), Pose.zero()).constant(0.0)

        fun curveTest(d: Double): Pair<Path, Path> =
            curve(Pose.zero(), Pose(d, 0.0), Pose(d, d)).tangent() to curve(Pose(d, d), Pose(d, 0.0), Pose.zero()).tangent()

        fun interpolationTest(d: Double): Pair<Path, Path> =
            curve(Pose.zero(), Pose(d, 0.0), Pose(d, d)).heading { _, _ -> Math.PI } to
                curve(Pose(d, d), Pose(d, 0.0), Pose.zero()).linear(Math.PI, 0.0)
    }
}

private class TestsHold(private val followerFunction: Function<HardwareMap, Follower>) :
    TuningOpMode<Boolean>("Hold Test", "Tests the Follower's ability to hold a position.", true) {
    override fun runTuningOpMode(): Boolean {
        val follower = followerFunction.apply(hardwareMap)
        follower.setPose(Pose.zero())
        Thread.sleep(1000)
        waitForStart()
        follower.setPose(Pose.zero())
        follower.update()
        follower.hold(Pose.zero())
        while (opModeIsActive()) follower.update()
        return true
    }
}

/** Line, Curve and Interpolation tests: follow one path, then the other, forever. */
private class TestsBackAndForth(
    private val followerFunction: Function<HardwareMap, Follower>,
    name: String,
    description: String,
    private val paths: Pair<Path, Path>,
) : TuningOpMode<Boolean>(name, description, true) {
    override fun runTuningOpMode(): Boolean {
        val follower = followerFunction.apply(hardwareMap)
        follower.setPose(Pose.zero())
        var forward = true
        Thread.sleep(1000)
        waitForStart()
        follower.setPose(Pose.zero())
        follower.update()
        follower.follow(paths.first)
        while (opModeIsActive()) {
            follower.update()
            if (follower.atParametricEnd()) {
                follower.follow(if (forward) paths.second else paths.first)
                forward = !forward
            }
        }
        return true
    }
}

private class TestsLocalization(
    private val drivetrainFunction: Function<HardwareMap, Drivetrain>,
    private val localizerFunction: Function<HardwareMap, Localizer>,
) : TuningOpMode<Boolean>("Localization Test", "Verifies localization and manual control.", true) {
    override fun runTuningOpMode(): Boolean {
        val localizer = localizerFunction.apply(hardwareMap)
        val drivetrain = drivetrainFunction.apply(hardwareMap)
        localizer.setPose(Pose.zero())
        Thread.sleep(1000)
        waitForStart()
        localizer.setPose(Pose.zero())
        while (opModeIsActive()) {
            drivetrain.drive(
                DrivePowers(-gamepad1.left_stick_y.toDouble(), -gamepad1.left_stick_x.toDouble(), -gamepad1.right_stick_x.toDouble()),
                true,
            )
            localizer.update()
            telemetry.addData("Pose", localizer.pose())
            telemetry.update()
        }
        return true
    }
}

private class TestsOdometry(
    private val drivetrainFunction: Function<HardwareMap, Drivetrain>,
    private val localizerFunction: Function<HardwareMap, Localizer>,
) : TuningOpMode<Boolean>("Odometry Test", "Drives forward, left, then turns to check the odometry pods.", true) {
    private enum class Phase { FORWARD, LEFT, TURN, IDLE }

    private var phase = Phase.FORWARD
    private var totalHeading = 0.0
    private var prevHeading = 0.0
    private val timer = ElapsedTime()
    private var passedX = false
    private var passedY = false
    private var passedHeading = false
    private var forwardPose = Pose.zero()
    private var leftPose = Pose.zero()

    override fun runTuningOpMode(): Boolean {
        val localizer = localizerFunction.apply(hardwareMap)
        val drivetrain = drivetrainFunction.apply(hardwareMap)
        localizer.setPose(Pose.zero())
        Thread.sleep(1000)
        waitForStart()
        localizer.setPose(Pose.zero())
        timer.reset()

        while (opModeIsActive()) {
            localizer.update()
            val now = localizer.pose()
            if (now.x() != 0.0 || now.y() != 0.0 || now.heading() != 0.0) {
                val currentHeading = now.heading()
                totalHeading += Angle.normalizeSigned(currentHeading - prevHeading)
                prevHeading = currentHeading
            }

            when (phase) {
                Phase.FORWARD -> {
                    drivetrain.drive(DrivePowers(POWER, 0.0, 0.0), false)
                    if (timer.seconds() > 1) {
                        phase = Phase.LEFT
                        timer.reset()
                        forwardPose = localizer.pose()
                    }
                }
                Phase.LEFT -> {
                    drivetrain.drive(DrivePowers(0.0, POWER, 0.0), false)
                    if (timer.seconds() > 1) {
                        phase = Phase.TURN
                        timer.reset()
                        leftPose = localizer.pose()
                        prevHeading = localizer.pose().heading()
                        totalHeading = 0.0
                    }
                }
                Phase.TURN -> {
                    drivetrain.drive(DrivePowers(0.0, 0.0, POWER), false)
                    if (timer.seconds() > 1) {
                        phase = Phase.IDLE
                        timer.reset()
                    }
                }
                Phase.IDLE -> idleReport(drivetrain, localizer.pose())
            }
            telemetry.addData("Pose", localizer.pose())
            telemetry.update()
        }
        return passedX && passedY && passedHeading
    }

    private fun idleReport(drivetrain: Drivetrain, pose: Pose) {
        drivetrain.drive(DrivePowers(0.0, 0.0, 0.0), true)
        telemetry.addData("Test", "Completed")
        val swapped = abs(forwardPose.y()) * 2 > abs(forwardPose.x()) ||
            abs(leftPose.x() - forwardPose.x()) * 2 > abs(leftPose.y() - forwardPose.y())
        if (swapped) {
            telemetry.addData("Pods", "Swapped")
        } else {
            when {
                pose.x() < 0 -> telemetry.addData("xPod Direction", "Flipped")
                pose.x() < 2 -> telemetry.addData("xPod Resolution", "Too high")
                pose.x() > 144 -> telemetry.addData("xPod Resolution", "Too low")
                else -> {
                    telemetry.addData("xPod", "Good")
                    passedX = true
                }
            }
            when {
                pose.y() < 0 -> telemetry.addData("yPod Direction", "Flipped")
                pose.y() < 2 -> telemetry.addData("yPod Resolution", "Too high")
                pose.y() > 144 -> telemetry.addData("yPod Resolution", "Too low")
                else -> {
                    telemetry.addData("yPod", "Good")
                    passedY = true
                }
            }
        }
        when {
            totalHeading < 0 -> telemetry.addData("Heading Direction", "Flipped")
            totalHeading < 0.02 -> telemetry.addData("Heading Resolution", "Too high")
            totalHeading > 2 * Math.PI -> telemetry.addData("Heading Resolution", "Too low")
            else -> {
                telemetry.addData("Heading", "Good")
                passedHeading = true
            }
        }
    }

    companion object {
        @JvmField var POWER = 0.5
    }
}

private class TestsDriving(private val drivetrainFunction: Function<HardwareMap, Drivetrain>) :
    TuningOpMode<Boolean>("Driving Test", "Tests raw drivetrain control without localization.", true) {
    override fun runTuningOpMode(): Boolean {
        val drivetrain = drivetrainFunction.apply(hardwareMap)
        waitForStart()
        while (opModeIsActive()) {
            drivetrain.drive(
                DrivePowers(-gamepad1.left_stick_y.toDouble(), -gamepad1.left_stick_x.toDouble(), -gamepad1.right_stick_x.toDouble()),
                true,
            )
        }
        return true
    }
}

private class TestsPose(private val localizerFunction: Function<HardwareMap, Localizer>) :
    TuningOpMode<Boolean>("Pose Test", "Verifies localizer output without a drivetrain.", true) {
    override fun runTuningOpMode(): Boolean {
        val localizer = localizerFunction.apply(hardwareMap)
        Thread.sleep(1000)
        waitForStart()
        localizer.setPose(Pose.zero())
        localizer.update()
        while (opModeIsActive()) {
            localizer.update()
            telemetry.addData("Pose", localizer.pose())
            telemetry.update()
        }
        return true
    }
}
