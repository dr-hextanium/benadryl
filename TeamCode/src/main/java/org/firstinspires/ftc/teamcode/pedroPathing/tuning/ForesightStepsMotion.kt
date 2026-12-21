package org.firstinspires.ftc.teamcode.pedroPathing.tuning

import com.pedropathing.drivetrain.DrivePowers
import com.pedropathing.drivetrain.Drivetrain
import com.pedropathing.localization.Localizer
import com.pedropathing.math.Pose
import com.pedropathing.tuning.autotune.TuningOpMode
import com.qualcomm.robotcore.hardware.HardwareMap
import java.util.ArrayDeque
import java.util.function.Function
import kotlin.math.abs

/** Port of Quickstart d06a187 ForesightTuner.java ForwardVelocity. */
internal class ForwardVelocity(
    private val localizerFunction: Function<HardwareMap, Localizer>,
    private val drivetrainFunction: Function<HardwareMap, Drivetrain>,
    private val distance: Double,
) : TuningOpMode<Double>(
    "Max Forward Velocity",
    "A tuner for finding the maximum achievable forward velocity. Point the robot at open space first. This will drive forward for $distance inches and then likely drift past that position.",
    true,
) {
    private val velocities = ArrayDeque<Double>()

    override fun runTuningOpMode(): Double {
        val localizer = localizerFunction.apply(hardwareMap)
        val drivetrain = drivetrainFunction.apply(hardwareMap)

        var end = false

        localizer.setPose(Pose.zero())
        localizer.update()

        val power = DrivePowers(1.0, 0.0, 0.0)

        var i = 0
        while (i < RECORD_NUMBER) {
            velocities.add(0.0)
            i++
        }

        Thread.sleep(1000)
        waitForStart()
        localizer.setPose(Pose.zero())
        localizer.update()
        val check = MotionCheck(true, 10.0)

        while (!end && !isStopRequested) {
            localizer.update()
            check.check(localizer, drivetrain)
            if (abs(localizer.pose().x()) > distance) {
                end = true
                drivetrain.stop()
            } else {
                drivetrain.drive(power, true)
                val currentVelocity = abs(localizer.twist().toVector2D().x())
                velocities.addLast(currentVelocity)
                velocities.removeFirst()
            }
        }

        drivetrain.stop()
        if (!end) throw IllegalStateException("stopped before it finished")
        var average = 0.0
        for (velocity in velocities) {
            average += velocity
        }
        average /= velocities.size
        return average
    }

    companion object {
        @JvmField var RECORD_NUMBER = 10.0
    }
}

/** Port of Quickstart d06a187 ForesightTuner.java StrafeVelocity. */
internal class StrafeVelocity(
    private val localizerFunction: Function<HardwareMap, Localizer>,
    private val drivetrainFunction: Function<HardwareMap, Drivetrain>,
    private val headingLinear: Double,
    private val headingQuadratic: Double,
    private val headingKP: Double,
    private val distance: Double,
) : TuningOpMode<Double>(
    "Max Strafe Velocity",
    "A tuner for finding the maximum achievable strafe velocity. Point the robot so its left side faces open space first. This will drive left for $distance inches and then likely drift past that position.",
    true,
) {
    private val velocities = ArrayDeque<Double>()

    override fun runTuningOpMode(): Double {
        val localizer = localizerFunction.apply(hardwareMap)
        val drivetrain = drivetrainFunction.apply(hardwareMap)

        var end = false

        localizer.setPose(Pose.zero())
        localizer.update()

        var i = 0
        while (i < RECORD_NUMBER) {
            velocities.add(0.0)
            i++
        }

        Thread.sleep(1000)
        waitForStart()
        localizer.setPose(Pose.zero())
        localizer.update()
        val check = MotionCheck(false, 10.0)

        while (!end && !isStopRequested) {
            localizer.update()
            check.check(localizer, drivetrain)
            if (abs(localizer.pose().y()) > distance) {
                end = true
                drivetrain.stop()
            } else {
                drivetrain.drive(
                    DrivePowers(0.0, 1.0, foresightHeadingPower(localizer, headingLinear, headingQuadratic, headingKP)),
                    false,
                )
                val currentVelocity = abs(localizer.twist().toVector2D().y())
                velocities.addLast(currentVelocity)
                velocities.removeFirst()
            }
        }

        drivetrain.stop()
        if (!end) throw IllegalStateException("stopped before it finished")
        var average = 0.0
        for (velocity in velocities) {
            average += velocity
        }
        average /= velocities.size
        return average
    }

    companion object {
        @JvmField var RECORD_NUMBER = 10.0
    }
}

/** Port of Quickstart d06a187 ForesightTuner.java ForwardDeceleration. */
internal class ForwardDeceleration(
    private val localizerFunction: Function<HardwareMap, Localizer>,
    private val drivetrainFunction: Function<HardwareMap, Drivetrain>,
    private val velocity: Double,
) : TuningOpMode<Double>(
    "Forward Deceleration",
    "A tuner for finding the deceleration of the robot when moving forward. This will move forward until it reaches $velocity inches per second.",
    true,
) {
    private val accelerations = ArrayList<Double>()

    private var previousVelocity = 0.0
    private var previousTimeNano = 0L
    private var stopping = false

    override fun runTuningOpMode(): Double {
        val localizer = localizerFunction.apply(hardwareMap)
        val drivetrain = drivetrainFunction.apply(hardwareMap)

        accelerations.clear()
        previousVelocity = 0.0
        previousTimeNano = 0L
        stopping = false

        localizer.setPose(Pose.zero())
        localizer.update()

        val power = DrivePowers(1.0, 0.0, 0.0)
        Thread.sleep(1000)
        waitForStart()
        localizer.setPose(Pose.zero())
        localizer.update()
        val check = MotionCheck(true, 3.0)

        drivetrain.drive(power, false)

        while (!stopping && !isStopRequested) {
            localizer.update()
            check.check(localizer, drivetrain)
            val currentVelocity = localizer.twist().toVector2D().x()
            if (abs(currentVelocity) > velocity) {
                previousVelocity = currentVelocity
                previousTimeNano = System.nanoTime()

                stopping = true
                drivetrain.stop(false)
            } else {
                drivetrain.drive(power, false)
            }
        }

        var end = false

        while (!end && !isStopRequested) {
            localizer.update()
            drivetrain.stop(false)
            val currentVelocity = localizer.twist().toVector2D().x()
            val currentTimeNano = System.nanoTime()
            val dt = (currentTimeNano - previousTimeNano) / 1e9

            if (dt > 0.0) {
                val acceleration = (currentVelocity - previousVelocity) / dt
                accelerations.add(acceleration)
            }

            previousVelocity = currentVelocity
            previousTimeNano = currentTimeNano

            if (abs(currentVelocity) <= 1.0) {
                end = true
            }
        }

        drivetrain.stop(false)
        if (!end) throw IllegalStateException("stopped before it finished")

        var average = 0.0

        for (acceleration in accelerations) {
            average += acceleration
        }

        if (accelerations.isEmpty()) {
            return 0.0
        }

        average /= accelerations.size

        return abs(average)
    }
}

/** Port of Quickstart d06a187 ForesightTuner.java StrafeDeceleration. */
internal class StrafeDeceleration(
    private val localizerFunction: Function<HardwareMap, Localizer>,
    private val drivetrainFunction: Function<HardwareMap, Drivetrain>,
    private val headingLinear: Double,
    private val headingQuadratic: Double,
    private val headingKP: Double,
    private val velocity: Double,
) : TuningOpMode<Double>(
    "Strafe Deceleration",
    "A tuner for finding the deceleration of the robot when moving laterally. This will drive left until it reaches $velocity inches per second.",
    true,
) {
    private val accelerations = ArrayList<Double>()

    private var previousVelocity = 0.0
    private var previousTimeNano = 0L
    private var stopping = false

    override fun runTuningOpMode(): Double {
        val localizer = localizerFunction.apply(hardwareMap)
        val drivetrain = drivetrainFunction.apply(hardwareMap)

        accelerations.clear()
        previousVelocity = 0.0
        previousTimeNano = 0L
        stopping = false

        localizer.setPose(Pose.zero())
        localizer.update()

        val power = DrivePowers(0.0, 1.0, 0.0)
        Thread.sleep(1000)
        waitForStart()
        localizer.setPose(Pose.zero())
        localizer.update()
        val check = MotionCheck(false, 3.0)

        drivetrain.drive(power, false)

        while (!stopping && !isStopRequested) {
            localizer.update()
            check.check(localizer, drivetrain)
            val currentVelocity = localizer.twist().toVector2D().y()
            if (abs(currentVelocity) > velocity) {
                previousVelocity = currentVelocity
                previousTimeNano = System.nanoTime()

                stopping = true
                drivetrain.stop(false)
            } else {
                drivetrain.drive(
                    DrivePowers(0.0, 1.0, foresightHeadingPower(localizer, headingLinear, headingQuadratic, headingKP)),
                    false,
                )
            }
        }

        var end = false

        while (!end && !isStopRequested) {
            drivetrain.stop(false)
            localizer.update()
            val currentVelocity = localizer.twist().toVector2D().y()
            val currentTimeNano = System.nanoTime()
            val dt = (currentTimeNano - previousTimeNano) / 1e9

            if (dt > 0.0) {
                val acceleration = (currentVelocity - previousVelocity) / dt
                accelerations.add(acceleration)
            }

            previousVelocity = currentVelocity
            previousTimeNano = currentTimeNano

            if (abs(currentVelocity) <= 1.0) {
                end = true
            }
        }

        drivetrain.stop(false)
        if (!end) throw IllegalStateException("stopped before it finished")

        var average = 0.0

        for (acceleration in accelerations) {
            average += acceleration
        }

        if (accelerations.isEmpty()) {
            return 0.0
        }

        average /= accelerations.size

        return abs(average)
    }
}
