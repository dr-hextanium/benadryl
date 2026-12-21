package org.firstinspires.ftc.teamcode.pedroPathing.tuning

import com.pedropathing.drivetrain.DrivePowers
import com.pedropathing.drivetrain.Drivetrain
import com.pedropathing.localization.Localizer
import com.pedropathing.math.Pose
import com.pedropathing.math.Vector2D
import com.pedropathing.tuning.autotune.TuningOpMode
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.util.ElapsedTime
import java.util.Locale
import java.util.function.Function

/** Port of Quickstart d06a187 ForesightTuner.java ForwardBraking. */
internal class ForwardBraking(
    private val localizerFunction: Function<HardwareMap, Localizer>,
    private val drivetrainFunction: Function<HardwareMap, Drivetrain>,
    private val headingLinear: Double,
    private val headingQuadratic: Double,
    private val headingKP: Double,
    var distance: Double,
) : TuningOpMode<List<Double>>(
    "Forward Braking",
    "A tuner for finding the Forward Braking Coefficients by driving forward and backward at various speeds. Please ensure that you have plenty of room at least $distance inches ahead of the robot, but also tile space behind and laterally around the robot.",
    true,
) {
    private var POWERS = doubleArrayOf()
    var MAX_BRAKE_TIME = 7.0
    var trials = 10
    var maxPower = 1.0
    var minPower = 0.35
    var bias = 1.5
    var brakingPower = 0.001
    var IDLE_SECONDS = 1.0
    /** Stops the robot if it gets this many inches past the test's ends. */
    var OVERRUN = 24.0
    /** Stops the robot if it drifts this many inches across the test's direction. */
    var DRIFT = 48.0

    private val timer = ElapsedTime()
    private val velocityToBrakingDistance = mutableListOf<DoubleArray>()
    private var state = State.DRIVE
    private var iteration = 0
    private var direction = 0
    private var power = 0.0
    private lateinit var startPosition: Vector2D
    private var measuredVelocity = 0.0
    private var brakeLoops = 0

    override fun runTuningOpMode(): List<Double> {
        val localizer = localizerFunction.apply(hardwareMap)
        val drivetrain = drivetrainFunction.apply(hardwareMap)

        localizer.setPose(Pose.zero())
        localizer.update()

        POWERS = biasedGradient(trials, maxPower, minPower, bias)

        var coefficients: List<Double> = emptyList()

        Thread.sleep(1000)
        waitForStart()
        localizer.setPose(Pose.zero())
        localizer.update()
        timer.reset()
        val check = MotionCheck(true, 10.0)

        drivetrain.drive(DrivePowers(maxPower, 0.0, 0.0), false)

        while (state != State.DONE && !isStopRequested) {
            localizer.update()
            if (Math.abs(localizer.pose().x()) > distance + OVERRUN || localizer.pose().x() < -OVERRUN || Math.abs(localizer.pose().y()) > DRIFT) {
                drivetrain.stop()
                throw IllegalStateException(String.format(Locale.US,
                    "stopped the robot at (%.0f, %.0f): more than %.0f in past the test's ends or %.0f in across them",
                    localizer.pose().x(), localizer.pose().y(), OVERRUN, DRIFT))
            }
            direction = if (iteration % 2 == 0) 1 else -1
            if (iteration < POWERS.size) {
                power = POWERS[iteration]
            }

            when (state) {
                State.DRIVE -> {
                    check.check(localizer, drivetrain)
                    if ((direction > 0 && Math.abs(localizer.pose().x()) >= distance) || (direction < 0 && Math.abs(localizer.pose().x()) <= 12)) {
                        startPosition = localizer.pose().toVector2D()
                        measuredVelocity = localizer.velocity().toVector2D().magnitude()

                        brake(drivetrain, localizer)
                        state = State.BRAKE
                        brakeLoops = 0
                        timer.reset()
                    } else {
                        drive(drivetrain, localizer)
                    }
                }
                State.BRAKE -> {
                    if (localizer.velocity().toVector2D().x() * direction > 0.25 && timer.seconds() < MAX_BRAKE_TIME) {
                        brake(drivetrain, localizer)
                        brakeLoops++
                    } else {
                        collectTrialData(localizer, drivetrain)
                    }
                }
                State.WAIT -> {
                    drivetrain.stop()
                    if (timer.seconds() > IDLE_SECONDS) {
                        state = State.DRIVE
                        check.reset(localizer.pose(), direction)
                    }
                }
                State.DONE -> {}
            }
        }

        if (state == State.DONE) {
            val c = foresightBrakeFit(velocityToBrakingDistance)
            coefficients = listOf(c[0], c[1])
        }

        return coefficients
    }

    private fun drive(drivetrain: Drivetrain, localizer: Localizer) {
        drivetrain.drive(DrivePowers(power * direction, 0.0, foresightHeadingPower(localizer, headingLinear, headingQuadratic, headingKP)), false)
    }

    private fun brake(drivetrain: Drivetrain, localizer: Localizer) {
        val headingPower = foresightHeadingPower(localizer, headingLinear, headingQuadratic, headingKP)
        var brake = -brakingPower * direction
        val minBrake = Math.abs(headingPower) + 0.001

        if (direction > 0) {
            brake = Math.min(brake, -minBrake)
        } else {
            brake = Math.max(brake, minBrake)
        }

        drivetrain.drive(DrivePowers(brake, 0.0, headingPower), false)
    }

    private fun collectTrialData(localizer: Localizer, drivetrain: Drivetrain) {
        val endPosition = localizer.pose().toVector2D()
        val brakingDistance = endPosition.minus(startPosition).magnitude()

        velocityToBrakingDistance.add(doubleArrayOf(measuredVelocity, brakingDistance))

        iteration++

        if (iteration >= POWERS.size) {
            drivetrain.stop()
            state = State.DONE
        } else {
            state = State.WAIT
            timer.reset()
        }
    }

    private enum class State {
        DRIVE,
        BRAKE,
        WAIT,
        DONE,
    }

    companion object {
        private fun biasedGradient(count: Int, max: Double, min: Double, bias: Double): DoubleArray {
            if (count < 2) return doubleArrayOf(max)
            val values = DoubleArray(count)
            for (i in 0 until count) {
                val t = i.toDouble() / (count - 1)
                val curved = 1 - Math.pow(t, bias)
                values[i] = min + curved * (max - min)
            }
            return values
        }
    }
}

/** Port of Quickstart d06a187 ForesightTuner.java StrafeBraking. */
internal class StrafeBraking(
    private val localizerFunction: Function<HardwareMap, Localizer>,
    private val drivetrainFunction: Function<HardwareMap, Drivetrain>,
    private val headingLinear: Double,
    private val headingQuadratic: Double,
    private val headingKP: Double,
    var distance: Double,
) : TuningOpMode<List<Double>>(
    "Strafe Braking",
    "A tuner for finding the Strafe Braking Coefficients by strafing left and right at various speeds. Please ensure that you have plenty of room at least $distance inches to the left and right of the robot and space in front and behind the robot.",
    true,
) {
    private var POWERS = doubleArrayOf()
    var MAX_BRAKE_TIME = 7.0
    var trials = 10
    var maxPower = 1.0
    var minPower = 0.4
    var bias = 1.5
    var brakingPower = 0.001
    var IDLE_SECONDS = 1.0
    /** Stops the robot if it gets this many inches past the test's ends. */
    var OVERRUN = 24.0
    /** Stops the robot if it drifts this many inches across the test's direction. */
    var DRIFT = 48.0

    private val timer = ElapsedTime()
    private val velocityToBrakingDistance = mutableListOf<DoubleArray>()
    private var state = State.DRIVE
    private var iteration = 0
    private var direction = 0
    private var power = 0.0
    private lateinit var startPosition: Vector2D
    private var measuredVelocity = 0.0
    private var brakeLoops = 0

    override fun runTuningOpMode(): List<Double> {
        val localizer = localizerFunction.apply(hardwareMap)
        val drivetrain = drivetrainFunction.apply(hardwareMap)

        localizer.setPose(Pose.zero())
        localizer.update()

        POWERS = biasedGradient(trials, maxPower, minPower, bias)

        var coefficients: List<Double> = emptyList()

        Thread.sleep(1000)
        waitForStart()
        localizer.setPose(Pose.zero())
        localizer.update()
        timer.reset()
        val check = MotionCheck(false, 10.0)

        drivetrain.drive(DrivePowers(0.0, maxPower, 0.0), false)

        while (state != State.DONE && !isStopRequested) {
            localizer.update()
            if (Math.abs(localizer.pose().y()) > distance + OVERRUN || localizer.pose().y() < -OVERRUN || Math.abs(localizer.pose().x()) > DRIFT) {
                drivetrain.stop()
                throw IllegalStateException(String.format(Locale.US,
                    "stopped the robot at (%.0f, %.0f): more than %.0f in past the test's ends or %.0f in across them",
                    localizer.pose().x(), localizer.pose().y(), OVERRUN, DRIFT))
            }
            direction = if (iteration % 2 == 0) 1 else -1
            if (iteration < POWERS.size) {
                power = POWERS[iteration]
            }

            when (state) {
                State.DRIVE -> {
                    check.check(localizer, drivetrain)
                    if ((direction > 0 && Math.abs(localizer.pose().y()) > distance) ||
                        (direction < 0 && Math.abs(localizer.pose().y()) <= 6)
                    ) {
                        startPosition = localizer.pose().toVector2D()
                        measuredVelocity = localizer.velocity().toVector2D().magnitude()

                        brake(drivetrain, localizer)
                        state = State.BRAKE
                        brakeLoops = 0
                        timer.reset()
                    } else {
                        drive(drivetrain, localizer)
                    }
                }
                State.BRAKE -> {
                    if (localizer.velocity().toVector2D().y() * direction > 0.25 && timer.seconds() < MAX_BRAKE_TIME) {
                        brake(drivetrain, localizer)
                        brakeLoops++
                    } else {
                        collectTrialData(localizer, drivetrain)
                    }
                }
                State.WAIT -> {
                    drivetrain.stop()
                    if (timer.seconds() > IDLE_SECONDS) {
                        state = State.DRIVE
                        check.reset(localizer.pose(), direction)
                    }
                }
                State.DONE -> {}
            }
        }

        if (state == State.DONE) {
            val c = foresightBrakeFit(velocityToBrakingDistance)
            coefficients = listOf(c[0], c[1])
        }

        return coefficients
    }

    private fun drive(drivetrain: Drivetrain, localizer: Localizer) {
        drivetrain.drive(DrivePowers(0.0, power * direction, foresightHeadingPower(localizer, headingLinear, headingQuadratic, headingKP)), false)
    }

    private fun brake(drivetrain: Drivetrain, localizer: Localizer) {
        val headingPower = foresightHeadingPower(localizer, headingLinear, headingQuadratic, headingKP)
        var brake = -brakingPower * direction
        val minBrake = Math.abs(headingPower) + 0.001

        if (direction > 0) {
            brake = Math.min(brake, -minBrake)
        } else {
            brake = Math.max(brake, minBrake)
        }

        drivetrain.drive(DrivePowers(0.0, brake, headingPower), false)
    }

    private fun collectTrialData(localizer: Localizer, drivetrain: Drivetrain) {
        val endPosition = localizer.pose().toVector2D()
        val brakingDistance = endPosition.minus(startPosition).magnitude()

        velocityToBrakingDistance.add(doubleArrayOf(measuredVelocity, brakingDistance))

        iteration++

        if (iteration >= POWERS.size) {
            drivetrain.stop()
            state = State.DONE
        } else {
            state = State.WAIT
            timer.reset()
        }
    }

    private enum class State {
        DRIVE,
        BRAKE,
        WAIT,
        DONE,
    }

    companion object {
        private fun biasedGradient(count: Int, max: Double, min: Double, bias: Double): DoubleArray {
            if (count < 2) return doubleArrayOf(max)
            val values = DoubleArray(count)
            for (i in 0 until count) {
                val t = i.toDouble() / (count - 1)
                val curved = 1 - Math.pow(t, bias)
                values[i] = min + curved * (max - min)
            }
            return values
        }
    }
}
