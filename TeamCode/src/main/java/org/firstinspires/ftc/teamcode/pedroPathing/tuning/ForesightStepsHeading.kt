package org.firstinspires.ftc.teamcode.pedroPathing.tuning

import com.pedropathing.drivetrain.DrivePowers
import com.pedropathing.drivetrain.Drivetrain
import com.pedropathing.localization.Localizer
import com.pedropathing.math.Pose
import com.pedropathing.tuning.autotune.TuningOpMode
import com.pedropathing.utils.Angle
import com.pedropathing.utils.Utils
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.util.ElapsedTime
import java.util.function.Function

/** Port of Quickstart d06a187 ForesightTuner.java HeadingBraking. */
internal class HeadingBraking(
    private val localizerFunction: Function<HardwareMap, Localizer>,
    private val drivetrainFunction: Function<HardwareMap, Drivetrain>,
) : TuningOpMode<List<Double>>(
    "Heading Braking",
    "A tuner for finding the Heading Braking Coefficients. The robot will turn back at forth at various speed levels.",
    false,
) {

    companion object {
        private var POWERS = DoubleArray(0)
        @JvmField var MAX_BRAKE_TIME = 3.0 // seconds, the robot shouldn't take longer than this to brake

        @JvmField var trials = 12
        @JvmField var maxPower = 1.0
        @JvmField var minPower = 0.2
        @JvmField var bias = 1.5 // how much it favors doing trials with higher powers
        @JvmField var brakingPower = 0.001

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

    private val timer = ElapsedTime()

    private val velocityToBrakingDistance = ArrayList<DoubleArray>()
    private var state = State.DRIVE
    private var iteration = 0
    private var direction = 0
    private var power = 0.0

    private var startHeading = 0.0
    private var measuredVelocity = 0.0
    private var brakeLoops = 0
    private var totalHeading = 0.0
    private var previousHeading = 0.0

    override fun runTuningOpMode(): List<Double> {
        val localizer = localizerFunction.apply(hardwareMap)
        val drivetrain = drivetrainFunction.apply(hardwareMap)

        localizer.setPose(Pose.zero())
        localizer.update()

        var coefficients: List<Double> = emptyList()

        POWERS = biasedGradient(trials, maxPower, minPower, bias)

        Thread.sleep(1000)
        waitForStart()
        localizer.setPose(Pose.zero())
        localizer.update()
        timer.reset()

        while (state != State.DONE && !isStopRequested) {
            localizer.update()
            val currentHeading = localizer.pose().heading()
            totalHeading += Angle.normalizeSigned(currentHeading - previousHeading)
            previousHeading = currentHeading

            direction = if (iteration % 2 == 0) 1 else -1
            if (iteration < POWERS.size) {
                power = POWERS[iteration]
            }

            when (state) {
                State.DRIVE -> {
                    if (timer.seconds() > 2) {
                        startHeading = totalHeading
                        measuredVelocity = Math.abs(localizer.velocity().omega)

                        drivetrain.drive(DrivePowers(0.0, 0.0, -brakingPower * direction), false)
                        state = State.BRAKE
                        brakeLoops = 0
                        timer.reset()
                    } else {
                        drivetrain.drive(DrivePowers(0.0, 0.0, power * direction), false)
                    }
                }
                State.BRAKE -> {
                    if (Math.abs(localizer.velocity().omega) > 0.05 && timer.seconds() < MAX_BRAKE_TIME) {
                        drivetrain.drive(DrivePowers(0.0, 0.0, -brakingPower * direction), false)
                        brakeLoops++
                    } else {
                        if (brakeLoops == 0) {
                            drivetrain.stop()
                            throw IllegalStateException(
                                "the robot was not turning when trial ${iteration + 1} started braking. " +
                                    "Check the drive motors and that the localizer's heading updates."
                            )
                        }

                        val endHeading = totalHeading
                        val brakingDistance = Math.abs(endHeading - startHeading)

                        velocityToBrakingDistance.add(doubleArrayOf(measuredVelocity, brakingDistance))

                        iteration++

                        if (iteration >= POWERS.size) {
                            drivetrain.stop()

                            val c = foresightBrakeFit(velocityToBrakingDistance)
                            coefficients = listOf(c[0], c[1])

                            state = State.DONE
                        } else {
                            timer.reset()
                            state = State.DRIVE
                        }
                    }
                }
                State.DONE -> {}
            }
        }

        return coefficients
    }

    private enum class State {
        DRIVE,
        BRAKE,
        DONE
    }
}

/** Port of Quickstart d06a187 ForesightTuner.java HeadingTuner. */
internal class HeadingTuner(
    private val localizerFunction: Function<HardwareMap, Localizer>,
    private val drivetrainFunction: Function<HardwareMap, Drivetrain>,
) : TuningOpMode<Double>(
    "Heading Tuner",
    "A tuner for finding the Heading Tuning Coefficients using system identification. This will spin the robot in place for a couple seconds.",
    false,
) {

    companion object {
        private const val POWER = 0.4
        private const val RUNTIME = 1.2
        private const val SAMPLES = 15
        @JvmField var ALPHA = 12.0
    }

    private var tau = 0.0
    private var K = 0.0
    private var kV = 0.0
    private var kA = 0.0
    private var vMax = 0.0
    private val times = ArrayList<Double>()
    private val velocities = ArrayList<Double>()
    private val timer = ElapsedTime()
    private var done = false
    private var lastTime = 0.0

    override fun runTuningOpMode(): Double {
        val localizer = localizerFunction.apply(hardwareMap)
        val drivetrain = drivetrainFunction.apply(hardwareMap)

        localizer.setPose(Pose.zero())
        localizer.update()

        times.clear()
        velocities.clear()
        done = false
        vMax = 0.0
        lastTime = 0.0

        Thread.sleep(1000)
        waitForStart()
        localizer.setPose(Pose.zero())
        localizer.update()
        timer.reset()
        lastTime = timer.seconds()
        drivetrain.drive(DrivePowers(0.0, 0.0, POWER), false)

        while (!done && !isStopRequested) {
            val now = timer.seconds()
            var dt = now - lastTime
            if (dt <= 0) dt = 1e-6
            lastTime = now

            localizer.update()

            if (!done) {
                times.add(timer.seconds())

                val turnVel = Math.abs(localizer.velocity().omega)
                vMax = Math.max(vMax, turnVel / POWER)

                velocities.add(turnVel)

                if (timer.seconds() >= RUNTIME) {
                    done = true
                    systemIdentification()
                    drivetrain.drive(DrivePowers(0.0, 0.0, 0.0), false)
                } else {
                    drivetrain.drive(DrivePowers(0.0, 0.0, POWER), false)
                }
            }
        }

        drivetrain.drive(DrivePowers(0.0, 0.0, 0.0), true)
        return calculatekP(ALPHA)
    }

    private fun calculatekP(alpha: Double): Double {
        kV = 1 / K
        kA = tau / K
        return tau * alpha * alpha / K
    }

    private fun systemIdentification() {
        val n = times.size
        if (n < 4) {
            throw IllegalArgumentException("Failed calibration.")
        }

        val start = Math.max(0, n - SAMPLES)
        val samples = (n - start).toDouble()
        var sum = 0.0
        for (i in start until n) sum += velocities[i]
        val a = sum / samples
        K = a / POWER

        val y = ArrayList<Double>()
        val x = ArrayList<Double>()
        for (i in 0 until n) {
            val vel = velocities[i] / POWER
            if (vel > 0.8 * K) continue
            if (vel < 0.1 * K) continue
            y.add(Math.log(K - vel))
            x.add(times[i])
        }
        val linReg = Utils.linearFit(
            x.toTypedArray(),
            y.toTypedArray(),
        )
        // With fewer than two samples between 10% and 80% the slope is NaN, which `== 0` let through.
        if (x.size < 2 || !linReg[1].isFinite() || linReg[1] >= 0) {
            throw IllegalArgumentException(
                "Failed calibration: only ${x.size} samples while the robot sped up."
            )
        }
        tau = -1.0 / linReg[1]
    }
}
