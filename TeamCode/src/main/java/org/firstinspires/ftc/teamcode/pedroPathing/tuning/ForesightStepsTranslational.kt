package org.firstinspires.ftc.teamcode.pedroPathing.tuning

import com.pedropathing.drivetrain.DrivePowers
import com.pedropathing.drivetrain.Drivetrain
import com.pedropathing.localization.Localizer
import com.pedropathing.math.Pose
import com.pedropathing.tuning.autotune.TuningOpMode
import com.pedropathing.utils.Utils
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.util.ElapsedTime
import java.util.function.Function

/** Port of Quickstart d06a187 ForesightTuner.java ForwardTranslational. */
internal class ForwardTranslational(
    private val localizerFunction: Function<HardwareMap, Localizer>,
    private val drivetrainFunction: Function<HardwareMap, Drivetrain>,
) : TuningOpMode<List<Double>>(
    "Forward Translational",
    "A tuner for finding the Forward Translational kP coefficients using system identification. This will move around 12-24 inches in front of the robot and then stop.",
    false,
) {

    companion object {
        @JvmField var ALPHA_LARGE = 10.2
        @JvmField var ALPHA_SMALL = 6.2
        private const val VEL_AGGRESSIVENESS = 0.85
        private const val POWER = 0.4
        private const val RUNTIME = 1.2
        private const val SAMPLES = 15
    }

    private var tau = 0.0
    private var k = 0.0
    private var kV = 0.0
    private var kA = 0.0
    private var vMax = 0.0
    private val times = ArrayList<Double>()
    private val velocities = ArrayList<Double>()
    private val timer = ElapsedTime()
    private var done = false
    private var lastTime = 0.0

    override fun runTuningOpMode(): List<Double> {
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
        drivetrain.drive(DrivePowers(POWER, 0.0, 0.0), false)

        while (!done && !isStopRequested) {
            val now = timer.seconds()
            var dt = now - lastTime
            if (dt <= 0) dt = 1e-6
            lastTime = now

            localizer.update()

            if (!done) {
                times.add(timer.seconds())

                val forwardVelocity = Math.abs(localizer.twist().toVector2D().x())
                vMax = Math.max(vMax, forwardVelocity / POWER)

                velocities.add(forwardVelocity)

                if (timer.seconds() >= RUNTIME) {
                    done = true
                    systemIdentification()
                    drivetrain.drive(DrivePowers(0.0, 0.0, 0.0), false)
                } else {
                    drivetrain.drive(DrivePowers(POWER, 0.0, 0.0), false)
                }
            }
        }

        drivetrain.drive(DrivePowers(0.0, 0.0, 0.0), true)

        val kPLarge = calculateKP(ALPHA_LARGE)
        val kPSmall = calculateKP(ALPHA_SMALL)

        // kP_large, kP_small, coast kV, and brake kV (scaled by aggressiveness factor)
        return listOf(kPLarge, kPSmall, kV, kV * VEL_AGGRESSIVENESS)
    }

    private fun calculateKP(alpha: Double): Double {
        kV = 1.0 / k
        kA = tau / k
        return tau * alpha * alpha / k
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
        k = a / POWER

        val y = ArrayList<Double>()
        val x = ArrayList<Double>()
        for (i in 0 until n) {
            val vel = velocities[i] / POWER
            if (vel > 0.8 * k) continue
            if (vel < 0.1 * k) continue
            y.add(Math.log(k - vel))
            x.add(times[i])
        }
        val linReg = Utils.linearFit(x.toTypedArray(), y.toTypedArray())
        // With fewer than two samples between 10% and 80% the slope is NaN, which `== 0` let through.
        if (x.size < 2 || !linReg[1].isFinite() || linReg[1] >= 0) {
            throw IllegalArgumentException(
                "Failed calibration: only ${x.size} samples while the robot sped up."
            )
        }
        tau = -1.0 / linReg[1]
    }
}

/** Port of Quickstart d06a187 ForesightTuner.java StrafeTranslational. */
internal class StrafeTranslational(
    private val localizerFunction: Function<HardwareMap, Localizer>,
    private val drivetrainFunction: Function<HardwareMap, Drivetrain>,
    private val headingLinear: Double,
    private val headingQuadratic: Double,
    private val headingKP: Double,
) : TuningOpMode<List<Double>>(
    "Strafe Translational",
    "A tuner for finding the Strafe Translational kP coefficients using system identification. This will move around 12-24 inches to the left and right of the robot and then stop.",
    false,
) {

    companion object {
        @JvmField var ALPHA_LARGE = 10.2
        @JvmField var ALPHA_SMALL = 6.2
        private const val POWER = 0.4
        private const val RUNTIME = 1.2
        private const val SAMPLES = 15
    }

    private var tau = 0.0
    private var k = 0.0
    private var kV = 0.0
    private var kA = 0.0
    private var vMax = 0.0
    private val times = ArrayList<Double>()
    private val velocities = ArrayList<Double>()
    private val timer = ElapsedTime()
    private var done = false
    private var lastTime = 0.0

    override fun runTuningOpMode(): List<Double> {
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
        drivetrain.drive(DrivePowers(0.0, POWER, 0.0), false)

        while (!done && !isStopRequested) {
            val now = timer.seconds()
            var dt = now - lastTime
            if (dt <= 0) dt = 1e-6
            lastTime = now

            localizer.update()

            if (!done) {
                times.add(timer.seconds())

                val lateralVelocity = Math.abs(localizer.twist().toVector2D().y())
                vMax = Math.max(vMax, lateralVelocity / POWER)

                velocities.add(lateralVelocity)

                if (timer.seconds() >= RUNTIME) {
                    done = true
                    systemIdentification()
                    drivetrain.drive(DrivePowers(0.0, 0.0, 0.0), false)
                } else {
                    drivetrain.drive(
                        DrivePowers(
                            0.0,
                            POWER,
                            foresightHeadingPower(localizer, headingLinear, headingQuadratic, headingKP),
                        ),
                        false,
                    )
                }
            }
        }

        drivetrain.drive(DrivePowers(0.0, 0.0, 0.0), true)

        val kPLarge = calculateKP(ALPHA_LARGE)
        val kPSmall = calculateKP(ALPHA_SMALL)

        return listOf(kPLarge, kPSmall)
    }

    private fun calculateKP(alpha: Double): Double {
        kV = 1.0 / k
        kA = tau / k
        return tau * alpha * alpha / k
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
        k = a / POWER

        val y = ArrayList<Double>()
        val x = ArrayList<Double>()
        for (i in 0 until n) {
            val vel = velocities[i] / POWER
            if (vel > 0.8 * k) continue
            if (vel < 0.1 * k) continue
            y.add(Math.log(k - vel))
            x.add(times[i])
        }
        val linReg = Utils.linearFit(x.toTypedArray(), y.toTypedArray())
        // With fewer than two samples between 10% and 80% the slope is NaN, which `== 0` let through.
        if (x.size < 2 || !linReg[1].isFinite() || linReg[1] >= 0) {
            throw IllegalArgumentException(
                "Failed calibration: only ${x.size} samples while the robot sped up."
            )
        }
        tau = -1.0 / linReg[1]
    }
}
