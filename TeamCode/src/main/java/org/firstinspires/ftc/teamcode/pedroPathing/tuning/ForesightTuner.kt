package org.firstinspires.ftc.teamcode.pedroPathing.tuning

import com.pedropathing.drivetrain.DrivePowers
import com.pedropathing.drivetrain.Drivetrain
import com.pedropathing.localization.Localizer
import com.pedropathing.math.Pose
import com.pedropathing.math.Vector2D
import com.pedropathing.tuning.autotune.Inputs
import com.pedropathing.tuning.autotune.Procedure
import com.pedropathing.tuning.autotune.TuningOpMode
import com.pedropathing.utils.Angle
import com.pedropathing.utils.Control
import com.pedropathing.utils.Utils
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.util.ElapsedTime
import java.util.ArrayDeque
import java.util.function.Function
import kotlin.math.abs
import kotlin.math.max
import kotlin.math.min
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.TunerKeys

/**
 * Kotlin port of Quickstart master (d06a187) procedures/ForesightTuner.java: heading braking and
 * heading kP, max achievable forward and strafe velocity, natural forward and strafe deceleration,
 * forward and strafe braking, and forward and strafe translational kP and kV. Each step runs as its
 * own OpMode, and a step that measures NaN, infinity, a negative value or a value above the limit
 * stops the tuning with a message instead of feeding bad numbers into the next step.
 *
 * Saves to tuning.json, read at the next init: `pedro.maxForwardVelocity`, `pedro.maxStrafeVelocity`,
 * `pedro.naturalForwardDeceleration`, `pedro.naturalStrafeDeceleration`, `pedro.headingBrakeLinear`,
 * `pedro.headingBrakeQuadratic`, `pedro.foresightHeadingP`, `pedro.forwardBrakeLinear`,
 * `pedro.forwardBrakeQuadratic`, `pedro.strafeBrakeLinear`, `pedro.strafeBrakeQuadratic`,
 * `pedro.forwardTranslationalPrimaryP`, `pedro.forwardTranslationalSecondaryP`,
 * `pedro.strafeTranslationalPrimaryP`, `pedro.strafeTranslationalSecondaryP`, `pedro.coastKV`,
 * `pedro.brakeKV` and `pedro.foresightTuned`. The generated Java config code is still shown in the
 * AutoTune results.
 */
class ForesightTuner(
    private val localizerFunction: Function<HardwareMap, Localizer>,
    private val drivetrainFunction: Function<HardwareMap, Drivetrain>,
) : Procedure("Foresight Tuner", "A procedure for tuning the Foresight Algorithm.") {

    companion object {
        private const val MAX_HEADING_KP = 5.0
        private const val MAX_TRANSLATIONAL_KP = 3.0
    }

    override fun run() {
        TuningResults.begin()
        val headingBraking = step(HeadingBraking(localizerFunction, drivetrainFunction))
        if (headingBraking.size < 2) abort("Heading Braking stopped before it finished. Run the tuner again.")
        var heading = step(HeadingTuner(localizerFunction, drivetrainFunction))

        heading = measured("Heading Tuner", "heading kP", heading, MAX_HEADING_KP)
        val headingLinear = measured("Heading Braking", "the linear coefficient", headingBraking[0], false)
        val headingQuadratic = measured("Heading Braking", "the quadratic coefficient", headingBraking[1], false)

        val distanceInput = inputs("Distance", "The distance to drive in inches for the Max Achievable Forward and Strafe Identifiers")
        val distance = distanceInput.d("Distance").withDefault(48.0)
        awaitInputs(distanceInput)

        val forwardVelocity = step(ForwardVelocity(localizerFunction, drivetrainFunction, distance.get()))
        val strafeVelocity = step(StrafeVelocity(localizerFunction, drivetrainFunction, headingLinear, headingQuadratic, heading, distance.get()))

        measured("Max Forward Velocity", "the max forward velocity", forwardVelocity, true)
        measured("Max Strafe Velocity", "the max strafe velocity", strafeVelocity, true)

        val velocityInput = inputs("Velocity", "The velocity to drive to in inches for the Max Achievable Forward and Strafe Deceleration Identifiers")
        val velocity = velocityInput.d("Velocity").withDefault(30.0)
        awaitInputs(velocityInput)

        val forwardDeceleration = step(ForwardDeceleration(localizerFunction, drivetrainFunction, min(velocity.get(), 0.8 * forwardVelocity)))
        val strafeDeceleration = step(StrafeDeceleration(localizerFunction, drivetrainFunction, headingLinear, headingQuadratic, heading, min(velocity.get(), 0.8 * strafeVelocity)))

        val distanceBrakingInput = inputs("Distance", "The distance to drive in inches for the Forward and Strafe Braking Identifiers. Distance must be at least 15 inches for accurate results.")
        val distanceBraking = distanceBrakingInput.d("Distance").withDefault(36.0)
        awaitInputs(distanceBrakingInput)
        val safeDistanceBraking = max(distanceBraking.get(), 15.0)

        val forwardBraking = step(ForwardBraking(localizerFunction, drivetrainFunction, headingLinear, headingQuadratic, heading, safeDistanceBraking))
        if (forwardBraking.size < 2) abort("Forward Braking stopped before it finished. Run the tuner again.")
        val strafeBraking = step(StrafeBraking(localizerFunction, drivetrainFunction, headingLinear, headingQuadratic, heading, safeDistanceBraking))
        if (strafeBraking.size < 2) abort("Strafe Braking stopped before it finished. Run the tuner again.")

        val forwardLinear = forwardBraking[0]
        val forwardQuadratic = forwardBraking[1]
        val strafeLinear = strafeBraking[0]
        val strafeQuadratic = strafeBraking[1]

        val forwardTranslational = step(ForwardTranslational(localizerFunction, drivetrainFunction))
        val strafeTranslational = step(StrafeTranslational(localizerFunction, drivetrainFunction, headingLinear, headingQuadratic, heading))

        val forwardTranslationalPrimary = forwardTranslational[0]
        val forwardTranslationalSecondary = forwardTranslational[1]
        val coast = forwardTranslational[2]
        val brake = forwardTranslational[3]

        val strafeTranslationalPrimary = strafeTranslational[0]
        val strafeTranslationalSecondary = strafeTranslational[1]

        measured("Forward Deceleration", "the natural forward deceleration", forwardDeceleration, true)
        measured("Strafe Deceleration", "the natural strafe deceleration", strafeDeceleration, true)
        measured("Forward Braking", "the linear coefficient", forwardLinear, false)
        measured("Forward Braking", "the quadratic coefficient", forwardQuadratic, false)
        measured("Strafe Braking", "the linear coefficient", strafeLinear, false)
        measured("Strafe Braking", "the quadratic coefficient", strafeQuadratic, false)
        measured("Forward Translational", "the primary kP", forwardTranslationalPrimary, MAX_TRANSLATIONAL_KP)
        measured("Forward Translational", "the secondary kP", forwardTranslationalSecondary, MAX_TRANSLATIONAL_KP)
        measured("Strafe Translational", "the primary kP", strafeTranslationalPrimary, MAX_TRANSLATIONAL_KP)
        measured("Strafe Translational", "the secondary kP", strafeTranslationalSecondary, MAX_TRANSLATIONAL_KP)
        measured("Forward Translational", "coast kV", coast, false)
        measured("Forward Translational", "brake kV", brake, false)

        result("maxAchievableForwardVelocity", forwardVelocity)
        result("maxAchievableStrafeVelocity", strafeVelocity)
        result("naturalForwardDeceleration", forwardDeceleration)
        result("naturalStrafeDeceleration", strafeDeceleration)
        result("headingBrakingLinearCoefficient", headingLinear)
        result("headingBrakingQuadraticCoefficient", headingQuadratic)
        result("heading kP", heading)
        result("forwardBrakingLinearCoefficient", forwardLinear)
        result("forwardBrakingQuadraticCoefficient", forwardQuadratic)
        result("strafeBrakingLinearCoefficient", strafeLinear)
        result("strafeBrakingQuadraticCoefficient", strafeQuadratic)
        result("forwardTranslational Primary kP", forwardTranslationalPrimary)
        result("forwardTranslational Secondary kP", forwardTranslationalSecondary)
        result("strafeTranslational Primary kP", strafeTranslationalPrimary)
        result("strafeTranslational Secondary kP", strafeTranslationalSecondary)
        result("coast kV", coast)
        result("brake kV", brake)

        val saved = TuningResults.save(mapOf(
            TunerKeys.PEDRO_MAX_FORWARD_VELOCITY to forwardVelocity,
            TunerKeys.PEDRO_MAX_STRAFE_VELOCITY to strafeVelocity,
            TunerKeys.PEDRO_NATURAL_FORWARD_DECELERATION to forwardDeceleration,
            TunerKeys.PEDRO_NATURAL_STRAFE_DECELERATION to strafeDeceleration,
            TunerKeys.PEDRO_HEADING_BRAKE_LINEAR to headingLinear,
            TunerKeys.PEDRO_HEADING_BRAKE_QUADRATIC to headingQuadratic,
            TunerKeys.PEDRO_FORESIGHT_HEADING_P to heading,
            TunerKeys.PEDRO_FORWARD_BRAKE_LINEAR to forwardLinear,
            TunerKeys.PEDRO_FORWARD_BRAKE_QUADRATIC to forwardQuadratic,
            TunerKeys.PEDRO_STRAFE_BRAKE_LINEAR to strafeLinear,
            TunerKeys.PEDRO_STRAFE_BRAKE_QUADRATIC to strafeQuadratic,
            TunerKeys.PEDRO_FORWARD_TRANSLATIONAL_PRIMARY_P to forwardTranslationalPrimary,
            TunerKeys.PEDRO_FORWARD_TRANSLATIONAL_SECONDARY_P to forwardTranslationalSecondary,
            TunerKeys.PEDRO_STRAFE_TRANSLATIONAL_PRIMARY_P to strafeTranslationalPrimary,
            TunerKeys.PEDRO_STRAFE_TRANSLATIONAL_SECONDARY_P to strafeTranslationalSecondary,
            TunerKeys.PEDRO_COAST_KV to coast,
            TunerKeys.PEDRO_BRAKE_KV to brake,
            TunerKeys.PEDRO_FORESIGHT_TUNED to true,
        ))
        result("tuning.json", TuningResults.status(saved))

        code(Language.JAVA,
            "public static ForesightConfig foresightConfig = new ForesightConfig(\n" +
                "            c -> {\n" +
                "                Controller primaryTranslationalForward = Controller.proportional(" + forwardTranslationalPrimary + ");\n" +
                "                Controller secondaryTranslationalForward = Controller.proportional(" + forwardTranslationalSecondary + ");\n" +
                "                Controller primaryTranslationalLateral = Controller.proportional(" + strafeTranslationalPrimary + ");\n" +
                "                Controller secondaryTranslationalLateral = Controller.proportional(" + strafeTranslationalSecondary + ");\n" +
                "\n" +
                "                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));\n" +
                "                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));\n" +
                "\n" +
                "                c.coast.set(Controller.proportionalFeedforward(" + coast + "));\n" +
                "                c.brake.set(Controller.proportionalFeedforward(" + brake + "));\n" +
                "\n" +
                "                c.headingFeedback.set(Controller.proportional(" + heading + "));\n" +
                "                c.headingBrakeCoefficients.set(Vector2D.cartesian(" + headingLinear + ", " + headingQuadratic + "));\n" +
                "\n" +
                "                c.linearBrakeCoefficients.set(Matrix.diag(" + forwardLinear + ", " + strafeLinear + "));\n" +
                "                c.quadraticBrakeCoefficients.set(Matrix.diag(" + forwardQuadratic + ", " + strafeQuadratic + "));\n" +
                "\n" +
                "                c.maxAchievableForwardVelocity.set(" + forwardVelocity + ");\n" +
                "                c.maxAchievableStrafeVelocity.set(" + strafeVelocity + ");\n" +
                "                c.naturalForwardDeceleration.set(" + forwardDeceleration + ");\n" +
                "                c.naturalStrafeDeceleration.set(" + strafeDeceleration + ");\n" +
                "            }\n" +
                "    );")
    }

    /**
     * Runs one step. If it fails, the tuning stops with the step's name and reason instead of the
     * exception ending the procedure without a message.
     */
    private fun <T> step(opMode: TuningOpMode<T>): T {
        try {
            return runOpMode(opMode)
        } catch (e: RuntimeException) {
            abort(opMode.name + " failed: " + e.message)
            error("unreachable") // abort() always throws
        }
    }

    /**
     * A measured value that later steps drive with, or that goes into the generated config. Stops the
     * tuning if it is NaN, infinite or negative, or zero where it must be positive. A NaN heading kP,
     * for example, made every power the braking steps sent NaN; CachedMotor ignores NaN powers, so the
     * motors kept their last power and the robot drove off.
     */
    private fun measured(stepName: String, name: String, value: Double, positive: Boolean): Double {
        if (!value.isFinite() || value < 0.0 || (positive && value == 0.0)) {
            abort(stepName + " measured " + name + " = " + value + ", which can't be used. Run the tuner again.")
        }
        return value
    }

    private fun measured(stepName: String, name: String, value: Double, max: Double): Double {
        measured(stepName, name, value, true)
        if (value > max) {
            abort(stepName + " measured " + name + " = " + value + ", which is too high. Check the localization and run the tuner again.")
        }
        return value
    }
}

internal fun foresightHeadingPower(localizer: Localizer, headingLinear: Double, headingQuadratic: Double, headingKP: Double): Double {
    val angularVel = localizer.velocity().omega
    val brakeDist = headingLinear * angularVel +
        headingQuadratic * angularVel * angularVel * Math.signum(angularVel)
    val headingError = Angle.normalizeSigned(-localizer.pose().heading())
    val error = Angle.normalizeSigned(headingError - brakeDist)
    return Utils.clamp(Control.clampBrakingPower(headingKP * error / 2, angularVel, 0.3), -0.5, 0.5)
}

internal fun foresightBrakeFit(samples: List<DoubleArray>): DoubleArray {
    val c = Utils.quadraticFit(samples)
    if (c[0] >= 0 && c[1] >= 0) return c

    val linear = c[0] >= 0
    var sum = 0.0
    var squares = 0.0
    for (sample in samples) {
        val x = if (linear) sample[0] else sample[0] * sample[0]
        sum += x * sample[1]
        squares += x * x
    }
    return if (linear) doubleArrayOf(sum / squares, 0.0) else doubleArrayOf(0.0, sum / squares)
}
