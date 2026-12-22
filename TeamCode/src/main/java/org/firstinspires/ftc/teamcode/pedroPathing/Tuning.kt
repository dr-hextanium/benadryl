@file:JvmName("Tuning")

/*
 * Pedro Pathing 3.0.2 tuning, on the AutoTune web UI from com.pedropathing:tuning:1.0.3.
 *
 * Connect to the robot's Wi-Fi and open http://192.168.43.1:10158. Each @Tuner function below is
 * one procedure in that page; AutoTune runs it as a temporary "Pedro Tuning" OpMode. Procedures are
 * Kotlin ports of Quickstart master (d06a187) procedures/, in pedroPathing/tuning/. Every procedure
 * loads tuning.json first and saves its result there (TuningResults), so every OpMode picks it up
 * at the next init; the generated config code is still shown, but nobody needs to paste it.
 *
 * TunerScanner (AutoTune) needs each @Tuner method static, no arguments, returning exactly
 * Procedure: top-level functions in this file compile to static methods of class `Tuning`.
 *
 * The Driver Station side is [PedroTuningInfo] (group "Pedro").
 *
 * Order (docs/TUNING_PEDRO.md): Mecanum, Pinpoint, Foresight, then Tests.
 */
package org.firstinspires.ftc.teamcode.pedroPathing

import com.pedropathing.algorithm.Algorithm
import com.pedropathing.algorithm.Foresight
import com.pedropathing.drivetrain.Drivetrain
import com.pedropathing.localization.Localizer
import com.pedropathing.revhub.drivetrains.Mecanum
import com.pedropathing.revhub.localizers.PinpointLocalizer
import com.pedropathing.tuning.autotune.Procedure
import com.pedropathing.tuning.autotune.Tuner
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.teamcode.core.Tunables
import org.firstinspires.ftc.teamcode.pedroPathing.tuning.ForesightTuner
import org.firstinspires.ftc.teamcode.pedroPathing.tuning.MecanumTuner
import org.firstinspires.ftc.teamcode.pedroPathing.tuning.PinpointTuner
import org.firstinspires.ftc.teamcode.pedroPathing.tuning.Tests
import java.util.function.Function
import java.util.function.Supplier

/** Benadryl's drivetrain, from Constants (directions from DriveMotorDirections, `frontLeft.reversed` and so on). */
private val drivetrain = Function<HardwareMap, Drivetrain> { hw -> Mecanum(hw, Constants.mecanumConfig()) }

/** Benadryl's Pinpoint with the saved offsets and directions (full bulk read: tuners read raw values). */
private val localizer = Function<HardwareMap, Localizer> { hw -> PinpointLocalizer(hw, Constants.pinpointConfig(zeroPodOffsets = false)) }

/** A Foresight built from the saved values, fresh each call. */
private val algorithm = Supplier<Algorithm> { Foresight(Constants.foresightConfig()) }

@Tuner(name = "1. Mecanum")
fun mecanumTuner(): Procedure = MecanumTuner()

@Tuner(name = "2. Pinpoint")
fun pinpointTuner(): Procedure = PinpointTuner(drivetrain)

@Tuner(name = "3. Foresight")
fun foresightTuner(): Procedure = ForesightTuner(localizer, drivetrain)

@Tuner(name = "4. Tests")
fun tests(): Procedure = Tests(drivetrain, localizer, algorithm)

/**
 * Driver Station entry for tuning: shows where AutoTune lives and the values the robot will use.
 * Panels is used only in tuning OpModes (R704D).
 */
@TeleOp(name = "Pedro Tuning (AutoTune)", group = "Pedro")
class PedroTuningInfo : OpMode() {
    private var loadError: String? = null

    override fun init() {
        loadError = Tunables.load().error
    }

    override fun init_loop() = show()

    override fun loop() = show()

    private fun show() {
        loadError?.let { telemetry.addLine("!! tuning.json: $it") }
        telemetry.addLine("Tune in a browser on the robot Wi-Fi: http://192.168.43.1:10158")
        telemetry.addLine("Order: 1. Mecanum, 2. Pinpoint, 3. Foresight, 4. Tests. Results save to tuning.json.")
        telemetry.addData("Foresight tuned", if (Constants.foresightTuned) "yes" else "NO: placeholders, autos capped at %.0f%% speed".format(Constants.untunedMaxPathSpeed * 100))
        telemetry.addData("Top speed fwd/strafe (in/s)", "%.1f / %.1f", Constants.maxForwardVelocity, Constants.maxStrafeVelocity)
        telemetry.addData("Pods forwardPodY / strafePodX (in)", "%.2f / %.2f (CAD 2.52 / -5.69)", Constants.forwardPodY, Constants.strafePodX)
        telemetry.addData("Pod reversed fwd/strafe", "%b / %b", Constants.forwardEncoderReversed, Constants.strafeEncoderReversed)
        telemetry.update()
    }
}
