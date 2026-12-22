package org.firstinspires.ftc.teamcode.pedroPathing.tuning

import com.pedropathing.tuning.autotune.Display
import com.pedropathing.tuning.autotune.Display.FourWheelBot.Wheel
import com.pedropathing.tuning.autotune.DisplayName
import com.pedropathing.tuning.autotune.Procedure
import com.pedropathing.tuning.autotune.TuningOpMode
import com.qualcomm.robotcore.hardware.DcMotor
import org.firstinspires.ftc.teamcode.core.HardwareNames
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.TunerKeys

internal enum class SpinDirection {
    @DisplayName("Forward") FORWARD,
    @DisplayName("Reversed") REVERSE,
}

/**
 * Kotlin port of Quickstart master (d06a187) procedures/MecanumTuner.java: spins each drive motor
 * and asks which way it turned.
 *
 * Changes: motor names default to [HardwareNames.Drive]; the answers are saved under the
 * catalog's direction keys ([TunerKeys.motorReversedKey], `frontLeft.reversed` and so on), which
 * Constants.mecanumConfig and DirectMecanum read at the next init. A motor picked under another
 * name has no key any code reads, so it is reported and not saved.
 */
class MecanumTuner : Procedure("Mecanum Tuner", "A procedure to find the directions of mecanum wheels.") {
    override fun run() {
        TuningResults.begin()
        val motorNames = inputs("Mecanum Motor Names", "Enter the names in HardwareMap of your drivetrain motors.")
        val frontLeftName = motorNames.s("Front Left Name").withDefault(HardwareNames.Drive.FRONT_LEFT)
        val frontRightName = motorNames.s("Front Right Name").withDefault(HardwareNames.Drive.FRONT_RIGHT)
        val backLeftName = motorNames.s("Back Left Name").withDefault(HardwareNames.Drive.BACK_LEFT)
        val backRightName = motorNames.s("Back Right Name").withDefault(HardwareNames.Drive.BACK_RIGHT)
        awaitInputs(motorNames)

        confirmation(
            "Motor Directions",
            "Each drivetrain motor will spin, one at a time. After each one, you will enter whether it spun forward or reversed. You may use the interactive diagram to see which wheel should be spinning and which direction is forward.",
        )

        val frontLeftDirection = testMotor(Wheel.FRONT_LEFT, "Front Left", frontLeftName.get())
        val frontRightDirection = testMotor(Wheel.FRONT_RIGHT, "Front Right", frontRightName.get())
        val backLeftDirection = testMotor(Wheel.BACK_LEFT, "Back Left", backLeftName.get())
        val backRightDirection = testMotor(Wheel.BACK_RIGHT, "Back Right", backRightName.get())

        result("frontLeftName", frontLeftName.get())
        result("frontRightName", frontRightName.get())
        result("backLeftName", backLeftName.get())
        result("backRightName", backRightName.get())
        result("frontLeftDirection", frontLeftDirection)
        result("frontRightDirection", frontRightDirection)
        result("backLeftDirection", backLeftDirection)
        result("backRightDirection", backRightDirection)

        val answers = listOf(
            frontLeftName.get() to frontLeftDirection, frontRightName.get() to frontRightDirection,
            backLeftName.get() to backLeftDirection, backRightName.get() to backRightDirection,
        )
        val values = LinkedHashMap<String, Any>()
        for ((name, direction) in answers) {
            val key = TunerKeys.motorReversedKey(name)
            if (key == null) result("not saved", "$name is not a drive motor name in HardwareNames") else values[key] = direction == SpinDirection.REVERSE
        }
        result("tuning.json", TuningResults.status(values.isNotEmpty() && TuningResults.save(values)))

        code(
            Language.JAVA,
            "public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {\n" +
                "    c.frontLeftName.set(\"" + frontLeftName.get() + "\");\n" +
                "    c.frontRightName.set(\"" + frontRightName.get() + "\");\n" +
                "    c.backLeftName.set(\"" + backLeftName.get() + "\");\n" +
                "    c.backRightName.set(\"" + backRightName.get() + "\");\n" +
                "    c.frontLeftDirection.set(DcMotorSimple.Direction." + frontLeftDirection + ");\n" +
                "    c.frontRightDirection.set(DcMotorSimple.Direction." + frontRightDirection + ");\n" +
                "    c.backLeftDirection.set(DcMotorSimple.Direction." + backLeftDirection + ");\n" +
                "    c.backRightDirection.set(DcMotorSimple.Direction." + backRightDirection + ");\n" +
                "});",
        )
    }

    private fun testMotor(wheel: Wheel, displayName: String, hardwareName: String): SpinDirection {
        var correctMotor = false
        var direction = SpinDirection.FORWARD

        withDisplay(Display.fourWheelBot(wheel, false)) {
            runOpMode(SpinMotor(displayName, hardwareName))

            val inputs = inputs(displayName, "Determine the " + displayName.lowercase() + " motor direction.")
            val correctMotorField = inputs.b("Did the " + displayName.lowercase() + " motor spin?").withDefault(true)
            val directionField = inputs.e("Which way did the motor spin?", SpinDirection::class.java)
            awaitInputs(inputs)

            correctMotor = correctMotorField.get()
            direction = directionField.get()
        }

        if (!correctMotor) {
            abort("The wrong motor spun. Check that your motors are plugged into the correct ports, and that they are configured correctly. Then, try again.")
        }
        return direction
    }
}

private class SpinMotor(displayName: String, private val hardwareName: String) : TuningOpMode<Unit?>(
    displayName,
    "The " + displayName.lowercase() + " motor will spin. The interactive diagram shows which way is forward. Click stop when you know if it is spinning forward or reversed.",
    true,
) {
    override fun runTuningOpMode(): Unit? {
        val motor: DcMotor = hardwareMap.dcMotor.get(hardwareName)
        waitForStart()
        motor.power = 0.5
        while (opModeIsActive()) {
            idle()
        }
        motor.power = 0.0
        return null
    }
}
