package org.firstinspires.ftc.teamcode.opmode.tune

import android.graphics.Color
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.AnalogInput
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DigitalChannel
import com.qualcomm.robotcore.hardware.DistanceSensor
import com.qualcomm.robotcore.hardware.HardwareDevice
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.IMU
import com.qualcomm.robotcore.hardware.NormalizedColorSensor
import com.qualcomm.robotcore.hardware.TouchSensor
import com.qualcomm.robotcore.hardware.VoltageSensor
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit

/**
 * Live readout of every sensor in the active configuration, one page per sensor kind.
 * Nothing is written to hardware except IMU initialization and color sensor gain.
 */
@TeleOp(name = "Sensor Dashboard", group = "Util")
class SensorDashboard : OpMode() {
    private class Named<T>(val name: String, val device: T)

    private enum class Page(val title: String) {
        DISTANCE("Distance"),
        COLOR("Color"),
        DIGITAL("Digital / touch"),
        ANALOG("Analog"),
        IMU("IMU"),
        ENCODERS("Motor encoders"),
        VOLTAGE("Battery"),
    }

    private lateinit var hubs: List<LynxModule>
    private lateinit var distances: List<Named<DistanceSensor>>
    private lateinit var colors: List<Named<NormalizedColorSensor>>
    private lateinit var touches: List<Named<TouchSensor>>
    private lateinit var digitals: List<Named<DigitalChannel>>
    private lateinit var analogs: List<Named<AnalogInput>>
    private lateinit var imus: List<Named<IMU>>
    private lateinit var motors: List<Named<DcMotorEx>>
    private lateinit var voltages: List<Named<VoltageSensor>>

    private var page = 0
    private var gain = DEFAULT_GAIN
    private var prevLeft = false
    private var prevRight = false
    private var prevLb = false
    private var prevRb = false
    private var prevCross = false
    private val hsv = FloatArray(3)

    override fun init() {
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE)
        hubs = hardwareMap.getAll(LynxModule::class.java)
        hubs.forEach { it.bulkCachingMode = LynxModule.BulkCachingMode.MANUAL }

        distances = hardwareMap.named(DistanceSensor::class.java)
        colors = hardwareMap.named(NormalizedColorSensor::class.java)
        touches = hardwareMap.named(TouchSensor::class.java)
        digitals = hardwareMap.named(DigitalChannel::class.java)
        analogs = hardwareMap.named(AnalogInput::class.java)
        imus = hardwareMap.named(IMU::class.java)
        motors = hardwareMap.named(DcMotorEx::class.java)
        voltages = hardwareMap.named(VoltageSensor::class.java)

        val orientation = RevHubOrientationOnRobot(
            RevHubOrientationOnRobot.LogoFacingDirection.UP,
            RevHubOrientationOnRobot.UsbFacingDirection.FORWARD,
        )
        imus.forEach { it.device.initialize(IMU.Parameters(orientation)) }
        colors.forEach { it.device.gain = gain }
    }

    override fun init_loop() = loop()

    override fun loop() {
        hubs.forEach { it.clearBulkCache() }
        handleInput()

        val current = Page.entries[page]
        telemetry.addLine("Page ${page + 1}/${Page.entries.size}: ${current.title}")
        telemetry.addLine("dpad L/R page | cross reset IMU yaw | LB/RB color gain")
        telemetry.addLine()
        when (current) {
            Page.DISTANCE -> showDistance()
            Page.COLOR -> showColor()
            Page.DIGITAL -> showDigital()
            Page.ANALOG -> showAnalog()
            Page.IMU -> showImu()
            Page.ENCODERS -> showEncoders()
            Page.VOLTAGE -> showVoltage()
        }
        telemetry.update()
    }

    private fun handleInput() {
        val pad = gamepad1
        if (pad.dpad_left && !prevLeft) page = (page + Page.entries.size - 1) % Page.entries.size
        if (pad.dpad_right && !prevRight) page = (page + 1) % Page.entries.size
        if (pad.left_bumper && !prevLb) setGain(gain / GAIN_STEP)
        if (pad.right_bumper && !prevRb) setGain(gain * GAIN_STEP)
        if (pad.cross && !prevCross) imus.forEach { it.device.resetYaw() }
        prevLeft = pad.dpad_left
        prevRight = pad.dpad_right
        prevLb = pad.left_bumper
        prevRb = pad.right_bumper
        prevCross = pad.cross
    }

    private fun setGain(value: Float) {
        gain = value.coerceIn(MIN_GAIN, MAX_GAIN)
        colors.forEach { it.device.gain = gain }
    }

    private fun showDistance() {
        if (distances.isEmpty()) return none()
        distances.forEach {
            val mm = it.device.getDistance(DistanceUnit.MM)
            val text = if (mm >= DistanceSensor.distanceOutOfRange) "out of range" else "%7.1f mm".format(mm)
            telemetry.addLine("%-16s %s".format(it.name, text))
        }
    }

    private fun showColor() {
        if (colors.isEmpty()) return none()
        telemetry.addLine("gain %.1f".format(gain))
        colors.forEach {
            val c = it.device.normalizedColors
            Color.colorToHSV(c.toColor(), hsv)
            telemetry.addLine(it.name)
            telemetry.addLine("  r %.3f g %.3f b %.3f a %.3f".format(c.red, c.green, c.blue, c.alpha))
            telemetry.addLine("  hue %5.1f sat %.2f val %.2f".format(hsv[0], hsv[1], hsv[2]))
        }
    }

    private fun showDigital() {
        if (touches.isEmpty() && digitals.isEmpty()) return none()
        touches.forEach {
            telemetry.addLine("%-16s touch %s (%.2f)".format(it.name, it.device.isPressed, it.device.value))
        }
        digitals.forEach {
            telemetry.addLine("%-16s %-6s %s".format(it.name, it.device.mode, if (it.device.state) "HIGH" else "LOW"))
        }
    }

    private fun showAnalog() {
        if (analogs.isEmpty()) return none()
        analogs.forEach {
            val v = it.device.voltage
            val max = it.device.maxVoltage
            telemetry.addLine("%-16s %.3f V / %.2f  (%5.1f deg)".format(it.name, v, max, v / max * 360.0))
        }
    }

    private fun showImu() {
        if (imus.isEmpty()) return none()
        telemetry.addLine("Initialized as logo UP, USB FORWARD")
        imus.forEach {
            val angles = it.device.robotYawPitchRollAngles
            val rates = it.device.getRobotAngularVelocity(AngleUnit.DEGREES)
            telemetry.addLine(it.name)
            telemetry.addLine(
                "  yaw %7.2f pitch %7.2f roll %7.2f".format(
                    angles.getYaw(AngleUnit.DEGREES),
                    angles.getPitch(AngleUnit.DEGREES),
                    angles.getRoll(AngleUnit.DEGREES),
                ),
            )
            telemetry.addLine(
                "  rate z %7.1f x %7.1f y %7.1f deg/s".format(
                    rates.zRotationRate,
                    rates.xRotationRate,
                    rates.yRotationRate,
                ),
            )
        }
    }

    private fun showEncoders() {
        if (motors.isEmpty()) return none()
        motors.forEach {
            telemetry.addLine(
                "%-16s p%d %8d tk %8.0f tk/s".format(
                    it.name,
                    it.device.portNumber,
                    it.device.currentPosition,
                    it.device.velocity,
                ),
            )
        }
    }

    private fun showVoltage() {
        if (voltages.isEmpty()) return none()
        voltages.forEach { telemetry.addLine("%-16s %.2f V".format(it.name, it.device.voltage)) }
    }

    private fun none() {
        telemetry.addLine("None in the active configuration")
    }

    private fun <T : HardwareDevice> HardwareMap.named(type: Class<T>): List<Named<T>> =
        getAll(type)
            .distinctBy { System.identityHashCode(it) }
            .map { Named(getNamesOf(it).firstOrNull() ?: it.deviceName, it) }
            .sortedBy { it.name }

    private companion object {
        const val DEFAULT_GAIN = 2f
        const val GAIN_STEP = 1.5f
        const val MIN_GAIN = 1f
        const val MAX_GAIN = 100f
    }
}
