package org.firstinspires.ftc.teamcode.opmode.tune

import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DistanceSensor
import com.qualcomm.robotcore.hardware.HardwareDevice
import com.qualcomm.robotcore.hardware.IMU
import com.qualcomm.robotcore.hardware.NormalizedColorSensor
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit

/**
 * Hub health: input and 5 V rail voltage, total, I2C and GPIO current, firmware, serial numbers,
 * and per-motor current. The SDK does not expose the I2C bus speed, so cross measures the real
 * cost of one read on each I2C sensor instead. Every value here is a blocking hub command, so the
 * screen refreshes twice a second rather than every loop.
 */
@TeleOp(name = "Hub Status", group = "Util")
class HubStatus : OpMode() {
    private class I2cDevice(val name: String, val kind: String, val read: () -> Unit) {
        var meanMs = Double.NaN
        var maxMs = Double.NaN
    }

    private lateinit var hubs: List<LynxModule>
    private lateinit var motors: List<Pair<String, DcMotorEx>>
    private lateinit var i2cDevices: List<I2cDevice>
    private val refresh = ElapsedTime()
    private var hubCommandMs = Double.NaN
    private var prevCross = false

    override fun init() {
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE)
        hubs = hardwareMap.getAll(LynxModule::class.java).sortedBy { !it.isParent }
        motors = hardwareMap.getAll(DcMotorEx::class.java)
            .distinctBy { System.identityHashCode(it) }
            .map { nameOf(it) to it }
            .sortedBy { it.first }
        i2cDevices = collectI2cDevices()
        refresh.reset()
        render()
    }

    override fun init_loop() = loop()

    override fun loop() {
        if (gamepad1.cross && !prevCross) {
            measureI2c()
            render()
            refresh.reset()
        }
        prevCross = gamepad1.cross
        if (refresh.milliseconds() >= REFRESH_MS) {
            refresh.reset()
            render()
        }
    }

    private fun collectI2cDevices(): List<I2cDevice> {
        val devices = mutableListOf<I2cDevice>()
        val seen = HashSet<Int>()
        hardwareMap.getAll(IMU::class.java).forEach { imu ->
            if (seen.add(System.identityHashCode(imu))) {
                devices += I2cDevice(nameOf(imu), "imu") { imu.robotYawPitchRollAngles }
            }
        }
        hardwareMap.getAll(NormalizedColorSensor::class.java).forEach { sensor ->
            if (seen.add(System.identityHashCode(sensor))) {
                devices += I2cDevice(nameOf(sensor), "color") { sensor.normalizedColors }
            }
        }
        hardwareMap.getAll(DistanceSensor::class.java).forEach { sensor ->
            if (seen.add(System.identityHashCode(sensor))) {
                devices += I2cDevice(nameOf(sensor), "distance") { sensor.getDistance(DistanceUnit.MM) }
            }
        }
        return devices
    }

    private fun measureI2c() {
        hubCommandMs = hubs.firstOrNull()?.let { hub -> timeMs { hub.getInputVoltage(VoltageUnit.VOLTS) }.first } ?: Double.NaN
        i2cDevices.forEach { device ->
            val (mean, max) = timeMs(device.read)
            device.meanMs = mean
            device.maxMs = max
        }
    }

    /** Mean and max time of [READS] calls, in ms. */
    private inline fun timeMs(action: () -> Unit): Pair<Double, Double> {
        var total = 0L
        var max = 0L
        repeat(READS) {
            val start = System.nanoTime()
            action()
            val elapsed = System.nanoTime() - start
            total += elapsed
            if (elapsed > max) max = elapsed
        }
        return total / READS / NANOS_PER_MS to max / NANOS_PER_MS
    }

    private fun render() {
        telemetry.addLine("Hub Status (refresh ${REFRESH_MS.toInt()} ms) | cross: measure I2C read cost")
        if (hubs.isEmpty()) telemetry.addLine("No Lynx hubs found.")
        hubs.forEach { hub ->
            telemetry.addLine()
            telemetry.addLine("== ${nameOf(hub)} (${if (hub.isParent) "parent" else "child"}, addr ${hub.moduleAddress})")
            telemetry.addLine("serial   ${hub.serialNumber}")
            telemetry.addLine("firmware ${hub.nullableFirmwareVersionString ?: "unknown"}")
            telemetry.addLine(
                "input %.2f V   5V rail %.2f V".format(
                    hub.getInputVoltage(VoltageUnit.VOLTS),
                    hub.getAuxiliaryVoltage(VoltageUnit.VOLTS),
                ),
            )
            telemetry.addLine(
                "current total %.2f A  i2c %.3f A  gpio %.3f A".format(
                    hub.getCurrent(CurrentUnit.AMPS),
                    hub.getI2cBusCurrent(CurrentUnit.AMPS),
                    hub.getGpioBusCurrent(CurrentUnit.AMPS),
                ),
            )
        }

        telemetry.addLine()
        telemetry.addLine("== Motors")
        if (motors.isEmpty()) telemetry.addLine("none")
        motors.forEach { (name, motor) ->
            val alert = if (motor.isOverCurrent) "  OVER CURRENT" else ""
            telemetry.addLine("%-16s %-22s %5.2f A%s".format(name, motor.connectionInfo, motor.getCurrent(CurrentUnit.AMPS), alert))
        }

        telemetry.addLine()
        telemetry.addLine("== I2C read cost ($READS reads each, press cross)")
        telemetry.addLine("I2C bus speed is not exposed by the SDK; read cost is the real number.")
        if (!hubCommandMs.isNaN()) telemetry.addLine("hub command (input voltage) %.2f ms mean".format(hubCommandMs))
        if (i2cDevices.isEmpty()) telemetry.addLine("no I2C sensors found")
        i2cDevices.forEach {
            val cost = if (it.meanMs.isNaN()) "not measured" else "mean %.2f ms  max %.2f ms".format(it.meanMs, it.maxMs)
            telemetry.addLine("%-16s %-8s %s".format(it.name, it.kind, cost))
        }
        telemetry.update()
    }

    private fun nameOf(device: HardwareDevice): String =
        hardwareMap.getNamesOf(device).firstOrNull() ?: device.deviceName

    private companion object {
        const val REFRESH_MS = 500.0
        const val READS = 20
        const val NANOS_PER_MS = 1_000_000.0
    }
}
