package org.firstinspires.ftc.teamcode.opmode.tune

import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.DcMotor.RunMode
import com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit
import org.firstinspires.ftc.teamcode.opmode.tune.common.DevicePicker
import org.firstinspires.ftc.teamcode.opmode.tune.common.PadEdges
import org.firstinspires.ftc.teamcode.opmode.tune.common.TelemetryMenu

/**
 * Finds which physical motor each config name drives. Lists every motor in the active config,
 * spins only the selected one while a trigger is held, and shows its port, hub, encoder and
 * current so miswired motors and dead encoders are obvious.
 *
 * The SDK direction is left FORWARD, so the encoder sign shown is the raw wiring truth.
 */
@TeleOp(name = "Motor Mapper", group = "Util")
class MotorMapper : OpMode() {
    private lateinit var motors: DevicePicker<DcMotorEx>
    private lateinit var pad: PadEdges
    private lateinit var menu: TelemetryMenu
    private lateinit var lastPower: DoubleArray
    private lateinit var names: List<String>
    private var power = START_POWER
    private var baseline = 0
    private var brake = true

    override fun init() {
        motors = DevicePicker(hardwareMap, DcMotorEx::class.java)
        pad = PadEdges(gamepad1)
        menu = TelemetryMenu(telemetry, "Motor Mapper", CONTROLS)
        lastPower = DoubleArray(motors.devices.size)
        names = motors.devices.map { it.name }
        for (named in motors.devices) {
            named.device.direction = Direction.FORWARD
            named.device.mode = RunMode.RUN_WITHOUT_ENCODER
            named.device.zeroPowerBehavior = ZeroPowerBehavior.BRAKE
            named.device.power = 0.0
        }
        captureBaseline()
    }

    override fun init_loop() {
        menu.render {
            value("Motors found", motors.devices.size)
            line("Press start. Motors only move while a trigger is held.")
        }
    }

    override fun loop() {
        pad.update()
        val selected = motors.current
        if (selected == null) {
            menu.render { line("No motors found. Check the Robot Configuration.") }
            return
        }

        if (pad.leftStickLeft.pressed) {
            motors.previous()
            captureBaseline()
        }
        if (pad.leftStickRight.pressed) {
            motors.next()
            captureBaseline()
        }
        if (pad.dpadUp.pressed) power = (power + POWER_STEP).coerceIn(0.0, MAX_POWER)
        if (pad.dpadDown.pressed) power = (power - POWER_STEP).coerceIn(0.0, MAX_POWER)
        if (pad.cross.pressed) captureBaseline()
        if (pad.circle.pressed) toggleBrake()

        val forward = pad.rightTrigger.held
        val reverse = pad.leftTrigger.held
        val signed = when {
            forward && !reverse -> power
            reverse && !forward -> -power
            else -> 0.0
        }
        motors.devices.forEachIndexed { i, named ->
            setPower(i, named.device, if (i == motors.index) signed else 0.0)
        }

        val motor = selected.device
        menu.render {
            value("Motor", "${selected.name}  (${motors.position()})")
            value("Port", "${motor.portNumber} @ ${motor.controller.connectionInfo}")
            value("Power", "%.2f (max %.2f)".format(power, MAX_POWER))
            value("State", if (signed == 0.0) "idle" else "RUNNING %+.2f".format(signed))
            value("Tick delta", motor.currentPosition - baseline)
            value("Velocity", "%.0f ticks/s".format(motor.velocity))
            value("Current", "%.2f A".format(motor.getCurrent(CurrentUnit.AMPS)))
            value("Zero power", if (brake) "BRAKE" else "FLOAT")
            line("Spins but ticks stay 0: encoder is not on this port.")
            line()
            rows(names, motors.index)
        }
    }

    override fun stop() {
        for (named in motors.devices) named.device.power = 0.0
    }

    private fun setPower(index: Int, motor: DcMotorEx, value: Double) {
        if (lastPower[index] == value) return
        motor.power = value
        lastPower[index] = value
    }

    private fun captureBaseline() {
        baseline = motors.current?.device?.currentPosition ?: 0
    }

    private fun toggleBrake() {
        brake = !brake
        val behavior = if (brake) ZeroPowerBehavior.BRAKE else ZeroPowerBehavior.FLOAT
        for (named in motors.devices) named.device.zeroPowerBehavior = behavior
    }

    companion object {
        private const val START_POWER = 0.2
        private const val POWER_STEP = 0.05
        private const val MAX_POWER = 0.6

        private val CONTROLS = listOf(
            "L stick L/R: previous / next motor",
            "R2 hold: spin +   L2 hold: spin -",
            "dpad U/D: power +/- 0.05",
            "cross: zero tick delta   circle: brake / float",
        )
    }
}
