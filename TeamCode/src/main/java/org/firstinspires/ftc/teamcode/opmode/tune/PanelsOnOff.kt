package org.firstinspires.ftc.teamcode.opmode.tune

import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.core.PanelsGate
import org.firstinspires.ftc.teamcode.core.PanelsSwitch
import org.firstinspires.ftc.teamcode.core.RobotFiles
import org.firstinspires.ftc.teamcode.opmode.tune.common.PadEdges

/**
 * Turns FTControl Panels on or off and remembers it ([PanelsGate], default OFF for R704D).
 * cross: ON, circle: OFF. The web server (port 8001) and socket (8002) start or stop at once;
 * Configurables (live tunable editing) loads or unloads only at the next Restart Robot, so after
 * turning Panels OFF, restart before a match. Match OpModes stop the servers whenever the flag is
 * off. Touches no hardware.
 */
@TeleOp(name = "Panels On/Off", group = "Util")
class PanelsOnOff : OpMode() {
    private lateinit var pad: PadEdges
    private var note = ""

    override fun init() {
        pad = PadEdges(gamepad1)
        note = "cross: ON   circle: OFF"
    }

    override fun init_loop() = update()

    override fun loop() = update()

    private fun update() {
        pad.update()
        if (pad.cross.pressed) set(true)
        if (pad.circle.pressed) set(false)
        val on = PanelsGate.isEnabled()
        telemetry.addLine("Panels is " + if (on) "ON: tuning only, turn OFF before a match (R704D)" else "OFF")
        telemetry.addData("clients", PanelsSwitch.clients())
        telemetry.addLine("http://192.168.43.1:8001 when ON (robot Wi-Fi)")
        telemetry.addLine(note)
        telemetry.update()
    }

    private fun set(on: Boolean) {
        val saved = PanelsGate.setEnabled(on)
        val applied = PanelsSwitch.apply(on)
        note = when {
            !saved -> "NOT SAVED: could not write ${RobotFiles.PANELS}"
            !applied -> "saved, but Panels did not respond: restart the robot"
            on -> "ON. Configurables appears after Restart Robot"
            PanelsGate.configurablesLoadedAtBoot -> "OFF. Servers stopped. Restart Robot before a match: Configurables stays loaded until then"
            else -> "OFF. Servers stopped"
        }
    }
}
