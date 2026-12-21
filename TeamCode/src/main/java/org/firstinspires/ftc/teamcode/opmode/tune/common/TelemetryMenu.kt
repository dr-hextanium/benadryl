package org.firstinspires.ftc.teamcode.opmode.tune.common

import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.robotcore.external.Telemetry

/**
 * One telemetry screen per loop: title, body, status message, then the controls, which are always
 * printed so a teammate never has to guess a button.
 *
 * Usage, once per loop:
 * ```
 * menu.render {
 *     value("Position", "%.3f".format(pos))
 *     rows(names, selected)
 * }
 * ```
 */
class TelemetryMenu(
    private val telemetry: Telemetry,
    private val title: String,
    private val controls: List<String>,
) {
    private var status = ""
    private val statusAge = ElapsedTime()

    /** Shows [message] under the body for [STATUS_SECONDS]. Use for save results and errors. */
    fun flash(message: String) {
        status = message
        statusAge.reset()
    }

    /** Clears the screen, draws [body], the status and the controls, then sends telemetry. */
    fun render(body: TelemetryMenu.() -> Unit) {
        telemetry.addLine("== $title ==")
        body()
        if (status.isNotEmpty() && statusAge.seconds() < STATUS_SECONDS) {
            telemetry.addLine()
            telemetry.addLine(status)
        }
        telemetry.addLine()
        telemetry.addLine("-- controls --")
        for (line in controls) telemetry.addLine(line)
        telemetry.update()
    }

    fun line(text: String = "") {
        telemetry.addLine(text)
    }

    fun value(label: String, value: Any) {
        telemetry.addData(label, value)
    }

    /** One list row, prefixed with ">" when [selected]. */
    fun row(text: String, selected: Boolean) {
        telemetry.addLine(if (selected) "> $text" else "  $text")
    }

    fun rows(items: List<String>, selectedIndex: Int) {
        items.forEachIndexed { i, text -> row(text, i == selectedIndex) }
    }

    companion object {
        const val STATUS_SECONDS = 3.0
    }
}
