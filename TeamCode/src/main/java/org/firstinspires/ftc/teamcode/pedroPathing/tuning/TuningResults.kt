package org.firstinspires.ftc.teamcode.pedroPathing.tuning

import org.firstinspires.ftc.teamcode.core.Tunables

/**
 * The save-results behavior of the 2.x tuners, kept for the AutoTune procedures: a finished
 * procedure writes its numbers to tuning.json, and every OpMode loads that file at init, so nobody
 * pastes generated config code. The AutoTune web UI still shows the generated code.
 */
object TuningResults {
    /** Load tuning.json first, so a procedure starts from the saved values. */
    fun begin() {
        Tunables.load()
    }

    /** Saves all [values] (keys `pedro.*`, `fl.reversed`, ...) in one write. False if the file could not be written. */
    fun save(values: Map<String, Any>): Boolean = Tunables.save(values)

    /** Text for the procedure's results panel. */
    fun status(saved: Boolean): String =
        if (saved) "saved to tuning.json, used at the next init" else "SAVE FAILED (tuning.json unreadable?), paste the code instead"
}
