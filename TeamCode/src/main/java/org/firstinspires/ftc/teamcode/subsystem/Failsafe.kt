package org.firstinspires.ftc.teamcode.subsystem

import org.firstinspires.ftc.teamcode.feedback.Feedback
import org.firstinspires.ftc.teamcode.feedback.FeedbackEvent

/** How much of a subsystem still works. Ordered from best to worst. */
enum class Health {
    /** Every feature available. */
    OK,

    /** Running on a simpler fallback (sensor rejected, open loop, robot-centric, ...). */
    DEGRADED,

    /** A safety cutoff tripped; outputs are off until the cause is cleared. */
    FAULT,

    /** The driver turned it off from gamepad2. */
    DISABLED,

    /** A required device was missing at init. The subsystem does nothing. */
    ABSENT,
}

/**
 * Failsafe surface every match subsystem exposes, so gamepad2 can override any of them and
 * telemetry can show one health line per subsystem.
 *
 * - [start]: outputs are held off until this is called from the OpMode's start (G403/G404: no
 *   actuator motion in INIT). [ISubsystem.reset] only seeds targets.
 * - [disabled]: driver kill switch. Outputs go to their safe state (motors 0, servos limp or held).
 * - [forceManual]: driver override to the simplest mode the subsystem has.
 */
interface Guarded {
    val health: Health
    var disabled: Boolean
    var forceManual: Boolean
    fun start()
}

/**
 * Signals [FeedbackEvent.FALLBACK_ENGAGED] once per transition into a fallback, never every loop.
 * [Feedback] only buffers the event; the OpMode pushes it to hardware in its write phase.
 */
class FallbackSignal {
    private var engaged = false

    fun update(inFallback: Boolean) {
        if (inFallback && !engaged) Feedback.signal(FeedbackEvent.FALLBACK_ENGAGED)
        engaged = inFallback
    }

    fun reset() {
        engaged = false
    }
}

/** Calls [emit] once per rising edge of a fault (not every loop while it stays latched). */
class FaultSignal(private val emit: () -> Unit) {
    private var faulted = false

    fun update(isFaulted: Boolean) {
        if (isFaulted && !faulted) emit()
        faulted = isFaulted
    }

    fun reset() {
        faulted = false
    }
}

/**
 * Time-based rate limiter for expensive reads (motor current, Limelight). [phaseSec] staggers
 * several throttles with the same period so two expensive reads never land in the same loop.
 * The first call after construction or [reset] fires at `start + phaseSec`.
 */
class Throttle(var periodSec: Double, var phaseSec: Double = 0.0) {
    private var nextSec = Double.NaN

    fun ready(nowSec: Double): Boolean {
        if (nextSec.isNaN()) nextSec = nowSec + phaseSec
        if (nowSec < nextSec) return false
        // Advance on the grid so the phase holds; skip ahead if we fell more than a period behind.
        nextSec += periodSec
        if (nextSec <= nowSec) nextSec = nowSec + periodSec
        return true
    }

    fun reset() {
        nextSec = Double.NaN
    }
}
