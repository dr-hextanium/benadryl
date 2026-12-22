package org.firstinspires.ftc.teamcode.field

/**
 * Debounced shot verdict for teleop. [AimSolver] judges each loop on its own, so a distance on
 * the edge of the shot envelope (teleop 67 to 89 in has gaps) flips in and out of range with pose
 * noise, chattering the feed gate and the flywheel target. This filter:
 * - enters only after the raw verdict has been valid for [Config.enterMs], leaves only after it
 *   has been invalid for [Config.exitMs];
 * - never changes its verdict faster than [Config.minToggleMs];
 * - holds the last valid rpm while briefly out ([rpm]);
 * - drops at once on a hard invalid (pose implausible or lost, automation off): safety is never
 *   debounced.
 *
 * Pure and clock-free (every call takes the time in seconds); allocation-free.
 */
class AimGate @JvmOverloads constructor(@JvmField val config: Config = Config()) {
    class Config {
        @JvmField var enterMs = 100.0
        @JvmField var exitMs = 250.0
        @JvmField var minToggleMs = 400.0
    }

    /** Debounced verdict: aim it and feed. */
    var valid: Boolean = false
        private set

    /** Last rpm seen with a valid raw verdict, while [valid]; NaN otherwise. */
    val rpm: Double get() = if (valid) heldRpm else Double.NaN

    private var heldRpm = Double.NaN
    private var rawSinceSec = Double.NaN
    private var lastRaw = false
    private var toggledSec = Double.NEGATIVE_INFINITY

    fun reset() {
        valid = false
        heldRpm = Double.NaN
        rawSinceSec = Double.NaN
        lastRaw = false
        toggledSec = Double.NEGATIVE_INFINITY
    }

    /**
     * One loop. [rawValid] this loop's [AimSolution.valid]; [hardInvalid] drops the verdict at
     * once; [rawRpm] the flywheel rpm for this loop's shot (used only while [rawValid]).
     */
    fun update(nowSec: Double, rawValid: Boolean, hardInvalid: Boolean, rawRpm: Double) {
        if (hardInvalid) {
            if (valid) toggledSec = nowSec
            valid = false
            heldRpm = Double.NaN
            lastRaw = false
            rawSinceSec = Double.NaN
            return
        }
        if (rawValid != lastRaw || rawSinceSec.isNaN()) {
            lastRaw = rawValid
            rawSinceSec = nowSec
        }
        if (rawValid && rawRpm.isFinite() && rawRpm > 0.0) heldRpm = rawRpm
        val heldFor = (nowSec - rawSinceSec) * 1000.0
        val sinceToggle = (nowSec - toggledSec) * 1000.0
        if (rawValid != valid && sinceToggle >= config.minToggleMs &&
            heldFor >= (if (rawValid) config.enterMs else config.exitMs)
        ) {
            valid = rawValid && heldRpm.isFinite()
            toggledSec = nowSec
        }
        if (!valid && !rawValid) heldRpm = Double.NaN
    }
}
