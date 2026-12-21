package org.firstinspires.ftc.teamcode.core

/**
 * Low-battery detector with hysteresis, fed by [Robot]'s throttled voltage samples. When [isLow],
 * subsystems scale or shed nonessential loads and feedback signals LOW_BATTERY.
 *
 * A NaN or non-positive reading (no sample yet, hub glitch) never changes the state.
 */
class BatteryMonitor @JvmOverloads constructor(
    /** Enter low state below this, volts. Under load a healthy 12 V pack sags to about 11. */
    var lowVolts: Double = 11.0,
    /** Leave low state only above this, volts, so the flag does not chatter at the threshold. */
    var recoverVolts: Double = 11.6,
) {
    var volts: Double = Double.NaN
        private set

    var isLow: Boolean = false
        private set

    /** Feed one sample. Returns true on the loop the low state is entered (signal once). */
    fun update(sampleVolts: Double): Boolean {
        if (!sampleVolts.isFinite() || sampleVolts <= 0.0) return false
        volts = sampleVolts
        if (!isLow && sampleVolts < lowVolts) {
            isLow = true
            return true
        }
        if (isLow && sampleVolts > recoverVolts) isLow = false
        return false
    }

    fun reset() {
        volts = Double.NaN
        isLow = false
    }
}
