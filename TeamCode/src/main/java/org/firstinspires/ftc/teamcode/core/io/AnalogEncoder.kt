package org.firstinspires.ftc.teamcode.core.io

import com.qualcomm.robotcore.hardware.AnalogInput
import kotlin.math.PI

/**
 * Absolute analog encoder (Axon servo feedback, REV Through Bore absolute output, and similar)
 * that reports 0 V to [maxVoltage] over one revolution.
 *
 * Analog inputs are part of the hub bulk packet, so [read] is free once bulk caching is MANUAL.
 *
 * Outputs after each [read]:
 * - [angleRad]: absolute angle in [0, 2*PI), after [offsetRad] and [inverted].
 * - [continuousRad]: unwrapped angle that counts whole turns, assuming the shaft moves less than
 *   half a turn between reads (true at any sane loop rate). Seeded to [angleRad] on the first read.
 *
 * @param maxVoltage voltage at one full turn. Most devices report 3.3 V; measure yours.
 * @param offsetRad subtracted from the raw angle so the mechanism's zero reads 0.
 * @param inverted flip the direction of increasing angle.
 */
class AnalogEncoder @JvmOverloads constructor(
    val input: AnalogInput,
    var maxVoltage: Double = DEFAULT_MAX_VOLTAGE,
    var offsetRad: Double = 0.0,
    var inverted: Boolean = false,
) {
    var voltage: Double = 0.0
        private set

    var angleRad: Double = 0.0
        private set

    var continuousRad: Double = 0.0
        private set

    val angleDeg: Double get() = Math.toDegrees(angleRad)

    private var seeded = false

    /** Latch the voltage and update both angles. Call once per loop from the read phase. */
    fun read() {
        voltage = input.voltage
        update(voltage)
    }

    /** Pure angle math, separated from [read] for tests. */
    internal fun update(volts: Double) {
        if (!volts.isFinite() || maxVoltage <= 0.0) return
        val raw = (volts / maxVoltage).coerceIn(0.0, 1.0) * TWO_PI
        val signed = if (inverted) -raw else raw
        val angle = wrap(signed - offsetRad)

        if (!seeded) {
            continuousRad = angle
            seeded = true
        } else {
            var delta = angle - angleRad
            if (delta > PI) delta -= TWO_PI else if (delta < -PI) delta += TWO_PI
            continuousRad += delta
        }
        angleRad = angle
    }

    /** Forget the turn count; the next [read] re-seeds [continuousRad] from the absolute angle. */
    fun reset() {
        seeded = false
    }

    companion object {
        const val DEFAULT_MAX_VOLTAGE = 3.3
        private const val TWO_PI = 2.0 * PI

        private fun wrap(rad: Double): Double {
            val w = rad % TWO_PI
            return if (w < 0.0) w + TWO_PI else w
        }
    }
}
