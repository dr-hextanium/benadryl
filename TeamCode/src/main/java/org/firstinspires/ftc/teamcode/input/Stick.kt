package org.firstinspires.ftc.teamcode.input

import kotlin.math.abs

/**
 * Shaping for one stick axis.
 *
 * @property deadband Raw magnitude treated as zero, 0 to below 1. The remaining range is rescaled
 *   so output starts at 0 right at the edge of the deadband.
 * @property expo Curve blend: 0 is linear, 1 is fully cubic (fine control near center).
 * @property slewPerSec Maximum change of the output per second, in output units. 0 disables slew.
 */
data class StickShape(
    val deadband: Double = 0.05,
    val expo: Double = 0.5,
    val slewPerSec: Double = 0.0,
) {
    init {
        require(deadband >= 0.0 && deadband < 1.0) { "deadband must be in [0, 1)" }
        require(expo in 0.0..1.0) { "expo must be in [0, 1]" }
        require(slewPerSec >= 0.0) { "slewPerSec must not be negative" }
    }
}

/** Deadband and curve only, without slew. Output keeps the sign of [raw]. */
fun shapeAxis(raw: Double, shape: StickShape): Double {
    val clamped = raw.coerceIn(-1.0, 1.0)
    val magnitude = abs(clamped)
    if (magnitude <= shape.deadband) return 0.0
    val normalized = (magnitude - shape.deadband) / (1.0 - shape.deadband)
    val curved = (1.0 - shape.expo) * normalized + shape.expo * normalized * normalized * normalized
    return if (clamped < 0.0) -curved else curved
}

/** One stick axis: deadband and curve, then an optional slew limit. */
class Axis internal constructor(private val shape: StickShape) {
    /** Latest raw value, -1 to 1. */
    var raw = 0.0
        private set

    /** Shaped and slew-limited value, -1 to 1. */
    var value = 0.0
        private set

    internal fun update(input: Double, dt: Double) {
        raw = input
        val target = shapeAxis(input, shape)
        value = if (shape.slewPerSec <= 0.0) {
            target
        } else {
            val step = shape.slewPerSec * dt
            value + (target - value).coerceIn(-step, step)
        }
    }
}

/** A two-axis stick. [x] is positive right, [y] is positive up. */
class Stick(shape: StickShape = StickShape()) {
    val x = Axis(shape)
    val y = Axis(shape)

    internal fun update(rawX: Double, rawY: Double, dt: Double) {
        x.update(rawX, dt)
        y.update(rawY, dt)
    }
}
