package org.firstinspires.ftc.teamcode.feedback

import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.teamcode.core.Devices
import org.firstinspires.ftc.teamcode.core.HardwareNames

/** A robot-mounted status light driven by [IndicatorPalette] indices. */
fun interface IndicatorLight {
    fun show(color: Int)
}

/** The small set of colors every supported light can show. */
object IndicatorPalette {
    const val OFF = 0
    const val RED = 1
    const val AMBER = 2
    const val GREEN = 3
    const val BLUE = 4
    const val WHITE = 5

    /**
     * Steady alliance colors. Full brightness on purpose: [nearest] snaps dim colors (for example
     * 0x400000) to [OFF], which would leave the robot light dark between cues.
     */
    const val ALLIANCE_RED_RGB = 0xFF0000
    const val ALLIANCE_BLUE_RGB = 0x0000FF

    private val reference = intArrayOf(0x000000, 0xFF0000, 0xFFA000, 0x00FF00, 0x0000FF, 0xFFFFFF)

    /** Palette index closest to [rgb] (0xRRGGBB) in RGB space. */
    fun nearest(rgb: Int): Int {
        var best = OFF
        var bestDistance = Int.MAX_VALUE
        for (i in reference.indices) {
            val d = distanceSquared(rgb, reference[i])
            if (d < bestDistance) {
                bestDistance = d
                best = i
            }
        }
        return best
    }

    private fun distanceSquared(a: Int, b: Int): Int {
        val dr = (a shr 16 and 0xFF) - (b shr 16 and 0xFF)
        val dg = (a shr 8 and 0xFF) - (b shr 8 and 0xFF)
        val db = (a and 0xFF) - (b and 0xFF)
        return dr * dr + dg * dg + db * db
    }
}

/**
 * A light that takes its color as a servo position (REV Blinkin, goBILDA RGB indicator).
 * [position] maps a palette index to a servo position. Writes only when the index changes.
 */
class ServoIndicatorLight(
    private val servo: Servo,
    private val position: (Int) -> Double,
) : IndicatorLight {
    private var shown = -1

    override fun show(color: Int) {
        if (color == shown) return
        shown = color
        servo.position = position(color)
    }
}

/** Factories for the supported lights. Positions come from [FeedbackConfig]. */
object IndicatorLights {
    /**
     * The configured robot light, or null. Benadryl has none, so with
     * [FeedbackConfig.robotLightEnabled] false (the default) this never touches the hardware map
     * and never adds a missing-device warning.
     */
    fun fromConfig(hardwareMap: HardwareMap): IndicatorLight? {
        if (!FeedbackConfig.robotLightEnabled) return null
        val servo = Devices.optional(hardwareMap, Servo::class.java, HardwareNames.Lights.LED) ?: return null
        return if (FeedbackConfig.robotLightIsGoBilda) goBilda(servo) else blinkin(servo)
    }

    fun blinkin(servo: Servo): IndicatorLight = ServoIndicatorLight(servo) { color ->
        with(FeedbackConfig) {
            when (color) {
                IndicatorPalette.RED -> blinkinRed
                IndicatorPalette.AMBER -> blinkinAmber
                IndicatorPalette.GREEN -> blinkinGreen
                IndicatorPalette.BLUE -> blinkinBlue
                IndicatorPalette.WHITE -> blinkinWhite
                else -> blinkinOff
            }
        }
    }

    fun goBilda(servo: Servo): IndicatorLight = ServoIndicatorLight(servo) { color ->
        with(FeedbackConfig) {
            when (color) {
                IndicatorPalette.RED -> gobildaRed
                IndicatorPalette.AMBER -> gobildaAmber
                IndicatorPalette.GREEN -> gobildaGreen
                IndicatorPalette.BLUE -> gobildaBlue
                IndicatorPalette.WHITE -> gobildaWhite
                else -> gobildaOff
            }
        }
    }
}
