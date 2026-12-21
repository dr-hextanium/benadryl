package org.firstinspires.ftc.teamcode.input

import com.arcrobotics.ftclib.command.button.Trigger

/** Adapts a digital input to an FTCLib [Trigger], active while it is down (after hysteresis). */
fun PadInput.asTrigger(): Trigger = object : Trigger() {
    override fun get(): Boolean = isDown
}

/** Adapts an analog trigger to an FTCLib [Trigger], active while its value is at or above [threshold]. */
fun AnalogTrigger.asTrigger(threshold: Double): Trigger = object : Trigger() {
    override fun get(): Boolean = value >= threshold
}
