package org.firstinspires.ftc.teamcode.feedback

import com.bylazar.configurables.annotations.Configurable

/** Every feedback tunable. Colors are 0xRRGGBB for the controller LED. */
@Configurable
object FeedbackConfig {
    /**
     * Benadryl has no robot light (owner, Dec 21): feedback is the gamepad lightbar and rumble only.
     * Set true only if a Blinkin or goBILDA indicator is added and configured as
     * HardwareNames.Lights.LED; while false the light is never looked up, so no missing-device warning.
     */
    @JvmField var robotLightEnabled = false
    /** Which light [robotLightEnabled] drives: true = goBILDA RGB indicator, false = REV Blinkin. */
    @JvmField var robotLightIsGoBilda = true

    // Rumble feel
    @JvmField var strength = 0.8
    @JvmField var blipMs = 120
    @JvmField var gapMs = 100
    @JvmField var longBuzzMs = 600

    /** Shortest time a cue holds the LED, so a single tap is still visible. */
    @JvmField var minShowSec = 0.5

    /** A cue waiting behind a higher-priority one is dropped if it waits longer than this. */
    @JvmField var pendingTtlSec = 1.0

    // Match timing (teleop seconds remaining)
    @JvmField var time60Sec = 60.0
    @JvmField var time20Sec = 20.0

    // Controller LED color per event
    @JvmField var intakeJamRgb = 0xFF0000
    @JvmField var shooterFaultRgb = 0xFF0000
    @JvmField var turretJamRgb = 0xFF0000
    @JvmField var autoEndRgb = 0xFFFFFF
    @JvmField var fallbackEngagedRgb = 0xFFA000
    @JvmField var lowBatteryRgb = 0xFF6000
    @JvmField var localizationResetRgb = 0x00A0FF
    @JvmField var time20Rgb = 0xFF0040
    @JvmField var hiveTippedRgb = 0xC000FF
    @JvmField var headingResetRgb = 0x0000FF
    @JvmField var shotReadyRgb = 0x00FF00
    @JvmField var holdingFullRgb = 0xFFFFFF
    @JvmField var shotFiredRgb = 0x00FF80
    @JvmField var time60Rgb = 0xFFC000

    // Minimum seconds between two plays of the same event
    @JvmField var intakeJamCooldownSec = 3.0
    @JvmField var shooterFaultCooldownSec = 3.0
    @JvmField var turretJamCooldownSec = 3.0
    @JvmField var autoEndCooldownSec = 0.0
    @JvmField var fallbackEngagedCooldownSec = 5.0
    @JvmField var lowBatteryCooldownSec = 30.0
    @JvmField var localizationResetCooldownSec = 1.0
    @JvmField var time20CooldownSec = 0.0
    /** A real TIP takes about 1.5 s; vision flapping right after it must not buzz twice. */
    @JvmField var hiveTippedCooldownSec = 4.0
    @JvmField var headingResetCooldownSec = 1.0
    @JvmField var shotReadyCooldownSec = 2.0
    @JvmField var holdingFullCooldownSec = 2.0
    @JvmField var shotFiredCooldownSec = 0.15
    @JvmField var time60CooldownSec = 0.0

    // REV Blinkin servo positions (REV pattern table, solid colors)
    @JvmField var blinkinOff = 0.99
    @JvmField var blinkinRed = 0.61
    @JvmField var blinkinAmber = 0.67
    @JvmField var blinkinGreen = 0.77
    @JvmField var blinkinBlue = 0.87
    @JvmField var blinkinWhite = 0.93

    // goBILDA RGB indicator servo positions (calibrate on hardware)
    @JvmField var gobildaOff = 0.0
    @JvmField var gobildaRed = 0.279
    @JvmField var gobildaAmber = 0.333
    @JvmField var gobildaGreen = 0.5
    @JvmField var gobildaBlue = 0.611
    @JvmField var gobildaWhite = 1.0
}
