package org.firstinspires.ftc.teamcode.feedback

/** How a cue feels on the driver's controller. Timings come from [FeedbackConfig]. */
enum class RumblePattern { TAP, DOUBLE_TAP, TRIPLE_TAP, LONG }

/**
 * Everything the robot can tell the driver. A higher [priority] preempts a lower one that is
 * playing. [oncePerMatch] events play at most once until [FeedbackEngine.resetMatch].
 * [light] is the [IndicatorPalette] index shown on the robot light while the cue plays. The
 * controller LED color and cooldown are tunable in [FeedbackConfig].
 */
enum class FeedbackEvent(
    val priority: Int,
    val rumble: RumblePattern,
    val light: Int,
    val oncePerMatch: Boolean = false,
) {
    INTAKE_JAM(90, RumblePattern.LONG, IndicatorPalette.RED),
    SHOOTER_FAULT(88, RumblePattern.LONG, IndicatorPalette.RED),
    TURRET_JAM(87, RumblePattern.LONG, IndicatorPalette.RED),
    AUTO_END(85, RumblePattern.LONG, IndicatorPalette.WHITE, oncePerMatch = true),
    FALLBACK_ENGAGED(80, RumblePattern.TRIPLE_TAP, IndicatorPalette.AMBER),
    LOW_BATTERY(75, RumblePattern.DOUBLE_TAP, IndicatorPalette.AMBER, oncePerMatch = true),
    LOCALIZATION_RESET(70, RumblePattern.DOUBLE_TAP, IndicatorPalette.BLUE),
    TIME_20(65, RumblePattern.TRIPLE_TAP, IndicatorPalette.RED, oncePerMatch = true),
    HEADING_RESET(60, RumblePattern.TAP, IndicatorPalette.BLUE),
    SHOT_READY(50, RumblePattern.TAP, IndicatorPalette.GREEN),
    HOLDING_FULL(50, RumblePattern.DOUBLE_TAP, IndicatorPalette.WHITE),
    SHOT_FIRED(45, RumblePattern.TAP, IndicatorPalette.GREEN),
    TIME_60(40, RumblePattern.DOUBLE_TAP, IndicatorPalette.AMBER, oncePerMatch = true),
}
