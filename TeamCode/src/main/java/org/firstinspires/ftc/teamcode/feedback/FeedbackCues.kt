package org.firstinspires.ftc.teamcode.feedback

/** One rumble step. A [strength] of 0 is a gap. */
data class Blip(val strength: Double, val durationMs: Int)

/**
 * What one event looks and feels like: controller LED [rgb], robot [light] palette index, and a
 * rumble made of [blips]. [durationSec] is how long the cue owns the LED and light.
 */
class Cue(val rgb: Int, val light: Int, val blips: List<Blip>, minShowSec: Double = 0.0) {
    val durationSec: Double = maxOf(blips.sumOf { it.durationMs } / 1000.0, minShowSec)
}

/** Source of cues and timing rules. Tests supply a fixed one, the robot uses [ConfiguredFeedbackProfile]. */
interface FeedbackProfile {
    fun cue(event: FeedbackEvent): Cue
    fun cooldownSec(event: FeedbackEvent): Double
    val pendingTtlSec: Double
    val time60Sec: Double
    val time20Sec: Double
}

/** Reads [FeedbackConfig] on every call, so Panels edits apply immediately. */
object ConfiguredFeedbackProfile : FeedbackProfile {
    override val pendingTtlSec get() = FeedbackConfig.pendingTtlSec
    override val time60Sec get() = FeedbackConfig.time60Sec
    override val time20Sec get() = FeedbackConfig.time20Sec

    override fun cue(event: FeedbackEvent): Cue =
        Cue(rgb(event), event.light, blips(event.rumble), FeedbackConfig.minShowSec)

    override fun cooldownSec(event: FeedbackEvent): Double = with(FeedbackConfig) {
        when (event) {
            FeedbackEvent.INTAKE_JAM -> intakeJamCooldownSec
            FeedbackEvent.SHOOTER_FAULT -> shooterFaultCooldownSec
            FeedbackEvent.TURRET_JAM -> turretJamCooldownSec
            FeedbackEvent.AUTO_END -> autoEndCooldownSec
            FeedbackEvent.FALLBACK_ENGAGED -> fallbackEngagedCooldownSec
            FeedbackEvent.LOW_BATTERY -> lowBatteryCooldownSec
            FeedbackEvent.LOCALIZATION_RESET -> localizationResetCooldownSec
            FeedbackEvent.TIME_20 -> time20CooldownSec
            FeedbackEvent.HIVE_TIPPED -> hiveTippedCooldownSec
            FeedbackEvent.HEADING_RESET -> headingResetCooldownSec
            FeedbackEvent.SHOT_READY -> shotReadyCooldownSec
            FeedbackEvent.HOLDING_FULL -> holdingFullCooldownSec
            FeedbackEvent.SHOT_FIRED -> shotFiredCooldownSec
            FeedbackEvent.TIME_60 -> time60CooldownSec
        }
    }

    private fun rgb(event: FeedbackEvent): Int = with(FeedbackConfig) {
        when (event) {
            FeedbackEvent.INTAKE_JAM -> intakeJamRgb
            FeedbackEvent.SHOOTER_FAULT -> shooterFaultRgb
            FeedbackEvent.TURRET_JAM -> turretJamRgb
            FeedbackEvent.AUTO_END -> autoEndRgb
            FeedbackEvent.FALLBACK_ENGAGED -> fallbackEngagedRgb
            FeedbackEvent.LOW_BATTERY -> lowBatteryRgb
            FeedbackEvent.LOCALIZATION_RESET -> localizationResetRgb
            FeedbackEvent.TIME_20 -> time20Rgb
            FeedbackEvent.HIVE_TIPPED -> hiveTippedRgb
            FeedbackEvent.HEADING_RESET -> headingResetRgb
            FeedbackEvent.SHOT_READY -> shotReadyRgb
            FeedbackEvent.HOLDING_FULL -> holdingFullRgb
            FeedbackEvent.SHOT_FIRED -> shotFiredRgb
            FeedbackEvent.TIME_60 -> time60Rgb
        }
    }

    private fun blips(pattern: RumblePattern): List<Blip> = when (pattern) {
        RumblePattern.TAP -> taps(1)
        RumblePattern.DOUBLE_TAP -> taps(2)
        RumblePattern.TRIPLE_TAP -> taps(3)
        RumblePattern.LONG -> listOf(Blip(FeedbackConfig.strength, FeedbackConfig.longBuzzMs))
        RumblePattern.TAP_LONG -> listOf(
            Blip(FeedbackConfig.strength, FeedbackConfig.blipMs),
            Blip(0.0, FeedbackConfig.gapMs),
            Blip(FeedbackConfig.strength, FeedbackConfig.longBuzzMs / 2),
        )
    }

    /** [count] blips separated by silent gaps. */
    private fun taps(count: Int): List<Blip> {
        val on = Blip(FeedbackConfig.strength, FeedbackConfig.blipMs)
        val off = Blip(0.0, FeedbackConfig.gapMs)
        return List(count * 2 - 1) { if (it % 2 == 0) on else off }
    }
}
