package org.firstinspires.ftc.teamcode.feedback

import org.firstinspires.ftc.teamcode.input.Clock

/**
 * Hardware-free feedback arbiter. Decides which cue plays, when, and what color shows.
 *
 * Anti-spam rules:
 * - Each event has a cooldown measured from its last play.
 * - A higher-priority event preempts the playing one. The preempted cue is dropped, never replayed.
 * - One pending slot holds the best lower-priority event, which plays when the current cue ends,
 *   unless it waited longer than [FeedbackProfile.pendingTtlSec].
 * - An event already playing or pending is ignored.
 * - [report] fires only on the rising edge of a condition, so a condition that stays true is silent.
 * - [matchTime] fires TIME_60 and TIME_20 once, when the remaining time crosses each mark.
 * - Once-per-match events stay silent after playing until [resetMatch].
 *
 * Between cues the LED shows [steadyRgb] and the robot light shows [steadyLight].
 */
class FeedbackEngine(private val clock: Clock, private val profile: FeedbackProfile) {
    private val events = FeedbackEvent.entries
    private val lastPlayedAt = DoubleArray(events.size) { Double.NEGATIVE_INFINITY }
    private val playedThisMatch = BooleanArray(events.size)
    private val conditionActive = BooleanArray(events.size)

    private var playingCue: Cue? = null
    private var playingUntil = 0.0
    private var pending: FeedbackEvent? = null
    private var pendingSince = 0.0
    private var started: Cue? = null
    private var lastRemainingSec = Double.NaN

    /** Event whose cue owns the LED right now, or null. */
    var current: FeedbackEvent? = null
        private set

    /** Event waiting for the current cue to end, or null. */
    val queued: FeedbackEvent? get() = pending

    /** Controller LED color between cues, 0xRRGGBB. */
    var steadyRgb = 0x000000

    /** Robot light [IndicatorPalette] index between cues. */
    var steadyLight = IndicatorPalette.OFF

    /** Controller LED color as of the last [update]. */
    var rgb = steadyRgb
        private set

    /** Robot light palette index as of the last [update]. */
    var light = steadyLight
        private set

    /** Requests a one-shot cue. Ignored if blocked by cooldown, dedupe or once-per-match. */
    fun signal(event: FeedbackEvent) {
        val now = clock.seconds()
        if (!eligible(event, now) || event == current || event == pending) return
        val playing = current
        when {
            playing == null || event.priority > playing.priority -> start(event, now)
            pending.let { it == null || event.priority > it.priority } -> {
                pending = event
                pendingSince = now
            }
        }
    }

    /** Reports a condition each loop. Signals [event] only when [active] turns true. */
    fun report(event: FeedbackEvent, active: Boolean) {
        val i = event.ordinal
        if (active && !conditionActive[i]) signal(event)
        conditionActive[i] = active
    }

    /**
     * Feeds teleop time remaining. TIME_60 and TIME_20 fire on the loop the value crosses their
     * marks. The first sample only sets a baseline, so starting late never replays old cues.
     */
    fun matchTime(remainingSec: Double) {
        val last = lastRemainingSec
        lastRemainingSec = remainingSec
        if (last.isNaN()) return
        if (crossed(last, remainingSec, profile.time60Sec)) signal(FeedbackEvent.TIME_60)
        if (crossed(last, remainingSec, profile.time20Sec)) signal(FeedbackEvent.TIME_20)
    }

    /** Clears cooldowns, once-per-match flags, conditions, queue and match time. */
    fun resetMatch() {
        lastPlayedAt.fill(Double.NEGATIVE_INFINITY)
        playedThisMatch.fill(false)
        conditionActive.fill(false)
        current = null
        playingCue = null
        pending = null
        started = null
        lastRemainingSec = Double.NaN
    }

    /** Advances time, promotes the pending cue if due, and returns the LED color to show. */
    fun update(): Int {
        val now = clock.seconds()
        if (current != null && now >= playingUntil) {
            current = null
            playingCue = null
        }
        val next = pending
        if (current == null && next != null) {
            pending = null
            if (now - pendingSince <= profile.pendingTtlSec && eligible(next, now)) start(next, now)
        }
        val cue = playingCue
        rgb = cue?.rgb ?: steadyRgb
        light = cue?.light ?: steadyLight
        return rgb
    }

    /** Returns the cue that started since the last call, once, so its rumble runs exactly once. */
    fun takeStarted(): Cue? = started.also { started = null }

    private fun eligible(event: FeedbackEvent, now: Double): Boolean {
        if (event.oncePerMatch && playedThisMatch[event.ordinal]) return false
        return now - lastPlayedAt[event.ordinal] >= profile.cooldownSec(event)
    }

    private fun start(event: FeedbackEvent, now: Double) {
        val cue = profile.cue(event)
        current = event
        playingCue = cue
        playingUntil = now + cue.durationSec
        lastPlayedAt[event.ordinal] = now
        if (event.oncePerMatch) playedThisMatch[event.ordinal] = true
        started = cue
        if (pending == event) pending = null
    }

    private fun crossed(from: Double, to: Double, mark: Double) = from > mark && to <= mark
}
