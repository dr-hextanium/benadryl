package org.firstinspires.ftc.teamcode.core.io

import com.qualcomm.robotcore.hardware.PwmControl
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.teamcode.control.TimeSource
import kotlin.math.abs

/**
 * [Servo] wrapper that skips redundant position writes and owns the PWM enable state.
 *
 * Write rules for [position]:
 * - Non-finite targets are ignored (the servo holds its last command). Targets clamp to [0, 1].
 * - The first write after construction, [invalidate] or [enable] always goes out.
 * - Otherwise a write goes out only when the target moved more than [epsilon].
 * - Optional [minWriteIntervalSec]: a servo cannot act faster than its PWM frame (about 20 ms at
 *   50 Hz), so a target that changes every loop can be rate limited. The newest target still lands
 *   once the interval passes. Default 0 (off).
 * - Keepalive: an unchanged target is re-sent once [IoConfig.keepaliveMs] has passed since the
 *   last write, bypassing [epsilon] and the rate limit.
 *
 * PWM: [disable] cuts the pulse train so the servo goes limp (saves current and heat while parked);
 * [enable] restores it and invalidates the cache, so re-commanding the same position after a
 * disable is never swallowed. Servos that do not implement [PwmControl] ignore both calls.
 */
class CachedServo @JvmOverloads constructor(
    val servo: Servo,
    var epsilon: Double = DEFAULT_EPSILON,
    var minWriteIntervalSec: Double = 0.0,
    private val clock: TimeSource = TimeSource.SYSTEM,
) {
    private var lastSent = 0.0
    private var hasSent = false
    private var lastWriteSec = 0.0

    /** Whether the PWM signal is on, as last commanded through this wrapper. */
    var isEnabled: Boolean = true
        private set

    /** Last position sent to hardware. Setting it writes through the rules above. */
    var position: Double
        get() = lastSent
        set(value) {
            if (!value.isFinite()) return
            val target = value.coerceIn(0.0, 1.0)
            val now = clock.seconds()
            if (hasSent && !IoConfig.keepaliveDue(lastWriteSec, now)) {
                if (abs(target - lastSent) <= epsilon) return
                if (minWriteIntervalSec > 0.0 && now - lastWriteSec < minWriteIntervalSec) return
            }
            servo.position = target
            lastSent = target
            hasSent = true
            lastWriteSec = now
        }

    /** Turn the PWM signal on. The next [position] write always reaches hardware. */
    fun enable() {
        (servo as? PwmControl)?.setPwmEnable()
        isEnabled = true
        invalidate()
    }

    /** Turn the PWM signal off so the servo goes limp. */
    fun disable() {
        (servo as? PwmControl)?.setPwmDisable()
        isEnabled = false
        invalidate()
    }

    /** Forget the cached position so the next write always reaches hardware. */
    fun invalidate() {
        hasSent = false
        lastWriteSec = 0.0
    }

    companion object {
        /** About a tenth of a degree on a 270 degree servo: below servo deadband. */
        const val DEFAULT_EPSILON = 0.0005
    }
}
