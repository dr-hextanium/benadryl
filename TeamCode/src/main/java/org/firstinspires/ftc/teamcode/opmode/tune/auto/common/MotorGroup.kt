package org.firstinspires.ftc.teamcode.opmode.tune.auto.common

import com.qualcomm.robotcore.hardware.DcMotor.RunMode
import com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit
import kotlin.math.abs
import kotlin.math.max

/** Which encoder a [MotorGroup] trusts for speed and position. */
enum class EncoderSource(val label: String) {
    PRIMARY("motor A"),
    SECONDARY("motor B"),
    AVERAGE("average A+B"),
    ;

    companion object {
        val labels = entries.map { it.label }

        fun fromLabel(label: String) = entries.first { it.label == label }
    }
}

/**
 * One motor, or two mechanically paired motors driven with the same power. Directions are applied
 * through the SDK, so encoders follow the same sign. Power writes are cache-and-compare.
 *
 * Many flywheels have an encoder cable on only one motor; averaging a dead encoder halves every
 * speed, so the source is a choice, and [encoderMismatch] catches a dead encoder or a pair that is
 * fighting itself (wrong reverse setting).
 */
class MotorGroup(
    private val primary: DcMotorEx,
    private val secondary: DcMotorEx?,
    primaryReversed: Boolean,
    secondaryReversed: Boolean,
    private val source: EncoderSource,
) {
    val motors: List<DcMotorEx> = listOfNotNull(primary, secondary)
    private var lastPower = Double.NaN

    init {
        primary.direction = if (primaryReversed) Direction.REVERSE else Direction.FORWARD
        secondary?.direction = if (secondaryReversed) Direction.REVERSE else Direction.FORWARD
    }

    /** Resets encoders and leaves the motors in raw power mode with [zeroPower] behavior. */
    fun configure(zeroPower: ZeroPowerBehavior) {
        for (motor in motors) {
            motor.mode = RunMode.STOP_AND_RESET_ENCODER
            motor.mode = RunMode.RUN_WITHOUT_ENCODER
            motor.zeroPowerBehavior = zeroPower
            motor.power = 0.0
        }
        lastPower = 0.0
    }

    /** Writes [power] (clipped to -1..1, NaN treated as 0) if it changed. Zero is always written. */
    fun setPower(power: Double) {
        val safe = if (power.isFinite()) power.coerceIn(-1.0, 1.0) else 0.0
        if (safe != 0.0 && abs(safe - lastPower) < WRITE_EPSILON) return
        for (motor in motors) motor.power = safe
        lastPower = safe
    }

    /** Zeroes every motor and the write cache, so the next [setPower] always reaches the hardware. */
    fun stop() {
        for (motor in motors) motor.power = 0.0
        lastPower = 0.0
    }

    /** Signed speed in ticks per second from the chosen [EncoderSource]. */
    fun velocity(): Double = when {
        source == EncoderSource.SECONDARY && secondary != null -> secondary.velocity
        source == EncoderSource.AVERAGE && secondary != null -> (primary.velocity + secondary.velocity) / 2.0
        else -> primary.velocity
    }

    /** Signed position in ticks from the chosen [EncoderSource]. */
    fun position(): Double = when {
        source == EncoderSource.SECONDARY && secondary != null -> secondary.currentPosition.toDouble()
        source == EncoderSource.AVERAGE && secondary != null ->
            (primary.currentPosition + secondary.currentPosition) / 2.0
        else -> primary.currentPosition.toDouble()
    }

    /** Highest current of the group in amps. Each read is a separate blocking hub transaction. */
    fun maxCurrentAmps(): Double = motors.maxOf { abs(it.getCurrent(CurrentUnit.AMPS)) }

    /**
     * Relative disagreement between the two encoders (0 = identical, 2 = opposite), or 0 when the
     * group has one motor, the source is not [EncoderSource.AVERAGE], or both are below [minSpeed].
     */
    fun encoderMismatch(minSpeed: Double): Double {
        if (secondary == null || source != EncoderSource.AVERAGE) return 0.0
        val a = primary.velocity
        val b = secondary.velocity
        val scale = max(abs(a), abs(b))
        return if (scale < minSpeed) 0.0 else abs(a - b) / scale
    }

    /** Achievable free speed of motor A in ticks per second, or [fallback] if the type is unknown. */
    fun ratedMaxTicksPerSecond(fallback: Double): Double {
        val rated = primary.motorType.achieveableMaxTicksPerSecond
        return if (rated.isFinite() && rated > 0.0) rated else fallback
    }

    companion object {
        const val WRITE_EPSILON = 0.002
    }
}
