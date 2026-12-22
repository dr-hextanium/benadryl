package org.firstinspires.ftc.teamcode.subsystem

import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.hypot

/** Wrap radians to (-PI, PI]. */
fun wrapPi(rad: Double): Double {
    var r = rad % (2.0 * PI)
    if (r <= -PI) r += 2.0 * PI
    if (r > PI) r -= 2.0 * PI
    return r
}

/**
 * Hold-heading PD for teleop. Turn command sign matches Pedro teleop: positive = counter-clockwise
 * (heading increasing). Yields instantly: a rotation stick past [overrideThreshold] releases the
 * lock in the same loop (LESSONS section 3: a lock that needs a second press traps the driver).
 */
class HeadingLock {
    var engaged: Boolean = false
        private set
    var targetRad: Double = 0.0
        private set

    fun engage(targetRad: Double) {
        if (!targetRad.isFinite()) return
        this.targetRad = targetRad
        engaged = true
    }

    fun release() {
        engaged = false
    }

    /**
     * @return the turn command in [-maxTurn, maxTurn] while engaged, or [stickTurn] when released.
     */
    fun turn(
        headingRad: Double,
        angularVelRadPerSec: Double,
        stickTurn: Double,
        kP: Double,
        kD: Double,
        maxTurn: Double,
        overrideThreshold: Double,
    ): Double {
        if (engaged && abs(stickTurn) > overrideThreshold) engaged = false
        if (!engaged || !headingRad.isFinite()) return stickTurn
        val error = wrapPi(targetRad - headingRad)
        val rate = if (angularVelRadPerSec.isFinite()) angularVelRadPerSec else 0.0
        val out = kP * error - kD * rate
        return if (out.isFinite()) out.coerceIn(-maxTurn, maxTurn) else 0.0
    }
}

/** Plausibility limits for [PoseWatchdog]. A jump is judged against `base + maxRate * dt`. */
class PoseLimits(
    @JvmField var jumpIn: Double = 3.0,
    @JvmField var maxSpeedInPerSec: Double = 120.0,
    @JvmField var headingJumpRad: Double = 0.2,
    @JvmField var maxTurnRadPerSec: Double = 12.0,
    @JvmField var recoverLoops: Int = 25,
)

/**
 * Localization sanity, split by what each consumer needs:
 * - [positionValid]: x/y finite and not teleporting. Drops for a jump, recovers after
 *   [PoseLimits.recoverLoops] good loops (auto-aim freezes meanwhile).
 * - [headingValid]: heading finite and not teleporting. LATCHES false until [clearHeadingLoss]
 *   (driver heading reset or relocalize), because a heading that jumped stays wrong afterwards.
 *   Field-centric driving needs only this.
 * Jumps are judged against `base + maxRate * dt`, so a long loop (GC, I2C stall) at full speed is
 * not a teleport. Expected jumps (relocalize) are excused with [expectJump].
 */
class PoseWatchdog {
    var positionValid: Boolean = true
        private set
    var headingValid: Boolean = true
        private set
    val poseValid: Boolean get() = positionValid && headingValid
    var rejections: Int = 0
        private set

    /** The last [update] saw a position or heading teleport (not a non-finite reading, not an excused jump). */
    var jumped: Boolean = false
        private set
    private var lastX = Double.NaN
    private var lastY = Double.NaN
    private var lastH = Double.NaN
    private var goodStreak = 0
    private var excuseNext = false

    fun expectJump() {
        excuseNext = true
    }

    fun clearHeadingLoss() {
        headingValid = true
    }

    fun update(x: Double, y: Double, headingRad: Double, dtSec: Double, limits: PoseLimits): Boolean {
        val dt = if (dtSec.isFinite() && dtSec > 0.0) dtSec else 0.0
        val excused = excuseNext
        excuseNext = false

        val xyFinite = x.isFinite() && y.isFinite()
        val xyJump = xyFinite && !excused && lastX.isFinite() && limits.jumpIn > 0.0 &&
            hypot(x - lastX, y - lastY) > limits.jumpIn + limits.maxSpeedInPerSec * dt
        if (!xyFinite || xyJump) {
            positionValid = false
            goodStreak = 0
            rejections++
        } else {
            goodStreak++
            if (!positionValid && goodStreak >= limits.recoverLoops) positionValid = true
        }
        if (xyFinite) {
            lastX = x
            lastY = y
        }

        val hFinite = headingRad.isFinite()
        val hJump = hFinite && !excused && lastH.isFinite() && limits.headingJumpRad > 0.0 &&
            abs(wrapPi(headingRad - lastH)) > limits.headingJumpRad + limits.maxTurnRadPerSec * dt
        if (!hFinite || hJump) {
            if (headingValid) rejections++
            headingValid = false
        }
        if (hFinite) lastH = headingRad
        jumped = xyJump || hJump
        return poseValid
    }

    fun reset() {
        positionValid = true
        headingValid = true
        rejections = 0
        jumped = false
        lastX = Double.NaN
        lastY = Double.NaN
        lastH = Double.NaN
        goodStreak = 0
        excuseNext = false
    }
}

/**
 * Robot-centric mecanum mix for X-pattern rollers, no heading needed. Inputs in Pedro teleop
 * signs (forward +, strafe left +, turn counter-clockwise +). Writes FL, BL, FR, BR into [out],
 * scaled down together so no wheel exceeds 1 and the direction of travel is kept. Non-finite
 * inputs count as 0.
 */
/**
 * Teleop stick vector to robot-frame drive powers, with Pedro 2.1.2 `setTeleOpDrive` semantics
 * (3.x `Follower.manual` only takes robot-frame powers, and 3.x `ManualDrive.fieldCentric` rotates
 * the other way around the offset). Each input clamped to [-1, 1], the (forward, strafe) magnitude
 * to 1. Field-centric: the stick is a field vector rotated by [offsetRad] ("stick forward faces
 * the offset heading"), then into the robot frame by -heading. Robot-centric: rotated by
 * [offsetRad] only (callers pass 0). A non-finite field-centric heading gives zero translation.
 */
object TeleopFrame {
    const val FORWARD = 0
    const val STRAFE = 1
    const val TURN = 2

    fun toRobot(
        forward: Double,
        strafe: Double,
        turn: Double,
        robotCentric: Boolean,
        headingRad: Double,
        offsetRad: Double,
        out: DoubleArray,
    ): DoubleArray {
        var f = clampUnit(forward)
        var s = clampUnit(strafe)
        val mag = hypot(f, s)
        if (mag > 1.0) {
            f /= mag
            s /= mag
        }
        val angle = if (robotCentric) offsetRad else offsetRad - headingRad
        if (!angle.isFinite()) {
            f = 0.0
            s = 0.0
        }
        val c = if (angle.isFinite()) kotlin.math.cos(angle) else 1.0
        val sn = if (angle.isFinite()) kotlin.math.sin(angle) else 0.0
        out[FORWARD] = f * c - s * sn
        out[STRAFE] = f * sn + s * c
        out[TURN] = clampUnit(turn)
        return out
    }

    private fun clampUnit(v: Double): Double = if (v.isFinite()) v.coerceIn(-1.0, 1.0) else 0.0
}

/**
 * Robot-frame strafe correction for mecanum roller slip ([DriveConfig.strafeMultiplier]). A
 * multiplier outside [MIN, MAX] or not finite counts as 1, so a bad tuning value cannot invert or
 * kill strafing. The result is not clamped: the wheel mix normalizes all four powers together.
 */
object StrafeScale {
    const val MIN = 0.5
    const val MAX = 2.0

    fun apply(strafe: Double, multiplier: Double): Double =
        strafe * (if (multiplier.isFinite() && multiplier in MIN..MAX) multiplier else 1.0)
}

object MecanumMix {
    const val FL = 0
    const val BL = 1
    const val FR = 2
    const val BR = 3

    fun robotCentric(forward: Double, strafeLeft: Double, turnCcw: Double, out: DoubleArray): DoubleArray {
        val x = if (forward.isFinite()) forward else 0.0
        val y = if (strafeLeft.isFinite()) strafeLeft else 0.0
        val r = if (turnCcw.isFinite()) turnCcw else 0.0
        out[FL] = x - y - r
        out[BL] = x + y - r
        out[FR] = x + y + r
        out[BR] = x - y + r
        var max = 1.0
        for (i in 0..3) max = maxOf(max, abs(out[i]))
        for (i in 0..3) out[i] /= max
        return out
    }
}

/**
 * Who drives the wheels in teleop. Pedro rotates the teleop vector by the pose heading in both
 * field- and robot-centric modes and its mecanum solver rotates by it again, so a NaN heading
 * makes every wheel power NaN. Pedro's motor cache then skips the write (2.1.2: its compare is
 * false for NaN; 3.x CachedMotor returns early on NaN), so the wheels would keep LAST loop's power:
 * a runaway. Robot-centric
 * driving needs no heading at all, so the drive never stops for a bad pose:
 *
 * - [Mode.FOLLOWER]: normal Pedro teleop. Pose unusable (non-finite or off-field) or heading
 *   untrusted (watchdog latch) -> [Action.ENTER]: stop the follower (Pedro writes 0 to every wheel).
 * - [Mode.ZEROED]: exactly one loop with the wheels at 0, then [Action.GO_DIRECT].
 * - [Mode.DIRECT]: wheels driven by [MecanumMix] through our own motor handles, follower bypassed.
 *   After [resumeLoops] consecutive loops with a usable pose and trusted heading ->
 *   [Action.RESUME]: zero our writes (so Pedro's power cache matches the motors) and restart
 *   Pedro teleop, field-centric again.
 */
class DriveFallback(var resumeLoops: Int = 25) {
    enum class Mode { FOLLOWER, ZEROED, DIRECT }
    enum class Action { NONE, ENTER, GO_DIRECT, RESUME }

    var mode: Mode = Mode.FOLLOWER
        private set

    /** Consecutive good loops while [Mode.DIRECT]. */
    var goodStreak: Int = 0
        private set

    val bypassing: Boolean get() = mode != Mode.FOLLOWER

    fun update(poseUsable: Boolean, headingTrusted: Boolean): Action {
        val good = poseUsable && headingTrusted
        return when (mode) {
            Mode.FOLLOWER -> if (good) {
                Action.NONE
            } else {
                mode = Mode.ZEROED
                goodStreak = 0
                Action.ENTER
            }
            Mode.ZEROED -> {
                mode = Mode.DIRECT
                Action.GO_DIRECT
            }
            Mode.DIRECT -> {
                goodStreak = if (good) goodStreak + 1 else 0
                if (goodStreak >= resumeLoops) {
                    mode = Mode.FOLLOWER
                    goodStreak = 0
                    Action.RESUME
                } else {
                    Action.NONE
                }
            }
        }
    }

    fun reset() {
        mode = Mode.FOLLOWER
        goodStreak = 0
    }
}
