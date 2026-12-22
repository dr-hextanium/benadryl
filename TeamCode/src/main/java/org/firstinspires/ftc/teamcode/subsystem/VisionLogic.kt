package org.firstinspires.ftc.teamcode.subsystem

import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.field.FieldMap
import org.firstinspires.ftc.teamcode.field.FieldPose
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin
import kotlin.math.tan

/**
 * Chassis-fixed camera pose on the robot: lens [forwardIn] ahead of and [leftIn] left of the robot
 * center, [heightIn] above the TILES, optical axis pitched [pitchDeg] above horizontal (no yaw or
 * roll). docs/CAD.md: 5.41 in forward, centered, 8.59 in up, pitched up 55 deg.
 *
 * Limelight camera space (docs.limelightvision.io, 3D coordinate systems): +X right, +Y down,
 * +Z out of the lens. Robot space here: forward, left, up. Inputs and outputs in inches.
 */
class CameraMount(
    @JvmField var forwardIn: Double,
    @JvmField var leftIn: Double,
    @JvmField var heightIn: Double,
    @JvmField var pitchDeg: Double,
) {
    private val p: Double get() = Math.toRadians(pitchDeg)

    fun robotForward(camX: Double, camY: Double, camZ: Double): Double = forwardIn + camZ * cos(p) + camY * sin(p)

    fun robotLeft(camX: Double, camY: Double, camZ: Double): Double = leftIn - camX

    /** Height above the TILES of a camera-space point. Odometry-free. */
    fun robotUp(camX: Double, camY: Double, camZ: Double): Double = heightIn + camZ * sin(p) - camY * cos(p)

    /** Inverse of the three functions above, for tests: robot-space point to camera space. */
    fun toCamera(forward: Double, left: Double, up: Double, out: DoubleArray) {
        val f = forward - forwardIn
        val u = up - heightIn
        out[0] = leftIn - left
        out[1] = f * sin(p) - u * cos(p)
        out[2] = f * cos(p) + u * sin(p)
    }
}

/** Nearest POLLEN from the color pipeline. [groundValid] when the floor intercept was solvable. */
class PollenSighting {
    @JvmField var valid = false
    @JvmField var txDeg = Double.NaN
    @JvmField var tyDeg = Double.NaN
    @JvmField var areaPct = Double.NaN
    @JvmField var groundValid = false
    @JvmField var forwardIn = Double.NaN
    @JvmField var leftIn = Double.NaN
    @JvmField var rangeIn = Double.NaN

    fun clear() {
        valid = false
        txDeg = Double.NaN
        tyDeg = Double.NaN
        areaPct = Double.NaN
        groundValid = false
        forwardIn = Double.NaN
        leftIn = Double.NaN
        rangeIn = Double.NaN
    }

    fun copyFrom(o: PollenSighting) {
        valid = o.valid
        txDeg = o.txDeg
        tyDeg = o.tyDeg
        areaPct = o.areaPct
        groundValid = o.groundValid
        forwardIn = o.forwardIn
        leftIn = o.leftIn
        rangeIn = o.rangeIn
    }
}

/**
 * POLLEN (2.8 in ball, center 1.4 in up) finder math. tx/ty are the Limelight target angles in
 * degrees (tx positive = right of the crosshair, ty positive = above it).
 *
 * GEOMETRY LIMIT: with the CAD mount (pitched up 55 deg, vertical FOV 42 deg) the lowest ray is
 * 34 deg ABOVE horizontal, so a ball on the floor is never in view. [floorInView] is false for that
 * mount and Vision keeps the POLLEN features off. They only work after the camera is re-pitched.
 */
object PollenFinder {
    const val BALL_CENTER_Z_IN = 1.4

    /** Limelight 3A vertical field of view (docs.limelightvision.io hardware comparison). */
    const val LL3A_VFOV_DEG = 42.0

    /** True if any ray in the vertical FOV points down to a target at [targetZIn] below the lens. */
    fun floorInView(mount: CameraMount, vFovDeg: Double = LL3A_VFOV_DEG, targetZIn: Double = BALL_CENTER_Z_IN): Boolean =
        mount.heightIn > targetZIn && mount.pitchDeg - vFovDeg / 2.0 < 0.0

    /**
     * Robot-space intercept of the ray through (tx, ty) with the plane z = [targetZIn]. Writes
     * forward/left/range into [out] and returns true; false (and [out] ground fields NaN) when the
     * ray does not reach the plane in front of the camera.
     */
    fun groundIntercept(txDeg: Double, tyDeg: Double, mount: CameraMount, out: PollenSighting, targetZIn: Double = BALL_CENTER_Z_IN): Boolean {
        out.groundValid = false
        out.forwardIn = Double.NaN
        out.leftIn = Double.NaN
        out.rangeIn = Double.NaN
        if (!txDeg.isFinite() || !tyDeg.isFinite() || abs(txDeg) >= 89.0 || abs(tyDeg) >= 89.0) return false
        // Pinhole ray in camera space: (tan tx, -tan ty, 1) with +Y down.
        val cx = tan(Math.toRadians(txDeg))
        val cy = -tan(Math.toRadians(tyDeg))
        val p = Math.toRadians(mount.pitchDeg)
        val dForward = cos(p) + cy * sin(p)
        val dLeft = -cx
        val dUp = sin(p) - cy * cos(p)
        val rise = targetZIn - mount.heightIn
        if (abs(dUp) < 1e-9) return false
        val t = rise / dUp
        if (t <= 0.0 || !t.isFinite()) return false
        val f = mount.forwardIn + t * dForward
        val l = mount.leftIn + t * dLeft
        out.forwardIn = f
        out.leftIn = l
        out.rangeIn = hypot(f, l)
        out.groundValid = true
        return true
    }

    /**
     * Picks the nearest of [n] color targets: smallest ground range when any intercept solves,
     * else the largest area. Writes it into [out]; returns false with [out] cleared when n is 0
     * or every target is junk. [scratch] avoids allocation.
     */
    fun pickNearest(
        txDeg: DoubleArray,
        tyDeg: DoubleArray,
        areaPct: DoubleArray,
        n: Int,
        mount: CameraMount,
        minAreaPct: Double,
        out: PollenSighting,
        scratch: PollenSighting,
    ): Boolean {
        out.clear()
        var bestRange = Double.POSITIVE_INFINITY
        var bestArea = Double.NEGATIVE_INFINITY
        for (i in 0 until n) {
            val a = areaPct[i]
            if (!a.isFinite() || a < minAreaPct || !txDeg[i].isFinite() || !tyDeg[i].isFinite()) continue
            scratch.clear()
            scratch.valid = true
            scratch.txDeg = txDeg[i]
            scratch.tyDeg = tyDeg[i]
            scratch.areaPct = a
            groundIntercept(txDeg[i], tyDeg[i], mount, scratch)
            val better = when {
                scratch.groundValid && !(out.valid && out.groundValid) -> true
                scratch.groundValid -> scratch.rangeIn < bestRange
                out.valid && out.groundValid -> false
                else -> a > bestArea
            }
            if (better) {
                out.copyFrom(scratch)
                bestRange = if (scratch.groundValid) scratch.rangeIn else Double.POSITIVE_INFINITY
                bestArea = a
            }
        }
        return out.valid
    }
}

/** Teleop "rotate toward POLLEN while I translate" assist. Pedro turn sign: counter-clockwise +. */
object PollenAssist {
    /** Turn command for a target at [txDeg]: target right (tx > 0) turns clockwise (negative). */
    fun turn(txDeg: Double, kPPerDeg: Double, maxTurn: Double, deadbandDeg: Double): Double {
        if (!txDeg.isFinite() || abs(txDeg) <= deadbandDeg) return 0.0
        return (-kPPerDeg * txDeg).coerceIn(-abs(maxTurn), abs(maxTurn))
    }

    /** The driver's right stick wins once past [overrideThreshold]; else the assist turn. */
    fun blend(driverTurn: Double, assistTurn: Double, overrideThreshold: Double): Double =
        if (abs(driverTurn) > overrideThreshold || !assistTurn.isFinite()) driverTurn else assistTurn
}

/** Field target for driving onto a seen POLLEN. */
object PollenApproach {
    /**
     * Pose [standoffIn] short of the ball along the line from the robot, facing the ball, from a
     * robot-space sighting ([forwardIn], [leftIn]) and the robot pose (Pedro). Null when the
     * input is not finite, the ball is farther than [maxRangeIn], or (with [alliance] set) the
     * ball or the target pose is not on our own half (G402 in AUTO).
     */
    fun target(
        robotX: Double,
        robotY: Double,
        robotHeadingRad: Double,
        forwardIn: Double,
        leftIn: Double,
        standoffIn: Double,
        maxRangeIn: Double,
        alliance: Alliance?,
    ): FieldPose? {
        if (!(robotX.isFinite() && robotY.isFinite() && robotHeadingRad.isFinite() && forwardIn.isFinite() && leftIn.isFinite())) return null
        val range = hypot(forwardIn, leftIn)
        if (range > maxRangeIn) return null
        val c = cos(robotHeadingRad)
        val s = sin(robotHeadingRad)
        val bx = robotX + forwardIn * c - leftIn * s
        val by = robotY + forwardIn * s + leftIn * c
        val dx = bx - robotX
        val dy = by - robotY
        val d = hypot(dx, dy)
        val bearing = atan2(dy, dx)
        val keep = (d - standoffIn).coerceAtLeast(0.0)
        val tx = robotX + keep * cos(bearing)
        val ty = robotY + keep * sin(bearing)
        if (alliance != null) {
            val margin = FieldMap.START_HALF_IN
            if (FieldMap.depthIntoOwnHalf(alliance, bx) <= 0.0 || FieldMap.depthIntoOwnHalf(alliance, tx) < margin) return null
        }
        return FieldPose(tx, ty, bearing)
    }
}

/** Gate limits for one relocalization context (normal or during a path). */
class RelocalizeLimits(
    @JvmField var minTags: Int,
    @JvmField var singleTagMaxDistIn: Double,
    @JvmField var maxAvgTagDistIn: Double,
    @JvmField var maxLatencyMs: Double,
    @JvmField var maxStalenessMs: Double,
    @JvmField var maxSpeedInPerSec: Double,
    @JvmField var maxTurnDegPerSec: Double,
    @JvmField var maxCorrectionIn: Double,
    /** Heading disagreement with odometry (IMU) above this rejects the solve as an outlier. */
    @JvmField var maxHeadingCorrectionDeg: Double,
)

/**
 * Pure relocalization gate: vision may overwrite odometry only when the robot is slow, the
 * result is fresh, every HIVE tag in the frame is UP (the field map holds UP poses only), the
 * solve is multi-tag or close, and the correction is plausible (outlier rejection vs odometry).
 */
object VisionGate {
    fun accept(
        valid: Boolean,
        tagCount: Int,
        avgTagDistIn: Double,
        allTagsUp: Boolean,
        latencyMs: Double,
        stalenessMs: Double,
        speedInPerSec: Double,
        turnDegPerSec: Double,
        correctionIn: Double,
        headingErrorDeg: Double,
        limits: RelocalizeLimits,
    ): Boolean =
        valid && allTagsUp &&
            tagCount >= limits.minTags &&
            avgTagDistIn.isFinite() && avgTagDistIn <= limits.maxAvgTagDistIn &&
            (tagCount >= 2 || avgTagDistIn <= limits.singleTagMaxDistIn) &&
            latencyMs.isFinite() && latencyMs <= limits.maxLatencyMs &&
            stalenessMs.isFinite() && stalenessMs <= limits.maxStalenessMs &&
            speedInPerSec.isFinite() && speedInPerSec <= limits.maxSpeedInPerSec &&
            turnDegPerSec.isFinite() && abs(turnDegPerSec) <= limits.maxTurnDegPerSec &&
            correctionIn.isFinite() && correctionIn <= limits.maxCorrectionIn &&
            headingErrorDeg.isFinite() && abs(headingErrorDeg) <= limits.maxHeadingCorrectionDeg

    /**
     * True when the correction is big enough to be worth applying: at least [minCorrectionIn]
     * of translation or [minCorrectionDeg] of heading (either sign). NaN never qualifies.
     */
    fun worthApplying(correctionIn: Double, headingErrorDeg: Double, minCorrectionIn: Double, minCorrectionDeg: Double): Boolean =
        (correctionIn.isFinite() && correctionIn >= minCorrectionIn) ||
            (headingErrorDeg.isFinite() && abs(headingErrorDeg) >= minCorrectionDeg)

    /** Signed heading difference [visionRad] - [odometryRad], wrapped to (-180, 180] degrees. */
    fun headingErrorDeg(visionRad: Double, odometryRad: Double): Double = Math.toDegrees(wrapPi(visionRad - odometryRad))
}

/**
 * Limelight link watchdog. DISCONNECTED: the SDK reports no connection. NO_DATA: no update for
 * [noDataMs], or the result timestamp has not changed for [frozenMs] (camera hung). Recovery is
 * automatic but needs [recoverMs] of continuous good data, so a flapping cable does not toggle
 * features every loop. [usable] is what vision features check.
 */
class VisionWatchdog(
    @JvmField var noDataMs: Double = 500.0,
    @JvmField var frozenMs: Double = 1000.0,
    @JvmField var recoverMs: Double = 500.0,
) {
    enum class State { OK, NO_DATA, DISCONNECTED }

    var state: State = State.OK
        private set

    /** False from the first bad reading until [recoverMs] of good ones. True before any data at all is judged. */
    var usable: Boolean = true
        private set

    private var lastTimestamp = Double.NaN
    private var lastChangeSec = Double.NaN
    private var goodSinceSec = Double.NaN

    fun reset(nowSec: Double) {
        state = State.OK
        usable = true
        lastTimestamp = Double.NaN
        lastChangeSec = nowSec
        goodSinceSec = nowSec
    }

    /**
     * [msSinceUpdate]: Limelight3A.getTimeSinceLastUpdate. [resultTimestamp]: LLResult timestamp
     * of the newest result (NaN if none).
     */
    fun update(nowSec: Double, connected: Boolean, msSinceUpdate: Double, resultTimestamp: Double): State {
        if (lastChangeSec.isNaN()) lastChangeSec = nowSec
        if (resultTimestamp.isFinite() && resultTimestamp != lastTimestamp) {
            lastTimestamp = resultTimestamp
            lastChangeSec = nowSec
        }
        state = when {
            !connected -> State.DISCONNECTED
            !msSinceUpdate.isFinite() || msSinceUpdate > noDataMs -> State.NO_DATA
            (nowSec - lastChangeSec) * 1000.0 > frozenMs -> State.NO_DATA
            else -> State.OK
        }
        if (state != State.OK) {
            usable = false
            goodSinceSec = Double.NaN
        } else {
            if (goodSinceSec.isNaN()) goodSinceSec = nowSec
            if (!usable && (nowSec - goodSinceSec) * 1000.0 >= recoverMs) usable = true
        }
        return state
    }
}

/**
 * Pipeline switching with latency awareness. Results produced before the Limelight actually
 * changed pipelines still carry the old index, so [accepts] drops them. [want] says when to send
 * the switch: on a change, and again every [retrySec] while results still show another pipeline.
 */
class PipelineSwitcher(@JvmField var retrySec: Double = 0.5) {
    var requested: Int = -1
        private set
    private var lastSendSec = Double.NaN
    private var confirmed = false

    /** True while the newest results are from [requested]. */
    val settled: Boolean get() = confirmed

    fun reset() {
        requested = -1
        lastSendSec = Double.NaN
        confirmed = false
    }

    /** Request [index]; returns true when the caller should send pipelineSwitch now. */
    fun want(index: Int, nowSec: Double): Boolean {
        if (index != requested) {
            requested = index
            confirmed = false
            lastSendSec = nowSec
            return true
        }
        if (!confirmed && !lastSendSec.isNaN() && nowSec - lastSendSec >= retrySec) {
            lastSendSec = nowSec
            return true
        }
        return false
    }

    /** Feed each new result's pipeline index; true if it belongs to the requested pipeline. */
    fun accepts(resultPipelineIndex: Int): Boolean {
        confirmed = resultPipelineIndex == requested
        return confirmed
    }
}
