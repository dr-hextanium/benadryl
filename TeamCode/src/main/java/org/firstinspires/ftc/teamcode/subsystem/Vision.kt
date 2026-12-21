package org.firstinspires.ftc.teamcode.subsystem

import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.ftc.FTCCoordinates
import com.pedropathing.geometry.PedroCoordinates
import com.pedropathing.geometry.Pose
import com.qualcomm.hardware.limelightvision.LLResult
import com.qualcomm.hardware.limelightvision.Limelight3A
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D
import org.firstinspires.ftc.teamcode.control.TimeSource
import org.firstinspires.ftc.teamcode.core.Devices
import org.firstinspires.ftc.teamcode.core.HardwareNames
import org.firstinspires.ftc.teamcode.core.ISubsystem
import org.firstinspires.ftc.teamcode.core.Robot
import org.firstinspires.ftc.teamcode.core.Tunables
import kotlin.math.abs
import kotlin.math.hypot

/** Limelight tunables. Keys `vision.<field>`. */
@Configurable
object VisionConfig {
    @JvmField var enabled = true
    @JvmField var pipeline = 0
    /** Use MegaTag2 (needs the robot yaw sent every read) instead of MegaTag1. */
    @JvmField var useMt2 = false
    @JvmField var readPeriodMs = 20.0
    /** MT2 yaw upload period (a network call; throttled separately). */
    @JvmField var yawUploadPeriodMs = 50.0

    // Relocalization gate
    @JvmField var minTags = 1
    @JvmField var maxLatencyMs = 80.0
    @JvmField var maxStalenessMs = 150.0
    @JvmField var maxSpeedInPerSec = 4.0
    @JvmField var maxTurnDegPerSec = 20.0
    /** Vision pose farther than this from odometry is rejected as an outlier. */
    @JvmField var maxCorrectionIn = 24.0
    /**
     * Corrections smaller than both of these are skipped (odometry already agrees; applying them
     * only adds jitter). Translation in inches, heading in degrees.
     */
    @JvmField var minCorrectionIn = 1.0
    @JvmField var minCorrectionDeg = 2.0
    /** Minimum time between two relocalizations. */
    @JvmField var relocalizeCooldownMs = 1000.0
    /** Results unchanged (same timestamp) this long mean the camera stopped updating. */
    @JvmField var frozenMs = 1000.0

    /** Feed per-tag heights to the HIVE tracker (fiducial results must be enabled in the pipeline). */
    @JvmField var tagHeightsEnabled = true
    /**
     * Added to each tag's robot-space z to get height above the TILES. 0 when the Limelight's
     * robot-space origin is configured on the floor; else the origin's height. Verify on hardware.
     */
    @JvmField var tagHeightOffsetIn = 0.0

    init {
        Tunables.register("vision.enabled", ::enabled)
        Tunables.register("vision.pipeline", ::pipeline)
        Tunables.register("vision.useMt2", ::useMt2)
        Tunables.register("vision.readPeriodMs", ::readPeriodMs)
        Tunables.register("vision.yawUploadPeriodMs", ::yawUploadPeriodMs)
        Tunables.register("vision.minTags", ::minTags)
        Tunables.register("vision.maxLatencyMs", ::maxLatencyMs)
        Tunables.register("vision.maxStalenessMs", ::maxStalenessMs)
        Tunables.register("vision.maxSpeedInPerSec", ::maxSpeedInPerSec)
        Tunables.register("vision.maxTurnDegPerSec", ::maxTurnDegPerSec)
        Tunables.register("vision.maxCorrectionIn", ::maxCorrectionIn)
        Tunables.register("vision.minCorrectionIn", ::minCorrectionIn)
        Tunables.register("vision.minCorrectionDeg", ::minCorrectionDeg)
        Tunables.register("vision.relocalizeCooldownMs", ::relocalizeCooldownMs)
        Tunables.register("vision.frozenMs", ::frozenMs)
        Tunables.register("vision.tagHeightsEnabled", ::tagHeightsEnabled)
        Tunables.register("vision.tagHeightOffsetIn", ::tagHeightOffsetIn)
    }
}

/**
 * Pure relocalization gate: vision may overwrite odometry only when the robot is nearly still,
 * the result is fresh and multi-tag enough, and the correction is plausible.
 */
object VisionGate {
    fun accept(
        valid: Boolean,
        tagCount: Int,
        latencyMs: Double,
        stalenessMs: Double,
        speedInPerSec: Double,
        turnDegPerSec: Double,
        correctionIn: Double,
        minTags: Int,
        maxLatencyMs: Double,
        maxStalenessMs: Double,
        maxSpeedInPerSec: Double,
        maxTurnDegPerSec: Double,
        maxCorrectionIn: Double,
    ): Boolean =
        valid &&
            tagCount >= minTags &&
            latencyMs.isFinite() && latencyMs <= maxLatencyMs &&
            stalenessMs.isFinite() && stalenessMs <= maxStalenessMs &&
            speedInPerSec.isFinite() && speedInPerSec <= maxSpeedInPerSec &&
            turnDegPerSec.isFinite() && abs(turnDegPerSec) <= maxTurnDegPerSec &&
            correctionIn.isFinite() && correctionIn <= maxCorrectionIn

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
 * Chassis-fixed Limelight 3A (pitched up 55 deg, docs/CAD.md). Fully optional: absent, disabled
 * or frozen, it reports nothing and the robot runs on odometry.
 *
 * Exposes the latest botpose ([botpose], Pedro frame, inches) with [hasPose], [tagCount],
 * [latencyMs] and [stalenessMs]. [shouldRelocalize] applies [VisionGate]; a command performs the
 * actual `drive.relocalize`. Slow loops shed processing on alternate loops ([Robot.shed]).
 *
 * Reads are throttled ([VisionConfig.readPeriodMs]) and allocate (LLResult parsing is the SDK's);
 * the MT2 yaw upload is a network call and is throttled separately.
 */
class Vision(
    hardwareMap: HardwareMap,
    private val clock: TimeSource = TimeSource.SYSTEM,
) : ISubsystem, Guarded {
    private val limelight: Limelight3A? =
        if (VisionConfig.enabled) Devices.optional(hardwareMap, Limelight3A::class.java, HardwareNames.Vision.LIMELIGHT) else null

    private val readThrottle = Throttle(0.02)
    private val yawThrottle = Throttle(0.05, 0.01)
    private var running = false
    private var lastResultTimestamp = Double.NaN
    private var lastResultChangeSec = Double.NaN
    private var lastRelocalizeSec = Double.NEGATIVE_INFINITY
    private var robotHeadingRad = Double.NaN

    override var disabled: Boolean = false
    override var forceManual: Boolean = false

    var hasPose: Boolean = false
        private set
    var botpose: Pose = Pose()
        private set
    var tagCount: Int = 0
        private set
    var latencyMs: Double = Double.NaN
        private set
    var stalenessMs: Double = Double.NaN
        private set
    var frozen: Boolean = false
        private set
    var failed: Boolean = false
        private set

    override val health: Health
        get() = when {
            limelight == null -> Health.ABSENT
            disabled || forceManual -> Health.DISABLED
            failed || frozen -> Health.DEGRADED
            else -> Health.OK
        }

    private val active: Boolean get() = limelight != null && running && !disabled && !forceManual && !failed

    /** Robot heading (Pedro, rad) for MT2. Call each loop when [VisionConfig.useMt2]. */
    fun setRobotHeading(headingRad: Double) {
        robotHeadingRad = headingRad
    }

    /**
     * True when [botpose] passes [VisionGate] against the odometry [odometry] pose and the cooldown
     * has passed. Call [markRelocalized] after applying it.
     */
    fun shouldRelocalize(odometry: Pose, speedInPerSec: Double, turnRadPerSec: Double): Boolean {
        if (!active || !hasPose || frozen) return false
        if ((clock.seconds() - lastRelocalizeSec) * 1000.0 < VisionConfig.relocalizeCooldownMs) return false
        val correctionIn = hypot(botpose.x - odometry.x, botpose.y - odometry.y)
        return VisionGate.accept(
            hasPose, tagCount, latencyMs, stalenessMs, speedInPerSec, Math.toDegrees(turnRadPerSec),
            correctionIn,
            VisionConfig.minTags, VisionConfig.maxLatencyMs, VisionConfig.maxStalenessMs,
            VisionConfig.maxSpeedInPerSec, VisionConfig.maxTurnDegPerSec, VisionConfig.maxCorrectionIn,
        ) && VisionGate.worthApplying(
            correctionIn, VisionGate.headingErrorDeg(botpose.heading, odometry.heading),
            VisionConfig.minCorrectionIn, VisionConfig.minCorrectionDeg,
        )
    }

    fun markRelocalized() {
        lastRelocalizeSec = clock.seconds()
    }

    /** Camera polling starts at init; it is not actuator motion. */
    override fun start() {}

    /** Tag sightings from the newest result, for `field.HiveTracker.onTagObservation`. */
    val observedTagIds = IntArray(MAX_TAG_OBSERVATIONS)
    val observedTagZIn = DoubleArray(MAX_TAG_OBSERVATIONS)

    /** Valid entries in [observedTagIds]/[observedTagZIn]; nonzero only on a loop with a new result. */
    var observedTagCount: Int = 0
        private set

    override fun reset() {
        hasPose = false
        tagCount = 0
        observedTagCount = 0
        latencyMs = Double.NaN
        stalenessMs = Double.NaN
        frozen = false
        lastResultTimestamp = Double.NaN
        lastResultChangeSec = Double.NaN
        lastRelocalizeSec = Double.NEGATIVE_INFINITY
        readThrottle.reset()
        yawThrottle.reset()
        val ll = limelight ?: return
        try {
            ll.pipelineSwitch(VisionConfig.pipeline)
            ll.start()
            running = true
            failed = false
        } catch (e: Exception) {
            failed = true
            running = false
        }
    }

    override fun read() {
        observedTagCount = 0
        val ll = limelight ?: return
        if (!active || Robot.shed.skipVision) {
            // A shed loop must not leave last loop's pose looking fresh to the relocalize gate.
            hasPose = false
            return
        }
        val now = clock.seconds()
        try {
            if (VisionConfig.useMt2 && robotHeadingRad.isFinite()) {
                yawThrottle.periodSec = VisionConfig.yawUploadPeriodMs / 1000.0
                if (yawThrottle.ready(now)) ll.updateRobotOrientation(Math.toDegrees(ftcHeading(robotHeadingRad)))
            }
            readThrottle.periodSec = VisionConfig.readPeriodMs / 1000.0
            if (!readThrottle.ready(now)) return
            val result = ll.latestResult
            if (result == null || !result.isValid) {
                hasPose = false
                tagCount = 0
                return
            }
            if (result.timestamp != lastResultTimestamp) {
                lastResultTimestamp = result.timestamp
                lastResultChangeSec = now
                if (VisionConfig.tagHeightsEnabled) latchTagHeights(result)
            }
            frozen = !lastResultChangeSec.isNaN() && (now - lastResultChangeSec) * 1000.0 > VisionConfig.frozenMs
            tagCount = result.botposeTagCount
            latencyMs = result.captureLatency + result.targetingLatency
            stalenessMs = result.staleness.toDouble()
            val pose = toPedro(if (VisionConfig.useMt2) result.botpose_MT2 else result.botpose)
            hasPose = pose != null && tagCount > 0 && !frozen
            if (pose != null) botpose = pose
        } catch (e: Exception) {
            // A misbehaving camera must never take the loop down.
            failed = true
            hasPose = false
        }
    }

    override fun update() {}

    override fun write() {}

    override fun telemetry(telemetry: Telemetry) {
        telemetry.addData(
            "Vision", "%s pose %b tags %d lat %.0f ms (%.1f, %.1f)",
            health, hasPose, tagCount, latencyMs, botpose.x, botpose.y,
        )
    }

    private fun latchTagHeights(result: LLResult) {
        val fiducials = result.fiducialResults ?: return
        var n = 0
        for (i in fiducials.indices) {
            if (n >= MAX_TAG_OBSERVATIONS) break
            val f = fiducials[i]
            val z = f.targetPoseRobotSpace?.position?.toUnit(DistanceUnit.INCH)?.z ?: continue
            if (!z.isFinite()) continue
            observedTagIds[n] = f.fiducialId
            observedTagZIn[n] = z + VisionConfig.tagHeightOffsetIn
            n++
        }
        observedTagCount = n
    }

    private companion object {
        const val MAX_TAG_OBSERVATIONS = 8
    }

    private fun toPedro(p: Pose3D?): Pose? {
        if (p == null) return null
        val pos = p.position.toUnit(DistanceUnit.INCH)
        val yaw = p.orientation.getYaw(AngleUnit.RADIANS)
        if (!(pos.x.isFinite() && pos.y.isFinite() && yaw.isFinite())) return null
        // An all-zero botpose is the Limelight's "no solution".
        if (pos.x == 0.0 && pos.y == 0.0) return null
        return Pose(pos.x, pos.y, yaw, FTCCoordinates.INSTANCE).getAsCoordinateSystem(PedroCoordinates.INSTANCE)
    }

    private fun ftcHeading(pedroHeadingRad: Double): Double =
        Pose(72.0, 72.0, pedroHeadingRad, PedroCoordinates.INSTANCE).getAsCoordinateSystem(FTCCoordinates.INSTANCE).heading
}
