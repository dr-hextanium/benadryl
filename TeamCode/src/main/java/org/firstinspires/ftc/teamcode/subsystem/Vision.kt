package org.firstinspires.ftc.teamcode.subsystem

import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.math.Pose
import com.qualcomm.hardware.limelightvision.LLFieldMap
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
import org.firstinspires.ftc.teamcode.field.FtcFieldFrame
import org.firstinspires.ftc.teamcode.field.HiveTagClassifier
import org.firstinspires.ftc.teamcode.field.HiveVoteFilter
import kotlin.math.hypot
import kotlin.math.sqrt

/** Limelight tunables. Keys `vision.<field>`. Setup and verification: docs/LIMELIGHT.md. */
@Configurable
object VisionConfig {
    @JvmField var enabled = true

    // ---- pipelines (slot numbers on the Limelight) ----
    /** AprilTag pipeline slot (36h11, field map uploaded). */
    @JvmField var pipeline = 0
    /** Yellow POLLEN color pipeline slot. */
    @JvmField var colorPipeline = 1
    /** Resend a pipeline switch this often until results show the new pipeline. */
    @JvmField var pipelineRetryMs = 500.0

    /** Use MegaTag2 (needs the robot yaw sent every read). Off until checked on the robot. */
    @JvmField var useMt2 = false
    @JvmField var readPeriodMs = 20.0
    /** MT2 yaw upload period (a network call; throttled separately). */
    @JvmField var yawUploadPeriodMs = 50.0

    // ---- camera mount (docs/CAD.md); used for tag heights and POLLEN ground math ----
    @JvmField var camForwardIn = 5.41
    @JvmField var camLeftIn = 0.0
    @JvmField var camHeightIn = 8.59
    @JvmField var camPitchDeg = 55.0

    // ---- link watchdog ----
    /** No update from the Limelight for this long: NO_DATA, vision features off. */
    @JvmField var noDataMs = 500.0
    /** Result timestamp unchanged this long: camera hung, vision features off. */
    @JvmField var frozenMs = 1000.0
    /** Good data needed this long before vision features come back. */
    @JvmField var recoverMs = 500.0

    // ---- relocalization gate (normal: robot nearly still) ----
    @JvmField var minTags = 1
    /** A single-tag MT1 solve is used only this close (avg tag distance, in). */
    @JvmField var singleTagMaxDistIn = 48.0
    @JvmField var maxAvgTagDistIn = 100.0
    @JvmField var maxLatencyMs = 80.0
    @JvmField var maxStalenessMs = 150.0
    @JvmField var maxSpeedInPerSec = 4.0
    @JvmField var maxTurnDegPerSec = 20.0
    /** Vision pose farther than this from odometry is rejected as an outlier. */
    @JvmField var maxCorrectionIn = 24.0
    /** Vision heading farther than this from odometry (Pinpoint IMU) is rejected as an outlier. */
    @JvmField var maxHeadingCorrectionDeg = 10.0
    /**
     * Corrections smaller than both of these are skipped (odometry already agrees; applying them
     * only adds jitter). Translation in inches, heading in degrees.
     */
    @JvmField var minCorrectionIn = 1.0
    @JvmField var minCorrectionDeg = 2.0
    /** Minimum time between two relocalizations. */
    @JvmField var relocalizeCooldownMs = 1000.0

    // ---- relocalization while a path runs (auto): off, and much stricter when on ----
    @JvmField var relocalizeDuringPath = false
    @JvmField var pathMinTags = 2
    @JvmField var pathMaxAvgTagDistIn = 60.0
    @JvmField var pathMaxSpeedInPerSec = 12.0
    @JvmField var pathMaxTurnDegPerSec = 30.0
    @JvmField var pathMaxCorrectionIn = 4.0
    @JvmField var pathMaxHeadingCorrectionDeg = 3.0

    // ---- HIVE tip detection ----
    /** Feed tag heights to the HIVE tracker. Heights are always measured (relocalization needs them). */
    @JvmField var tagHeightsEnabled = true
    @JvmField var tagHeightToleranceIn = 4.0
    @JvmField var tagMaxRangeIn = 120.0
    @JvmField var hiveMinConfidence = 0.3
    @JvmField var hiveMinFrames = 3
    @JvmField var hiveMinSpanMs = 150.0
    @JvmField var hiveMaxGapMs = 300.0

    // ---- POLLEN finder (off: the CAD mount cannot see the floor, docs/LIMELIGHT.md) ----
    @JvmField var pollenEnabled = false
    @JvmField var pollenMinAreaPct = 0.05
    /** A POLLEN sighting older than this is not used. */
    @JvmField var pollenFreshMs = 250.0
    @JvmField var assistKpPerDeg = 0.02
    @JvmField var assistMaxTurn = 0.5
    @JvmField var assistDeadbandDeg = 1.5
    /** Driver right stick past this overrides the assist turn. */
    @JvmField var assistOverride = 0.2

    init {
        Tunables.register("vision.enabled", ::enabled)
        Tunables.register("vision.pipeline", ::pipeline)
        Tunables.register("vision.colorPipeline", ::colorPipeline)
        Tunables.register("vision.pipelineRetryMs", ::pipelineRetryMs)
        Tunables.register("vision.useMt2", ::useMt2)
        Tunables.register("vision.readPeriodMs", ::readPeriodMs)
        Tunables.register("vision.yawUploadPeriodMs", ::yawUploadPeriodMs)
        Tunables.register("vision.camForwardIn", ::camForwardIn)
        Tunables.register("vision.camLeftIn", ::camLeftIn)
        Tunables.register("vision.camHeightIn", ::camHeightIn)
        Tunables.register("vision.camPitchDeg", ::camPitchDeg)
        Tunables.register("vision.noDataMs", ::noDataMs)
        Tunables.register("vision.frozenMs", ::frozenMs)
        Tunables.register("vision.recoverMs", ::recoverMs)
        Tunables.register("vision.minTags", ::minTags)
        Tunables.register("vision.singleTagMaxDistIn", ::singleTagMaxDistIn)
        Tunables.register("vision.maxAvgTagDistIn", ::maxAvgTagDistIn)
        Tunables.register("vision.maxLatencyMs", ::maxLatencyMs)
        Tunables.register("vision.maxStalenessMs", ::maxStalenessMs)
        Tunables.register("vision.maxSpeedInPerSec", ::maxSpeedInPerSec)
        Tunables.register("vision.maxTurnDegPerSec", ::maxTurnDegPerSec)
        Tunables.register("vision.maxCorrectionIn", ::maxCorrectionIn)
        Tunables.register("vision.maxHeadingCorrectionDeg", ::maxHeadingCorrectionDeg)
        Tunables.register("vision.minCorrectionIn", ::minCorrectionIn)
        Tunables.register("vision.minCorrectionDeg", ::minCorrectionDeg)
        Tunables.register("vision.relocalizeCooldownMs", ::relocalizeCooldownMs)
        Tunables.register("vision.relocalizeDuringPath", ::relocalizeDuringPath)
        Tunables.register("vision.pathMinTags", ::pathMinTags)
        Tunables.register("vision.pathMaxAvgTagDistIn", ::pathMaxAvgTagDistIn)
        Tunables.register("vision.pathMaxSpeedInPerSec", ::pathMaxSpeedInPerSec)
        Tunables.register("vision.pathMaxTurnDegPerSec", ::pathMaxTurnDegPerSec)
        Tunables.register("vision.pathMaxCorrectionIn", ::pathMaxCorrectionIn)
        Tunables.register("vision.pathMaxHeadingCorrectionDeg", ::pathMaxHeadingCorrectionDeg)
        Tunables.register("vision.tagHeightsEnabled", ::tagHeightsEnabled)
        Tunables.register("vision.tagHeightToleranceIn", ::tagHeightToleranceIn)
        Tunables.register("vision.tagMaxRangeIn", ::tagMaxRangeIn)
        Tunables.register("vision.hiveMinConfidence", ::hiveMinConfidence)
        Tunables.register("vision.hiveMinFrames", ::hiveMinFrames)
        Tunables.register("vision.hiveMinSpanMs", ::hiveMinSpanMs)
        Tunables.register("vision.hiveMaxGapMs", ::hiveMaxGapMs)
        Tunables.register("vision.pollenEnabled", ::pollenEnabled)
        Tunables.register("vision.pollenMinAreaPct", ::pollenMinAreaPct)
        Tunables.register("vision.pollenFreshMs", ::pollenFreshMs)
        Tunables.register("vision.assistKpPerDeg", ::assistKpPerDeg)
        Tunables.register("vision.assistMaxTurn", ::assistMaxTurn)
        Tunables.register("vision.assistDeadbandDeg", ::assistDeadbandDeg)
        Tunables.register("vision.assistOverride", ::assistOverride)
    }

    fun mount(into: CameraMount) {
        into.forwardIn = camForwardIn
        into.leftIn = camLeftIn
        into.heightIn = camHeightIn
        into.pitchDeg = camPitchDeg
    }

    fun limits(into: RelocalizeLimits, duringPath: Boolean) {
        into.minTags = if (duringPath) maxOf(minTags, pathMinTags) else minTags
        into.singleTagMaxDistIn = singleTagMaxDistIn
        into.maxAvgTagDistIn = if (duringPath) minOf(maxAvgTagDistIn, pathMaxAvgTagDistIn) else maxAvgTagDistIn
        into.maxLatencyMs = maxLatencyMs
        into.maxStalenessMs = maxStalenessMs
        into.maxSpeedInPerSec = if (duringPath) pathMaxSpeedInPerSec else maxSpeedInPerSec
        into.maxTurnDegPerSec = if (duringPath) pathMaxTurnDegPerSec else maxTurnDegPerSec
        into.maxCorrectionIn = if (duringPath) minOf(maxCorrectionIn, pathMaxCorrectionIn) else maxCorrectionIn
        into.maxHeadingCorrectionDeg =
            if (duringPath) minOf(maxHeadingCorrectionDeg, pathMaxHeadingCorrectionDeg) else maxHeadingCorrectionDeg
    }

    fun hiveFilter(into: HiveVoteFilter.Config) {
        into.heightToleranceIn = tagHeightToleranceIn
        into.maxRangeIn = tagMaxRangeIn
        into.minConfidence = hiveMinConfidence
        into.minFrames = hiveMinFrames
        into.minSpanSec = hiveMinSpanMs / 1000.0
        into.maxGapSec = hiveMaxGapMs / 1000.0
    }
}

/** What the Limelight is looking for. Each mode is one pipeline slot. */
enum class VisionMode { TAGS, POLLEN }

/**
 * Chassis-fixed Limelight 3A (pitched up 55 deg, docs/CAD.md). Fully optional: absent, disabled,
 * disconnected, hung or throwing, it reports nothing and the robot runs on odometry, the driver's
 * HIVE toggle and its own aim. One FALLBACK_ENGAGED signal on each loss of a present camera.
 *
 * TAGS mode (pipeline [VisionConfig.pipeline]): per-tag heights above the TILES from camera-space
 * positions and the mount ([observedTagIds], [observedTagZIn], [observedTagRangeIn], new frames
 * only), [allTagsUp], and the MT1 botpose ([botpose], Pedro frame) for [shouldRelocalize].
 *
 * POLLEN mode (pipeline [VisionConfig.colorPipeline]): [pollen], the nearest yellow target.
 * Results still carrying the other pipeline's index after a switch are dropped.
 *
 * Reads are throttled ([VisionConfig.readPeriodMs]) and allocate (LLResult parsing is the SDK's);
 * slow loops shed vision on alternate loops ([Robot.shed]).
 */
class Vision(
    hardwareMap: HardwareMap,
    private val clock: TimeSource = TimeSource.SYSTEM,
) : ISubsystem, Guarded {
    private val limelight: Limelight3A? =
        if (VisionConfig.enabled) Devices.optional(hardwareMap, Limelight3A::class.java, HardwareNames.Vision.LIMELIGHT) else null

    private val readThrottle = Throttle(0.02)
    private val yawThrottle = Throttle(0.05, 0.01)
    private val watchdog = VisionWatchdog()
    private val switcher = PipelineSwitcher()
    private val fallbackSignal = FallbackSignal()
    private val mount = CameraMount(0.0, 0.0, 0.0, 0.0)
    private val limits = RelocalizeLimits(1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    private val pollenScratch = PollenSighting()
    private val colorTx = DoubleArray(MAX_COLOR_TARGETS)
    private val colorTy = DoubleArray(MAX_COLOR_TARGETS)
    private val colorArea = DoubleArray(MAX_COLOR_TARGETS)

    private var running = false
    private var lastResultTimestamp = Double.NaN
    private var lastRelocalizeSec = Double.NEGATIVE_INFINITY
    private var robotHeadingRad = Double.NaN
    private var failedUntilSec = Double.NEGATIVE_INFINITY
    private var failures = 0
    private var pollenSeenSec = Double.NEGATIVE_INFINITY
    private var everLinked = false

    override var disabled: Boolean = false
    override var forceManual: Boolean = false

    /** Requested mode; the pipeline follows on the next read. */
    var mode: VisionMode = VisionMode.TAGS

    var hasPose: Boolean = false
        private set
    var botpose: Pose = Pose.zero()
        private set
    var tagCount: Int = 0
        private set
    var avgTagDistIn: Double = Double.NaN
        private set
    var latencyMs: Double = Double.NaN
        private set
    var stalenessMs: Double = Double.NaN
        private set

    /** Every HIVE tag in the newest TAGS frame reads UP (the field map is valid for this frame). */
    var allTagsUp: Boolean = false
        private set

    /** Link state from the watchdog. */
    val link: VisionWatchdog.State get() = watchdog.state

    /** The camera threw [MAX_FAILURES] times: given up for this OpMode. */
    var failed: Boolean = false
        private set

    /** Nearest POLLEN from the newest POLLEN frame. Check [pollenFresh] before use. */
    val pollen = PollenSighting()

    override val health: Health
        get() = when {
            limelight == null -> Health.ABSENT
            disabled || forceManual -> Health.DISABLED
            failed || inFailCooldown() || !watchdog.usable -> Health.DEGRADED
            else -> Health.OK
        }

    /** Vision data may be used this loop (present, enabled, linked, not faulted). */
    val usable: Boolean get() = active && watchdog.usable

    private val active: Boolean
        get() = limelight != null && running && !disabled && !forceManual && !failed && !inFailCooldown()

    private fun inFailCooldown(): Boolean = clock.seconds() < failedUntilSec

    /** Robot heading (Pedro, rad) for MT2. Call each loop when [VisionConfig.useMt2]. */
    fun setRobotHeading(headingRad: Double) {
        robotHeadingRad = headingRad
    }

    /** True when the nearest POLLEN was seen within [VisionConfig.pollenFreshMs]. */
    fun pollenFresh(): Boolean =
        usable && VisionConfig.pollenEnabled && pollen.valid &&
            (clock.seconds() - pollenSeenSec) * 1000.0 <= VisionConfig.pollenFreshMs

    /**
     * True when [botpose] passes [VisionGate] against the odometry [odometry] pose and the cooldown
     * has passed. [pathActive]: a path is being followed; refused unless
     * [VisionConfig.relocalizeDuringPath], then the stricter path limits apply. Call
     * [markRelocalized] after applying it.
     */
    fun shouldRelocalize(odometry: Pose, speedInPerSec: Double, turnRadPerSec: Double, pathActive: Boolean = false): Boolean {
        if (!usable || !hasPose || mode != VisionMode.TAGS) return false
        if (pathActive && !VisionConfig.relocalizeDuringPath) return false
        if ((clock.seconds() - lastRelocalizeSec) * 1000.0 < VisionConfig.relocalizeCooldownMs) return false
        VisionConfig.limits(limits, pathActive)
        val correctionIn = hypot(botpose.x() - odometry.x(), botpose.y() - odometry.y())
        val headingErrorDeg = VisionGate.headingErrorDeg(botpose.heading(), odometry.heading())
        return VisionGate.accept(
            hasPose, tagCount, avgTagDistIn, allTagsUp, latencyMs, stalenessMs, speedInPerSec,
            Math.toDegrees(turnRadPerSec), correctionIn, headingErrorDeg, limits,
        ) && VisionGate.worthApplying(
            correctionIn, if (tagCount >= 2) headingErrorDeg else 0.0,
            VisionConfig.minCorrectionIn, VisionConfig.minCorrectionDeg,
        )
    }

    /**
     * The pose to apply after [shouldRelocalize] passed: the vision x/y, and the vision heading
     * only for a multi-tag solve. A single 3.25 in tag's yaw is noisier than the Pinpoint IMU, so
     * then the odometry heading is kept.
     */
    fun relocalizePose(odometryHeadingRad: Double): Pose =
        if (tagCount >= 2) botpose else Pose(botpose.x(), botpose.y(), odometryHeadingRad)

    fun markRelocalized() {
        lastRelocalizeSec = clock.seconds()
    }

    /** Upload a field map to pipeline [index] (setup opmode only: a blocking network call). */
    fun uploadFieldMap(map: LLFieldMap, index: Int): Boolean = try {
        limelight?.uploadFieldmap(map, index) ?: false
    } catch (e: Exception) {
        false
    }

    /** Camera polling starts at init; it is not actuator motion. */
    override fun start() {}

    /** Tag sightings from the newest TAGS frame. Valid entries: [observedTagCount]. */
    val observedTagIds = IntArray(MAX_TAG_OBSERVATIONS)
    val observedTagZIn = DoubleArray(MAX_TAG_OBSERVATIONS)
    val observedTagRangeIn = DoubleArray(MAX_TAG_OBSERVATIONS)

    /** Valid entries in the observedTag arrays; nonzero only on a loop with a new TAGS frame. */
    var observedTagCount: Int = 0
        private set

    override fun reset() {
        clearFrame()
        observedTagCount = 0
        latencyMs = Double.NaN
        stalenessMs = Double.NaN
        lastResultTimestamp = Double.NaN
        lastRelocalizeSec = Double.NEGATIVE_INFINITY
        failedUntilSec = Double.NEGATIVE_INFINITY
        failures = 0
        failed = false
        everLinked = false
        mode = VisionMode.TAGS
        readThrottle.reset()
        yawThrottle.reset()
        switcher.reset()
        fallbackSignal.reset()
        val ll = limelight ?: return
        watchdog.reset(clock.seconds())
        try {
            switcher.want(VisionConfig.pipeline, clock.seconds())
            ll.pipelineSwitch(VisionConfig.pipeline)
            ll.start()
            running = true
        } catch (e: Exception) {
            running = false
            failed = true
            Robot.warn("Limelight start failed: vision off")
        }
    }

    override fun read() {
        observedTagCount = 0
        val ll = limelight ?: return
        if (!running || disabled || forceManual || failed || inFailCooldown()) {
            clearFrame()
            return
        }
        if (Robot.shed.skipVision) {
            // A shed loop must not leave last loop's pose looking fresh to the relocalize gate.
            hasPose = false
            return
        }
        val now = clock.seconds()
        try {
            if (VisionConfig.useMt2 && mode == VisionMode.TAGS && robotHeadingRad.isFinite()) {
                yawThrottle.periodSec = VisionConfig.yawUploadPeriodMs / 1000.0
                if (yawThrottle.ready(now)) ll.updateRobotOrientation(Math.toDegrees(FtcFieldFrame.pedroToFtcHeading(robotHeadingRad)))
            }
            readThrottle.periodSec = VisionConfig.readPeriodMs / 1000.0
            if (!readThrottle.ready(now)) return

            val result = ll.latestResult
            watchdog.noDataMs = VisionConfig.noDataMs
            watchdog.frozenMs = VisionConfig.frozenMs
            watchdog.recoverMs = VisionConfig.recoverMs
            watchdog.update(now, ll.isConnected, ll.timeSinceLastUpdate.toDouble(), result?.timestamp ?: Double.NaN)

            // pipelineSwitch is a blocking HTTP call: never send it to a camera that is not answering.
            // A request made while the link is down goes out on the first good read after.
            val wantIndex = if (mode == VisionMode.POLLEN) VisionConfig.colorPipeline else VisionConfig.pipeline
            switcher.retrySec = VisionConfig.pipelineRetryMs / 1000.0
            if (watchdog.state == VisionWatchdog.State.OK && switcher.want(wantIndex, now)) ll.pipelineSwitch(wantIndex)
            if (watchdog.state == VisionWatchdog.State.OK && result != null) everLinked = true
            // Only a camera that worked and then dropped signals; one still booting at init does not.
            fallbackSignal.update(everLinked && !watchdog.usable)
            if (!watchdog.usable || result == null) {
                clearFrame()
                return
            }
            stalenessMs = result.staleness.toDouble()
            if (result.timestamp == lastResultTimestamp) {
                // No new frame. The pose ages; the gate's staleness check sees it.
                return
            }
            lastResultTimestamp = result.timestamp
            if (!switcher.accepts(result.pipelineIndex)) {
                // Still the old pipeline (switch latency): ignore this frame.
                clearFrame()
                return
            }
            latencyMs = result.captureLatency + result.targetingLatency
            if (!result.isValid) {
                clearFrame()
                return
            }
            when (mode) {
                VisionMode.TAGS -> readTags(result, now)
                VisionMode.POLLEN -> readPollen(result, now)
            }
        } catch (e: Exception) {
            // A misbehaving camera must never take the loop down. Back off, retry, give up after a few.
            failures++
            clearFrame()
            if (failures >= MAX_FAILURES) {
                failed = true
                Robot.warn("Limelight threw $failures times: vision off")
            } else {
                failedUntilSec = now + FAIL_BACKOFF_SEC
            }
            fallbackSignal.update(true)
        }
    }

    override fun update() {}

    override fun write() {}

    override fun telemetry(telemetry: Telemetry) {
        telemetry.addData(
            "Vision", "%s %s %s pose %b tags %d up %b lat %.0f ms (%.1f, %.1f)",
            health, link, mode, hasPose, tagCount, allTagsUp, latencyMs, botpose.x(), botpose.y(),
        )
        if (mode == VisionMode.POLLEN) {
            telemetry.addData(
                "Pollen", "%b tx %.1f ty %.1f a %.2f%% range %.1f in",
                pollen.valid, pollen.txDeg, pollen.tyDeg, pollen.areaPct, pollen.rangeIn,
            )
        }
    }

    private fun clearFrame() {
        hasPose = false
        tagCount = 0
        allTagsUp = false
        avgTagDistIn = Double.NaN
        pollen.clear()
    }

    private fun readTags(result: LLResult, now: Double) {
        pollen.clear()
        VisionConfig.mount(mount)
        latchTags(result) // always: relocalization needs the UP check even with the HIVE feed off
        allTagsUp = HiveTagClassifier.allMappedTagsUp(observedTagIds, observedTagZIn, observedTagCount, VisionConfig.tagHeightToleranceIn)
        tagCount = result.botposeTagCount
        avgTagDistIn = result.botposeAvgDist * M_TO_IN
        val pose = toPedro(if (VisionConfig.useMt2) result.botpose_MT2 else result.botpose)
        hasPose = pose != null && tagCount > 0
        if (pose != null) botpose = pose
    }

    private fun readPollen(result: LLResult, now: Double) {
        hasPose = false
        tagCount = 0
        allTagsUp = false
        val targets = result.colorResults
        var n = 0
        if (targets != null) {
            for (i in targets.indices) {
                if (n >= MAX_COLOR_TARGETS) break
                val t = targets[i]
                colorTx[n] = t.targetXDegrees
                colorTy[n] = t.targetYDegrees
                colorArea[n] = t.targetArea
                n++
            }
        }
        if (n == 0) {
            // Older firmware without per-target results: fall back to the primary target.
            colorTx[0] = result.tx
            colorTy[0] = result.ty
            colorArea[0] = result.ta
            n = 1
        }
        VisionConfig.mount(mount)
        if (PollenFinder.pickNearest(colorTx, colorTy, colorArea, n, mount, VisionConfig.pollenMinAreaPct, pollen, pollenScratch)) {
            pollenSeenSec = now
        }
    }

    private fun latchTags(result: LLResult) {
        val fiducials = result.fiducialResults ?: return
        var n = 0
        for (i in fiducials.indices) {
            if (n >= MAX_TAG_OBSERVATIONS) break
            val f = fiducials[i]
            // Position only: the SDK's yaw/pitch/roll labels for this array are not trustworthy.
            val p = f.targetPoseCameraSpace?.position?.toUnit(DistanceUnit.INCH) ?: continue
            if (!(p.x.isFinite() && p.y.isFinite() && p.z.isFinite()) || p.z <= 0.0) continue
            observedTagIds[n] = f.fiducialId
            observedTagZIn[n] = mount.robotUp(p.x, p.y, p.z)
            observedTagRangeIn[n] = sqrt(p.x * p.x + p.y * p.y + p.z * p.z)
            n++
        }
        observedTagCount = n
    }

    private companion object {
        const val MAX_TAG_OBSERVATIONS = 8
        const val MAX_COLOR_TARGETS = 8
        const val MAX_FAILURES = 5
        const val FAIL_BACKOFF_SEC = 2.0
        const val M_TO_IN = 39.37007874
    }

    private fun toPedro(p: Pose3D?): Pose? {
        if (p == null) return null
        val pos = p.position.toUnit(DistanceUnit.INCH)
        val yaw = p.orientation.getYaw(AngleUnit.RADIANS)
        if (!(pos.x.isFinite() && pos.y.isFinite() && yaw.isFinite())) return null
        // An all-zero botpose is the Limelight's "no solution".
        if (pos.x == 0.0 && pos.y == 0.0) return null
        return Pose(
            FtcFieldFrame.toPedroX(pos.x, pos.y),
            FtcFieldFrame.toPedroY(pos.x, pos.y),
            FtcFieldFrame.toPedroHeading(yaw),
        )
    }
}
