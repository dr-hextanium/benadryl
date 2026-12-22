package org.firstinspires.ftc.teamcode.subsystem

import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.drivetrain.DrivePowers
import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import com.pedropathing.revhub.drivetrains.Mecanum
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.util.RobotLog
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.Globals
import org.firstinspires.ftc.teamcode.core.ISubsystem
import org.firstinspires.ftc.teamcode.core.Tunables
import org.firstinspires.ftc.teamcode.field.FieldPose
import org.firstinspires.ftc.teamcode.pedroPathing.Constants

/** Teleop drive tunables. Keys `drive.<field>`. */
@Configurable
object DriveConfig {
    @JvmField var slowScale = 0.35
    @JvmField var turnScale = 1.0

    /**
     * Field heading (deg, Pedro frame) that "stick forward" means for the AUTHORED (red) alliance;
     * converted for blue (+180). The red ALLIANCE AREA is outside the x = 0 wall (docs/GAME.md
     * 3.7), so red drivers look along +x: 0 deg.
     */
    @JvmField var driverForwardHeadingDeg = 0.0

    // Heading lock
    @JvmField var headingKP = 1.5
    @JvmField var headingKD = 0.08
    @JvmField var headingMaxTurn = 0.8
    @JvmField var stickOverride = 0.3

    // Localization watchdog: a jump is judged against base + max rate * loop dt
    @JvmField var maxPoseJumpIn = 3.0
    @JvmField var maxSpeedInPerSec = 120.0
    @JvmField var maxHeadingJumpDeg = 12.0
    @JvmField var maxTurnDegPerSec = 700.0
    @JvmField var poseRecoverLoops = 25

    @JvmField var brakeInTeleop = true

    /**
     * Teleop robot-frame strafe power per unit of strafe command, so a full strafe matches a full
     * forward in speed (Drive Feedforward Tune: strafe kV / forward kV). 1 = no correction.
     */
    @JvmField var strafeMultiplier = 1.0

    /** Good loops (usable pose, trusted heading) before a direct-drive fallback hands back to Pedro. */
    @JvmField var resumeLoops = 25

    init {
        Tunables.register("drive.slowScale", ::slowScale)
        Tunables.register("drive.turnScale", ::turnScale)
        Tunables.register("drive.driverForwardHeadingDeg", ::driverForwardHeadingDeg)
        Tunables.register("drive.headingKP", ::headingKP)
        Tunables.register("drive.headingKD", ::headingKD)
        Tunables.register("drive.headingMaxTurn", ::headingMaxTurn)
        Tunables.register("drive.stickOverride", ::stickOverride)
        Tunables.register("drive.maxPoseJumpIn", ::maxPoseJumpIn)
        Tunables.register("drive.maxSpeedInPerSec", ::maxSpeedInPerSec)
        Tunables.register("drive.maxHeadingJumpDeg", ::maxHeadingJumpDeg)
        Tunables.register("drive.maxTurnDegPerSec", ::maxTurnDegPerSec)
        Tunables.register("drive.poseRecoverLoops", ::poseRecoverLoops)
        Tunables.register("drive.brakeInTeleop", ::brakeInTeleop)
        Tunables.register("drive.resumeLoops", ::resumeLoops)
        Tunables.register("drive.strafeMultiplier", ::strafeMultiplier)
    }
}

/**
 * Teleop drive on the Pedro [Follower]: field-centric with a heading offset, slow mode, heading
 * lock and relocalization.
 *
 * The follower is owned here but ticked by [org.firstinspires.ftc.teamcode.core.Robot] (exactly one
 * `follower.update()` per loop, LESSONS 7): the OpMode must set `Robot.follower = drive.follower`.
 * Robot reads the Pinpoint in its read phase and runs `follower.update()` (which drives the wheels)
 * at the END of its write phase, after this subsystem's [write]. So the pose is validated here
 * BEFORE Pedro drives on it, and the fallback's hardware actions (stop, pose seed, direct engage)
 * happen in [write], never in [read].
 *
 * Pedro types stay inside this class: OpModes read [x], [y], [headingRad] and relocalize with
 * plain numbers or a [FieldPose].
 *
 * Inputs to [drive] are already in Pedro teleop signs: forward +, strafe left +, turn
 * counter-clockwise +. Typical PS4 mapping: `drive(-ly, -lx, -rx)`.
 *
 * Failsafes:
 * - No follower (drive motors or Pinpoint missing): [Health.ABSENT], nothing runs.
 * - Position NaN or teleporting ([PoseWatchdog]): [poseValid] false until it settles; turret
 *   AIM should read [poseValid]. Teleop driving is unaffected.
 * - Pose unusable (NaN, off-field) or heading untrusted (teleport latch), in teleop: [DriveFallback]
 *   stops the follower for one zeroed loop (the same loop the bad pose is read), then drives the wheels itself ([DirectMecanum],
 *   robot-centric, no heading needed) until the pose is usable and the heading trusted for
 *   [DriveConfig.resumeLoops] loops, then hands back to Pedro field-centric. FALLBACK_ENGAGED once.
 *   A sensor dropout (non-finite pose) clears the heading latch by itself once the pose is finite
 *   again; a heading teleport needs [resetHeading] (R3) or [relocalize].
 * - [resetHeading] while bypassing re-seeds the heading: the robot is taken to face the driver
 *   forward direction ([headingOffsetRad]).
 * - Follower missing (Pinpoint or Pedro construction failed) but drive motors present: permanent
 *   direct robot-centric driving, [Health.DEGRADED].
 * - Auto (started, not teleop): any unusable pose (NaN, off-field, untrusted heading, position
 *   still settling) stops the follower every loop before Pedro drives (Pedro IDLE writes 0) and
 *   zeroes the wheels directly once, so NaN never reaches Pedro's motor writes and a teleported
 *   pose is never driven on. [poseValid] reads false meanwhile, so the running DriveTo aborts and
 *   later motion steps abort at start. A sensor dropout (non-finite, no jump) recovers once the pose
 *   is back and settled; a teleport ([PoseWatchdog.jumped]) holds still for the rest of auto
 *   (only [relocalize] clears it).
 * - [forceManual] (gamepad2): robot-centric, no heading lock. [disabled]: zero vector.
 * - Zero vector until [startTeleop]. [start] only arms the subsystem; it never switches the
 *   follower into teleop, so an auto that registers Drive keeps path following.
 */
class Drive(val follower: Follower?, private val direct: DirectMecanum? = null) : ISubsystem, Guarded {
    private val headingLock = HeadingLock()
    private val watchdog = PoseWatchdog()
    private val limits = PoseLimits()
    private var lastReadNs = 0L
    private var teleop = false
    private val fallbackSignal = FallbackSignal()
    private val fallback = DriveFallback()
    private var lossFromSensor = false
    private var lastFiniteHeading = Double.NaN
    private var lastFiniteX = Double.NaN
    private var lastFiniteY = Double.NaN
    private var pendingAction = DriveFallback.Action.NONE
    private val teleopOut = DoubleArray(3)

    /** Auto: the follower is held stopped this loop. */
    var autoHalted: Boolean = false
        private set
    /** Auto: a pose teleport was seen; held for the rest of auto. */
    private var autoLatched = false
    private var pendingAutoZero = false

    private var started = false
    private var inForward = 0.0
    private var inStrafe = 0.0
    private var inTurn = 0.0

    var slowMode: Boolean = false
    override var disabled: Boolean = false
    override var forceManual: Boolean = false

    /** Field heading (rad) that stick-forward drives toward. */
    var headingOffsetRad: Double = Math.toRadians(DriveConfig.driverForwardHeadingDeg)
        private set

    // Latched follower state
    var pose: Pose = Pose.zero()
        private set
    var speedInPerSec: Double = 0.0
        private set
    var angularVelRadPerSec: Double = 0.0
        private set

    /** Latched pose as plain numbers (Pedro frame, inches and radians). No allocation. */
    var x: Double = 0.0
        private set
    var y: Double = 0.0
        private set
    var headingRad: Double = 0.0
        private set

    /** Field velocity, in/s, for aim lead. */
    var velX: Double = 0.0
        private set
    var velY: Double = 0.0
        private set

    /** True when [createForTeleop] restored the auto handoff pose instead of the fallback. */
    var startedFromHandoff: Boolean = false
        private set

    /** True while Pedro is bypassed and the wheels are driven robot-centric directly. */
    val bypassing: Boolean get() = follower == null && direct != null || fallback.bypassing

    /** Where the wheels' commands come from right now. */
    val fallbackMode: DriveFallback.Mode get() = if (follower == null) DriveFallback.Mode.DIRECT else fallback.mode

    val poseValid: Boolean get() = follower != null && watchdog.poseValid && !autoHalted
    val headingValid: Boolean get() = follower != null && watchdog.headingValid
    val headingLocked: Boolean get() = headingLock.engaged

    // Outputs
    private var outForward = 0.0
    private var outStrafe = 0.0
    private var outTurn = 0.0
    var robotCentric: Boolean = false
        private set

    override val health: Health
        get() = when {
            follower == null && direct == null -> Health.ABSENT
            disabled -> Health.DISABLED
            robotCentric || bypassing -> Health.DEGRADED
            else -> Health.OK
        }

    /** Teleop sticks, Pedro signs, each in [-1, 1]. Call every loop. */
    fun drive(forward: Double, strafe: Double, turn: Double) {
        inForward = sanitize(forward)
        inStrafe = sanitize(strafe)
        inTurn = sanitize(turn)
    }

    /**
     * Driver heading reset. Normally stick-forward becomes the robot's current facing. While
     * bypassing, the heading itself is re-seeded instead: the robot is taken to face the driver
     * forward direction, so field-centric resumes correctly once the pose is usable.
     */
    fun resetHeading() {
        val f = follower
        if (f != null && fallback.bypassing) {
            val px = if (x.isFinite()) x else lastFiniteX
            val py = if (y.isFinite()) y else lastFiniteY
            if (px.isFinite() && py.isFinite()) {
                watchdog.expectJump()
                watchdog.clearHeadingLoss()
                f.setPose(Pose(px, py, headingOffsetRad))
                lossFromSensor = true
            }
            return
        }
        if (!pose.heading().isFinite()) return
        headingOffsetRad = pose.heading()
        watchdog.clearHeadingLoss()
    }

    /** Default driver frame for [alliance], at init. Null alliance keeps the authored frame. */
    fun setAlliance(alliance: Alliance?) {
        val authored = Math.toRadians(DriveConfig.driverForwardHeadingDeg)
        headingOffsetRad = alliance?.heading(authored) ?: authored
    }

    /** Snap localization to a known pose given as plain numbers. Allocates; driver presses only. */
    fun relocalize(xIn: Double, yIn: Double, headingRad: Double) = relocalize(Pose(xIn, yIn, headingRad))

    fun relocalize(to: FieldPose) = relocalize(to.x, to.y, to.headingRad)

    /** Snap localization to a known pose (Pose is immutable; this replaces it). */
    fun relocalize(to: Pose) {
        val f = follower ?: return
        if (!(to.x().isFinite() && to.y().isFinite() && to.heading().isFinite())) return
        watchdog.expectJump()
        watchdog.clearHeadingLoss()
        f.setPose(to)
        headingLock.release()
        autoLatched = false
    }

    fun lockHeading(targetRad: Double) = headingLock.engage(targetRad)

    fun unlockHeading() = headingLock.release()

    override fun start() {
        started = true
    }

    /** Switch the follower to teleop driving. Teleop only, at START, after [start]. */
    fun startTeleop() {
        started = true
        teleop = true
        autoHalted = false
        autoLatched = false
        pendingAutoZero = false
        val f = follower
        if (f != null) startManual(f) else direct?.engage()
    }

    override fun reset() {
        started = false
        teleop = false
        lastReadNs = 0L
        inForward = 0.0
        inStrafe = 0.0
        inTurn = 0.0
        outForward = 0.0
        outStrafe = 0.0
        outTurn = 0.0
        slowMode = false
        robotCentric = false
        headingLock.release()
        watchdog.reset()
        fallbackSignal.reset()
        fallback.reset()
        lossFromSensor = false
        lastFiniteHeading = Double.NaN
        pendingAction = DriveFallback.Action.NONE
        autoHalted = false
        autoLatched = false
        pendingAutoZero = false
    }

    override fun read() {
        val f = follower ?: return
        // Robot.read() refreshed the localizer this loop; Pedro has not driven on this pose yet.
        pose = f.pose()
        val v = f.velocity()
        speedInPerSec = v.linSpeed()
        angularVelRadPerSec = v.omega
        velX = v.vx
        velY = v.vy
        x = pose.x()
        y = pose.y()
        headingRad = pose.heading()
        if (x.isFinite() && y.isFinite()) {
            lastFiniteX = x
            lastFiniteY = y
        }
        if (headingRad.isFinite()) lastFiniteHeading = headingRad
        val now = System.nanoTime()
        val dt = if (lastReadNs == 0L) 0.0 else (now - lastReadNs) / 1e9
        lastReadNs = now
        limits.jumpIn = DriveConfig.maxPoseJumpIn
        limits.maxSpeedInPerSec = DriveConfig.maxSpeedInPerSec
        limits.headingJumpRad = Math.toRadians(DriveConfig.maxHeadingJumpDeg)
        limits.maxTurnRadPerSec = Math.toRadians(DriveConfig.maxTurnDegPerSec)
        limits.recoverLoops = DriveConfig.poseRecoverLoops
        watchdog.update(x, y, headingRad, dt, limits)
        if (teleop) guardPose() else if (started) guardAuto()
    }

    override fun update() {
        robotCentric = forceManual || !watchdog.headingValid || bypassing
        fallbackSignal.update(bypassing || (follower != null && !watchdog.headingValid && !forceManual))
        val canDrive = follower != null || direct != null
        if (!canDrive || disabled || !started || !teleop || fallbackMode == DriveFallback.Mode.ZEROED) {
            outForward = 0.0
            outStrafe = 0.0
            outTurn = 0.0
            return
        }
        if (robotCentric) headingLock.release()

        val scale = if (slowMode) DriveConfig.slowScale else 1.0
        outForward = inForward * scale
        outStrafe = inStrafe * scale
        if (bypassing) {
            outTurn = inTurn * DriveConfig.turnScale * scale
            return
        }
        outTurn = headingLock.turn(
            headingRad, angularVelRadPerSec, inTurn * DriveConfig.turnScale * scale,
            DriveConfig.headingKP, DriveConfig.headingKD, DriveConfig.headingMaxTurn, DriveConfig.stickOverride,
        )
    }

    override fun write() {
        val f0 = follower
        if (f0 != null) {
            if (teleop) applyFallbackAction(f0) else if (started) applyAutoHalt(f0)
        }
        if (!started || !teleop) return
        when (fallbackMode) {
            DriveFallback.Mode.ZEROED -> return // follower stopped: Robot's follower.update() writes 0
            DriveFallback.Mode.DIRECT -> {
                direct?.drive(outForward, StrafeScale.apply(outStrafe, DriveConfig.strafeMultiplier), outTurn)
                return
            }
            DriveFallback.Mode.FOLLOWER -> {}
        }
        val f = follower ?: return
        if (!(outForward.isFinite() && outStrafe.isFinite() && outTurn.isFinite())) return
        // 2.x setTeleOpDrive semantics: field-centric treats (forward, strafe) as a field vector
        // rotated by the offset; robot-centric uses no offset.
        TeleopFrame.toRobot(
            outForward, outStrafe, outTurn, robotCentric, headingRad,
            if (robotCentric) 0.0 else headingOffsetRad, teleopOut,
        )
        val strafe = StrafeScale.apply(teleopOut[TeleopFrame.STRAFE], DriveConfig.strafeMultiplier)
        f.manual(DrivePowers(teleopOut[TeleopFrame.FORWARD], strafe, teleopOut[TeleopFrame.TURN]))
    }

    override fun telemetry(telemetry: Telemetry) {
        telemetry.addData(
            "Drive", "%s (%.1f, %.1f, %.0f deg) %s%s%s",
            health, x, y, Math.toDegrees(headingRad),
            if (robotCentric) "ROBOT-CENTRIC " else "", if (slowMode) "SLOW " else "",
            if (headingLock.engaged) "LOCK" else "",
        )
        if (autoHalted) telemetry.addLine(if (autoLatched) "Drive: POSE JUMPED, holding still" else "Drive: pose lost, holding still")
    }

    /**
     * See [DriveFallback]. Runs in [read], after the watchdog and before Robot's follower.update():
     * it only DECIDES. The hardware action runs in [write] ([applyFallbackAction]), still before
     * Pedro drives, so a bad pose never reaches the wheels through Pedro.
     */
    private fun guardPose() {
        val usable = x.isFinite() && y.isFinite() && headingRad.isFinite() && Globals.isPlausible(pose)
        // A sensor dropout says nothing about a heading jump: once the pose is back, trust it again.
        if (lossFromSensor && usable && fallback.bypassing) watchdog.clearHeadingLoss()
        fallback.resumeLoops = DriveConfig.resumeLoops
        val action = fallback.update(usable, watchdog.headingValid)
        if (action == DriveFallback.Action.ENTER) {
            headingLock.release()
            lossFromSensor = !usable
        }
        if (action != DriveFallback.Action.NONE) pendingAction = action
    }

    /**
     * Auto pose guard, in [read] after the watchdog. Decides only; [applyAutoHalt] acts in [write],
     * before Robot's follower.update().
     */
    private fun guardAuto() {
        if (watchdog.jumped) autoLatched = true
        // A heading lost to a non-finite reading (no jump) is trusted again once finite.
        if (!autoLatched && headingRad.isFinite() && !watchdog.headingValid) watchdog.clearHeadingLoss()
        val usable = x.isFinite() && y.isFinite() && headingRad.isFinite() && Globals.isPlausible(pose)
        val hold = autoLatched || !usable || !watchdog.poseValid
        if (hold && !autoHalted) pendingAutoZero = true
        autoHalted = hold
    }

    /** Every held loop: follower IDLE (overrides any follow() a step issued this loop). Wheels zeroed directly once. */
    private fun applyAutoHalt(f: Follower) {
        if (!autoHalted) return
        f.stop()
        if (pendingAutoZero) {
            pendingAutoZero = false
            direct?.stop()
        }
    }

    private fun applyFallbackAction(f: Follower) {
        val action = pendingAction
        pendingAction = DriveFallback.Action.NONE
        when (action) {
            DriveFallback.Action.ENTER -> {
                f.stop()
                // A NaN Pinpoint heading may recover from a seed; one write per loss event.
                if (!headingRad.isFinite() && lastFiniteHeading.isFinite() && lastFiniteX.isFinite() && lastFiniteY.isFinite()) {
                    watchdog.expectJump()
                    f.setPose(Pose(lastFiniteX, lastFiniteY, lastFiniteHeading))
                }
            }
            DriveFallback.Action.GO_DIRECT -> direct?.engage()
            DriveFallback.Action.RESUME -> {
                direct?.release() // zeros and restores the zero-power mode Pedro's cache holds
                lossFromSensor = false
                startManual(f)
            }
            DriveFallback.Action.NONE -> {}
        }
    }

    /** Pedro manual (teleop) mode at zero power; BRAKE per [DriveConfig.brakeInTeleop] (read live by Mecanum). */
    private fun startManual(f: Follower) {
        (f.drivetrain as? Mecanum)?.config?.manualBrakeMode?.set(DriveConfig.brakeInTeleop)
        f.manual(DrivePowers.zero())
    }

    private fun sanitize(v: Double): Double = if (v.isFinite()) v.coerceIn(-1.0, 1.0) else 0.0

    companion object {
        /** Build from pedroPathing/Constants; a construction failure yields an ABSENT drive. */
        fun create(hardwareMap: HardwareMap, startPose: Pose? = null): Drive {
            val follower = try {
                Constants.createFollower(hardwareMap).also { f -> startPose?.let { f.setPose(it) } }
            } catch (e: Exception) {
                RobotLog.ee("Drive", e, "follower construction failed; drive disabled")
                null
            }
            return Drive(follower, DirectMecanum.create(hardwareMap))
        }

        /**
         * Teleop drive starting from the auto handoff pose if one is valid and younger than
         * [maxHandoffAgeMs], else from [fallback]. [Drive.startedFromHandoff] says which.
         */
        fun createForTeleop(hardwareMap: HardwareMap, fallback: FieldPose, maxHandoffAgeMs: Long): Drive {
            val handoff = Globals.restoreHandoffPose(maxHandoffAgeMs)
            val start = handoff ?: Pose(fallback.x, fallback.y, fallback.headingRad)
            return create(hardwareMap, start).also { it.startedFromHandoff = handoff != null }
        }
    }
}
