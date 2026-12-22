package org.firstinspires.ftc.teamcode.auto

import com.arcrobotics.ftclib.command.Command
import com.arcrobotics.ftclib.command.CommandBase
import com.arcrobotics.ftclib.command.Subsystem
import org.firstinspires.ftc.teamcode.control.TimeSource
import org.firstinspires.ftc.teamcode.field.FieldPose
import kotlin.math.hypot

/**
 * What the auto needs from a path follower. The only implementation that touches Pedro is
 * [PedroPathFollower] in PathFactory.kt, so a Pedro version switch rewrites that file alone.
 * Reads are latched values (no allocation); they are valid after the loop's follower update.
 */
interface PathFollower {
    /** Pose finite, plausible and trusted by the localization watchdog. */
    val poseValid: Boolean
    val x: Double
    val y: Double
    val headingRad: Double
    val speedInPerSec: Double
    val turnRateRadPerSec: Double

    /** Start following [path], holding its end, with every wheel power capped at [maxPower]. */
    fun follow(path: PlannedPath, maxPower: Double)

    /** Stop following and drop drive power. */
    fun stop()

    /** Snap localization to [pose] (start of auto). */
    fun setPose(pose: FieldPose)
}

/** A phase inside a [TimedStep] that can give up; an aborted phase ends the whole step. */
interface StepPhase {
    val abortReason: String?
}

/**
 * One auto step: [phases] run in order under one deadline ([timeoutSec], read at initialize so
 * it can depend on the match clock). The step ends when the last phase finishes, a phase aborts
 * ([StepPhase.abortReason] set), or the deadline passes (the running phase is interrupted).
 * [onEnd] always runs, for cleanup (gate closed, intake off, flywheel down).
 *
 * The phases are driven directly, never scheduled, so their requirements are this command's.
 */
class TimedStep(
    val label: String,
    private val timeoutSec: () -> Double,
    private val phases: List<Command>,
    private val clock: TimeSource,
    private val log: (String) -> Unit,
    private val onEnd: () -> Unit = {},
) : CommandBase() {
    enum class Outcome { RUNNING, DONE, ABORTED, TIMED_OUT }

    var outcome: Outcome = Outcome.RUNNING
        private set

    private val deadline = Deadline()
    private var index = 0
    private var phaseActive = false

    init {
        for (p in phases) addRequirements(*p.requirements.toTypedArray())
    }

    override fun initialize() {
        outcome = Outcome.RUNNING
        index = 0
        phaseActive = false
        deadline.start(clock.seconds(), timeoutSec())
        startPhase()
    }

    override fun execute() {
        if (outcome != Outcome.RUNNING) return
        if (deadline.expired(clock.seconds())) {
            stopPhase(interrupted = true)
            outcome = Outcome.TIMED_OUT
            log("$label: timed out")
            return
        }
        val phase = phases.getOrNull(index) ?: run {
            outcome = Outcome.DONE
            return
        }
        phase.execute()
        if (!phase.isFinished()) return
        stopPhase(interrupted = false)
        val reason = (phase as? StepPhase)?.abortReason
        if (reason != null) {
            outcome = Outcome.ABORTED
            log(reason)
            return
        }
        index++
        startPhase()
    }

    override fun isFinished(): Boolean = outcome != Outcome.RUNNING

    override fun end(interrupted: Boolean) {
        stopPhase(interrupted = true)
        if (outcome == Outcome.RUNNING) outcome = if (interrupted) Outcome.TIMED_OUT else Outcome.DONE
        onEnd()
    }

    private fun startPhase() {
        if (index >= phases.size) {
            outcome = Outcome.DONE
            return
        }
        phases[index].initialize()
        phaseActive = true
    }

    private fun stopPhase(interrupted: Boolean) {
        if (!phaseActive) return
        phaseActive = false
        phases[index].end(interrupted)
    }
}

/** One-shot action as a phase. */
class RunOnce(vararg requirements: Subsystem, private val action: () -> Unit) : CommandBase() {
    init {
        addRequirements(*requirements)
    }

    override fun initialize() = action()

    override fun isFinished(): Boolean = true
}

/**
 * Counts the [DriveTo] phases following a path right now. [active] gates vision relocalization in
 * auto (VisionRelocalize's pathActive): Pedro's own isBusy also covers the hold after arrival.
 */
class PathActivity {
    private var count = 0

    val active: Boolean get() = count > 0

    fun begin() {
        count++
    }

    fun end() {
        if (count > 0) count--
    }
}

/**
 * Drive to [target] (read at initialize, alliance frame) along a planner-checked path.
 *
 * Done when the [ArrivalGate] passes on measured pose and velocity, or as soon as [doneWhen]
 * holds for the current pose (Leave: off the wall; Park: in the LOADING ZONE), including before
 * moving at all. Aborts, stopping the drive, when the pose is untrusted at start or on any loop
 * while driving, no safe route exists (G402, HIVE, FLOWERS), or the robot is stuck ([ProgressWatch]). The step deadline lives
 * in the enclosing [TimedStep].
 */
class DriveTo(
    private val label: String,
    private val follower: PathFollower,
    private val planner: AutoPlanner,
    private val target: () -> FieldPose?,
    private val maxPower: () -> Double,
    private val clock: TimeSource,
    private val doneWhen: ((x: Double, y: Double, headingRad: Double) -> Boolean)? = null,
    vararg requirements: Subsystem,
    private val activity: PathActivity? = null,
) : CommandBase(), StepPhase {
    override var abortReason: String? = null
        private set

    var path: PlannedPath? = null
        private set

    private var done = false
    private var following = false
    private val gate = ArrivalGate()
    private val watch = ProgressWatch()

    init {
        addRequirements(*requirements)
    }

    override fun initialize() {
        abortReason = null
        done = false
        path = null
        gate.reset()
        if (!follower.poseValid) {
            abortReason = "$label: no trusted pose"
            return
        }
        val goal = target() ?: run {
            abortReason = "$label: no target"
            return
        }
        if (doneWhen?.invoke(follower.x, follower.y, follower.headingRad) == true) {
            done = true
            return
        }
        if (hypot(goal.x - follower.x, goal.y - follower.y) < AutoPlanner.MIN_SEGMENT_IN) {
            done = true // already there; a zero-length Pedro path is not worth the risk
            return
        }
        val start = FieldPose(follower.x, follower.y, follower.headingRad)
        val planned = planner.route(label, start, goal) ?: run {
            abortReason = "$label: no safe route"
            return
        }
        path = planned
        val t = AutoTiming
        watch.windowSec = t.stuckWindowSec
        watch.minMoveIn = t.stuckMinMoveIn
        watch.nearEndIn = t.stuckNearEndIn
        watch.reset(clock.seconds(), follower.x, follower.y)
        follower.follow(planned, maxPower().coerceIn(0.1, 1.0))
        setFollowing(true)
    }

    private fun setFollowing(on: Boolean) {
        if (on == following) return
        following = on
        activity?.let { if (on) it.begin() else it.end() }
    }

    override fun execute() {
        if (done || abortReason != null) return
        val end = path?.end ?: return
        val now = clock.seconds()
        val x = follower.x
        val y = follower.y
        val h = follower.headingRad
        val valid = follower.poseValid
        if (!valid) {
            // The drive has already stopped Pedro; never resume this path on a pose that went bad.
            abortReason = "$label: pose lost"
            return
        }
        if (valid && doneWhen?.invoke(x, y, h) == true) {
            done = true
            return
        }
        val dist = if (valid) hypot(x - end.x, y - end.y) else Double.NaN
        val t = AutoTiming
        if (valid && gate.update(
                now, dist, Angle.wrap(h - end.headingRad), follower.speedInPerSec, follower.turnRateRadPerSec,
                t.arrivePosTolIn, Math.toRadians(t.arriveHeadingTolDeg), t.arriveSpeedTolInPerSec,
                Math.toRadians(t.arriveTurnTolDegPerSec), t.arriveSettleSec,
            )
        ) {
            done = true
            return
        }
        if (watch.update(now, if (valid) x else Double.NaN, if (valid) y else Double.NaN, dist)) {
            abortReason = "$label: stuck"
        }
    }

    override fun isFinished(): Boolean = done || abortReason != null

    override fun end(interrupted: Boolean) {
        setFollowing(false)
        // On success Pedro keeps holding the path end; on any failure drop power.
        if (interrupted || abortReason != null) follower.stop()
    }
}
