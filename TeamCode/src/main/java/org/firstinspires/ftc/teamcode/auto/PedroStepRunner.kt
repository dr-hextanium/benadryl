package org.firstinspires.ftc.teamcode.auto

import com.arcrobotics.ftclib.command.Command
import com.arcrobotics.ftclib.command.CommandBase
import com.arcrobotics.ftclib.command.Subsystem
import com.arcrobotics.ftclib.command.WaitCommand
import org.firstinspires.ftc.teamcode.auto.builder.AutoContext
import org.firstinspires.ftc.teamcode.auto.builder.AutoStep
import org.firstinspires.ftc.teamcode.auto.builder.AutoStepRunner
import org.firstinspires.ftc.teamcode.auto.builder.HiveTarget
import org.firstinspires.ftc.teamcode.auto.builder.PickupSpot
import org.firstinspires.ftc.teamcode.auto.builder.StepTimes
import org.firstinspires.ftc.teamcode.control.TimeSource
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.field.AimSolution
import org.firstinspires.ftc.teamcode.field.AimSolver
import org.firstinspires.ftc.teamcode.field.CellOpening
import org.firstinspires.ftc.teamcode.field.CellRole
import org.firstinspires.ftc.teamcode.field.FieldMap
import org.firstinspires.ftc.teamcode.field.HiveTracker
import org.firstinspires.ftc.teamcode.subsystem.Feeder
import org.firstinspires.ftc.teamcode.subsystem.Health
import org.firstinspires.ftc.teamcode.subsystem.Intake
import org.firstinspires.ftc.teamcode.subsystem.Shooter
import org.firstinspires.ftc.teamcode.subsystem.ShotPreset
import org.firstinspires.ftc.teamcode.subsystem.Turret
import org.firstinspires.ftc.teamcode.subsystem.TurretMode

/** The robot pieces the auto drives. [follower] null means no drive: motion steps abort at once. */
class AutoMechanisms(
    val follower: PathFollower?,
    val drive: Subsystem,
    val shooter: Shooter,
    val feeder: Feeder,
    val turret: Turret,
    val intake: Intake,
)

/**
 * HiveTracker tuned for AUTO. The opmode feeds it Limelight tag votes when the camera works.
 * Vision decides a TIP: seen tipped flips it, seen still up after [AutoTiming.tipSettleSec]
 * re-targets the same CELL. Only with vision not looking at our HIVE does a counted TIP flip it,
 * after [AutoTiming.countFlipDelaySec].
 */
fun autoHiveTracker(alliance: Alliance): HiveTracker = HiveTracker(
    alliance,
    HiveTracker.Config().apply {
        countMayFlip = true
        countFlipDelaySec = AutoTiming.countFlipDelaySec
        firstTipShots = AutoTiming.firstTipShots
        retargetOnVisionDenial = true
        tipSettleSec = AutoTiming.tipSettleSec
        visionLookMaxBlockSec = AutoTiming.visionLookMaxBlockSec
    },
)

/**
 * Builder steps as FTCLib commands on Pedro paths. Every step is a [TimedStep] with its own
 * deadline; every drive is a [DriveTo] (planner-checked path, measured end gate, stuck abort).
 *
 * - Leave: drive straight off the start wall; done as soon as the footprint clears every wall.
 * - ScorePreload / TipHive: spin up early, drive to the shooting pose for the CELL the tracker
 *   believes is up (the pose warmed in INIT or by the shot table build, never searched in the
 *   loop: [ShotEnvelope.cachedPose]; no pose aborts the step unlaunched), aim the turret, feed until N shots are counted or time runs out, then wait
 *   briefly for the tracker to confirm the TIP. Never launches without a valid aim solution.
 * - Collect: intake on, drive to the approach pose, then slowly onto the pickup pose.
 * - Park: into our LOADING ZONE, not touching the wall; done as soon as that holds. Its deadline
 *   is capped by the time left in AUTO.
 *
 * Build in start(), like the compiler: commands hold per-run state.
 */
class PedroStepRunner(
    private val m: AutoMechanisms,
    val tracker: HiveTracker,
    private val clock: TimeSource,
    private val log: (String) -> Unit,
    private val aim: AimSolver = AimSolver(),
) : AutoStepRunner {
    /** Software count of POLLEN on board (no ball sensor); gates Collect for G407. */
    val held = HeldEstimate()

    /** True while one of this runner's DriveTo phases is following its path (vision relocalization gate). */
    val pathActivity = PathActivity()

    override fun commandFor(step: AutoStep, ctx: AutoContext): Command {
        val planner = AutoPlanner(ctx.alliance)
        return when (step) {
            is AutoStep.Wait -> WaitCommand(Math.round(step.sec * 1000.0))
            AutoStep.Leave -> leave(planner, ctx)
            is AutoStep.ScorePreload -> shoot(step.label, planner, ctx, step.target, AutoTiming.preloadShots)
            is AutoStep.TipHive -> shoot(step.label, planner, ctx, step.target, AutoTiming.tipShots)
            is AutoStep.Collect -> collect(step.label, planner, ctx, step.spot)
            AutoStep.Park -> park(planner, ctx)
        }
    }

    private fun leave(planner: AutoPlanner, ctx: AutoContext): Command {
        val f = m.follower ?: return noDrive("Leave")
        val drive = DriveTo(
            "Leave", f, planner, { AutoTargets.leave(ctx.alliance, ctx.startPosition) }, { AutoTiming.travelMaxPower },
            clock, planner::isOffWall, m.drive, activity = pathActivity,
        )
        return step("Leave", { StepTimes.worstCase(AutoStep.Leave) }, listOf(drive))
    }

    private fun park(planner: AutoPlanner, ctx: AutoContext): Command {
        val f = m.follower ?: return noDrive("Park")
        val drive = DriveTo(
            "Park", f, planner, { AutoTargets.park(ctx.alliance) }, { AutoTiming.parkMaxPower },
            clock, planner::isParked, m.drive, activity = pathActivity,
        )
        val timeout = {
            val left = StepTimes.autoLengthSec - ctx.elapsed() - AutoTiming.parkEndMarginSec
            minOf(StepTimes.worstCase(AutoStep.Park), left)
        }
        return step("Park", timeout, listOf(drive))
    }

    private fun collect(label: String, planner: AutoPlanner, ctx: AutoContext, spot: PickupSpot): Command {
        val f = m.follower ?: return noDrive(label)
        val intake = m.intake
        val phases = listOf(
            held.collectGate(label),
            RunOnce(intake) { intake.intake() },
            DriveTo(
                "$label approach", f, planner, { AutoTargets.collectApproach(ctx.alliance, spot) },
                { AutoTiming.travelMaxPower }, clock, null, m.drive, activity = pathActivity,
            ),
            DriveTo(
                "$label pickup", f, planner, { AutoTargets.collectPickup(ctx.alliance, spot) },
                { AutoTiming.collectMaxPower }, clock, null, m.drive, activity = pathActivity,
            ),
        )
        return step(label, { StepTimes.collectTimeoutSec }, phases) {
            intake.stop()
            held.afterCollect(phases.first() as HeldEstimate.Gate)
        }
    }

    private fun shoot(label: String, planner: AutoPlanner, ctx: AutoContext, target: HiveTarget, shots: Int): Command {
        val f = m.follower ?: return noDrive(label)
        val shooter = m.shooter
        val role = { resolveRole(ctx, target) }
        val phases = listOf(
            RunOnce(shooter) { shooter.spinForDistance(predictedDistance(ctx.alliance, role()), ShotPreset.NEAR) },
            DriveTo(
                "$label drive", f, planner, { AutoTargets.shootCached(ctx.alliance, role()) },
                { AutoTiming.travelMaxPower }, clock, null, m.drive, activity = pathActivity,
            ),
            ShootPhase(f, m, tracker, aim, shots, clock),
            ConfirmTip(tracker, clock, log, label),
        )
        val feed = phases[2] as ShootPhase
        return step(label, { StepTimes.shootTimeoutSec }, phases) {
            held.afterShoot(feed.shotsCounted, feed.ranDry)
            m.feeder.close()
            shooter.stopShot()
            m.turret.requestedMode = TurretMode.FIXED
        }
    }

    /**
     * The CELL to shoot at. Only the up CELL scores, and launching at a down CELL is a G417 risk, so
     * NEAR/FAR are preferences: if the preferred CELL is not the tracked up CELL, the up CELL wins.
     */
    private fun resolveRole(ctx: AutoContext, target: HiveTarget): CellRole {
        val up = tracker.upRole
        val preferred = when (target) {
            HiveTarget.AUTO -> up
            HiveTarget.NEAR_CELL, HiveTarget.FAR_CELL -> {
                val startSide = AutoTargets.absoluteSide(ctx.startPosition)
                val nearRole = CellRole.values().first { FieldMap.fieldSide(ctx.alliance, it) == startSide }
                if (target == HiveTarget.NEAR_CELL) nearRole else nearRole.other
            }
        }
        if (preferred != up) log("${target.label} is down, shooting the up CELL")
        return up
    }

    private fun predictedDistance(alliance: Alliance, role: CellRole): Double =
        AutoTargets.shootCached(alliance, role)?.let { aim.solve(it, FieldMap.cellOpening(alliance, role)).distanceIn } ?: Double.NaN

    private fun step(
        label: String,
        timeoutSec: () -> Double,
        phases: List<Command>,
        onEnd: () -> Unit = {},
    ): TimedStep = TimedStep(label, timeoutSec, phases, clock, { log("%.1f s  %s".format(clock.seconds(), it)) }, onEnd)

    private fun noDrive(label: String): Command = step(label, { 0.1 }, listOf(Abort("$label: drive absent")))

    private class Abort(override val abortReason: String) : CommandBase(), StepPhase {
        override fun isFinished(): Boolean = true
    }
}

/**
 * Shots to fire at the up CELL now: [requested], but no more than the CELL needs to TIP, so no
 * POLLEN goes into a CELL that is already tipping. 0 when a TIP is already expected.
 */
fun shotsToFire(requested: Int, tracker: HiveTracker): Int =
    minOf(requested, maxOf(0, tracker.shotThreshold - tracker.shotsInCell)).coerceAtLeast(0)

/**
 * A feed is over once [counted] reaches [target], the robot ran dry, or the tracked up CELL
 * flipped since the feed started ([flipsAtStart]): the latched CELL may now be down (G417), which
 * vision can report mid-volley, for example during a re-target after a denied TIP.
 */
fun feedDone(counted: Int, target: Int, ranDry: Boolean, flipsAtStart: Int, tracker: HiveTracker): Boolean =
    counted >= target || ranDry || tracker.flips != flipsAtStart

/**
 * Aim at the CELL that is up when the phase starts and feed until [shotsToFire] shots are counted,
 * or until the gate has been open [AutoTiming.dryFeedSec] with no shot ([DryFeedWatch]): there is
 * no ball sensor, so a short load (a GARDEN or spill pickup that got fewer than planned) would
 * otherwise burn the whole feed deadline. Each counted shot is reported to the
 * [HiveTracker]. Feeds only while the aim solution is valid (pose trusted, right side of the
 * opening, in range, turret reachable), the turret is on target and the robot is still; the
 * [Feeder] adds the flywheel speed interlock. Ends on the shot count or a flip of the tracked CELL ([feedDone]); the step deadline covers
 * the rest. Aborts if the shooter or feeder cannot work at all.
 */
class ShootPhase(
    private val follower: PathFollower,
    private val m: AutoMechanisms,
    private val tracker: HiveTracker,
    private val aim: AimSolver,
    private val shots: Int,
    private val clock: TimeSource,
) : CommandBase(), StepPhase {
    override var abortReason: String? = null
        private set

    private val solution = AimSolution()
    private val dryFeed = DryFeedWatch()
    private var counted = 0
    private var target = 0
    private var lastShotCount = 0
    private var flipsAtStart = 0
    private var cell: CellOpening = tracker.upCell

    init {
        addRequirements(m.shooter, m.feeder, m.turret)
    }

    override fun initialize() {
        counted = 0
        lastShotCount = m.shooter.shotCount
        // Latched: the tracker may flip mid-feed once a TIP is counted; never swing to the other CELL.
        cell = tracker.upCell
        flipsAtStart = tracker.flips
        target = shotsToFire(shots, tracker)
        dryFeed.reset(clock.seconds())
        abortReason = when {
            m.shooter.health.unusable() -> "shooter ${m.shooter.health}"
            m.feeder.health.unusable() -> "feeder ${m.feeder.health}"
            m.turret.health == Health.ABSENT -> "turret absent"
            else -> null
        }
        if (abortReason == null) m.turret.requestedMode = TurretMode.AIM
    }

    override fun execute() {
        if (abortReason != null) return
        val h = follower.headingRad
        aim.solve(follower.x, follower.y, h, cell, solution)
        // Never launch outside the shot envelope: the shot model has no robust rpm window there.
        val valid = follower.poseValid && solution.valid && ShotEnvelope.contains(follower.x, follower.y, cell)
        m.turret.aimAt(Math.toDegrees(solution.fieldRad), Math.toDegrees(h), valid)
        m.shooter.spinForDistance(if (valid) solution.distanceIn else Double.NaN, ShotPreset.NEAR, solution.approachDeg)

        val still = follower.speedInPerSec <= AutoTiming.shootMaxSpeedInPerSec &&
            Math.abs(follower.turnRateRadPerSec) <= Math.toRadians(AutoTiming.shootMaxTurnDegPerSec)
        if (valid && still && m.turret.atTarget) m.feeder.open() else m.feeder.close()

        val count = m.shooter.shotCount
        val now = clock.seconds()
        val shot = lastShotCount < count
        while (lastShotCount < count) {
            lastShotCount++
            counted++
            tracker.onShotLanded(now)
        }
        dryFeed.update(now, m.feeder.isOpen, shot, AutoTiming.dryFeedSec)
    }

    /** Shots counted by this phase so far. */
    val shotsCounted: Int get() = counted

    /** True once the gate stayed open with no shot for [AutoTiming.dryFeedSec]: the robot is empty. */
    val ranDry: Boolean get() = dryFeed.dry

    override fun isFinished(): Boolean =
        abortReason != null || feedDone(counted, target, dryFeed.dry, flipsAtStart, tracker)

    override fun end(interrupted: Boolean) {
        m.feeder.close()
    }

    private fun Health.unusable(): Boolean = this == Health.ABSENT || this == Health.FAULT || this == Health.DISABLED
}

/**
 * After shooting, wait up to [StepTimes.tipConfirmSec] for the tracker to flip (a confirmed TIP).
 * While vision is watching our HIVE the wait runs on to [AutoTiming.tipConfirmVisionMaxSec]
 * (tipSettleSec + the vote window + a margin, so a denial can still form; a TIP takes about 1.5 s). Ends early when vision says the CELL is still up (a denied TIP: the next
 * shooting step re-targets it).
 */
class ConfirmTip(
    private val tracker: HiveTracker,
    private val clock: TimeSource,
    private val log: (String) -> Unit,
    private val label: String,
) : CommandBase() {
    private var flipsAtStart = 0
    private var denialsAtStart = 0
    private var startSec = 0.0
    private var waiting = false

    override fun initialize() {
        flipsAtStart = tracker.flips
        denialsAtStart = tracker.tipDenials
        startSec = clock.seconds()
        waiting = tracker.tipSuspected
        if (!waiting) log("$label: ${tracker.shotsInCell} in CELL, no TIP expected yet")
    }

    override fun execute() {
        if (!waiting) return
        val now = clock.seconds()
        tracker.update(now)
        val waited = now - startSec
        when {
            tracker.flips > flipsAtStart -> {
                waiting = false
                log("$label: TIP confirmed (${tracker.source}), ${tracker.upRole} up")
            }
            tracker.tipDenials > denialsAtStart -> {
                waiting = false
                log("$label: TIP not seen, vision says ${tracker.upRole} still up: re-target")
            }
            waited >= StepTimes.tipConfirmSec &&
                (!tracker.isVisionLooking(now) || waited >= AutoTiming.tipConfirmVisionMaxSec(tracker.config)) -> {
                waiting = false
                log("$label: TIP not confirmed")
            }
        }
    }

    override fun isFinished(): Boolean = !waiting
}
