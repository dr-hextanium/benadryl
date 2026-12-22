package org.firstinspires.ftc.teamcode.auto.sim

import com.arcrobotics.ftclib.command.Command
import com.arcrobotics.ftclib.command.CommandBase
import org.firstinspires.ftc.teamcode.auto.AutoPlanner
import org.firstinspires.ftc.teamcode.auto.AutoTargets
import org.firstinspires.ftc.teamcode.auto.AutoTiming
import org.firstinspires.ftc.teamcode.auto.ConfirmTip
import org.firstinspires.ftc.teamcode.auto.DriveTo
import org.firstinspires.ftc.teamcode.auto.DryFeedWatch
import org.firstinspires.ftc.teamcode.auto.HeldEstimate
import org.firstinspires.ftc.teamcode.auto.RunOnce
import org.firstinspires.ftc.teamcode.auto.ShotEnvelope
import org.firstinspires.ftc.teamcode.auto.StepPhase
import org.firstinspires.ftc.teamcode.auto.TimedStep
import org.firstinspires.ftc.teamcode.auto.builder.AutoConfig
import org.firstinspires.ftc.teamcode.auto.builder.AutoContext
import org.firstinspires.ftc.teamcode.auto.builder.AutoPlanCompiler
import org.firstinspires.ftc.teamcode.auto.builder.AutoStep
import org.firstinspires.ftc.teamcode.auto.builder.AutoStepRunner
import org.firstinspires.ftc.teamcode.auto.builder.HiveTarget
import org.firstinspires.ftc.teamcode.auto.builder.PickupSpot
import org.firstinspires.ftc.teamcode.auto.builder.StepTimes
import org.firstinspires.ftc.teamcode.auto.shotsToFire
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.Field
import org.firstinspires.ftc.teamcode.field.AimSolver
import org.firstinspires.ftc.teamcode.field.CellRole
import org.firstinspires.ftc.teamcode.field.FieldMap
import org.firstinspires.ftc.teamcode.field.FieldPose
import org.firstinspires.ftc.teamcode.field.HiveTracker
import org.firstinspires.ftc.teamcode.field.Rect
import org.firstinspires.ftc.teamcode.field.SideGuard
import org.firstinspires.ftc.teamcode.testfakes.FakeTimeSource
import kotlin.math.abs
import kotlin.math.min
import kotlin.random.Random

/** Where the robot starts and where its Leave step drives (alliance frame). Defaults: AutoTargets. */
data class Scenario(val start: FieldPose, val leave: FieldPose) {
    companion object {
        fun of(alliance: Alliance, config: AutoConfig) = Scenario(
            AutoTargets.start(alliance, config.startPosition),
            AutoTargets.leave(alliance, config.startPosition),
        )
    }
}

data class SimResult(
    val points: Double,
    val leave: Boolean,
    val park: Boolean,
    val tips: Int,
    /** Match time the compiled plan finished (s); NaN if it never finished. */
    val finishSec: Double,
    /** Hard rule breaks: CI fails on any. */
    val violations: List<String>,
    /** Closer than the safety margins, or a judgement-call risk: penalized, reported. */
    val nearMisses: List<String>,
    val g402MarginIn: Double,
    val keepOutMarginIn: Double,
    val downCellShots: Int,
    /** POLLEN in the up CELL at the end of AUTO: TELEOP head start toward the next TIP. */
    val headStart: Int,
    val maxControlled: Int,
    val log: List<String>,
)

/**
 * Offline AUTO simulator. Runs the REAL [AutoPlanCompiler] output (watchdog, park reserve, match
 * waits) with the REAL [TimedStep], [DriveTo], [AutoPlanner] routes, [ConfirmTip] and auto
 * [HiveTracker]; only the mechanisms are modeled ([SimFollower], [SimShootPhase], the intake in
 * [step]). Mirrors PedroStepRunner step for step: keep them in sync.
 *
 * Checked every tick: G402 (24 x 18 envelope strictly on our half), HIVE frame and FLOWER contact
 * (real body), walls (real body, after the first move), G407 (held plus pushed), G409 (spill
 * landing on the robot), the 30 s end, G304 start legality, LEAVE (off every wall) and PARK (real
 * body in the LOADING ZONE) at 30 s.
 */
class AutoSim(
    val alliance: Alliance,
    val config: AutoConfig,
    val params: SimParams = SimParams.TUNED,
    val noise: Noise = Noise.NOMINAL,
    val seed: Long = 1L,
    val scenario: Scenario = Scenario.of(alliance, config),
    val firstTipShots: Int = AutoTiming.firstTipShots,
) {
    private val clock = FakeTimeSource()
    private val rng = Random(seed)
    val world = World(alliance, params, noise, rng)
    private val follower = SimFollower(scenario.start, params, noise, clock)
    private val tracker = HiveTracker(
        alliance,
        HiveTracker.Config().apply {
            countMayFlip = true
            countFlipDelaySec = AutoTiming.countFlipDelaySec
            this.firstTipShots = this@AutoSim.firstTipShots
        },
    )
    private val log = ArrayList<String>()
    private val violations = LinkedHashSet<String>()
    private val near = LinkedHashSet<String>()
    private val guard = SideGuard(alliance)
    private var intakeOn = false
    private val heldEstimate = HeldEstimate()
    private var flywheelAt = Double.NaN
    private var g402Margin = Double.POSITIVE_INFINITY
    private var keepOutMargin = Double.POSITIVE_INFINITY
    private var overControlSec = 0.0
    private var maxControlled = 0

    fun run(dt: Double = DT): SimResult {
        checkStart()
        val ctx = AutoContext(alliance, config.startPosition) { clock.now }
        val plan = AutoPlanCompiler.compile(config, Runner(), ctx)
        plan.initialize()
        var finish = Double.NaN
        if (plan.isFinished()) finish = 0.0
        while (clock.now < AUTO_SEC - 1e-9) {
            clock.advance(dt)
            world.update(clock.now)
            follower.advance()
            tracker.update(clock.now)
            step(dt)
            if (finish.isNaN()) {
                plan.execute()
                if (plan.isFinished()) {
                    plan.end(false)
                    finish = clock.now
                }
            }
        }
        if (finish.isNaN()) {
            violations += "30 s: plan still running at the end of AUTO"
            plan.end(true)
        }
        if (follower.speedInPerSec > 6.0) near += "still moving at 30 s"
        val endX = follower.px
        val endY = follower.py
        val endH = follower.ph
        // TIPs that started by 30 s may finish in the transition (10.5.B); nothing moves then.
        while (clock.now < AUTO_SEC + TRANSITION_SEC) {
            clock.advance(dt)
            world.update(clock.now)
        }
        val body = Body.bounds(endX, endY, endH)
        val leave = follower.moved && wallGap(body) >= LEAVE_GAP_IN
        val park = overlap(body, FieldMap.loadingZone(alliance)) >= PARK_OVERLAP_IN
        if (park && !leave) near += "parked against the wall: PARK without LEAVE"
        if (world.downCellShots > 0) near += "launched at a DOWN CELL (tracker believed a TIP that did not happen)"
        val foul = if (world.downCellShots > 0) params.downCellFoulProb * 20.0 else 0.0
        val points = (if (leave) 3.0 else 0.0) + (if (park) 5.0 else 0.0) + 20.0 * world.tips - foul
        return SimResult(
            points, leave, park, world.tips, finish, violations.toList(), near.toList(),
            g402Margin, keepOutMargin, world.downCellShots, world.pollenIn(world.up), maxControlled,
            log + world.events,
        )
    }

    // ---- per tick: intake, rules ----

    private fun step(dt: Double) {
        val x = follower.px
        val y = follower.py
        val h = follower.ph
        val now = clock.now

        // G402: the R105 envelope strictly on our half.
        val ext = guard.xExtent(h)
        val m = FieldMap.depthIntoOwnHalf(alliance, x) - ext
        g402Margin = min(g402Margin, m)
        if (m < 0.0) violations += "G402: envelope crosses the center line at (%.1f, %.1f)".format(x, y)
        else if (m < NEAR_IN) near += "G402: under $NEAR_IN in from the center line"

        // HIVE frame and FLOWERS: real body contact (G417 / G418).
        val body = Body.bounds(x, y, h)
        val keepOuts = listOf(FieldMap.hiveFrame) + FieldMap.flowers.map { it.footprint }
        for (r in keepOuts) {
            val s = separation(body, r)
            keepOutMargin = min(keepOutMargin, s)
            if (s < 0.0) violations += "contact with %s at (%.1f, %.1f)".format(name(r), x, y)
            else if (s < NEAR_IN) near += "under $NEAR_IN in from ${name(r)}"
        }
        if (follower.moved && wallGap(body) < -WALL_TOL_IN) violations += "body through a wall at (%.1f, %.1f)".format(x, y)

        // Intake and G407: held plus pushed.
        var pushed = 0
        if (intakeOn) {
            for (e in world.elements) {
                if (e.gone || e.availableAt > now) continue
                val (f, l) = Body.toRobot(x, y, h, e.x, e.y)
                val mouth = f in Body.INTAKE_NEAR_IN..Body.INTAKE_FAR_IN && abs(l) <= Body.INTAKE_HALF_IN
                val pocket = !mouth && f in Body.INTAKE_FAR_IN..(Body.FRONT_IN + 1.6) && abs(l) <= Body.INTAKE_HALF_IN &&
                    nearWall(e.x, e.y)
                if (!mouth && !pocket) continue
                if (e.kind == Kind.POLLEN && world.held < params.maxControl && !e.tried) {
                    e.tried = true
                    val pTake = (if (pocket) params.wallAssistProb else 1.0) * params.ingestProb
                    if (rng.nextDouble() < pTake / noise.intake.coerceAtLeast(1.0)) {
                        e.gone = true
                        world.held++
                        continue
                    }
                }
                if (mouth) {
                    // Not taken: the roller pushes it ahead (CONTROL by herding).
                    pushed++
                    val c = Math.cos(h)
                    val s = Math.sin(h)
                    val nf = Body.INTAKE_FAR_IN + 0.1
                    val nx = x + nf * c - l * s
                    val ny = y + nf * s + l * c
                    if (!nearWall(nx, ny)) {
                        e.x = nx
                        e.y = ny
                    }
                }
            }
        }
        val controlled = world.held + pushed
        maxControlled = maxOf(maxControlled, controlled)
        if (controlled > params.maxControl) {
            overControlSec += dt
            near += "G407: controlled $controlled at once"
            if (controlled > params.maxControl + 1 || overControlSec > MOMENTARY_SEC) {
                violations += "G407: controlled $controlled for over $MOMENTARY_SEC s"
            }
        } else {
            overControlSec = 0.0
        }

        // G409: a spilled element landing on the robot.
        for ((at, e) in world.spillLandings) {
            if (at > now - dt && at <= now && body.contains(e.x, e.y)) near += "G409: spill landed on the robot"
        }
    }

    private fun nearWall(x: Double, y: Double): Boolean =
        x - Field.WALL_INNER_MIN < 2.0 || Field.WALL_INNER_MAX - x < 2.0 ||
            y - Field.WALL_INNER_MIN < 2.0 || Field.WALL_INNER_MAX - y < 2.0

    private fun name(r: Rect): String =
        if (r == FieldMap.hiveFrame) "HIVE frame" else "FLOWER " + FieldMap.flowers.first { it.footprint == r }.name

    /** G304 with the 18 in start cube, plus the planner's start rule (SideGuard). */
    private fun checkStart() {
        val s = scenario.start
        violations += startProblems(alliance, s)
        if (world.held != 4) violations += "G304.G: not exactly 4 preloads"
    }

    // ---- step runner (mirror of PedroStepRunner) ----

    private inner class Runner : AutoStepRunner {
        override fun commandFor(step: AutoStep, ctx: AutoContext): Command {
            val planner = AutoPlanner(alliance)
            return when (step) {
                is AutoStep.Wait -> org.firstinspires.ftc.teamcode.auto.builder.MatchWait(step.sec, ctx.elapsed)
                AutoStep.Leave -> timed(
                    "Leave", { StepTimes.worstCase(AutoStep.Leave) },
                    listOf(DriveTo("Leave", follower, planner, { scenario.leave }, { AutoTiming.travelMaxPower }, clock, planner::isOffWall)),
                )
                is AutoStep.ScorePreload -> shoot(step.label, planner, step.target, AutoTiming.preloadShots)
                is AutoStep.TipHive -> shoot(step.label, planner, step.target, AutoTiming.tipShots)
                is AutoStep.Collect -> collect(step.label, planner, step.spot)
                AutoStep.Park -> timed(
                    "Park",
                    { minOf(StepTimes.worstCase(AutoStep.Park), StepTimes.autoLengthSec - ctx.elapsed() - AutoTiming.parkEndMarginSec) },
                    listOf(DriveTo("Park", follower, planner, { AutoTargets.park(alliance) }, { AutoTiming.parkMaxPower }, clock, planner::isParked)),
                )
            }
        }

        private fun collect(label: String, planner: AutoPlanner, spot: PickupSpot): Command {
            val gate = heldEstimate.collectGate(label)
            return timed(
            label, { StepTimes.collectTimeoutSec },
            listOf(
                gate,
                RunOnce { intakeOn = true },
                DriveTo("$label approach", follower, planner, { AutoTargets.collectApproach(alliance, spot) }, { AutoTiming.travelMaxPower }, clock),
                DriveTo("$label pickup", follower, planner, { AutoTargets.collectPickup(alliance, spot) }, { AutoTiming.collectMaxPower }, clock),
                Dwell(INTAKE_DWELL_SEC * noise.intake),
            ),
        ) {
                intakeOn = false
                heldEstimate.afterCollect(gate)
            }
        }

        private fun shoot(label: String, planner: AutoPlanner, target: HiveTarget, shots: Int): Command {
            val role = { tracker.upRole } // AUTO / NEAR / FAR all resolve to the tracked up CELL
            val feed = SimShootPhase(shots)
            return timed(
                label, { StepTimes.shootTimeoutSec },
                listOf(
                    RunOnce { flywheelAt = clock.now + params.spinUpSec * noise.shoot },
                    DriveTo("$label drive", follower, planner, { AutoTargets.shoot(alliance, role()) }, { AutoTiming.travelMaxPower }, clock),
                    feed,
                    ConfirmTip(tracker, clock, { log += "%.2f %s".format(clock.now, it) }, label),
                ),
            ) {
                flywheelAt = Double.NaN
                heldEstimate.afterShoot(feed.counted, feed.dryNow)
            }
        }

        private fun timed(label: String, timeout: () -> Double, phases: List<Command>, onEnd: () -> Unit = {}): Command =
            TimedStep(label, timeout, phases, clock, { log += "%.2f %s".format(clock.now, it) }, onEnd)
    }

    /** Intake keeps running on the pickup pose for a moment (balls travel up the path). */
    private inner class Dwell(private val sec: Double) : CommandBase() {
        private var end = 0.0
        override fun initialize() { end = clock.now + sec }
        override fun isFinished(): Boolean = clock.now >= end
    }

    /**
     * Mirror of ShootPhase: latched up CELL, [shotsToFire] target, feeds only with a valid aim on a
     * still robot and the flywheel at speed, gate travel, one shot per interval while POLLEN is
     * held, the same [DryFeedWatch] exit.
     */
    private inner class SimShootPhase(private val shots: Int) : CommandBase(), StepPhase {
        override val abortReason: String? = null
        private val aim = AimSolver()
        private val dry = DryFeedWatch()
        private var cell = CellRole.START_UP
        private var target = 0
        var counted = 0
            private set
        val dryNow: Boolean get() = dry.dry
        private var readySince = Double.NaN
        private var nextShot = 0.0

        override fun initialize() {
            cell = tracker.upRole
            target = shotsToFire(shots, tracker)
            counted = 0
            readySince = Double.NaN
            dry.reset(clock.now)
        }

        override fun execute() {
            val now = clock.now
            val still = follower.speedInPerSec <= AutoTiming.shootMaxSpeedInPerSec &&
                abs(follower.turnRateRadPerSec) <= Math.toRadians(AutoTiming.shootMaxTurnDegPerSec)
            val opening = FieldMap.cellOpening(alliance, cell)
            val valid = aim.solve(FieldPose(follower.px, follower.py, follower.ph), opening).valid &&
                ShotEnvelope.contains(follower.px, follower.py, opening)
            val spun = !flywheelAt.isNaN() && now >= flywheelAt
            if (still && valid && spun) {
                if (readySince.isNaN()) {
                    readySince = now
                    nextShot = now + (params.aimSettleSec + params.gateTravelSec) * noise.shoot
                }
            } else {
                readySince = Double.NaN
            }
            val gateOpen = !readySince.isNaN() && now >= readySince + (params.aimSettleSec + params.gateTravelSec) * noise.shoot
            var shot = false
            if (gateOpen && world.held > 0 && now >= nextShot) {
                world.held--
                counted++
                tracker.onShotLanded(now)
                if (!ShotEnvelope.contains(follower.px, follower.py, FieldMap.cellOpening(alliance, cell))) {
                    violations += "launched outside the shot envelope (%.0f in)".format(
                        ShotEnvelope.distanceIn(follower.px, follower.py, FieldMap.cellOpening(alliance, cell)),
                    )
                }
                world.launch(now, cell, ShotEnvelope.contains(follower.px, follower.py, FieldMap.cellOpening(alliance, cell)))
                nextShot = now + params.shotIntervalSec * noise.shoot
                shot = true
            }
            dry.update(now, gateOpen, shot, AutoTiming.dryFeedSec)
        }

        override fun isFinished(): Boolean = counted >= target || dry.dry
    }

    companion object {
        const val AUTO_SEC = 30.0
        const val TRANSITION_SEC = 8.0
        const val DT = 0.02
        const val NEAR_IN = 1.0
        const val WALL_TOL_IN = 0.25
        const val LEAVE_GAP_IN = 0.5
        const val PARK_OVERLAP_IN = 0.5
        const val MOMENTARY_SEC = 1.0
        const val INTAKE_DWELL_SEC = 0.4

        /** G304 problems for a start pose (alliance frame), with the 18 in start cube; empty if legal. */
        fun startProblems(alliance: Alliance, s: FieldPose): List<String> {
            val out = ArrayList<String>()
            val half = FieldMap.START_HALF_IN
            val box = Rect(s.x - half, s.x + half, s.y - half, s.y + half)
            if (FieldMap.depthIntoOwnHalf(alliance, if (alliance == Alliance.RED) box.xMax else box.xMin) <= 0.0) {
                out += "G304.A: start not fully on our half"
            }
            val gap = wallGap(box)
            if (gap < -0.05) out += "G304: start through a wall"
            if (gap > 0.1) out += "G304.C: start not touching the wall"
            if (FieldMap.flowers.any { overlap(box, it.footprint) > 0.0 }) out += "G304.D: start contacts a FLOWER"
            if (overlap(box, FieldMap.loadingZone(alliance)) > 0.0) out += "G304.E: start in the LOADING ZONE"
            if (overlap(box, FieldMap.garden(alliance)) > 0.0) out += "G304.G: start touches GARDEN POLLEN"
            if (!SideGuard(alliance).isPoseSafe(s)) out += "start inside the SideGuard margin: no route out"
            return out
        }
    }
}
