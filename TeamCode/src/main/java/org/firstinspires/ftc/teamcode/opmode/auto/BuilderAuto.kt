package org.firstinspires.ftc.teamcode.opmode.auto

import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.auto.AutoMechanisms
import org.firstinspires.ftc.teamcode.auto.AutoPaths
import org.firstinspires.ftc.teamcode.auto.AutoTargets
import org.firstinspires.ftc.teamcode.auto.AutoTiming
import org.firstinspires.ftc.teamcode.auto.PathFactory
import org.firstinspires.ftc.teamcode.auto.PedroPathFollower
import org.firstinspires.ftc.teamcode.auto.PedroStepRunner
import org.firstinspires.ftc.teamcode.auto.ShotEnvelope
import org.firstinspires.ftc.teamcode.auto.autoHiveTracker
import org.firstinspires.ftc.teamcode.auto.builder.AutoContext
import org.firstinspires.ftc.teamcode.auto.builder.AutoPlanCompiler
import org.firstinspires.ftc.teamcode.auto.builder.BuilderMenu
import org.firstinspires.ftc.teamcode.auto.builder.BuilderScreen
import org.firstinspires.ftc.teamcode.auto.builder.ConfigCodec
import org.firstinspires.ftc.teamcode.auto.builder.MenuAction
import org.firstinspires.ftc.teamcode.auto.builder.AutoStep
import org.firstinspires.ftc.teamcode.auto.builder.MenuState
import org.firstinspires.ftc.teamcode.auto.builder.AutoTuning
import org.firstinspires.ftc.teamcode.auto.builder.Preset
import org.firstinspires.ftc.teamcode.command.vision.VisionRelocalize
import org.firstinspires.ftc.teamcode.control.TimeSource
import org.firstinspires.ftc.teamcode.core.PanelsSwitch
import org.firstinspires.ftc.teamcode.core.Globals
import org.firstinspires.ftc.teamcode.core.Robot
import org.firstinspires.ftc.teamcode.core.RobotFiles
import org.firstinspires.ftc.teamcode.core.Tunables
import org.firstinspires.ftc.teamcode.feedback.Feedback
import org.firstinspires.ftc.teamcode.feedback.FeedbackEvent
import org.firstinspires.ftc.teamcode.feedback.IndicatorLights
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.field.CellRole
import org.firstinspires.ftc.teamcode.field.FieldMap
import org.firstinspires.ftc.teamcode.field.HiveTracker
import org.firstinspires.ftc.teamcode.field.HiveVoteFilter
import org.firstinspires.ftc.teamcode.subsystem.Drive
import org.firstinspires.ftc.teamcode.subsystem.Feeder
import org.firstinspires.ftc.teamcode.subsystem.Intake
import org.firstinspires.ftc.teamcode.subsystem.Shooter
import org.firstinspires.ftc.teamcode.subsystem.Turret
import org.firstinspires.ftc.teamcode.subsystem.Vision
import org.firstinspires.ftc.teamcode.subsystem.VisionConfig
import java.io.File

/**
 * Driver-station auto builder. In init, gamepad1 (PS4) edits the plan:
 * dpad navigates, CROSS select, CIRCLE back, TRIANGLE insert, SQUARE delete, OPTIONS lock
 * (hold OPTIONS 1.5 s to unlock). The plan is saved on lock and on start, and reloaded next init.
 */
@Autonomous(name = "Builder Auto", group = "Match")
class BuilderAuto : LinearOpMode() {
    private val buttons = Buttons()
    private val screen = BuilderScreen()
    private val log = ArrayDeque<String>()

    override fun runOpMode() {
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML)
        telemetry.msTransmissionInterval = TELEMETRY_INTERVAL_MS.toInt()
        val clock = ElapsedTime()

        // ---- Robot, no motion in INIT (G403) ----
        Robot.init(hardwareMap)
        PanelsSwitch.enforceForMatch(this)
        val tunables = Tunables.load()
        AutoPaths.hashCode() // register auto.* keys so stored values apply
        AutoTiming.hashCode()
        AutoTuning.hashCode() // auto.advancedTuned: clears NEEDS TUNING on T2/T3
        val drive = Drive.create(hardwareMap)
        Robot.follower = drive.follower
        val shooter = Shooter(hardwareMap)
        val feeder = Feeder(hardwareMap, shooter)
        val turret = Turret(hardwareMap)
        val intake = Intake(hardwareMap)
        val vision = Vision(hardwareMap)
        Robot.register(drive, shooter, feeder, turret, intake, vision)
        Robot.reset()
        tunables.error?.let { Robot.warn("tuning.json: $it") }
        Feedback.attach(gamepad1, IndicatorLights.fromConfig(hardwareMap))
        val follower = drive.follower?.let { f -> PedroPathFollower(f) { drive.poseValid } }
        if (follower == null) Robot.warn("no drive: every motion step will abort")

        // ---- Builder menu ----
        val loaded = ConfigCodec.decode(readSaved())
        var state = MenuState(
            alliance = loaded.alliance,
            config = loaded.config,
            customSteps = loaded.config.steps.takeIf { loaded.config.preset == Preset.CUSTOM },
        )
        // Both CELLs' shot poses now: a shooting step in the match only reads them, never searches.
        // A shot table still building in the background (shot.* geometry changed) is waited for here,
        // but START or STOP ends the wait at once; the build thread warms the poses when it finishes.
        if (!ShotEnvelope.model.isReady) {
            telemetry.addLine("Building the shot table (shot.* geometry changed)...")
            telemetry.update()
        }
        val waitStart = clock.milliseconds()
        while (!ShotEnvelope.model.isReady && opModeInInit() && clock.milliseconds() - waitStart < SHOT_TABLE_WAIT_MS) {
            sleep(10)
        }
        if (ShotEnvelope.model.isReady) {
            ShotEnvelope.warm()
        } else {
            Robot.warn("shot table still building: shot poses are warmed when it finishes, shooting steps skip until then")
        }
        val notes = (loaded.warnings + Robot.warnings.map { "!! $it" })
            .map { "<small><font color=\"#909090\">${it.replace("<", "&lt;")}</font></small>" }

        while (opModeInInit()) {
            val wasLocked = state.locked
            // Cheap once warmed; picks up a build that finished during INIT or a tunable change.
            if (ShotEnvelope.model.isReady) ShotEnvelope.warm()
            buttons.update(gamepad1)
            for (action in buttons.pressed) state = BuilderMenu.handle(state, action)
            state = BuilderMenu.tick(state, gamepad1.options, clock.seconds())
            if (state.locked && !wasLocked) save(state)
            screen.show(telemetry, state, clock.milliseconds().toLong(), notes + shotNote(state))
        }
        val alliance = state.alliance
        val config = state.config
        // No warm here: after START a search would delay the auto. The INIT loop kept the poses warm.

        // Every exit path from here saves the HIVE state and (in Robot.stop) the pose.
        tracker = autoHiveTracker(alliance)
        if (isStopRequested) {
            // Stopped in INIT: nothing moved, so the HIVE is as it started.
            try {
                saveHive()
            } finally {
                Robot.stop()
            }
            return
        }

        var ended = false
        try {
            // ---- START ----
            save(state)
            Globals.alliance = alliance
            Globals.isAuto = true
            val matchClock = ElapsedTime()
            val time = TimeSource { matchClock.seconds() }
            val start = AutoTargets.start(alliance, config.startPosition)
            drive.relocalize(PathFactory.pose(start))
            drive.start()
            shooter.start()
            feeder.start()
            turret.start()
            intake.start()
            // One fresh read so the first scheduled step sees the relocalized pose, not stale INIT state.
            Robot.clearBulkCache()
            Robot.read()

            val mechanisms = AutoMechanisms(follower, drive, shooter, feeder, turret, intake)
            val runner = PedroStepRunner(mechanisms, tracker!!, time, ::logLine)
            val hiveVotes = HiveVoteFilter(alliance)
            // Vision relocalization: never while the drive holds on a bad pose; during a DriveTo path
            // only under the very-high-confidence vision.path* limits (and only if vision.relocalizeDuringPath).
            Robot.scheduler.schedule(VisionRelocalize(vision, drive, { runner.pathActivity.active }, { drive.poseValid }))
            val ctx = AutoContext(alliance, config.startPosition) { matchClock.seconds() }
            val plan = AutoPlanCompiler.compile(config, runner, ctx)
            Robot.scheduler.schedule(plan)
            logLine("start ${alliance.name} ${config.startPosition.label}")

            var lastTelemetryMs = -TELEMETRY_INTERVAL_MS
            while (opModeIsActive()) {
                Robot.clearBulkCache()
                Robot.read()
                tracker?.let { feedHive(it, vision, hiveVotes, alliance, matchClock.seconds()) }
                tracker?.update(matchClock.seconds())
                Robot.update() // runs the scheduler once
                Robot.write()
                if (!ended && !Robot.scheduler.isScheduled(plan)) {
                    ended = true
                    endOfAuto()
                    logLine("%.1f s  plan done".format(matchClock.seconds()))
                }
                Feedback.write()

                val now = matchClock.milliseconds()
                if (now - lastTelemetryMs >= TELEMETRY_INTERVAL_MS) {
                    lastTelemetryMs = now
                    telemetry.addLine("<b>${alliance.name}</b> ${config.preset.label}  t=%.1f s".format(now / 1000.0))
                    tracker?.let { telemetry.addLine("HIVE: ${it.upRole} up, ${it.shotsInCell} in CELL, ${it.flips} tips") }
                    for (line in log) telemetry.addLine(line)
                    Robot.telemetry(telemetry)
                    telemetry.update()
                }
            }
        } finally {
            if (!ended) Feedback.signal(FeedbackEvent.AUTO_END)
            saveHive()
            Globals.isAuto = false
            Robot.stop() // cancels commands, saves the PoseGuard pose to Globals and file
        }
    }

    private var tracker: HiveTracker? = null

    /**
     * Limelight tag sightings into the AUTO tracker (new frames only): every frame with one of our
     * HIVE tags is a look (blocks the count flip), and the debounced UP/DOWN votes confirm or deny a TIP.
     */
    private fun feedHive(t: HiveTracker, vision: Vision, votes: HiveVoteFilter, alliance: Alliance, now: Double) {
        val n = vision.observedTagCount
        if (!VisionConfig.tagHeightsEnabled || !vision.usable || n == 0) return
        for (i in 0 until n) {
            if (FieldMap.tag(vision.observedTagIds[i])?.alliance == alliance) {
                t.onVisionLook(now)
                break
            }
        }
        VisionConfig.hiveFilter(votes.config)
        votes.onFrame(vision.observedTagIds, vision.observedTagZIn, vision.observedTagRangeIn, n, now, t)
    }

    /** AUTO_END cue (once per match) plus the HIVE state for teleop. */
    private fun endOfAuto() {
        Feedback.signal(FeedbackEvent.AUTO_END)
        saveHive()
    }

    /** HIVE state for teleop, next to the pose Robot.stop saves. Every exit path calls this. */
    private fun saveHive() {
        tracker?.let { Globals.saveHiveState(it.upRole == CellRole.START_UP, it.flips) }
    }

    private fun logLine(text: String) {
        log.addLast(text)
        while (log.size > LOG_LINES) log.removeFirst()
    }

    private fun readSaved(): String? = try {
        CONFIG_FILE.takeIf { it.isFile }?.readText()
    } catch (e: Exception) {
        null
    }

    private fun save(state: MenuState) {
        try {
            CONFIG_FILE.parentFile?.mkdirs()
            CONFIG_FILE.writeText(ConfigCodec.encode(state.alliance, state.config))
        } catch (e: Exception) {
            logLine("Save failed: ${e.message}")
        }
    }

    /** Press-edge detection for the builder buttons. Lives here until the input package exists. */
    private class Buttons {
        private val last = BooleanArray(MenuAction.values().size)
        val pressed = ArrayList<MenuAction>(4)

        fun update(pad: com.qualcomm.robotcore.hardware.Gamepad) {
            pressed.clear()
            edge(MenuAction.UP, pad.dpad_up)
            edge(MenuAction.DOWN, pad.dpad_down)
            edge(MenuAction.LEFT, pad.dpad_left)
            edge(MenuAction.RIGHT, pad.dpad_right)
            edge(MenuAction.SELECT, pad.cross)
            edge(MenuAction.BACK, pad.circle)
            edge(MenuAction.INSERT, pad.triangle)
            edge(MenuAction.DELETE, pad.square)
            edge(MenuAction.LOCK, pad.options)
        }

        private fun edge(action: MenuAction, down: Boolean) {
            if (down && !last[action.ordinal]) pressed += action
            last[action.ordinal] = down
        }
    }

    private companion object {
        val CONFIG_FILE = File(RobotFiles.ROOT, "auto_config.json")
        /** Match telemetry at 250 ms (docs/ARCHITECTURE.md loop-time rules). */
        const val TELEMETRY_INTERVAL_MS = 250.0
        const val LOG_LINES = 8
        /** Longest INIT wait for a background shot table build (shot.* geometry changed), ms. */
        const val SHOT_TABLE_WAIT_MS = 20_000L
    }

    /** Warns when the plan shoots but no pose on our half is inside the shot envelope (ShotEnvelope). */
    private fun shotNote(state: MenuState): List<String> {
        val shoots = state.config.steps.any { it is AutoStep.ScorePreload || it is AutoStep.TipHive }
        if (!shoots) return emptyList()
        // Both CELLs every time (no short-circuit), so a tunable change re-warms the START_DOWN pose here in INIT too.
        val found = CellRole.values().map { AutoTargets.shoot(state.alliance, it) != null }
        if (found.any { it }) return emptyList()
        return listOf(
            "<font color=\"#FFB000\">No shot pose on our half is in the shot envelope (shot.*): shooting steps are skipped</font>",
        )
    }
}
