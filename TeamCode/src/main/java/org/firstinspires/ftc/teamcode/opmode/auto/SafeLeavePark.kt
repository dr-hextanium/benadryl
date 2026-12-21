package org.firstinspires.ftc.teamcode.opmode.auto

import com.arcrobotics.ftclib.command.SequentialCommandGroup
import com.bylazar.configurables.annotations.Configurable
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.teamcode.auto.AutoPaths
import org.firstinspires.ftc.teamcode.auto.AutoPlanner
import org.firstinspires.ftc.teamcode.auto.AutoTargets
import org.firstinspires.ftc.teamcode.auto.AutoTiming
import org.firstinspires.ftc.teamcode.auto.DriveTo
import org.firstinspires.ftc.teamcode.auto.PathFactory
import org.firstinspires.ftc.teamcode.auto.PedroPathFollower
import org.firstinspires.ftc.teamcode.auto.TimedStep
import org.firstinspires.ftc.teamcode.auto.builder.ConfigCodec
import org.firstinspires.ftc.teamcode.auto.builder.StartPosition
import org.firstinspires.ftc.teamcode.auto.builder.StepTimes
import org.firstinspires.ftc.teamcode.control.TimeSource
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.Devices
import org.firstinspires.ftc.teamcode.core.Globals
import org.firstinspires.ftc.teamcode.core.HardwareNames
import org.firstinspires.ftc.teamcode.core.Robot
import org.firstinspires.ftc.teamcode.core.RobotFiles
import org.firstinspires.ftc.teamcode.core.Tunables
import org.firstinspires.ftc.teamcode.feedback.Feedback
import org.firstinspires.ftc.teamcode.feedback.FeedbackEvent
import org.firstinspires.ftc.teamcode.subsystem.Drive
import java.io.File

/** Fallback auto tunables. Keys `safeAuto.<name>`. */
@Configurable
object SafeAutoConfig {
    /** No follower at all: drive straight forward (off the start wall) open loop for this long. */
    @JvmField var openLoopPower = 0.35
    @JvmField var openLoopSec = 0.8

    init {
        Tunables.register("safeAuto.openLoopPower", ::openLoopPower)
        Tunables.register("safeAuto.openLoopSec", ::openLoopSec)
    }
}

/**
 * Fallback AUTO: LEAVE then PARK, nothing else. No builder, no mechanisms, drive only, so it runs
 * even when every other subsystem is broken.
 *
 * INIT (gamepad1): dpad left/right alliance, dpad up/down start wall. Defaults come from the
 * builder's saved plan. Paths are the same planner-checked paths as Builder Auto (G402 safe), each
 * step under a timeout and stuck detection; Park is cut before 30 s.
 * Without a follower (Pinpoint or Pedro init failed) it drives forward open loop for a moment to
 * score LEAVE (every start faces away from its wall) and skips Park.
 */
@Autonomous(name = "Safe Leave+Park", group = "Match")
class SafeLeavePark : LinearOpMode() {
    override fun runOpMode() {
        Robot.init(hardwareMap)
        Tunables.load()
        AutoPaths.hashCode() // register tunables
        AutoTiming.hashCode()
        SafeAutoConfig.hashCode()
        val drive = Drive.create(hardwareMap)
        Robot.follower = drive.follower
        Robot.register(drive)
        Robot.reset()
        Feedback.attach(gamepad1)

        val saved = try {
            ConfigCodec.decode(File(RobotFiles.ROOT, "auto_config.json").takeIf { it.isFile }?.readText())
        } catch (e: Exception) {
            null
        }
        var alliance = Globals.alliance ?: saved?.alliance ?: Alliance.RED
        var position = saved?.config?.startPosition ?: StartPosition.NEAR_WALL_AUDIENCE
        var last = 0
        while (opModeInInit()) {
            val pad = gamepad1
            val bits = (if (pad.dpad_left) 1 else 0) or (if (pad.dpad_right) 2 else 0) or
                (if (pad.dpad_up) 4 else 0) or (if (pad.dpad_down) 8 else 0)
            val pressed = bits and last.inv()
            last = bits
            if (pressed and 3 != 0) alliance = alliance.opposite
            if (pressed and 12 != 0) {
                position = if (position == StartPosition.NEAR_WALL_AUDIENCE) StartPosition.NEAR_WALL_FAR else StartPosition.NEAR_WALL_AUDIENCE
            }
            telemetry.addLine("SAFE LEAVE + PARK")
            telemetry.addData("Alliance (dpad L/R)", alliance.name)
            telemetry.addData("Start (dpad U/D)", position.label)
            if (drive.follower == null) telemetry.addLine("!! no follower: open-loop LEAVE only")
            for (w in Robot.warnings) telemetry.addLine("!! $w")
            telemetry.update()
            sleep(20)
        }
        if (isStopRequested) {
            Robot.stop()
            return
        }

        Globals.alliance = alliance
        Globals.isAuto = true
        val matchClock = ElapsedTime()
        val clock = TimeSource { matchClock.seconds() }
        val status = ArrayList<String>()
        val log: (String) -> Unit = { status.add("%.1f s  %s".format(matchClock.seconds(), it)) }
        try {
            val f = drive.follower
            if (f == null) {
                openLoopLeave()
                return
            }
            drive.relocalize(PathFactory.pose(AutoTargets.start(alliance, position)))
            drive.start()
            val follower = PedroPathFollower(f) { drive.poseValid }
            val planner = AutoPlanner(alliance)
            val leave = TimedStep(
                "Leave", { AutoTiming.leaveTimeoutSec },
                listOf(
                    DriveTo(
                        "Leave", follower, planner, { AutoTargets.leave(alliance, position) },
                        { AutoTiming.travelMaxPower }, clock, planner::isOffWall, drive,
                    ),
                ),
                clock, log,
            )
            val park = TimedStep(
                "Park",
                {
                    minOf(AutoTiming.parkTimeoutSec, StepTimes.autoLengthSec - matchClock.seconds() - AutoTiming.parkEndMarginSec)
                },
                listOf(
                    DriveTo(
                        "Park", follower, planner, { AutoTargets.park(alliance) },
                        { AutoTiming.parkMaxPower }, clock, planner::isParked, drive,
                    ),
                ),
                clock, log,
            )
            val plan = SequentialCommandGroup(leave, park)
            Robot.scheduler.schedule(plan)
            var signalled = false
            var lastFrameSec = -1.0
            while (opModeIsActive()) {
                Robot.clearBulkCache()
                Robot.read()
                Robot.update()
                Robot.write()
                if (!signalled && !Robot.scheduler.isScheduled(plan)) {
                    signalled = true
                    Feedback.signal(FeedbackEvent.AUTO_END)
                }
                Feedback.write()
                if (matchClock.seconds() - lastFrameSec < 0.25) continue
                lastFrameSec = matchClock.seconds()
                telemetry.addData("t", "%.1f s", matchClock.seconds())
                telemetry.addData("Leave", leave.outcome)
                telemetry.addData("Park", park.outcome)
                for (s in status) telemetry.addLine(s)
                telemetry.update()
            }
        } finally {
            Feedback.signal(FeedbackEvent.AUTO_END)
            // No shooting here: the HIVE is still in its start state. Overwrites any stale hive.json.
            Globals.saveHiveState(startCellUp = true, flips = 0)
            Globals.isAuto = false
            Robot.stop()
        }
    }

    /** Last resort: all four wheels forward, then stop. Motor directions as in pedroPathing/Constants. */
    private fun openLoopLeave() {
        val names = listOf(
            HardwareNames.Drive.FRONT_LEFT to true,
            HardwareNames.Drive.BACK_LEFT to true,
            HardwareNames.Drive.FRONT_RIGHT to false,
            HardwareNames.Drive.BACK_RIGHT to false,
        )
        val motors = names.mapNotNull { (name, leftSide) ->
            Devices.optional(hardwareMap, DcMotorEx::class.java, name)?.also { m ->
                val reversed = Tunables.stored("$name.reversed") as? Boolean ?: leftSide
                m.direction = if (reversed) DcMotorSimple.Direction.REVERSE else DcMotorSimple.Direction.FORWARD
            }
        }
        if (motors.size < 4) {
            telemetry.addLine("!! drive motors missing, not moving")
            telemetry.update()
            while (opModeIsActive()) sleep(50)
            return
        }
        val timer = ElapsedTime()
        val power = SafeAutoConfig.openLoopPower.coerceIn(0.0, 0.6)
        while (opModeIsActive() && timer.seconds() < SafeAutoConfig.openLoopSec) {
            for (m in motors) m.power = power
            sleep(10)
        }
        for (m in motors) m.power = 0.0
        Feedback.signal(FeedbackEvent.AUTO_END)
        Feedback.write()
        while (opModeIsActive()) sleep(50)
    }
}
