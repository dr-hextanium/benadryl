/*
 * Pedro Pathing 2.1.2 tuning OpModes, ported to Kotlin from the official Quickstart at tag v2.1.2
 * (TeamCode/.../pedroPathing/Tuning.java). The swerve tuners are dropped. Version notes are at the
 * top of Constants.kt.
 *
 * Changes from the Quickstart:
 * - Calls Tunables.load() before building the follower (SelectableOpMode bypasses OpModeBase).
 * - "Press A" saves the result (or, in the Manual and Tests tuners, the Panels-edited gains) to
 *   tuning.json through Tunables, so nobody copies numbers by hand.
 * - The PIDF and test OpModes push Constants into the live follower every loop, so Panels edits
 *   take effect without a restart.
 * - The Offsets Tuner builds its own follower with both pod offsets at 0, so nobody has to edit
 *   Constants first.
 * - Tuner knobs (distances, radii) are in one @Configurable object, [PedroTuningConfig].
 *
 * Panels is used only here. R704D forbids it in Match OpModes.
 */
package org.firstinspires.ftc.teamcode.pedroPathing

import com.bylazar.configurables.annotations.Configurable
import com.bylazar.field.PanelsField
import com.bylazar.field.Style
import com.bylazar.telemetry.PanelsTelemetry
import com.bylazar.telemetry.TelemetryManager
import com.pedropathing.follower.Follower
import com.pedropathing.geometry.BezierCurve
import com.pedropathing.geometry.BezierLine
import com.pedropathing.geometry.Pose
import com.pedropathing.math.MathFunctions
import com.pedropathing.math.Vector
import com.pedropathing.paths.HeadingInterpolator
import com.pedropathing.paths.Path
import com.pedropathing.paths.PathChain
import com.pedropathing.telemetry.SelectableOpMode
import com.pedropathing.util.PoseHistory
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.teamcode.core.Tunables
import java.util.function.Supplier
import kotlin.math.PI
import kotlin.math.abs

/** Tuner knobs. Editable in Panels. Not persisted. */
@Configurable
object PedroTuningConfig {
    /** Push distance for the Forward and Lateral multiplier tuners (in). Longer is more accurate. */
    @JvmField var pushDistance = 48.0

    /** Turn angle for the Turn Tuner (rad). */
    @JvmField var turnAngle = 2 * PI

    /** Run distance for the velocity tuners (in). */
    @JvmField var velocityDistance = 48.0

    /** Number of most recent velocity samples averaged by the velocity tuners. */
    @JvmField var velocitySamples = 10

    /** Speed (in/s) at which the zero power acceleration tuners cut power. Closer to max speed is better. */
    @JvmField var zeroPowerTriggerVelocity = 30.0

    /** The zero power acceleration tuners stop recording below this speed (in/s). */
    @JvmField var zeroPowerEndVelocity = 0.1

    /** Out-and-back distance for the Translational, Heading, Drive and Line tests (in). */
    @JvmField var lineDistance = 40.0

    /** Curve size for the Centripetal Tuner (in). */
    @JvmField var centripetalDistance = 20.0

    /** Circle test radius (in). */
    @JvmField var circleRadius = 10.0
}

private fun tuner(factory: () -> OpMode): Supplier<OpMode> = Supplier { factory() }

/** Driver Station menu of every Pedro tuner. Dpad to navigate, then select one and press start. */
@TeleOp(name = "Pedro Tuning", group = "Pedro")
class Tuning : SelectableOpMode("Select a Pedro tuner", { s ->
    s.folder("Localization") { l ->
        l.add("Localization Test", tuner(::LocalizationTest))
        l.add("Offsets Tuner", tuner(::OffsetsTuner))
        l.add("Forward Tuner", tuner(::ForwardTuner))
        l.add("Lateral Tuner", tuner(::LateralTuner))
        l.add("Turn Tuner", tuner(::TurnTuner))
    }
    s.folder("Automatic") { a ->
        a.add("Forward Velocity Tuner", tuner(::ForwardVelocityTuner))
        a.add("Lateral Velocity Tuner", tuner(::LateralVelocityTuner))
        a.add("Forward Zero Power Acceleration Tuner", tuner(::ForwardZeroPowerAccelerationTuner))
        a.add("Lateral Zero Power Acceleration Tuner", tuner(::LateralZeroPowerAccelerationTuner))
        a.add("Predictive Braking Tuner", tuner(::PredictiveBrakingTuner))
    }
    s.folder("Manual") { m ->
        m.add("Translational Tuner", tuner(::TranslationalTuner))
        m.add("Heading Tuner", tuner(::HeadingTuner))
        m.add("Drive Tuner", tuner(::DriveTuner))
        m.add("Centripetal Tuner", tuner(::CentripetalTuner))
    }
    s.folder("Tests") { t ->
        t.add("Line", tuner(::Line))
        t.add("Triangle", tuner(::Triangle))
        t.add("Circle", tuner(::Circle))
    }
}) {
    override fun onSelect() {
        Tunables.load()
        hardware = hardwareMap
        // Tuners do not clear a bulk cache each loop, so AUTO is the safe faster mode here.
        for (hub in hardwareMap.getAll(LynxModule::class.java)) hub.bulkCachingMode = LynxModule.BulkCachingMode.AUTO
        rebuildFollower(zeroPodOffsets = false)
        telemetryM = PanelsTelemetry.telemetry
        Drawing.init()
    }

    override fun onLog(lines: List<String>) {}

    companion object {
        lateinit var follower: Follower
        lateinit var telemetryM: TelemetryManager
        private lateinit var hardware: HardwareMap
        private lateinit var poseHistory: PoseHistory

        /** Builds a fresh tuning follower (full Pinpoint bulk read). */
        fun rebuildFollower(zeroPodOffsets: Boolean) {
            follower = Constants.createFollower(hardware, forTuning = true, zeroPodOffsets = zeroPodOffsets)
            follower.setStartingPose(Pose())
            poseHistory = follower.poseHistory
        }

        /** Copies the Panels-edited Constants into the running follower. Pedro re-reads them on update(). */
        fun applyLiveConstants() = Constants.applyTo(follower.constants)

        /** Saves [value] to tuning.json under [key], applies it to Constants, and reports the result on telemetry. */
        fun save(key: String, value: Double): String =
            if (Tunables.save(key, value)) "Saved $key = $value" else "SAVE FAILED for $key (tuning.json unreadable?)"

        fun drawCurrent() {
            Drawing.drawRobot(follower.pose)
            Drawing.sendPacket()
        }

        fun drawCurrentAndHistory() {
            Drawing.drawPoseHistory(poseHistory)
            drawCurrent()
        }

        /** Full stop: zero power in brake mode. */
        fun stopRobot() {
            follower.startTeleopDrive(true)
            follower.setTeleOpDrive(0.0, 0.0, 0.0, true)
        }
    }
}

private val follower: Follower get() = Tuning.follower
private val telemetryM: TelemetryManager get() = Tuning.telemetryM
private val CENTER = Pose(72.0, 72.0)

/**
 * Basic robot-centric drive on gamepad 1 that prints the pose. Push forward and x must rise. Push
 * left and y must rise. Spin 10 times in place and the position must stay put.
 */
class LocalizationTest : OpMode() {
    private var debugString = false

    override fun init() {
        follower.setStartingPose(CENTER)
    }

    override fun init_loop() {
        if (gamepad1.aWasPressed()) debugString = !debugString
        telemetryM.debug("Drive with gamepad 1. Pose is printed and drawn in Panels.")
        telemetryM.debug("Drivetrain debug string ${if (debugString) "on" else "off"} (A toggles)")
        telemetryM.update(telemetry)
        follower.update()
        Tuning.drawCurrent()
    }

    override fun start() {
        follower.startTeleopDrive()
        follower.update()
    }

    override fun loop() {
        if (gamepad1.aWasPressed()) debugString = !debugString
        follower.setTeleOpDrive(-gamepad1.left_stick_y.toDouble(), -gamepad1.left_stick_x.toDouble(), -gamepad1.right_stick_x.toDouble(), true)
        follower.update()
        val pose = follower.pose
        telemetryM.debug("x: ${pose.x}")
        telemetryM.debug("y: ${pose.y}")
        telemetryM.debug("heading: ${pose.heading}")
        telemetryM.debug("total heading: ${follower.totalHeading}")
        if (debugString) telemetryM.debug("Drivetrain:\n${follower.drivetrain.debugString()}")
        telemetryM.update(telemetry)
        Tuning.drawCurrentAndHistory()
    }
}

/**
 * Turn the robot 180 degrees by hand about its center. Prints both pod offsets in inches. The
 * localizer runs with both offsets at 0, as the method requires. Press A to save.
 */
class OffsetsTuner : OpMode() {
    private var status = ""

    override fun init() {
        Tuning.rebuildFollower(zeroPodOffsets = true)
        follower.setStartingPose(CENTER)
        follower.update()
        Tuning.drawCurrent()
    }

    override fun init_loop() {
        telemetryM.debug("Offsets are forced to 0 for this run.")
        telemetryM.debug("After start, turn the robot 180 degrees in place, then press A to save.")
        telemetryM.update(telemetry)
        Tuning.drawCurrent()
    }

    override fun loop() {
        follower.update()
        val strafeX = (72.0 - follower.pose.x) / 2.0
        val forwardY = (72.0 - follower.pose.y) / 2.0
        if (gamepad1.aWasPressed()) {
            status = Tuning.save("pedro.strafePodX", strafeX) + "\n" + Tuning.save("pedro.forwardPodY", forwardY)
        }
        telemetryM.debug("Total angle (rad): ${follower.totalHeading} (target ${PI})")
        telemetryM.debug("strafePodX: $strafeX")
        telemetryM.debug("forwardPodY: $forwardY")
        telemetryM.debug("CAD says strafePodX -5.69, forwardPodY +2.52")
        telemetryM.debug(status)
        telemetryM.update(telemetry)
        Tuning.drawCurrentAndHistory()
    }
}

/**
 * Multiplier check. Not needed for Pinpoint, because the Pinpoint scales ticks itself
 * (PinpointLocalizer.java:167). Push the robot [PedroTuningConfig.pushDistance] forward on a tape
 * measure. "Distance moved" should match. If it does not, fix customEncoderResolutionTicksPerMm.
 */
class ForwardTuner : OpMode() {
    override fun init() {
        follower.setStartingPose(CENTER)
        follower.update()
        Tuning.drawCurrent()
    }

    override fun init_loop() {
        telemetryM.debug("Push the robot forward ${PedroTuningConfig.pushDistance} in.")
        telemetryM.update(telemetry)
        Tuning.drawCurrent()
    }

    override fun loop() {
        follower.update()
        val moved = follower.pose.x - CENTER.x
        val multiplier = follower.poseTracker.localizer.forwardMultiplier
        telemetryM.debug("Distance moved: $moved")
        telemetryM.debug("Multiplier: ${PedroTuningConfig.pushDistance / (moved / multiplier)}")
        telemetryM.update(telemetry)
        Tuning.drawCurrentAndHistory()
    }
}

/** Same as [ForwardTuner], pushing to the RIGHT. Pedro y decreases to the right. */
class LateralTuner : OpMode() {
    override fun init() {
        follower.setStartingPose(CENTER)
        follower.update()
        Tuning.drawCurrent()
    }

    override fun init_loop() {
        telemetryM.debug("Push the robot right ${PedroTuningConfig.pushDistance} in.")
        telemetryM.update(telemetry)
        Tuning.drawCurrent()
    }

    override fun loop() {
        follower.update()
        val moved = follower.pose.y - CENTER.y
        val multiplier = follower.poseTracker.localizer.lateralMultiplier
        telemetryM.debug("Distance moved: $moved")
        telemetryM.debug("Multiplier: ${PedroTuningConfig.pushDistance / (moved / multiplier)}")
        telemetryM.update(telemetry)
        Tuning.drawCurrentAndHistory()
    }
}

/** Turn the robot [PedroTuningConfig.turnAngle] by hand. For Pinpoint this is only an IMU sanity check. */
class TurnTuner : OpMode() {
    override fun init() {
        follower.setStartingPose(CENTER)
        follower.update()
        Tuning.drawCurrent()
    }

    override fun init_loop() {
        telemetryM.debug("Turn the robot ${PedroTuningConfig.turnAngle} rad.")
        telemetryM.update(telemetry)
        Tuning.drawCurrent()
    }

    override fun loop() {
        follower.update()
        val multiplier = follower.poseTracker.localizer.turningMultiplier
        telemetryM.debug("Total angle: ${follower.totalHeading}")
        telemetryM.debug("Multiplier: ${PedroTuningConfig.turnAngle / (follower.totalHeading / multiplier)}")
        telemetryM.update(telemetry)
        Tuning.drawCurrentAndHistory()
    }
}

/**
 * Drives at full power for [PedroTuningConfig.velocityDistance], then averages the last few speeds.
 * Under predictive braking the result is used only by [Constants.useMeasuredWheelVector] and PIDF
 * mode. It still tells you the robot's real top speed.
 */
abstract class VelocityTuner(private val lateral: Boolean) : OpMode() {
    private lateinit var samples: DoubleArray
    private var next = 0
    private var finished = false
    private var status = ""
    private val label get() = if (lateral) "Lateral" else "Forward"

    override fun init() {
        follower.setStartingPose(CENTER)
    }

    override fun init_loop() {
        telemetryM.debug("Robot runs ${if (lateral) "LEFT" else "forward"} at full power for ${PedroTuningConfig.velocityDistance} in, then cuts power.")
        telemetryM.debug("Leave extra room for coasting. B stops.")
        telemetryM.update(telemetry)
        follower.update()
        Tuning.drawCurrent()
    }

    override fun start() {
        samples = DoubleArray(PedroTuningConfig.velocitySamples.coerceAtLeast(1))
        follower.startTeleopDrive(true)
        follower.update()
    }

    override fun loop() {
        if (gamepad1.bWasPressed()) {
            Tuning.stopRobot()
            requestOpModeStop()
        }
        follower.update()
        Tuning.drawCurrentAndHistory()

        if (!finished) {
            val travelled = if (lateral) follower.pose.y - CENTER.y else follower.pose.x - CENTER.x
            if (abs(travelled) > PedroTuningConfig.velocityDistance) {
                finished = true
                Tuning.stopRobot()
            } else {
                if (lateral) follower.setTeleOpDrive(0.0, 1.0, 0.0, true) else follower.setTeleOpDrive(1.0, 0.0, 0.0, true)
                val v = follower.poseTracker.localizer.velocity
                samples[next] = abs(if (lateral) v.y else v.x)
                next = (next + 1) % samples.size
            }
            return
        }

        Tuning.stopRobot()
        val average = samples.average()
        if (gamepad1.aWasPressed()) status = Tuning.save(if (lateral) "pedro.yVelocity" else "pedro.xVelocity", average)
        telemetryM.debug("$label velocity: $average in/s")
        telemetryM.debug("A saves it. Run 3 times on a full battery and keep the typical value.")
        telemetryM.debug(status)
        telemetryM.update(telemetry)
    }
}

class ForwardVelocityTuner : VelocityTuner(lateral = false)
class LateralVelocityTuner : VelocityTuner(lateral = true)

/**
 * Drives until [PedroTuningConfig.zeroPowerTriggerVelocity], cuts power (float), and averages the
 * deceleration while the robot coasts. PIDF mode only.
 */
abstract class ZeroPowerAccelerationTuner(private val lateral: Boolean) : OpMode() {
    private var sum = 0.0
    private var count = 0
    private var previousVelocity = 0.0
    private var previousTimeNs = 0L
    private var stopping = false
    private var finished = false
    private var status = ""

    override fun init() {
        follower.setStartingPose(CENTER)
    }

    override fun init_loop() {
        telemetryM.debug("Robot runs ${if (lateral) "left" else "forward"} to ${PedroTuningConfig.zeroPowerTriggerVelocity} in/s, then coasts to a stop.")
        telemetryM.debug("Only used when usePredictiveBraking = false. B stops.")
        telemetryM.update(telemetry)
        follower.update()
        Tuning.drawCurrent()
    }

    override fun start() {
        follower.startTeleopDrive(false)
        follower.update()
        if (lateral) follower.setTeleOpDrive(0.0, 1.0, 0.0, true) else follower.setTeleOpDrive(1.0, 0.0, 0.0, true)
    }

    override fun loop() {
        if (gamepad1.bWasPressed()) {
            Tuning.stopRobot()
            requestOpModeStop()
        }
        follower.update()
        Tuning.drawCurrentAndHistory()

        val axis = Vector(1.0, follower.pose.heading - if (lateral) PI / 2 else 0.0)
        val speed = abs(follower.velocity.dot(axis))
        if (!finished) {
            if (!stopping) {
                if (speed > PedroTuningConfig.zeroPowerTriggerVelocity) {
                    previousVelocity = speed
                    previousTimeNs = System.nanoTime()
                    stopping = true
                    follower.setTeleOpDrive(0.0, 0.0, 0.0, true)
                }
            } else {
                val now = System.nanoTime()
                sum += (speed - previousVelocity) / ((now - previousTimeNs) / 1e9)
                count++
                previousVelocity = speed
                previousTimeNs = now
                if (speed < PedroTuningConfig.zeroPowerEndVelocity) finished = true
            }
            return
        }

        val average = if (count == 0) 0.0 else sum / count
        val key = if (lateral) "pedro.lateralZeroPowerAcceleration" else "pedro.forwardZeroPowerAcceleration"
        if (gamepad1.aWasPressed()) status = Tuning.save(key, average)
        telemetryM.debug("${if (lateral) "Lateral" else "Forward"} zero power acceleration: $average in/s^2")
        telemetryM.debug("A saves it.")
        telemetryM.debug(status)
        telemetryM.update(telemetry)
    }
}

class ForwardZeroPowerAccelerationTuner : ZeroPowerAccelerationTuner(lateral = false)
class LateralZeroPowerAccelerationTuner : ZeroPowerAccelerationTuner(lateral = true)

/**
 * Drives forward and back at falling powers for 1 s each, brakes at -0.2 power, and records
 * velocity against stopping distance. It fits d = kQuadratic * v^2 + kLinear * v. Needs 4 to 5 ft
 * of clear space. Heading drift and the nose lifting are normal. Press A at the end to save
 * kLinear and kQuadratic.
 */
class PredictiveBrakingTuner : OpMode() {
    private enum class State { START_MOVE, WAIT_DRIVE_TIME, APPLY_BRAKE, WAIT_BRAKE_TIME, RECORD, DONE }

    private var state = State.START_MOVE
    private val timer = ElapsedTime()
    private var iteration = 0
    private lateinit var startPosition: Vector
    private var measuredVelocity = 0.0
    private val samples = ArrayList<DoubleArray>()
    private var fit: DoubleArray? = null
    private var status = ""

    override fun init() {}

    override fun init_loop() {
        telemetryM.debug("Robot drives forward and back, slowing each time. Leave 4-5 ft. B stops.")
        telemetryM.update(telemetry)
        follower.update()
        Tuning.drawCurrent()
    }

    override fun start() {
        timer.reset()
        follower.update()
        follower.startTeleOpDrive(true)
    }

    override fun loop() {
        follower.update()
        if (gamepad1.b) {
            Tuning.stopRobot()
            requestOpModeStop()
            return
        }
        val direction = if (iteration % 2 == 0) 1.0 else -1.0

        when (state) {
            State.START_MOVE -> {
                if (iteration >= TEST_POWERS.size) {
                    state = State.DONE
                } else {
                    follower.setMaxPower(TEST_POWERS[iteration])
                    follower.setTeleOpDrive(direction, 0.0, 0.0, true)
                    timer.reset()
                    state = State.WAIT_DRIVE_TIME
                }
            }
            State.WAIT_DRIVE_TIME -> if (timer.milliseconds() >= DRIVE_TIME_MS) {
                measuredVelocity = follower.velocity.magnitude
                startPosition = follower.pose.asVector
                state = State.APPLY_BRAKE
            }
            State.APPLY_BRAKE -> {
                follower.setTeleOpDrive(BRAKING_POWER * direction, 0.0, 0.0, true)
                timer.reset()
                state = State.WAIT_BRAKE_TIME
            }
            State.WAIT_BRAKE_TIME -> if (follower.velocity.dot(Vector(direction, follower.heading)) <= 0) {
                state = State.RECORD
            }
            State.RECORD -> {
                val distance = follower.pose.asVector.minus(startPosition).magnitude
                samples.add(doubleArrayOf(measuredVelocity, distance))
                iteration++
                state = State.START_MOVE
            }
            State.DONE -> {
                Tuning.stopRobot()
                follower.setMaxPower(1.0)
                val coefficients = fit ?: MathFunctions.quadraticFit(samples).also { fit = it } // {linear, quadratic}
                if (gamepad1.aWasPressed()) {
                    status = Tuning.save("pedro.brakingKLinear", coefficients[0]) + "\n" +
                        Tuning.save("pedro.brakingKQuadratic", coefficients[1])
                }
                telemetryM.debug("Done. kLinear = ${coefficients[0]}, kQuadratic = ${coefficients[1]}")
                telemetryM.debug("A saves both. Then tune brakingKP with Tests > Line.")
                telemetryM.debug(status)
            }
        }
        for (i in samples.indices) telemetryM.debug("Test $i: v=%.2f d=%.2f".format(samples[i][0], samples[i][1]))
        telemetryM.update(telemetry)
    }

    override fun stop() {
        follower.setMaxPower(1.0)
    }

    private companion object {
        val TEST_POWERS = doubleArrayOf(1.0, 1.0, 1.0, 0.9, 0.9, 0.8, 0.7, 0.6, 0.5, 0.4, 0.3, 0.2)
        const val BRAKING_POWER = -0.2
        const val DRIVE_TIME_MS = 1000.0
    }
}

/**
 * Base for out-and-back tuners. Follows [forwards], then [backwards], forever, and pushes Panels
 * edits of Constants into the follower every loop.
 */
abstract class OutAndBack : OpMode() {
    private var goingForward = true
    private lateinit var forwards: PathChain
    private lateinit var backwards: PathChain

    abstract val intro: String

    /** Enables the follower's vectors for this tuner. */
    open fun activate() = follower.activateAllPIDFs()

    open fun buildForwards(): PathChain = line(CENTER, Pose(CENTER.x + PedroTuningConfig.lineDistance, CENTER.y))
    open fun buildBackwards(): PathChain = line(Pose(CENTER.x + PedroTuningConfig.lineDistance, CENTER.y), CENTER)

    /** Extra telemetry for this tuner. */
    open fun report() {}

    /** Constants keys that A saves to tuning.json, with their current values. */
    open fun saveKeys(): Map<String, Double> = emptyMap()

    private var status = ""

    protected open fun line(from: Pose, to: Pose): PathChain =
        follower.pathBuilder().addPath(BezierLine(from, to)).setConstantHeadingInterpolation(0.0).build()

    override fun init() {
        follower.setStartingPose(CENTER)
    }

    override fun init_loop() {
        telemetryM.debug(intro)
        telemetryM.update(telemetry)
        follower.update()
        Tuning.drawCurrent()
    }

    override fun start() {
        follower.deactivateAllPIDFs()
        activate()
        forwards = buildForwards()
        backwards = buildBackwards()
        follower.followPath(forwards)
    }

    override fun loop() {
        Tuning.applyLiveConstants()
        follower.update()
        Tuning.drawCurrentAndHistory()
        if (!follower.isBusy) {
            goingForward = !goingForward
            follower.followPath(if (goingForward) forwards else backwards)
        }
        if (gamepad1.aWasPressed()) status = saveKeys().entries.joinToString("\n") { Tuning.save(it.key, it.value) }
        telemetryM.debug("Going forward: $goingForward. A saves: ${saveKeys().keys.joinToString()}")
        telemetryM.debug(status)
        report()
        telemetryM.update(telemetry)
    }
}

/** Translational vector only. Push the robot sideways and watch it return. PIDF mode tunes translational PIDF; predictive mode tunes brakingKP. */
class TranslationalTuner : OutAndBack() {
    override val intro = "Translational correction only. Push the robot sideways; edit translational* (PIDF) or brakingKP (predictive) in Panels."
    override fun activate() = follower.activateTranslational()
    override fun saveKeys() = mapOf(
        "pedro.brakingKP" to Constants.brakingKP,
        "pedro.translationalP" to Constants.translationalP,
        "pedro.translationalI" to Constants.translationalI,
        "pedro.translationalD" to Constants.translationalD,
        "pedro.translationalF" to Constants.translationalF,
    )
    override fun report() {
        val error = follower.errorCalculator.translationalError
        telemetryM.addData("Zero Line", 0.0)
        telemetryM.addData("Error X", error.xComponent)
        telemetryM.addData("Error Y", error.yComponent)
    }
}

/** Heading vector only. Twist the robot and watch it return. Edit heading* in Panels. */
class HeadingTuner : OutAndBack() {
    override val intro = "Heading correction only. Twist the robot; edit headingP/D/F in Panels. Return fast, no oscillation."
    override fun activate() = follower.activateHeading()
    override fun saveKeys() = mapOf(
        "pedro.headingP" to Constants.headingP,
        "pedro.headingI" to Constants.headingI,
        "pedro.headingD" to Constants.headingD,
        "pedro.headingF" to Constants.headingF,
        "pedro.secondaryHeadingP" to Constants.secondaryHeadingP,
        "pedro.secondaryHeadingI" to Constants.secondaryHeadingI,
        "pedro.secondaryHeadingD" to Constants.secondaryHeadingD,
        "pedro.secondaryHeadingF" to Constants.secondaryHeadingF,
        "pedro.headingPIDFSwitch" to Constants.headingPIDFSwitch,
    )
    override fun report() {
        telemetryM.addData("Zero Line", 0.0)
        telemetryM.addData("Error", follower.errorCalculator.headingError)
    }
}

/** Drive vector only, PIDF mode. Uses whole-chain (global) deceleration as the Quickstart does. */
class DriveTuner : OutAndBack() {
    override val intro = "Drive PIDF only (PIDF mode). Under predictive braking use Tests > Line instead."
    override fun activate() = follower.activateDrive()
    override fun saveKeys() = mapOf(
        "pedro.driveP" to Constants.driveP,
        "pedro.driveI" to Constants.driveI,
        "pedro.driveD" to Constants.driveD,
        "pedro.driveT" to Constants.driveT,
        "pedro.driveF" to Constants.driveF,
    )
    override fun line(from: Pose, to: Pose): PathChain =
        follower.pathBuilder().setGlobalDeceleration().addPath(BezierLine(from, to)).setConstantHeadingInterpolation(0.0).build()
    override fun report() {
        telemetryM.addData("Zero Line", 0.0)
        telemetryM.addData("Error", follower.errorCalculator.driveErrors[1])
    }
}

/** Full follower on a straight line. The main test for brakingKP: raise it until the stop jitters. */
class Line : OutAndBack() {
    override val intro = "Full follower, ${PedroTuningConfig.lineDistance} in out and back. Tune brakingKP here."
    override fun saveKeys() = mapOf(
        "pedro.brakingKP" to Constants.brakingKP,
        "pedro.holdPointTranslationalScaling" to Constants.holdPointTranslationalScaling,
        "pedro.holdPointHeadingScaling" to Constants.holdPointHeadingScaling,
    )
    override fun report() {
        telemetryM.addData("Speed", follower.velocity.magnitude)
        telemetryM.addData("Cross-track error", follower.errorCalculator.translationalError.magnitude)
    }
}

/** Curve forward and left, then back. Inside-of-curve correction means scaling is too high. Outside means too low. PIDF mode only. */
class CentripetalTuner : OutAndBack() {
    override val intro = "Curve ${PedroTuningConfig.centripetalDistance} in forward and left, then back. centripetalScaling is 0 under predictive braking."
    override fun saveKeys() = mapOf("pedro.centripetalScaling" to Constants.centripetalScaling)
    override fun buildForwards(): PathChain {
        val d = PedroTuningConfig.centripetalDistance
        return follower.pathBuilder()
            .addPath(BezierCurve(CENTER, Pose(CENTER.x + abs(d), CENTER.y), Pose(CENTER.x + abs(d), CENTER.y + d)))
            .setTangentHeadingInterpolation()
            .build()
    }
    override fun buildBackwards(): PathChain {
        val d = PedroTuningConfig.centripetalDistance
        return follower.pathBuilder()
            .addPath(BezierCurve(Pose(CENTER.x + abs(d), CENTER.y + d), Pose(CENTER.x + abs(d), CENTER.y), CENTER))
            .setTangentHeadingInterpolation()
            .setReversed()
            .build()
    }
}

/** Three-segment chain from the bottom-middle point. Checks chained handoff and heading interpolation. */
class Triangle : OpMode() {
    private val start = Pose(72.0, 72.0, 0.0)
    private val middle = Pose(96.0, 48.0, Math.toRadians(90.0))
    private val end = Pose(96.0, 96.0, Math.toRadians(45.0))
    private lateinit var triangle: PathChain

    override fun init() {
        follower.setStartingPose(start)
    }

    override fun init_loop() {
        telemetryM.debug("Drives a triangle from the bottom-middle point. Clear space left, front and right.")
        telemetryM.update(telemetry)
        follower.update()
        Tuning.drawCurrent()
    }

    override fun start() {
        follower.setStartingPose(start)
        triangle = follower.pathBuilder()
            .addPath(BezierLine(start, middle)).setLinearHeadingInterpolation(start.heading, middle.heading)
            .addPath(BezierLine(middle, end)).setLinearHeadingInterpolation(middle.heading, end.heading)
            .addPath(BezierLine(end, start)).setLinearHeadingInterpolation(end.heading, start.heading)
            .build()
        follower.followPath(triangle)
    }

    override fun loop() {
        Tuning.applyLiveConstants()
        follower.update()
        Tuning.drawCurrentAndHistory()
        if (follower.atParametricEnd()) follower.followPath(triangle, true)
    }
}

/** Four curves approximating a circle, always facing the center. Some heading lag is expected. */
class Circle : OpMode() {
    private lateinit var circle: PathChain

    override fun init() {
        follower.setStartingPose(CENTER)
    }

    override fun init_loop() {
        telemetryM.debug("Drives a circle of radius ${PedroTuningConfig.circleRadius} facing its center. Clear space left, front and back.")
        telemetryM.update(telemetry)
        follower.update()
        Tuning.drawCurrent()
    }

    override fun start() {
        val r = PedroTuningConfig.circleRadius
        val x = CENTER.x
        val y = CENTER.y
        val facing = HeadingInterpolator.facingPoint(x, y + r)
        circle = follower.pathBuilder()
            .addPath(BezierCurve(Pose(x, y), Pose(x + r, y), Pose(x + r, y + r))).setHeadingInterpolation(facing)
            .addPath(BezierCurve(Pose(x + r, y + r), Pose(x + r, y + 2 * r), Pose(x, y + 2 * r))).setHeadingInterpolation(facing)
            .addPath(BezierCurve(Pose(x, y + 2 * r), Pose(x - r, y + 2 * r), Pose(x - r, y + r))).setHeadingInterpolation(facing)
            .addPath(BezierCurve(Pose(x - r, y + r), Pose(x - r, y), Pose(x, y))).setHeadingInterpolation(facing)
            .build()
        follower.followPath(circle)
    }

    override fun loop() {
        Tuning.applyLiveConstants()
        follower.update()
        Tuning.drawCurrentAndHistory()
        if (follower.atParametricEnd()) follower.followPath(circle)
    }
}

/** Panels field drawing (robot, path, pose history), from the Quickstart. Tuning OpModes only. */
object Drawing {
    private const val ROBOT_RADIUS = 9.0
    private val field = PanelsField.field
    private val robotLook = Style("", "#3F51B5", 0.75)
    private val historyLook = Style("", "#4CAF50", 0.75)

    fun init() {
        field.setOffsets(PanelsField.presets.PEDRO_PATHING)
    }

    fun drawRobot(pose: Pose?, style: Style = robotLook) {
        if (pose == null || pose.x.isNaN() || pose.y.isNaN() || pose.heading.isNaN()) return
        field.setStyle(style)
        field.moveCursor(pose.x, pose.y)
        field.circle(ROBOT_RADIUS)
        val v = pose.headingAsUnitVector
        v.setMagnitude(v.magnitude * ROBOT_RADIUS)
        field.setStyle(style)
        field.moveCursor(pose.x + v.xComponent / 2, pose.y + v.yComponent / 2)
        field.line(pose.x + v.xComponent, pose.y + v.yComponent)
    }

    fun drawPath(path: Path, style: Style) {
        val points = path.panelsDrawingPoints
        for (i in points[0].indices) for (j in points.indices) if (points[j][i].isNaN()) points[j][i] = 0.0
        field.setStyle(style)
        field.moveCursor(points[0][0], points[0][1])
        field.line(points[1][0], points[1][1])
    }

    fun drawPath(chain: PathChain, style: Style) {
        for (i in 0 until chain.size()) drawPath(chain.getPath(i), style)
    }

    fun drawPoseHistory(history: PoseHistory, style: Style = historyLook) {
        field.setStyle(style)
        val xs = history.xPositionsArray
        val ys = history.yPositionsArray
        for (i in 0 until xs.size - 1) {
            field.moveCursor(xs[i], ys[i])
            field.line(xs[i + 1], ys[i + 1])
        }
    }

    fun sendPacket() = field.update()
}
