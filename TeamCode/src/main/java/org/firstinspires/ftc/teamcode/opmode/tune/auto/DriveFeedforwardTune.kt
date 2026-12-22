package org.firstinspires.ftc.teamcode.opmode.tune.auto

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.DcMotor.RunMode
import com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.AutoTuneOpMode
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.ConfigForm
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.Identification
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.PingPongTraverse
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.PowerVelocity
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.SettleDetector
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.TunerKeys
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.sweepLevels
import org.firstinspires.ftc.teamcode.opmode.tune.common.TelemetryMenu
import kotlin.math.abs

/**
 * Supplementary open-loop drive characterization for a mecanum base, robot-centric. Pedro
 * Pathing's own tuners (Forward/Lateral Velocity, Zero Power Acceleration, the PIDF tuners) are
 * the source of truth for path following; run those for Pedro's constants. This gives quick
 * feedforward numbers and a strafe multiplier for teleop and for sanity checks.
 *
 * For each axis (forward, then strafe right) and each power level, the robot drives one traverse
 * out and one back (ping-pong, so it stays in place), and the settled speed is recorded.
 * Two-direction fits give `kS`, `kV` (forward) and strafe `kS`, `kV`, shown only: Pedro's own
 * constants drive the paths and no code reads these. Saved, only when a Pinpoint measured the
 * speed: `drive.strafeMultiplier = strafe kV / forward kV`, which teleop applies to the strafe
 * command to match forward speed.
 *
 * Speed source: a Pinpoint, if picked, measures real robot speed in inches per second
 * (`velocityInches = true`), including mecanum roller slip on strafes. Without one, wheel encoder
 * ticks per second are used, which cannot see slip, so the strafe multiplier then reflects only
 * friction; prefer the Pinpoint.
 *
 * Safety: hold-to-run (all four motors zero on release), traverse and hard distance caps in wheel
 * ticks, per-motor overcurrent, overspeed, per-traverse timeout. Needs about 2 m of clear floor in
 * front of and to the right of the start position.
 */
@TeleOp(name = "Drive Feedforward Tune", group = "Tune")
class DriveFeedforwardTune : AutoTuneOpMode("Drive Feedforward Tune") {
    /** Wheel power signs for a + command on each mecanum diagonal pair. */
    private enum class Axis(val label: String, val leftFrontRightBack: Double, val rightFrontLeftBack: Double) {
        FORWARD("forward", 1.0, 1.0),
        STRAFE("strafe right", 1.0, -1.0),
    }

    /** Init-time settings, created in [buildForm] in display order. */
    private inner class Settings {
        val leftFront = form.device("Left front", hardwareMap, DcMotorEx::class.java)
        val rightFront = form.device("Right front", hardwareMap, DcMotorEx::class.java)
        val leftBack = form.device("Left back", hardwareMap, DcMotorEx::class.java)
        val rightBack = form.device("Right back", hardwareMap, DcMotorEx::class.java)
        val reverseLeftFront = form.toggle("Reverse left front", true)
        val reverseRightFront = form.toggle("Reverse right front", false)
        val reverseLeftBack = form.toggle("Reverse left back", true)
        val reverseRightBack = form.toggle("Reverse right back", false)
        val pinpoint = form.device("Pinpoint (speed)", hardwareMap, GoBildaPinpointDriver::class.java, optional = true)
        val sweepMin = form.number("Sweep min power", 0.15, 0.05, 0.05, 0.9)
        val sweepMax = form.number("Sweep max power", 0.6, 0.05, 0.1, 1.0)
        val sweepSteps = form.number("Sweep steps", 4.0, 1.0, 2.0, 8.0, "%.0f")
        val traverseTicks = form.number("Traverse (wheel ticks)", 1500.0, 100.0, 300.0, 10000.0, "%.0f")
        val abortCurrent = form.number("Abort current A (per motor)", 15.0, 1.0, 5.0, 30.0, "%.0f")
    }

    override val setupHints = listOf(
        "Robot WILL drive. Clear ~2 m ahead and to the right.",
        "Run Motor Direction Wizard first: + power must drive every wheel forward.",
        "Pedro's own tuners set the path-following constants; this is supplementary.",
    )

    private lateinit var settings: Settings
    private lateinit var motors: List<DcMotorEx>
    private var pinpoint: GoBildaPinpointDriver? = null

    private var axis = Axis.FORWARD
    private var powers: List<Double> = emptyList()
    private var levelIndex = 0
    private var direction = 1.0
    private var traverses = 0
    private val traverse = PingPongTraverse(0.0)
    private var needOrigin = true
    private var traverseStart = 0.0
    private var recorded = false
    private var stopping = false
    private var stopStart = 0.0
    private val settle = SettleDetector(0.0, SETTLE_DWELL_SEC, SETTLE_MIN_CLIMB_SEC, SETTLE_FILTER_SEC)
    private val samples = mapOf(Axis.FORWARD to ArrayList<PowerVelocity>(), Axis.STRAFE to ArrayList<PowerVelocity>())

    private val wheelTicks = DoubleArray(4)
    private val wheelVelocity = DoubleArray(4)
    private var peakCurrent = 0.0
    private var forwardKV = 0.0

    override fun buildForm() {
        settings = Settings()
    }

    override fun configure(): String? {
        val rows: List<Pair<ConfigForm.Device<DcMotorEx>, ConfigForm.Toggle>> = listOf(
            settings.leftFront to settings.reverseLeftFront,
            settings.rightFront to settings.reverseRightFront,
            settings.leftBack to settings.reverseLeftBack,
            settings.rightBack to settings.reverseRightBack,
        )
        val picked = rows.map { it.first.selected?.device ?: return "pick all four drive motors." }
        if (picked.toSet().size < 4) return "each drive motor must be a different device."
        motors = picked
        for ((motor, row) in motors.zip(rows)) {
            register(motor)
            motor.direction = if (row.second.value) Direction.REVERSE else Direction.FORWARD
            motor.mode = RunMode.STOP_AND_RESET_ENCODER
            motor.mode = RunMode.RUN_WITHOUT_ENCODER
            motor.zeroPowerBehavior = ZeroPowerBehavior.BRAKE
            motor.power = 0.0
        }
        pinpoint = settings.pinpoint.selected?.device?.also { it.resetPosAndIMU() }
        val rated = motors[0].motorType.achieveableMaxTicksPerSecond
        safety.maxSpeed = if (rated > 0.0) rated * OVERSPEED_MARGIN else Double.POSITIVE_INFINITY
        safety.maxCurrentAmps = settings.abortCurrent.value
        val low = minOf(settings.sweepMin.value, settings.sweepMax.value - 0.05)
        powers = sweepLevels(low, settings.sweepMax.value, settings.sweepSteps.intValue)
        traverse.lengthTicks = settings.traverseTicks.value
        needOrigin = true
        note = "Forward sweep first, then strafe."
        return null
    }

    override fun sense() {
        for (i in motors.indices) {
            wheelTicks[i] = motors[i].currentPosition.toDouble()
            wheelVelocity[i] = motors[i].velocity
        }
        peakCurrent = motors.maxOf { abs(it.getCurrent(CurrentUnit.AMPS)) }
        pinpoint?.update()
    }

    override fun safetyFault(): String? {
        if (!needOrigin && traverse.tooFar(axisTicks(), HARD_DISTANCE_FACTOR)) {
            return "traveled too far (%.0f ticks from the start of this level).".format(abs(traverse.offset(axisTicks())))
        }
        return safety.check(wheelVelocity.maxOf { abs(it) }, peakCurrent)
    }

    /** Wheel-tick displacement along the current axis: LF, RF, LB, RB order. */
    private fun axisTicks(): Double = combine(wheelTicks)

    private fun combine(wheels: DoubleArray): Double =
        (axis.leftFrontRightBack * (wheels[0] + wheels[3]) + axis.rightFrontLeftBack * (wheels[1] + wheels[2])) / 4.0

    /** Robot speed along the current axis: Pinpoint in/s if present, else wheel ticks/s. */
    private fun axisSpeed(): Double {
        val p = pinpoint ?: return combine(wheelVelocity)
        return if (axis == Axis.FORWARD) p.getVelX(DistanceUnit.INCH) else -p.getVelY(DistanceUnit.INCH)
    }

    private fun drive(command: Double) {
        motors[0].power = command * axis.leftFrontRightBack
        motors[1].power = command * axis.rightFrontLeftBack
        motors[2].power = command * axis.rightFrontLeftBack
        motors[3].power = command * axis.leftFrontRightBack
    }

    override fun onPause() {
        note = "PAUSED. Hold RIGHT BUMPER to continue."
    }

    override fun onResume() {
        note = "%s sweep.".format(axis.label)
        // Settle again, but keep the level's origin: the leg still ends where it would have.
        beginStop()
    }

    override fun step() {
        if (stopping) {
            drive(0.0)
            if (now - stopStart < STOP_SEC) return
            stopping = false
            if (needOrigin) {
                traverse.startLevel(axisTicks())
                needOrigin = false
            }
            traverseStart = now
            recorded = false
            settle.restart(now)
        }
        val power = powers[levelIndex]
        drive(direction * power)
        val speed = axisSpeed()
        val settled = settle.update(speed, now, dt, bandOverride = SETTLE_BAND_FRACTION * abs(settle.value) + MIN_BAND)
        val done = traverse.done(axisTicks())
        if (!recorded && (settled || done)) {
            samples.getValue(axis).add(PowerVelocity(direction * power, settle.value))
            recorded = true
        }
        if (done || now - traverseStart > TRAVERSE_TIMEOUT_SEC) endTraverse()
    }

    private fun beginStop() {
        stopping = true
        stopStart = now
    }

    private fun endTraverse() {
        direction = -direction
        traverses++
        if (traverses == 1) traverse.turnBack(axisTicks())
        if (traverses >= 2) {
            traverses = 0
            needOrigin = true
            levelIndex++
            if (levelIndex >= powers.size) {
                finishAxis()
                return
            }
        }
        beginStop()
    }

    private fun finishAxis() {
        val fit = Identification.fitTwoWay(samples.getValue(axis), MIN_SPEED).getOrElse {
            abort("%s fit failed: %s".format(axis.label, it.message))
            return
        }
        if (fit.kV <= 0.0) {
            abort("%s kV is not positive. Check wheel directions or the Pinpoint axis signs.".format(axis.label))
            return
        }
        if (axis == Axis.FORWARD) {
            forwardKV = fit.kV
            results.measured("forward kS", fit.kS)
            results.measured(if (pinpoint != null) "forward kV (per in/s)" else "forward kV (per tick/s)", fit.kV)
            axis = Axis.STRAFE
            levelIndex = 0
            direction = 1.0
            traverses = 0
            needOrigin = true
            pinpoint?.resetPosAndIMU()
            note = "Strafe sweep."
            beginStop()
            return
        }
        results.measured("strafe kS", fit.kS)
        results.measured(if (pinpoint != null) "strafe kV (per in/s)" else "strafe kV (per tick/s)", fit.kV)
        if (forwardKV > 0.0) {
            // Wheel encoders cannot see roller slip, so only a Pinpoint run measures the real ratio.
            if (pinpoint != null) results.put(TunerKeys.DRIVE_STRAFE_MULTIPLIER, fit.kV / forwardKV)
            else results.measured("strafe multiplier (wheel encoders, no slip)", fit.kV / forwardKV)
        }
        finish("Done. Cross saves. Run Pedro's tuners for path-following constants.")
    }

    override fun TelemetryMenu.body() {
        value("Axis", axis.label)
        value("Speed source", if (pinpoint != null) "Pinpoint (in/s)" else "wheel encoders (ticks/s)")
        value(
            "Level",
            "power %.2f (%d/%d), %s".format(
                powers[levelIndex.coerceAtMost(powers.lastIndex)], levelIndex + 1, powers.size,
                if (direction > 0.0) "out" else "back",
            ),
        )
        value("Speed (filtered)", "%.1f".format(settle.value))
        value("Ticks from level start", "%.0f / %.0f".format(abs(traverse.offset(axisTicks())), settings.traverseTicks.value))
        value("Peak motor current A", "%.1f".format(peakCurrent))
        value("Samples fwd / strafe", "${samples.getValue(Axis.FORWARD).size} / ${samples.getValue(Axis.STRAFE).size}")
    }

    companion object {
        const val OVERSPEED_MARGIN = 1.1
        const val HARD_DISTANCE_FACTOR = 1.5
        const val STOP_SEC = 0.4
        const val TRAVERSE_TIMEOUT_SEC = 5.0
        const val SETTLE_FILTER_SEC = 0.1
        const val SETTLE_DWELL_SEC = 0.3
        const val SETTLE_MIN_CLIMB_SEC = 0.4
        const val SETTLE_BAND_FRACTION = 0.03
        const val MIN_BAND = 1.0
        const val MIN_SPEED = 1.0
    }
}
