package org.firstinspires.ftc.teamcode.opmode.tune

import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.control.ShotEnvelope
import org.firstinspires.ftc.teamcode.control.ShotFit
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.OpModeBase
import org.firstinspires.ftc.teamcode.core.Robot
import org.firstinspires.ftc.teamcode.core.RobotFiles
import org.firstinspires.ftc.teamcode.field.AimSolver
import org.firstinspires.ftc.teamcode.field.AimSolution
import org.firstinspires.ftc.teamcode.field.Angles
import org.firstinspires.ftc.teamcode.field.CellRole
import org.firstinspires.ftc.teamcode.field.FieldMap
import org.firstinspires.ftc.teamcode.field.StartSpot
import org.firstinspires.ftc.teamcode.opmode.tune.auto.common.TunerKeys
import org.firstinspires.ftc.teamcode.opmode.tune.common.PadEdges
import org.firstinspires.ftc.teamcode.opmode.tune.common.TuningStore
import org.firstinspires.ftc.teamcode.subsystem.Drive
import org.firstinspires.ftc.teamcode.subsystem.Feeder
import org.firstinspires.ftc.teamcode.subsystem.FlywheelMath
import org.firstinspires.ftc.teamcode.subsystem.Shooter
import org.firstinspires.ftc.teamcode.subsystem.Turret
import java.io.File
import kotlin.math.abs
import kotlin.math.atan2

/**
 * Shot Table Tuner: measure which flywheel speeds score from which distances, fit the shot model's
 * slip efficiency (optionally its launch angle) from them, and save the fit and a measured
 * distance table.
 *
 * Distance: MANUAL (driver places the robot, square to the CELL, and dials the measured
 * horizontal distance from the turret axis to the opening center) or ODOMETRY (AimSolver distance
 * from the localized pose to the chosen up CELL; start from the LOADING-ZONE handoff or the red
 * audience-wall start). The turret stays FIXED (forward): point the robot at the CELL. In
 * ODOMETRY mode the approach angle is recorded too.
 *
 * gamepad1:
 *  - dpad up / down: rpm +/- 25 (hold L1: 100). L3: rpm = the model's window center here.
 *  - dpad right / left: MANUAL distance +/- 1 in (hold L1: 6). Triangle: MANUAL / ODOMETRY.
 *  - share: next target CELL (red/blue, start-up/start-down) for ODOMETRY.
 *  - sticks: drive slowly (ODOMETRY repositioning).
 *  - R1: flywheel on/off. Hold R2: feed (the gate waits for speed).
 *  - circle: last shot MADE. square: last shot MISSED. touchpad: undo the last mark.
 *  - R3: fit the launch angle too (on/off). options: fit now. cross: save the fit and the table.
 *
 * Every mark is appended to [RobotFiles.SHOTS] (kept across sessions; hold L1 + touchpad to
 * clear it). A save writes `shot.slipEfficiency` (and `shot.launchAngleDeg` when fitted) and the
 * six `shooter.lutD*`/`lutRpm*` slots from the makes, all through [TunerKeys].
 */
@TeleOp(name = "Shot Table Tuner", group = "Tune")
class ShotTableTuner : OpModeBase() {
    private lateinit var drive: Drive
    private lateinit var shooter: Shooter
    private lateinit var feeder: Feeder
    private lateinit var turret: Turret
    private lateinit var pad: PadEdges

    private val aimSolver = AimSolver()
    private val aim = AimSolution()
    private val shotsFile = File(RobotFiles.SHOTS)
    private val shots = ArrayList<ShotFit.Shot>()

    private var odometry = false
    private var targetIndex = 0
    private var manualDistanceIn = 50.0
    private var rpm = 3000.0
    private var spinning = false
    private var fitAngle = false
    private var fit: ShotFit.Result? = null
    private var flash = ""

    override val telemetryIntervalMs: Long = 100L

    override fun onInit() {
        pad = PadEdges(gamepad1)
        drive = Drive.createForTeleop(hardwareMap, FieldMap.start(Alliance.RED, StartSpot.AUDIENCE_WALL), HANDOFF_MAX_AGE_MS)
        Robot.follower = drive.follower
        shooter = Shooter(hardwareMap)
        feeder = Feeder(hardwareMap, shooter)
        turret = Turret(hardwareMap)
        Robot.register(drive, shooter, feeder, turret)
        ShotEnvelope.model.prepare()
        shots += try {
            if (shotsFile.exists()) ShotFit.parse(shotsFile.readText()) else emptyList()
        } catch (e: Exception) {
            emptyList()
        }
        val suggested = ShotEnvelope.model.flywheelRpm(manualDistanceIn)
        if (suggested.isFinite()) rpm = Math.round(suggested / 25.0) * 25.0
        flash = "${shots.size} saved shots loaded"
    }

    override fun onStart() {
        drive.startTeleop()
    }

    override fun cycle() {
        pad.update()
        val coarse = pad.leftBumper.held

        if (pad.triangle.pressed) odometry = !odometry
        if (pad.share.pressed) targetIndex = (targetIndex + 1) % TARGETS.size
        if (pad.dpadRight.pressed) manualDistanceIn += if (coarse) 6.0 else 1.0
        if (pad.dpadLeft.pressed) manualDistanceIn = (manualDistanceIn - if (coarse) 6.0 else 1.0).coerceAtLeast(1.0)
        if (pad.dpadUp.pressed) rpm += if (coarse) 100.0 else 25.0
        if (pad.dpadDown.pressed) rpm -= if (coarse) 100.0 else 25.0
        rpm = rpm.coerceIn(0.0, FlywheelMath.MAX_FLYWHEEL_RPM)

        val distance = distanceIn()
        val approach = approachDeg()
        if (pad.leftStickButton.pressed) {
            val m = ShotEnvelope.model.flywheelRpm(distance, if (approach.isFinite()) approach else 0.0)
            if (m.isFinite()) rpm = m else flash = "model: nothing scores from %.0f in".format(distance)
        }

        if (pad.rightBumper.pressed) spinning = !spinning
        if (spinning) shooter.spinTo(rpm) else shooter.stopShot()
        if (spinning && gamepad1.right_trigger > 0.3f) feeder.open() else feeder.close()

        drive.drive(-gamepad1.left_stick_y * DRIVE_SCALE, -gamepad1.left_stick_x * DRIVE_SCALE, -gamepad1.right_stick_x * DRIVE_SCALE)

        if (pad.circle.pressed) mark(true, distance, approach)
        if (pad.square.pressed) mark(false, distance, approach)
        if (pad.touchpad.pressed) {
            if (coarse) {
                shots.clear()
                fit = null
                flash = if (saveShots()) "all shots cleared" else "NOT CLEARED: could not write ${shotsFile.path}"
            } else if (shots.isNotEmpty()) {
                shots.removeAt(shots.size - 1)
                fit = null
                flash = if (saveShots()) "last mark removed" else "NOT SAVED: could not write ${shotsFile.path}"
            }
        }
        if (pad.rightStickButton.pressed) {
            fitAngle = !fitAngle
            fit = null
        }
        if (pad.options.pressed) {
            fit = ShotFit.fit(ShotEnvelope.model, shots, fitAngle)
            flash = fit?.toString() ?: "no fit: mark at least one make"
        }
        if (pad.cross.pressed) save()
    }

    private fun distanceIn(): Double {
        if (!odometry) return manualDistanceIn
        aimSolver.solve(drive.x, drive.y, drive.headingRad, target(), aim)
        return if (drive.poseValid) aim.distanceIn else Double.NaN
    }

    /** Approach angle from the pose (ODOMETRY), 0 when MANUAL (the driver squares up). */
    private fun approachDeg(): Double {
        if (!odometry) return 0.0
        val cell = target()
        val nx = cell.normal.x
        val ny = cell.normal.y
        val toX = drive.x - cell.center.x
        val toY = drive.y - cell.center.y
        val a = Math.toDegrees(atan2(nx * toY - ny * toX, nx * toX + ny * toY))
        return abs(a)
    }

    private fun target() = FieldMap.cellOpening(TARGETS[targetIndex].first, TARGETS[targetIndex].second)

    private fun mark(made: Boolean, distance: Double, approach: Double) {
        if (!distance.isFinite() || !(rpm > 0.0)) {
            flash = "not marked: no distance (pose invalid?) or rpm 0"
            return
        }
        shots += ShotFit.Shot(distance, rpm, made, if (approach.isFinite()) approach else 0.0)
        fit = null
        flash = (if (made) "MADE" else "MISS") + " %.0f in @ %.0f rpm".format(distance, rpm) +
            if (saveShots()) "" else " (NOT SAVED to ${shotsFile.path})"
    }

    private fun saveShots(): Boolean =
        RobotFiles.writeAtomically(shotsFile, "# distanceIn,rpm,made,approachDeg\n" + shots.joinToString("") { ShotFit.format(it) + "\n" })

    private fun save() {
        val f = fit
        if (f == null) {
            flash = "press options to fit first"
            return
        }
        val values = LinkedHashMap<String, Any>()
        values[TunerKeys.SHOT_SLIP_EFFICIENCY] = f.slipEfficiency
        if (fitAngle) values[TunerKeys.SHOT_LAUNCH_ANGLE_DEG] = f.launchAngleDeg
        val table = ShotFit.tableFromMakes(shots, TunerKeys.SHOOTER_LUT_DISTANCE.size)
        for (i in TunerKeys.SHOOTER_LUT_DISTANCE.indices) {
            val point = table.getOrNull(i)
            values[TunerKeys.SHOOTER_LUT_DISTANCE[i]] = point?.first ?: 0.0
            values[TunerKeys.SHOOTER_LUT_RPM[i]] = point?.second ?: 0.0
        }
        val result = TuningStore.putAll(values)
        if (result.ok) shooter.reloadShotTable()
        flash = if (result.ok) "saved slip %.3f%s, %d table points".format(
            f.slipEfficiency, if (fitAngle) ", launch %.1f deg".format(f.launchAngleDeg) else "", table.size,
        ) else result.message
    }

    override fun telemetry(telemetry: Telemetry) {
        val m = ShotEnvelope.model
        val distance = distanceIn()
        val approach = approachDeg()
        val a = if (approach.isFinite()) approach else 0.0
        telemetry.addLine("Shot Table Tuner   $flash")
        val (alliance, role) = TARGETS[targetIndex]
        telemetry.addData(
            "distance", "%.1f in (%s%s)", distance,
            if (odometry) "ODOMETRY, $alliance $role, %.0f deg off-axis".format(a) else "MANUAL",
            if (odometry && !drive.poseValid) ", POSE INVALID" else "",
        )
        if (odometry) {
            val bearing = Math.toDegrees(atan2(target().center.y - drive.y, target().center.x - drive.x))
            telemetry.addData("point robot", "turn %.0f deg", Angles.wrap180(bearing - Math.toDegrees(drive.headingRad)))
        }
        telemetry.addData(
            "rpm", "set %.0f  measured %.0f  %s", rpm, shooter.measuredRpm,
            if (!spinning) "off" else if (shooter.isReady) "READY" else "spinning",
        )
        telemetry.addData(
            "model", "window %.0f-%.0f, center %.0f (slip %.3f, launch %.1f)",
            m.windowLowRpm(distance, a), m.windowHighRpm(distance, a), m.flywheelRpm(distance, a), m.slipEfficiency, m.launchAngleDeg,
        )
        telemetry.addData("shots", "%d marked, %d made", shots.size, shots.count { it.made })
        telemetry.addData("fit", "%s%s", fit?.toString() ?: "none (options)", if (fitAngle) ", angle too" else ", slip only")
        telemetry.addLine("R1 spin  R2 feed  O made  [] miss  pad undo  options fit  X save")
    }

    private companion object {
        const val DRIVE_SCALE = 0.35
        const val HANDOFF_MAX_AGE_MS = 10L * 60L * 1000L
        val TARGETS = listOf(
            Alliance.RED to CellRole.START_UP, Alliance.RED to CellRole.START_DOWN,
            Alliance.BLUE to CellRole.START_UP, Alliance.BLUE to CellRole.START_DOWN,
        )
    }
}
