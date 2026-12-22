package org.firstinspires.ftc.teamcode.opmode.tune

import com.qualcomm.hardware.limelightvision.LLFieldMap
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.Globals
import org.firstinspires.ftc.teamcode.core.OpModeBase
import org.firstinspires.ftc.teamcode.core.Robot
import org.firstinspires.ftc.teamcode.field.FieldMap
import org.firstinspires.ftc.teamcode.field.HiveTagClassifier
import org.firstinspires.ftc.teamcode.field.LimelightFieldMap
import org.firstinspires.ftc.teamcode.field.StartSpot
import org.firstinspires.ftc.teamcode.subsystem.Drive
import org.firstinspires.ftc.teamcode.subsystem.CameraMount
import org.firstinspires.ftc.teamcode.subsystem.PollenFinder
import org.firstinspires.ftc.teamcode.subsystem.Vision
import org.firstinspires.ftc.teamcode.subsystem.VisionConfig
import org.firstinspires.ftc.teamcode.subsystem.VisionMode
import kotlin.math.hypot

/**
 * Limelight bring-up and check (docs/LIMELIGHT.md, "Verify on the robot"). Never drives.
 *
 * Shows link health, pipeline, every tag's measured height and UP/DOWN call, the MT1 botpose next
 * to odometry, and in POLLEN mode the nearest POLLEN. gamepad1: cross uploads the HIVE field map
 * to the AprilTag pipeline slot, circle toggles TAGS/POLLEN, square snaps odometry to the vision
 * pose (to compare against a tape-measured spot).
 */
@TeleOp(name = "Limelight Check", group = "Util")
class LimelightCheck : OpModeBase() {
    private lateinit var vision: Vision
    private lateinit var drive: Drive
    private val mount = CameraMount(0.0, 0.0, 0.0, 0.0)
    private var prevCross = false
    private var prevCircle = false
    private var prevSquare = false
    private var uploadNote = "cross: upload field map"

    override fun onInit() {
        val alliance = Globals.alliance ?: Alliance.RED
        drive = Drive.create(hardwareMap, FieldMap.start(alliance, StartSpot.AUDIENCE_WALL).let {
            com.pedropathing.math.Pose(it.x, it.y, it.headingRad)
        })
        Robot.follower = drive.follower
        vision = Vision(hardwareMap)
        Robot.register(drive, vision)
    }

    override fun onStart() {
        drive.startTeleop()
    }

    override fun cycle() {
        drive.drive(0.0, 0.0, 0.0)
        val cross = gamepad1.cross
        val circle = gamepad1.circle
        val square = gamepad1.square
        if (cross && !prevCross) {
            val ok = vision.uploadFieldMap(buildMap(), VisionConfig.pipeline)
            uploadNote = if (ok) "field map uploaded to slot ${VisionConfig.pipeline}" else "field map upload FAILED"
        }
        if (circle && !prevCircle) vision.mode = if (vision.mode == VisionMode.TAGS) VisionMode.POLLEN else VisionMode.TAGS
        if (square && !prevSquare && vision.hasPose) drive.relocalize(vision.botpose)
        prevCross = cross
        prevCircle = circle
        prevSquare = square
    }

    override fun telemetry(telemetry: Telemetry) {
        VisionConfig.mount(mount)
        telemetry.addLine(uploadNote)
        telemetry.addLine("Vision ${vision.health} link ${vision.link} mode ${vision.mode} usable ${vision.usable}")
        telemetry.addLine(
            "mount fwd %.2f up %.2f pitch %.1f  floor in view: %b".format(
                mount.forwardIn, mount.heightIn, mount.pitchDeg, PollenFinder.floorInView(mount),
            ),
        )
        val tol = VisionConfig.tagHeightToleranceIn
        for (i in 0 until vision.observedTagCount) {
            val z = vision.observedTagZIn[i]
            telemetry.addLine(
                "tag %d  z %.1f in (UP %.1f / DOWN %.1f)  %s  range %.0f in".format(
                    vision.observedTagIds[i], z, FieldMap.TAG_Z_UP, FieldMap.TAG_Z_DOWN,
                    HiveTagClassifier.classify(z, tol), vision.observedTagRangeIn[i],
                ),
            )
        }
        telemetry.addLine(
            "MT1 %b tags %d avg %.0f in all-up %b lat %.0f ms".format(
                vision.hasPose, vision.tagCount, vision.avgTagDistIn, vision.allTagsUp, vision.latencyMs,
            ),
        )
        telemetry.addLine(
            "vision (%.1f, %.1f, %.0f deg)  odo (%.1f, %.1f, %.0f deg)  diff %.1f in".format(
                vision.botpose.x(), vision.botpose.y(), Math.toDegrees(vision.botpose.heading()),
                drive.x, drive.y, Math.toDegrees(drive.headingRad),
                hypot(vision.botpose.x() - drive.x, vision.botpose.y() - drive.y),
            ),
        )
        if (vision.mode == VisionMode.POLLEN) {
            val p = vision.pollen
            telemetry.addLine(
                "POLLEN %b tx %.1f ty %.1f area %.2f%%  ground %b fwd %.1f left %.1f".format(
                    p.valid, p.txDeg, p.tyDeg, p.areaPct, p.groundValid, p.forwardIn, p.leftIn,
                ),
            )
        }
        telemetry.addLine("cross upload map, circle TAGS/POLLEN, square odometry := vision")
    }

    private fun buildMap(): LLFieldMap {
        val fiducials = FieldMap.tags.map { tag ->
            LLFieldMap.Fiducial(
                tag.id, LimelightFieldMap.TAG_SIZE_MM, LimelightFieldMap.FAMILY,
                LimelightFieldMap.transform(tag).toList(), true,
            )
        }
        return LLFieldMap(fiducials, LimelightFieldMap.TYPE)
    }
}
