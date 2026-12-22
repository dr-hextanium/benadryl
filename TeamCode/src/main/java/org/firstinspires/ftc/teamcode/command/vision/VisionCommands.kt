package org.firstinspires.ftc.teamcode.command.vision

import com.arcrobotics.ftclib.command.Command
import com.arcrobotics.ftclib.command.CommandBase
import org.firstinspires.ftc.teamcode.control.TimeSource
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.field.FieldPose
import org.firstinspires.ftc.teamcode.subsystem.Drive
import org.firstinspires.ftc.teamcode.subsystem.PollenApproach
import org.firstinspires.ftc.teamcode.subsystem.Vision
import org.firstinspires.ftc.teamcode.subsystem.VisionMode

/**
 * Opportunistic relocalization: while scheduled, applies the Limelight botpose to the drive
 * whenever [Vision.shouldRelocalize] passes (robot slow, result fresh, every HIVE tag UP,
 * multi-tag or close, correction plausible and big enough). Silent: only the driver's L3
 * relocalize signals LOCALIZATION_RESET, so automatic corrections never rumble. Requires only
 * vision, so it runs alongside the drive's default command.
 *
 * [pathActive]: true while a path is being followed (auto passes its DriveTo PathActivity). Then
 * nothing is applied unless `vision.relocalizeDuringPath`, and only under the very-high-confidence
 * `vision.path*` limits (2+ tags, close, tiny correction).
 * [allowed]: false skips relocalization entirely (auto: while the drive holds still on a lost or
 * teleported pose, a relocalize must not quietly release that hold).
 */
class VisionRelocalize @JvmOverloads constructor(
    private val vision: Vision,
    private val drive: Drive,
    private val pathActive: () -> Boolean = { drive.follower?.isBusy == true },
    private val allowed: () -> Boolean = { true },
) : CommandBase() {
    init {
        addRequirements(vision)
    }

    override fun execute() {
        vision.setRobotHeading(drive.headingRad)
        if (allowed() && vision.shouldRelocalize(drive.pose, drive.speedInPerSec, drive.angularVelRadPerSec, pathActive())) {
            drive.relocalize(vision.relocalizePose(drive.headingRad))
            vision.markRelocalized()
        }
    }
}

/**
 * Auto Collect helper: look for the nearest POLLEN for up to [lookSec] (color pipeline), then
 * drive onto it with the command [driveTo] builds (the auto's own DriveTo, so its stuck detection
 * and timeouts apply). With no usable sighting in time, or with POLLEN vision off, it drives to
 * [fallback] instead. The whole thing ends after [timeoutSec]. The pipeline goes back to TAGS at
 * the end. The approach target stays on our own half ([alliance], G402); a target that would
 * cross is treated as no sighting.
 *
 * Not wired into the auto runner yet (auto/ is owned elsewhere): wrap the Collect pickup with
 * `ApproachPollen(vision, drive, { pose -> DriveTo(...) }, { collectPickup }, alliance, ...)`.
 */
class ApproachPollen @JvmOverloads constructor(
    private val vision: Vision,
    private val drive: Drive,
    private val driveTo: (FieldPose) -> Command,
    private val fallback: () -> FieldPose,
    private val alliance: Alliance?,
    private val lookSec: Double = 0.6,
    private val timeoutSec: Double = 4.0,
    private val standoffIn: Double = 4.0,
    private val maxRangeIn: Double = 60.0,
    private val clock: TimeSource = TimeSource.SYSTEM,
) : CommandBase() {
    private var startSec = 0.0
    private var inner: Command? = null

    /** True once the target came from vision (for telemetry); false when the fallback spot was used. */
    var usedVision: Boolean = false
        private set

    init {
        addRequirements(vision, drive)
    }

    override fun initialize() {
        startSec = clock.seconds()
        inner = null
        usedVision = false
        vision.mode = VisionMode.POLLEN
    }

    override fun execute() {
        val now = clock.seconds()
        var cmd = inner
        if (cmd == null) {
            val target = if (vision.pollenFresh() && vision.pollen.groundValid && drive.poseValid) {
                PollenApproach.target(
                    drive.x, drive.y, drive.headingRad, vision.pollen.forwardIn, vision.pollen.leftIn,
                    standoffIn, maxRangeIn, alliance,
                )
            } else {
                null
            }
            val lookDone = now - startSec >= lookSec || !vision.usable
            if (target == null && !lookDone) return
            usedVision = target != null
            cmd = driveTo(target ?: fallback())
            vision.mode = VisionMode.TAGS
            cmd.initialize()
            inner = cmd
        }
        cmd.execute()
    }

    override fun isFinished(): Boolean {
        if (clock.seconds() - startSec >= timeoutSec) return true
        return inner?.isFinished == true
    }

    override fun end(interrupted: Boolean) {
        val cmd = inner
        if (cmd != null) cmd.end(interrupted || !cmd.isFinished)
        vision.mode = VisionMode.TAGS
    }
}
