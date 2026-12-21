package org.firstinspires.ftc.teamcode.command.drive

import com.arcrobotics.ftclib.command.CommandBase
import com.pedropathing.geometry.Pose
import org.firstinspires.ftc.teamcode.subsystem.Drive

/**
 * Default teleop drive command. Suppliers return Pedro teleop signs (forward +, strafe left +,
 * turn CCW +), for a PS4 pad: `{ -ly }, { -lx }, { -rx }`.
 */
class TeleopDrive(
    private val drive: Drive,
    private val forward: () -> Double,
    private val strafe: () -> Double,
    private val turn: () -> Double,
    private val slow: () -> Boolean = { false },
) : CommandBase() {
    init {
        addRequirements(drive)
    }

    override fun execute() {
        drive.slowMode = slow()
        drive.drive(forward(), strafe(), turn())
    }

    override fun end(interrupted: Boolean) = drive.drive(0.0, 0.0, 0.0)
}

/** Driver heading reset: stick-forward becomes the robot's current facing. Instant, no requirement. */
class ResetHeading(private val drive: Drive) : CommandBase() {
    override fun initialize() = drive.resetHeading()

    override fun isFinished(): Boolean = true
}

/** Snap localization to [pose] (from [pose] supplier, read at run time). Instant, no requirement. */
class Relocalize(private val drive: Drive, private val pose: () -> Pose) : CommandBase() {
    override fun initialize() = drive.relocalize(pose())

    override fun isFinished(): Boolean = true
}

/**
 * Lock heading to [targetRad] (read every loop). Ends when the driver's turn stick overrides the
 * lock or localization is lost (the drive releases it in either case).
 */
class LockHeading(private val drive: Drive, private val targetRad: () -> Double) : CommandBase() {
    override fun initialize() = drive.lockHeading(targetRad())

    override fun execute() {
        if (drive.headingLocked) drive.lockHeading(targetRad())
    }

    override fun isFinished(): Boolean = !drive.headingLocked

    override fun end(interrupted: Boolean) = drive.unlockHeading()
}
