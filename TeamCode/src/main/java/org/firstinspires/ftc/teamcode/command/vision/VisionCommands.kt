package org.firstinspires.ftc.teamcode.command.vision

import com.arcrobotics.ftclib.command.CommandBase
import org.firstinspires.ftc.teamcode.feedback.Feedback
import org.firstinspires.ftc.teamcode.feedback.FeedbackEvent
import org.firstinspires.ftc.teamcode.subsystem.Drive
import org.firstinspires.ftc.teamcode.subsystem.Vision

/**
 * Opportunistic relocalization: while scheduled, applies the Limelight botpose to the drive
 * whenever [Vision.shouldRelocalize] passes (robot slow, result fresh, correction plausible).
 * Requires only vision, so it runs alongside the drive's default command.
 */
class VisionRelocalize(private val vision: Vision, private val drive: Drive) : CommandBase() {
    init {
        addRequirements(vision)
    }

    override fun execute() {
        vision.setRobotHeading(drive.pose.heading)
        if (vision.shouldRelocalize(drive.pose, drive.speedInPerSec, drive.angularVelRadPerSec)) {
            drive.relocalize(vision.botpose)
            vision.markRelocalized()
            Feedback.signal(FeedbackEvent.LOCALIZATION_RESET)
        }
    }
}
