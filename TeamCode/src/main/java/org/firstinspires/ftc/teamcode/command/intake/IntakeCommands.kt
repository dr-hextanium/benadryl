package org.firstinspires.ftc.teamcode.command.intake

import com.arcrobotics.ftclib.command.CommandBase
import org.firstinspires.ftc.teamcode.subsystem.Intake
import org.firstinspires.ftc.teamcode.subsystem.IntakeMode

/** Run the intake in [mode] while scheduled; always stops in [end] (LESSONS 14). */
class RunIntake(private val intake: Intake, private val mode: IntakeMode) : CommandBase() {
    init {
        addRequirements(intake)
    }

    override fun initialize() {
        intake.mode = mode
    }

    override fun execute() {
        intake.mode = mode
    }

    override fun end(interrupted: Boolean) = intake.stop()
}

/** Stop the intake. Instant. */
class StopIntake(private val intake: Intake) : CommandBase() {
    init {
        addRequirements(intake)
    }

    override fun initialize() = intake.stop()

    override fun isFinished(): Boolean = true
}
