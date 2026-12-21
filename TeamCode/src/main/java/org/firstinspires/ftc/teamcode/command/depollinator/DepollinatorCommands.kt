package org.firstinspires.ftc.teamcode.command.depollinator

import com.arcrobotics.ftclib.command.CommandBase
import org.firstinspires.ftc.teamcode.subsystem.ArmPosition
import org.firstinspires.ftc.teamcode.subsystem.Depollinator

/** Command the arm to a named position. Instant: a servo position is held state, not a running actuator. */
class SetArm(private val arm: Depollinator, private val position: ArmPosition) : CommandBase() {
    init {
        addRequirements(arm)
    }

    override fun initialize() {
        arm.target = position
    }

    override fun isFinished(): Boolean = true
}
