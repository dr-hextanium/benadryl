package org.firstinspires.ftc.teamcode.command.depollinator

import com.arcrobotics.ftclib.command.CommandBase
import org.firstinspires.ftc.teamcode.subsystem.ArmPosition
import org.firstinspires.ftc.teamcode.subsystem.Depollinator

/**
 * Command the arm to a named position and finish once it has [Depollinator.arrived] (slew done
 * plus the tuned `depollinator.travelSec`). The position is held after the command ends.
 */
class SetArm(private val arm: Depollinator, private val position: ArmPosition) : CommandBase() {
    init {
        addRequirements(arm)
    }

    override fun initialize() {
        arm.target = position
    }

    override fun isFinished(): Boolean = arm.arrived
}
