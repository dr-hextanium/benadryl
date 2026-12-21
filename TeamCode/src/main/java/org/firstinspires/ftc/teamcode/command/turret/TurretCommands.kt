package org.firstinspires.ftc.teamcode.command.turret

import com.arcrobotics.ftclib.command.CommandBase
import org.firstinspires.ftc.teamcode.subsystem.Turret
import org.firstinspires.ftc.teamcode.subsystem.TurretMode

/**
 * Auto-aim while scheduled. Every loop feeds the turret the field direction to the target, the
 * robot heading (both degrees CCW) and whether they are trustworthy (alliance known, pose valid).
 * The turret itself falls back to FIXED when [valid] goes false. Ends back in FIXED.
 */
class AimTurret(
    private val turret: Turret,
    private val targetFieldDeg: () -> Double,
    private val robotHeadingDeg: () -> Double,
    private val valid: () -> Boolean,
) : CommandBase() {
    init {
        addRequirements(turret)
    }

    override fun initialize() {
        turret.requestedMode = TurretMode.AIM
    }

    override fun execute() = turret.aimAt(targetFieldDeg(), robotHeadingDeg(), valid())

    override fun end(interrupted: Boolean) {
        turret.requestedMode = TurretMode.FIXED
    }
}

/** Hold the fixed angle. Instant. */
class HoldTurretFixed(private val turret: Turret) : CommandBase() {
    init {
        addRequirements(turret)
    }

    override fun initialize() {
        turret.requestedMode = TurretMode.FIXED
    }

    override fun isFinished(): Boolean = true
}

/** Stick nudging while scheduled ([stick] positive = CCW). On end the turret holds where it is, in MANUAL. */
class ManualTurret(private val turret: Turret, private val stick: () -> Double) : CommandBase() {
    init {
        addRequirements(turret)
    }

    override fun initialize() {
        turret.requestedMode = TurretMode.MANUAL
    }

    override fun execute() = turret.nudge(stick())

    override fun end(interrupted: Boolean) = turret.nudge(0.0)
}
