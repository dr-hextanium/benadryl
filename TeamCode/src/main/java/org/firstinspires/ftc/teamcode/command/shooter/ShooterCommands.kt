package org.firstinspires.ftc.teamcode.command.shooter

import com.arcrobotics.ftclib.command.CommandBase
import org.firstinspires.ftc.teamcode.subsystem.ShotPreset
import org.firstinspires.ftc.teamcode.subsystem.Shooter

/** Hold a flywheel speed from [rpm] (re-read every loop) until interrupted; then drop the shot. */
class SpinShooter(private val shooter: Shooter, private val rpm: () -> Double) : CommandBase() {
    init {
        addRequirements(shooter)
    }

    override fun initialize() = shooter.spinTo(rpm())

    override fun execute() = shooter.spinTo(rpm())

    override fun end(interrupted: Boolean) = shooter.stopShot()
}

/** Hold a preset speed until interrupted. */
class SpinPreset(private val shooter: Shooter, private val preset: ShotPreset) : CommandBase() {
    init {
        addRequirements(shooter)
    }

    override fun initialize() = shooter.spinTo(preset)

    override fun execute() = shooter.spinTo(preset)

    override fun end(interrupted: Boolean) = shooter.stopShot()
}

/**
 * Hold the table speed for [distanceIn] (re-read every loop) until interrupted. A NaN or
 * non-positive distance uses [fallback].
 */
class SpinForDistance(
    private val shooter: Shooter,
    private val fallback: ShotPreset = ShotPreset.NEAR,
    private val distanceIn: () -> Double,
) : CommandBase() {
    init {
        addRequirements(shooter)
    }

    override fun execute() = shooter.spinForDistance(distanceIn(), fallback)

    override fun end(interrupted: Boolean) = shooter.stopShot()
}

/** Drop the shot request (idle speed or coast). Instant. */
class StopShooter(private val shooter: Shooter) : CommandBase() {
    init {
        addRequirements(shooter)
    }

    override fun initialize() = shooter.stopShot()

    override fun isFinished(): Boolean = true
}

/** Turn idle spin on or off. Instant; does not require the shooter so it never interrupts a shot. */
class SetShooterIdle(private val shooter: Shooter, private val on: Boolean) : CommandBase() {
    override fun initialize() {
        shooter.idleEnabled = on
    }

    override fun isFinished(): Boolean = true
}
