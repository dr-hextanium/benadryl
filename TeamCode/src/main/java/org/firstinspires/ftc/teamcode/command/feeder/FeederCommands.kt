package org.firstinspires.ftc.teamcode.command.feeder

import com.arcrobotics.ftclib.command.CommandBase
import org.firstinspires.ftc.teamcode.control.TimeSource
import org.firstinspires.ftc.teamcode.subsystem.Feeder
import org.firstinspires.ftc.teamcode.subsystem.Shooter

/**
 * Feed [count] shots: request the gate open (the [Feeder] interlock only opens it while the
 * shooter is at speed) until the shooter has counted [count] more shots or [timeoutSec] passes.
 * Always closes the gate in [end]. Requires only the feeder; the shooter is read.
 */
class FeedShots @JvmOverloads constructor(
    private val feeder: Feeder,
    private val shooter: Shooter,
    private val count: Int = 1,
    private val timeoutSec: Double = 2.0,
    private val clock: TimeSource = TimeSource.SYSTEM,
) : CommandBase() {
    private var startShots = 0
    private var startSec = 0.0

    init {
        addRequirements(feeder)
    }

    override fun initialize() {
        startShots = shooter.shotCount
        startSec = clock.seconds()
        feeder.open()
    }

    override fun execute() = feeder.open()

    override fun isFinished(): Boolean =
        shooter.shotCount - startShots >= count || clock.seconds() - startSec >= timeoutSec

    override fun end(interrupted: Boolean) = feeder.close()
}

/** Hold the gate open (still speed-interlocked) while scheduled, e.g. while a trigger is held. */
class HoldGateOpen(private val feeder: Feeder) : CommandBase() {
    init {
        addRequirements(feeder)
    }

    override fun execute() = feeder.open()

    override fun end(interrupted: Boolean) = feeder.close()
}

/** Close the gate. Instant. */
class CloseGate(private val feeder: Feeder) : CommandBase() {
    init {
        addRequirements(feeder)
    }

    override fun initialize() = feeder.close()

    override fun isFinished(): Boolean = true
}
