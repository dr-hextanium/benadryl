package org.firstinspires.ftc.teamcode.auto.builder

import com.arcrobotics.ftclib.command.Command
import com.arcrobotics.ftclib.command.CommandBase
import com.arcrobotics.ftclib.command.SequentialCommandGroup
import org.firstinspires.ftc.teamcode.core.Alliance

/** Everything a step runner needs besides the step itself. [elapsed] is seconds since auto start. */
data class AutoContext(
    val alliance: Alliance,
    val startPosition: StartPosition,
    val elapsed: () -> Double,
)

/** Turns one plan step into a robot command. Wait steps never reach the runner. */
fun interface AutoStepRunner {
    fun commandFor(step: AutoStep, ctx: AutoContext): Command
}

/**
 * Builds the command for a whole plan:
 * start delay, then every non-Park step in order under a watchdog, then Park.
 * The watchdog ends the main steps once less than [parkReserveSec] remains, so Park always gets
 * its time. Park is pulled out of the list and run once at the end, wherever it was placed.
 *
 * Compile in start(), not init(): FTCLib commands are single use inside groups.
 */
object AutoPlanCompiler {
    fun compile(
        config: AutoConfig,
        runner: AutoStepRunner,
        ctx: AutoContext,
        autoLengthSec: Double = StepTimes.autoLengthSec,
        parkReserveSec: Double = StepTimes.parkReserveSec,
    ): SequentialCommandGroup {
        val plan = SequentialCommandGroup()
        if (config.startDelaySec > 0.0) plan.addCommands(MatchWait(config.startDelaySec, ctx.elapsed))

        val main = config.steps.filter { it != AutoStep.Park }.map { step ->
            if (step is AutoStep.Wait) MatchWait(step.sec, ctx.elapsed) else runner.commandFor(step, ctx)
        }

        if (config.hasPark) {
            if (main.isNotEmpty()) {
                val cutoff = autoLengthSec - parkReserveSec
                plan.addCommands(ParkWatchdog(SequentialCommandGroup(*main.toTypedArray()), ctx.elapsed, cutoff))
            }
            plan.addCommands(runner.commandFor(AutoStep.Park, ctx))
        } else if (main.isNotEmpty()) {
            plan.addCommands(*main.toTypedArray())
        }
        return plan
    }
}

/**
 * Waits [sec] on the match clock ([elapsed], the same clock as the watchdog and the step
 * deadlines), so a plan runs identically on the robot and in the offline simulator.
 */
class MatchWait(private val sec: Double, private val elapsed: () -> Double) : CommandBase() {
    private var endSec = Double.NaN

    override fun initialize() {
        endSec = elapsed() + sec
    }

    override fun isFinished(): Boolean = elapsed() >= endSec
}

/**
 * Runs [inner] until it finishes or [elapsed] reaches [cutoffSec], then interrupts it so the
 * group moves on to Park. [cut] tells telemetry whether the watchdog fired.
 */
class ParkWatchdog(
    private val inner: Command,
    private val elapsed: () -> Double,
    private val cutoffSec: Double,
) : CommandBase() {
    var cut = false
        private set

    private var innerDone = false

    init {
        addRequirements(*inner.requirements.toTypedArray())
    }

    override fun initialize() {
        cut = false
        innerDone = false
        if (elapsed() >= cutoffSec) {
            cut = true
            return
        }
        inner.initialize()
    }

    override fun execute() {
        if (cut || innerDone) return
        if (elapsed() >= cutoffSec) {
            cut = true
            inner.end(true)
            return
        }
        inner.execute()
        if (inner.isFinished()) {
            innerDone = true
            inner.end(false)
        }
    }

    override fun isFinished(): Boolean = cut || innerDone

    override fun end(interrupted: Boolean) {
        // Interrupted from outside (opmode stop) while inner was still running.
        if (interrupted && !cut && !innerDone) inner.end(true)
    }
}
