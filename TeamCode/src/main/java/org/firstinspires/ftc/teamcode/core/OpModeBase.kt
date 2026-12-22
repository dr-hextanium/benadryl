package org.firstinspires.ftc.teamcode.core

import com.qualcomm.robotcore.eventloop.opmode.OpMode
import org.firstinspires.ftc.robotcore.external.Telemetry

/**
 * OpMode groups for `@TeleOp(group = ...)` / `@Autonomous(group = ...)`. Every OpMode uses one.
 */
object OpModeGroup {
    /** Competition OpModes. */
    const val MATCH = "Match"

    /** Tuners that write tuning.json. */
    const val TUNE = "Tune"

    /** Bring-up and diagnostic utilities. */
    const val UTIL = "Util"
}

/**
 * Template for every robot OpMode. Subclasses implement hooks; the SDK entry points are final so
 * the loop order cannot drift:
 *
 * ```
 * init():      Robot.init -> Devices.clear -> Tunables.load -> onInit (build + register
 *              subsystems) -> Robot.reset
 * init_loop(): clear bulk cache -> onInitLoop -> throttled telemetry (nothing is written: G403)
 * start():     reset loop timer -> Robot.start (arm every subsystem) -> onStart
 * loop():      clear bulk cache -> Robot.read (follower once, subsystems) -> beforeUpdate
 *              -> Robot.update (scheduler once, subsystems) -> cycle -> Robot.write
 *              -> loop timer -> throttled telemetry
 * stop():      onStop -> Robot.stop (cancel commands, save handoff pose)
 * ```
 *
 * Telemetry is throttled to [telemetryIntervalMs]. On frames in between, nothing is added or
 * formatted: [telemetry] hooks run only on a frame, so their cost is paid at the frame rate, not
 * the loop rate.
 *
 * [compactTelemetry] hands the whole match frame to the OpMode (driver telemetry with a line
 * budget); core then adds nothing, not even its banners, so the OpMode must show them itself.
 */
abstract class OpModeBase : OpMode() {
    /** Minimum time between telemetry frames. Lower only in tuning OpModes. */
    open val telemetryIntervalMs: Long = 100L

    /** Report from loading tuning.json at init. */
    protected var tunablesReport: Tunables.LoadReport? = null
        private set

    protected val loopTimer = LoopTimer()

    /** When true, loop frames contain only what [telemetry] adds. Init frames are unchanged. */
    protected open val compactTelemetry: Boolean get() = false

    private var lastFrameNs = 0L

    /** Build hardware and subsystems, then [Robot.register] them. Runs once at INIT. */
    protected abstract fun onInit()

    /** Runs every init loop, after the bulk cache is cleared. Default does nothing. */
    protected open fun onInitLoop() {}

    /** Runs once at START. */
    protected open fun onStart() {}

    /**
     * Runs after sensors are latched and before subsystems update: read gamepads and set subsystem
     * targets here so they take effect this loop instead of the next. Default does nothing.
     */
    protected open fun beforeUpdate() {}

    /** OpMode logic for one loop: bind inputs, schedule commands, set subsystem targets. */
    protected abstract fun cycle()

    /** Runs once at STOP, before [Robot.stop]. */
    protected open fun onStop() {}

    /** Append OpMode telemetry. Called only on telemetry frames, after the loop and subsystem lines. */
    protected open fun telemetry(telemetry: Telemetry) {}

    final override fun init() {
        telemetry.msTransmissionInterval = telemetryIntervalMs.toInt()
        Robot.init(hardwareMap)
        PanelsSwitch.enforceForMatch(this)
        Devices.clear()
        tunablesReport = Tunables.load()
        onInit()
        Robot.reset()
        tunablesReport?.error?.let { Robot.warn("tuning.json: $it") }
        addWarnings()
        telemetry.update()
    }

    final override fun init_loop() {
        Robot.clearBulkCache()
        onInitLoop()
        if (frameDue()) {
            addWarnings()
            telemetry(telemetry)
            telemetry.update()
        }
    }

    final override fun start() {
        loopTimer.reset()
        lastFrameNs = 0L
        Robot.start()
        onStart()
    }

    final override fun loop() {
        Robot.clearBulkCache()
        Robot.read()
        beforeUpdate()
        Robot.update()
        cycle()
        Robot.write()
        loopTimer.tick()
        Robot.loopSlow = loopTimer.isSlow

        if (frameDue()) {
            if (compactTelemetry) {
                telemetry(telemetry)
                telemetry.update()
                return
            }
            addBanners()
            telemetry.addData(
                "loop",
                "%.1f ms (%.0f Hz) worst %.1f / %.1f ms",
                loopTimer.averageMs, loopTimer.hz, loopTimer.worstMs, loopTimer.lifetimeWorstMs,
            )
            Robot.telemetry(telemetry)
            telemetry(telemetry)
            telemetry.update()
        }
    }

    final override fun stop() {
        try {
            onStop()
        } finally {
            Robot.stop()
        }
    }

    /** Init-time warnings, one line each. */
    private fun addWarnings() {
        val warnings = Robot.warnings
        for (i in warnings.indices) telemetry.addLine("!! " + warnings[i])
    }

    /** Always-on match banners: only present while their condition holds. */
    private fun addBanners() {
        if (Automation.disabled) telemetry.addLine("!! AUTOMATION OFF")
        if (Robot.battery.isLow) telemetry.addData("!! LOW BATTERY", "%.1f V", Robot.battery.volts)
        if (loopTimer.isSlow) telemetry.addLine("!! SLOW LOOP: shedding nonessential work")
        if (Robot.warnings.isNotEmpty()) telemetry.addData("!! warnings", Robot.warnings.size)
    }

    private fun frameDue(): Boolean {
        val now = System.nanoTime()
        // Telemetry is the one piece of nonessential work core owns: halve its rate on slow loops.
        val intervalMs = if (loopTimer.isSlow) 2 * telemetryIntervalMs else telemetryIntervalMs
        if (lastFrameNs != 0L && now - lastFrameNs < intervalMs * 1_000_000L) return false
        lastFrameNs = now
        return true
    }
}
