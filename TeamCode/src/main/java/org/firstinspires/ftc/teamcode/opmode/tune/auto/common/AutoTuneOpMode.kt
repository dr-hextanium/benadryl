package org.firstinspires.ftc.teamcode.opmode.tune.auto.common

import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.VoltageSensor
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.teamcode.opmode.tune.common.PadEdges
import org.firstinspires.ftc.teamcode.opmode.tune.common.TelemetryMenu

/**
 * Shared lifecycle for every self-tuner:
 *
 * - INIT: a [ConfigForm] picks devices, the key prefix and limits. Nothing moves.
 * - START: [configure] grabs and sets up hardware, or returns a reason to refuse.
 * - RUN: hold-to-run. [step] is called only while RIGHT BUMPER is held. Releasing it zeroes every
 *   output at once and calls [onPause]; holding it again calls [onResume], which must restart the
 *   current sub-move so a gap cannot corrupt a timing window.
 * - ABORT: circle, a [safetyFault], or [runTimeoutSec] latch ABORTED and zero everything for good.
 * - DONE: the tuner calls [finish]; cross saves [results] through `TuningStore` in one write.
 *
 * Bulk caching is MANUAL and cleared once at the top of each loop.
 */
abstract class AutoTuneOpMode(private val title: String) : OpMode() {
    protected enum class Status { WAITING, RUNNING, PAUSED, DONE, ABORTED }

    protected lateinit var pad: PadEdges
        private set
    protected val form = ConfigForm()
    protected val results = TuneResults()
    protected val safety = SafetyMonitor()

    protected var status = Status.WAITING
        private set

    /** One line describing what the tuner is doing or wants from the operator. */
    protected var note = ""

    /** Seconds since START, and seconds since the previous loop (clamped). */
    protected var now = 0.0
        private set
    protected var dt = 0.0
        private set

    /** Total seconds the deadman has been held, for [runTimeoutSec]. */
    protected var runSeconds = 0.0
        private set

    protected var minBatteryVolts = Double.NaN
        private set

    /** Abort once the deadman has been held this long in total. */
    protected open val runTimeoutSec = 600.0

    /** Lines shown under the form during INIT. */
    protected open val setupHints: List<String> = emptyList()

    private val motors = ArrayList<DcMotorEx>()
    private val groups = ArrayList<MotorGroup>()
    private var configured = false
    private val clock = ElapsedTime()
    private var hubs: List<LynxModule> = emptyList()
    private var batteries: List<VoltageSensor> = emptyList()
    private lateinit var setupMenu: TelemetryMenu
    private lateinit var runMenu: TelemetryMenu

    /** Adds rows to [form]. Called once in init. */
    protected abstract fun buildForm()

    /** Reads [form], grabs and configures hardware. Returns null on success or why it cannot run. */
    protected abstract fun configure(): String?

    /** Reads sensors every loop after START. */
    protected abstract fun sense()

    /** One loop of the tuning sequence. Called only while the deadman is held. */
    protected abstract fun step()

    /** Run-time body of the telemetry screen. */
    protected abstract fun TelemetryMenu.body()

    /** Checked every loop while RUNNING or PAUSED. Return a reason to abort. */
    protected open fun safetyFault(): String? = null

    protected open fun onPause() {}

    protected open fun onResume() {}

    /** Commands every output to a safe state. Default: zero every [register]ed motor and group. */
    protected open fun zeroOutputs() {
        for (group in groups) group.stop()
        for (motor in motors) motor.power = 0.0
    }

    /** Tracks [motor] so [zeroOutputs] and `stop()` always reach it. */
    protected fun register(motor: DcMotorEx) {
        if (motors.none { it === motor }) motors.add(motor)
    }

    /** Tracks [group]; zeroing through the group also clears its write cache. */
    protected fun register(group: MotorGroup) {
        if (groups.none { it === group }) groups.add(group)
    }

    protected fun finish(message: String) {
        zeroOutputs()
        status = Status.DONE
        note = message
    }

    protected fun abort(reason: String) {
        zeroOutputs()
        status = Status.ABORTED
        note = "ABORTED: $reason"
    }

    final override fun init() {
        hubs = hardwareMap.getAll(LynxModule::class.java)
        for (hub in hubs) hub.bulkCachingMode = LynxModule.BulkCachingMode.MANUAL
        batteries = hardwareMap.getAll(VoltageSensor::class.java)
        pad = PadEdges(gamepad1)
        setupMenu = TelemetryMenu(telemetry, "$title (setup)", SETUP_CONTROLS)
        runMenu = TelemetryMenu(telemetry, title, RUN_CONTROLS)
        buildForm()
    }

    final override fun init_loop() {
        pad.update()
        form.update(pad)
        setupMenu.render {
            form.render(this)
            if (setupHints.isNotEmpty()) line()
            for (hint in setupHints) line(hint)
        }
    }

    final override fun start() {
        clock.reset()
        val problem = configure()
        configured = problem == null
        if (problem != null) abort(problem) else if (note.isEmpty()) note = "HOLD RIGHT BUMPER to begin."
    }

    final override fun loop() {
        for (hub in hubs) hub.clearBulkCache()
        val t = clock.seconds()
        dt = (t - now).coerceIn(0.0, MAX_DT)
        now = t
        pad.update()
        readBattery()
        if (configured && status != Status.ABORTED) sense()

        if (configured && (status == Status.WAITING || status == Status.RUNNING || status == Status.PAUSED)) {
            val fault = if (pad.circle.pressed) "stopped by operator (circle)." else safetyFault()
            if (fault != null) abort(fault)
        }

        when (status) {
            Status.WAITING, Status.RUNNING, Status.PAUSED -> runDeadman()
            Status.DONE -> {
                zeroOutputs()
                if (pad.cross.pressed) runMenu.flash(results.save().message)
            }
            Status.ABORTED -> {
                zeroOutputs()
                // Values already in results came from completed fits; keep them saveable.
                if (pad.cross.pressed) runMenu.flash("partial: " + results.save().message)
            }
        }

        runMenu.render {
            value("State", status)
            if (note.isNotEmpty()) line(note)
            value("Battery min (V)", if (minBatteryVolts.isNaN()) "-" else "%.2f".format(minBatteryVolts))
            if (configured) body()
            if (!results.isEmpty) {
                line()
                line(
                    when (status) {
                        Status.DONE -> "-- results (cross saves) --"
                        Status.ABORTED -> "-- partial results (cross saves these) --"
                        else -> "-- results so far --"
                    },
                )
                for (result in results.lines()) line(result)
            }
        }
    }

    final override fun stop() {
        zeroOutputs()
    }

    private fun runDeadman() {
        if (!gamepad1.right_bumper) {
            zeroOutputs()
            if (status == Status.RUNNING) {
                status = Status.PAUSED
                onPause()
            }
            return
        }
        if (status != Status.RUNNING) {
            status = Status.RUNNING
            onResume()
        }
        runSeconds += dt
        if (runSeconds > runTimeoutSec) {
            abort("run timeout (%.0f s).".format(runTimeoutSec))
            return
        }
        step()
    }

    private fun readBattery() {
        for (battery in batteries) {
            val volts = battery.voltage
            if (volts > 0.0 && (minBatteryVolts.isNaN() || volts < minBatteryVolts)) minBatteryVolts = volts
        }
    }

    companion object {
        const val MAX_DT = 0.2
        val SETUP_CONTROLS = listOf(
            "Dpad up/down: row   Dpad left/right: change",
            "Hold square: 10x number steps",
            "Start when every row is set",
        )
        val RUN_CONTROLS = listOf(
            "HOLD RIGHT BUMPER: run (release = stop)",
            "Circle: abort   Cross: save (when done or aborted)",
        )
    }
}
