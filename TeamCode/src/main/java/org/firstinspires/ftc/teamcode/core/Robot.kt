package org.firstinspires.ftc.teamcode.core

import com.arcrobotics.ftclib.command.CommandScheduler
import com.pedropathing.follower.Follower
import com.qualcomm.hardware.lynx.LynxI2cDeviceSynch
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit
import org.firstinspires.ftc.teamcode.control.ShotEnvelope
import org.firstinspires.ftc.teamcode.pedroPathing.LatchedLocalizer
import org.firstinspires.ftc.teamcode.pedroPathing.PoseGuard

/**
 * The one robot. Owns the hubs, the subsystem registry, the FTCLib scheduler and the Pedro
 * follower, and fans the loop phases out to every registered [ISubsystem].
 *
 * The app process keeps this object alive across OpModes, so [init] rebuilds everything each run.
 * [OpModeBase] drives the lifecycle; OpModes only [register] subsystems and set [follower].
 *
 * Failsafes owned here (docs/ARCHITECTURE.md "Failsafes"):
 * - Every device is optional: look devices up with [Devices.optional], which returns null and
 *   records a [warnings] line instead of throwing. Subsystems built on a null device disable themselves.
 * - [battery] watches the throttled voltage samples for a low battery.
 * - [loopSlow] mirrors the loop watchdog so subsystems can shed nonessential work.
 * - [Automation] is re-armed at every [init].
 *
 * Loop-time levers applied here (public SDK API only):
 * 1. Bulk caching MANUAL on every hub, cleared exactly once per loop in [clearBulkCache]. Every
 *    encoder, velocity, analog and digital read on a hub then shares one bulk command per loop.
 * 2. Battery voltage ([batteryVoltage]) is not in the bulk packet; it is sampled at most every
 *    [VOLTAGE_SAMPLE_INTERVAL_MS] instead of every loop.
 * 3. [setI2cFast] opt-in helper to run an I2C bus at 400 kHz for devices that support it.
 * Deliberately NOT applied: Photon-style reflection into the Lynx stack (parallel commands,
 * removed ack waits). It reaches into SDK internals that change between releases, cannot be
 * tested without hardware, and has caused silent dropped writes. Reliability over speed.
 */
object Robot {
    /** Voltage is a separate Lynx command; four samples a second is plenty for compensation. */
    const val VOLTAGE_SAMPLE_INTERVAL_MS = 250L

    lateinit var hardwareMap: HardwareMap
        private set

    /** Every Lynx hub, Control Hub first when present. */
    var hubs: Array<LynxModule> = emptyArray()
        private set

    val scheduler: CommandScheduler get() = CommandScheduler.getInstance()

    /**
     * Pedro follower, or null until the OpMode builds it. When set, [read] refreshes its Pinpoint
     * (one I2C read) and [write] calls `update()` on it exactly once per loop, AFTER every subsystem
     * write. Pedro 3's update() drives the wheels, so this order lets subsystems validate the pose
     * (Drive's watchdog and fallback) and set the commands before Pedro drives on it.
     */
    var follower: Follower? = null

    /** Last plausible follower pose, tracked every loop; a pose read at stop is not trusted (PoseGuard). */
    private val poseGuard = PoseGuard()

    var subsystems: Array<ISubsystem> = emptyArray()
        private set

    /** Main battery voltage, refreshed every [VOLTAGE_SAMPLE_INTERVAL_MS]. NaN before the first sample. */
    val batteryVoltage: Double get() = battery.volts

    /** Low-battery detector fed by the throttled voltage samples. */
    val battery = BatteryMonitor()

    /**
     * True while the loop watchdog says loops are slow (set by [OpModeBase] every loop). Skip
     * nonessential work (vision, motor current reads, diagnostics) while it is set.
     */
    @JvmField
    var loopSlow: Boolean = false

    /** What to shed this loop while [loopSlow] (vision, current reads). Updated at the top of [read]. */
    val shed = LoadShedder()

    /** Copy-on-write: the shot table build thread may warn while the opmode thread reads. */
    private val warningList = java.util.concurrent.CopyOnWriteArrayList<String>()

    /** Init-time problems (missing devices, bad config) for the driver station. Never cleared mid-run. */
    val warnings: List<String> get() = warningList

    private var lastVoltageSampleNs = 0L

    /** Reset all state for a new OpMode run and put every hub in MANUAL bulk caching. */
    fun init(hardwareMap: HardwareMap) {
        this.hardwareMap = hardwareMap

        hubs = hardwareMap.getAll(LynxModule::class.java)
            .sortedByDescending { it.isParent }
            .toTypedArray()
        for (hub in hubs) hub.bulkCachingMode = LynxModule.BulkCachingMode.MANUAL

        scheduler.cancelAll()
        scheduler.reset()
        scheduler.clearButtons()

        subsystems = emptyArray()
        follower = null
        poseGuard.reset()
        battery.reset()
        loopSlow = false
        shed.reset()
        lastVoltageSampleNs = 0L
        warningList.clear()
        Automation.disabled = false
    }

    /** Record an init-time warning shown on the driver station. */
    fun warn(message: String) {
        warningList.addIfAbsent(message)
    }

    /** Add subsystems to the loop fan-out and to the scheduler. Call during OpMode init only. */
    fun register(vararg toAdd: ISubsystem) {
        subsystems += toAdd
        scheduler.registerSubsystem(*toAdd)
    }

    /** The registered subsystem of type [T]. Linear scan; call at init, not per loop. */
    inline fun <reified T : ISubsystem> get(): T =
        subsystems.firstOrNull { it is T } as? T
            ?: throw IllegalStateException("${T::class.java.simpleName} is not registered")

    /** Drop last loop's bulk data. Call exactly once per loop, before [read]. */
    fun clearBulkCache() {
        for (hub in hubs) hub.clearBulkCache()
    }

    fun reset() {
        for (s in subsystems) s.reset()
    }

    /** Arm every subsystem at START. Before this, no subsystem moves an actuator (G403). */
    fun start() {
        for (s in subsystems) s.start()
    }

    /** Read the follower's localizer once (no driving yet), then latch every subsystem's sensors. */
    fun read() {
        shed.update(loopSlow)
        val f = follower
        if (f != null) {
            (f.localizer as? LatchedLocalizer)?.refresh()
            poseGuard.track(f.pose())
        }
        for (s in subsystems) s.read()
        sampleVoltage()
    }

    /** Run the scheduler once, then every subsystem's update. */
    fun update() {
        scheduler.run()
        for (s in subsystems) s.update()
    }

    /** Every subsystem's writes, then one follower update (its wheel writes, on this loop's pose). */
    fun write() {
        for (s in subsystems) s.write()
        follower?.update()
    }

    /** Append every subsystem's telemetry. Telemetry frames only. */
    fun telemetry(telemetry: Telemetry) {
        for (s in subsystems) s.telemetry(telemetry)
    }

    /** Cancel all commands and hand the last pose to the next OpMode. Safe after a failed init. */
    fun stop() {
        scheduler.cancelAll()
        ShotEnvelope.model.abandonBuild() // a background shot table build does not outlive the opmode
        val f = follower ?: return
        try {
            Globals.saveHandoffPose(poseGuard.pose ?: f.pose()) // rejects NaN, off-field and the (0, 0, 0) placeholder
        } catch (e: Exception) {
            // stop() must never throw; a lost handoff falls back to the file or a known pose.
        }
    }

    /**
     * Run an I2C device's bus at 400 kHz. Opt in per device after checking its datasheet; most
     * modern sensors (Pinpoint, OTOS, color sensors) support it. Halves transaction time.
     * Returns false if the device is not on a Lynx I2C bus.
     */
    fun setI2cFast(device: I2cDeviceSynchSimple): Boolean {
        val lynx = device as? LynxI2cDeviceSynch ?: return false
        lynx.setBusSpeed(LynxI2cDeviceSynch.BusSpeed.FAST_400K)
        return true
    }

    private fun sampleVoltage() {
        if (hubs.isEmpty()) return
        val now = System.nanoTime()
        if (lastVoltageSampleNs != 0L && now - lastVoltageSampleNs < VOLTAGE_SAMPLE_INTERVAL_MS * 1_000_000L) return
        lastVoltageSampleNs = now
        val volts = try {
            hubs[0].getInputVoltage(VoltageUnit.VOLTS)
        } catch (e: Exception) {
            Double.NaN
        }
        battery.update(volts)
    }
}
