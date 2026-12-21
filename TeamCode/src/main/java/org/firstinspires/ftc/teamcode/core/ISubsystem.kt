package org.firstinspires.ftc.teamcode.core

import com.arcrobotics.ftclib.command.Subsystem
import org.firstinspires.ftc.robotcore.external.Telemetry

/**
 * Every mechanism runs the same four phases each loop, in this order, driven by [Robot]:
 *
 * 1. [read]: latch every sensor value this subsystem needs into fields. The only phase that reads
 *    hardware. Bulk-cached reads (encoders, velocities, analog, digital) are free after the first
 *    one each loop; anything outside the bulk packet (I2C, motor current) costs a full Lynx
 *    round trip, so read it here at most once and only when needed.
 * 2. [update]: pure computation on the latched fields (control laws, state machines, targets).
 *    Never touches hardware, so it can be unit tested with an injected clock.
 * 3. [write]: push the computed outputs through the cached wrappers in `core.io`. The only phase
 *    that writes hardware.
 *
 * [reset] seeds both the hardware and every write target, so the first [write] after a reset is
 * deliberate (jimmy-2 slammed a hood servo because a target defaulted to 0.0).
 *
 * Extends FTCLib [Subsystem] so commands can declare real requirements. [Subsystem.periodic] is
 * left empty: the four phases above replace it.
 */
interface ISubsystem : Subsystem {
    /** Re-initialize hardware modes and every output target. Called once from [Robot.init]. */
    fun reset()

    /**
     * Arm outputs. Called once on every registered subsystem at START by [Robot.start]; until then
     * [write] must not move any actuator (G403/G404, no motion in INIT).
     */
    fun start() {}

    /** Latch sensor state. The only phase allowed to read hardware. */
    fun read()

    /** Compute outputs from latched state. Must not touch hardware. */
    fun update()

    /** Push outputs to hardware through the cached wrappers. */
    fun write()

    /**
     * Add this subsystem's telemetry lines. Called only on throttled telemetry frames (see
     * [OpModeBase.telemetryIntervalMs]), never every loop, so formatting here costs nothing on the
     * loops in between.
     */
    fun telemetry(telemetry: Telemetry) {}
}
