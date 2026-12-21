package org.firstinspires.ftc.teamcode.opmode.tune.auto.common

import org.firstinspires.ftc.teamcode.subsystem.FlywheelMath

/**
 * Every Tunables key the auto-tuners and the Servo Tuner's turret pair mode may write, spelled
 * exactly as the subsystem registers it (`Tunables.register` in `subsystem/`), in its units. A key a tuner writes that no
 * subsystem registers would land in tuning.json and never be applied; `TunerKeysTest` checks
 * [ALL] against the registrations.
 */
object TunerKeys {
    /** ShooterConfig: power, power per flywheel rpm, power per (rpm/s), power per rpm error, amps. */
    const val SHOOTER_KS = "shooter.kS"
    const val SHOOTER_KV = "shooter.kV"
    const val SHOOTER_KA = "shooter.kA"
    const val SHOOTER_KP = "shooter.kP"
    const val SHOOTER_SPINUP_CURRENT_LIMIT_AMPS = "shooter.spinUpCurrentLimitAmps"

    /** IntakeConfig: amps, milliseconds, milliseconds. */
    const val INTAKE_JAM_THRESHOLD_AMPS = "intake.jamThresholdAmps"
    const val INTAKE_JAM_STALL_MS = "intake.jamStallMs"
    const val INTAKE_JAM_BLANKING_MS = "intake.jamBlankingMs"

    /** TurretConfig: right servo gets 1 - p when mirrored, then this trim (servo position). */
    const val TURRET_MIRRORED = "turret.mirrored"
    const val TURRET_RIGHT_TRIM = "turret.rightTrim"

    val ALL: List<String> = listOf(
        SHOOTER_KS, SHOOTER_KV, SHOOTER_KA, SHOOTER_KP, SHOOTER_SPINUP_CURRENT_LIMIT_AMPS,
        INTAKE_JAM_THRESHOLD_AMPS, INTAKE_JAM_STALL_MS, INTAKE_JAM_BLANKING_MS,
        TURRET_MIRRORED, TURRET_RIGHT_TRIM,
    )

    /**
     * Convert a gain per motor-encoder tick/s (what the flywheel tuner measures) to the Shooter's
     * gain per flywheel rpm. Works for kV, kA (per tick/s^2 to per rpm/s) and kP alike.
     */
    fun perTpsToPerFlywheelRpm(gainPerTps: Double): Double = gainPerTps * FlywheelMath.ticksPerSecFromRpm(1.0)

    fun secToMs(sec: Double): Double = sec * 1000.0
}
