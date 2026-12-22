package org.firstinspires.ftc.teamcode.opmode.tune.auto.common

import org.firstinspires.ftc.teamcode.core.HardwareNames
import org.firstinspires.ftc.teamcode.subsystem.FlywheelMath

/**
 * The one catalog of tuning-file keys a tuner may write: every auto-tuner, the Servo Tuner, Servo
 * Timing Tune, Motor Direction Wizard, Encoder Zeroer and the Pedro AutoTune procedures. Each key
 * is spelled exactly as the code that reads it registers it (`Tunables.register`), in that code's
 * units. A key a tuner writes that nothing registers would land in tuning.json and never be
 * applied, so tuners never build keys from strings: they use these constants and lookups.
 * `TunerKeysTest` checks [ALL] against the live registrations and scans the tuners for literal keys.
 */
object TunerKeys {
    // ---- Shooter (ShooterConfig): power, power per flywheel rpm, power per (rpm/s), amps ----
    const val SHOOTER_KS = "shooter.kS"
    const val SHOOTER_KV = "shooter.kV"
    const val SHOOTER_FEEDFORWARD_TUNED = "shooter.feedforwardTuned"
    const val SHOOTER_KA = "shooter.kA"
    const val SHOOTER_KP = "shooter.kP"
    const val SHOOTER_SPINUP_CURRENT_LIMIT_AMPS = "shooter.spinUpCurrentLimitAmps"
    const val SHOOTER_LEFT_REVERSED = "shooter.leftReversed"
    const val SHOOTER_RIGHT_REVERSED = "shooter.rightReversed"
    /** Jam cutoff: fraction, amps (one motor's stall current), amps, ms, ms, ms, count. */
    const val SHOOTER_JAM_STALL_FRACTION = "shooter.jamStallFraction"
    const val SHOOTER_STALL_CURRENT_AMPS = "shooter.stallCurrentAmps"
    const val SHOOTER_JAM_MIN_AMPS = "shooter.jamMinAmps"
    const val SHOOTER_JAM_MS = "shooter.jamMs"
    const val SHOOTER_JAM_BLANKING_MS = "shooter.jamBlankingMs"
    const val SHOOTER_JAM_COOLDOWN_MS = "shooter.jamCooldownMs"
    const val SHOOTER_JAM_MAX_RETRIES = "shooter.jamMaxRetries"
    /** Overcurrent hard cap: amps, ms. */
    const val SHOOTER_OVERCURRENT_AMPS = "shooter.overcurrentAmps"
    const val SHOOTER_OVERCURRENT_MS = "shooter.overcurrentMs"

    // ---- Shot model (ShotEnvelope.model) and shot table (ShooterConfig), Shot Table Tuner ----
    /** Ball speed / wheel surface speed (fraction). */
    const val SHOT_SLIP_EFFICIENCY = "shot.slipEfficiency"
    /** Launch elevation, degrees above horizontal. */
    const val SHOT_LAUNCH_ANGLE_DEG = "shot.launchAngleDeg"
    /** Measured table slots: distance (in) and flywheel rpm, slot i of each list is one point. */
    val SHOOTER_LUT_DISTANCE: List<String> = listOf(
        "shooter.lutD0", "shooter.lutD1", "shooter.lutD2", "shooter.lutD3", "shooter.lutD4", "shooter.lutD5",
    )
    val SHOOTER_LUT_RPM: List<String> = listOf(
        "shooter.lutRpm0", "shooter.lutRpm1", "shooter.lutRpm2", "shooter.lutRpm3", "shooter.lutRpm4", "shooter.lutRpm5",
    )

    // ---- Intake (IntakeConfig): amps, milliseconds, milliseconds ----
    const val INTAKE_JAM_THRESHOLD_AMPS = "intake.jamThresholdAmps"
    const val INTAKE_JAM_STALL_MS = "intake.jamStallMs"
    const val INTAKE_JAM_BLANKING_MS = "intake.jamBlankingMs"
    const val INTAKE_REVERSED = "intake.reversed"

    // ---- Turret (TurretConfig): servo positions, TURRET degrees, deg/s, volts ----
    /** Right servo gets 1 - p when mirrored, then this trim (servo position). */
    const val TURRET_MIRRORED = "turret.mirrored"
    const val TURRET_RIGHT_TRIM = "turret.rightTrim"
    const val TURRET_CENTER_POSITION = "turret.centerPosition"
    const val TURRET_SOFT_MIN_DEG = "turret.softMinDeg"
    const val TURRET_SOFT_MAX_DEG = "turret.softMaxDeg"
    const val TURRET_ESTIMATED_SPEED_DEG_PER_SEC = "turret.estimatedSpeedDegPerSec"
    const val TURRET_ANALOG_INVERTED = "turret.analogInverted"
    const val TURRET_ANALOG_MAX_VOLTAGE = "turret.analogMaxVoltage"
    const val TURRET_ANALOG_ZERO_SERVO_DEG = "turret.analogZeroServoDeg"

    // ---- Feed gate (FeederConfig): servo positions, seconds ----
    const val FEEDER_OPEN_POSITION = "feeder.openPosition"
    const val FEEDER_CLOSED_POSITION = "feeder.closedPosition"
    const val FEEDER_MIN_POSITION = "feeder.minPosition"
    const val FEEDER_MAX_POSITION = "feeder.maxPosition"
    const val FEEDER_TRAVEL_SEC = "feeder.travelSec"

    // ---- Depollinator (DepollinatorConfig): left-servo positions, seconds ----
    const val DEPOLLINATOR_STOW_POSITION = "depollinator.stowPosition"
    const val DEPOLLINATOR_DEPLOY_POSITION = "depollinator.deployPosition"
    const val DEPOLLINATOR_MID_POSITION = "depollinator.midPosition"
    const val DEPOLLINATOR_MIN_POSITION = "depollinator.minPosition"
    const val DEPOLLINATOR_MAX_POSITION = "depollinator.maxPosition"
    const val DEPOLLINATOR_TRAVEL_SEC = "depollinator.travelSec"

    // ---- Drive (DriveConfig): strafe power per forward power for equal speed ----
    const val DRIVE_STRAFE_MULTIPLIER = "drive.strafeMultiplier"

    // ---- Drive motor directions (DriveMotorDirections): read by Pedro, DirectMecanum, SafeLeavePark ----
    const val FRONT_LEFT_REVERSED = HardwareNames.Drive.FRONT_LEFT + ".reversed"
    const val FRONT_RIGHT_REVERSED = HardwareNames.Drive.FRONT_RIGHT + ".reversed"
    const val BACK_LEFT_REVERSED = HardwareNames.Drive.BACK_LEFT + ".reversed"
    const val BACK_RIGHT_REVERSED = HardwareNames.Drive.BACK_RIGHT + ".reversed"

    // ---- Pedro (pedroPathing/Constants), written by the AutoTune procedures ----
    const val PEDRO_MAX_FORWARD_VELOCITY = "pedro.maxForwardVelocity"
    const val PEDRO_MAX_STRAFE_VELOCITY = "pedro.maxStrafeVelocity"
    const val PEDRO_NATURAL_FORWARD_DECELERATION = "pedro.naturalForwardDeceleration"
    const val PEDRO_NATURAL_STRAFE_DECELERATION = "pedro.naturalStrafeDeceleration"
    const val PEDRO_HEADING_BRAKE_LINEAR = "pedro.headingBrakeLinear"
    const val PEDRO_HEADING_BRAKE_QUADRATIC = "pedro.headingBrakeQuadratic"
    const val PEDRO_FORESIGHT_HEADING_P = "pedro.foresightHeadingP"
    const val PEDRO_FORWARD_BRAKE_LINEAR = "pedro.forwardBrakeLinear"
    const val PEDRO_FORWARD_BRAKE_QUADRATIC = "pedro.forwardBrakeQuadratic"
    const val PEDRO_STRAFE_BRAKE_LINEAR = "pedro.strafeBrakeLinear"
    const val PEDRO_STRAFE_BRAKE_QUADRATIC = "pedro.strafeBrakeQuadratic"
    const val PEDRO_FORWARD_TRANSLATIONAL_PRIMARY_P = "pedro.forwardTranslationalPrimaryP"
    const val PEDRO_FORWARD_TRANSLATIONAL_SECONDARY_P = "pedro.forwardTranslationalSecondaryP"
    const val PEDRO_STRAFE_TRANSLATIONAL_PRIMARY_P = "pedro.strafeTranslationalPrimaryP"
    const val PEDRO_STRAFE_TRANSLATIONAL_SECONDARY_P = "pedro.strafeTranslationalSecondaryP"
    const val PEDRO_COAST_KV = "pedro.coastKV"
    const val PEDRO_BRAKE_KV = "pedro.brakeKV"
    const val PEDRO_FORESIGHT_TUNED = "pedro.foresightTuned"
    const val PEDRO_FORWARD_ENCODER_REVERSED = "pedro.forwardEncoderReversed"
    const val PEDRO_STRAFE_ENCODER_REVERSED = "pedro.strafeEncoderReversed"
    const val PEDRO_FORWARD_POD_Y = "pedro.forwardPodY"
    const val PEDRO_STRAFE_POD_X = "pedro.strafePodX"
    const val PEDRO_CUSTOM_ENCODER_RESOLUTION_TICKS_PER_MM = "pedro.customEncoderResolutionTicksPerMm"

    /** A Servo Tuner save slot: its menu label and the key it writes. */
    class ServoSlot(val label: String, val key: String)

    /**
     * Servo Tuner slots per servo config name. Turret limits are TURRET degrees, so the tuner
     * converts the captured position through the Turret's mapping before saving them. A servo not
     * listed here has no position any code reads (the right arm and right turret servo follow the
     * left through mirror and trim).
     */
    val SERVO_SLOTS: Map<String, List<ServoSlot>> = mapOf(
        HardwareNames.Gate.SERVO to listOf(
            ServoSlot("open", FEEDER_OPEN_POSITION),
            ServoSlot("closed", FEEDER_CLOSED_POSITION),
            ServoSlot("min", FEEDER_MIN_POSITION),
            ServoSlot("max", FEEDER_MAX_POSITION),
        ),
        HardwareNames.Depollinator.ARM_LEFT to listOf(
            ServoSlot("stow", DEPOLLINATOR_STOW_POSITION),
            ServoSlot("deploy", DEPOLLINATOR_DEPLOY_POSITION),
            ServoSlot("mid", DEPOLLINATOR_MID_POSITION),
            ServoSlot("min", DEPOLLINATOR_MIN_POSITION),
            ServoSlot("max", DEPOLLINATOR_MAX_POSITION),
        ),
        HardwareNames.Turret.SERVO_LEFT to listOf(
            ServoSlot("center", TURRET_CENTER_POSITION),
            ServoSlot("limit min (deg)", TURRET_SOFT_MIN_DEG),
            ServoSlot("limit max (deg)", TURRET_SOFT_MAX_DEG),
        ),
    )

    /** Keys whose value is turret degrees, converted from a captured servo position. */
    val TURRET_DEGREE_KEYS: Set<String> = setOf(TURRET_SOFT_MIN_DEG, TURRET_SOFT_MAX_DEG)

    /** Servo Timing Tune targets: menu label to the key its measured travel feeds. */
    enum class TimingTarget(val label: String, val key: String) {
        FEEDER("feeder (gate)", FEEDER_TRAVEL_SEC),
        DEPOLLINATOR("depollinator (arm)", DEPOLLINATOR_TRAVEL_SEC),

        /** Saved as a speed: |B - A| in turret degrees over the travel time. */
        TURRET("turret (speed estimate)", TURRET_ESTIMATED_SPEED_DEG_PER_SEC),
    }

    /** Motor config name to the registered key for its direction, or null if no code reads one. */
    fun motorReversedKey(motorName: String): String? = when (motorName) {
        HardwareNames.Drive.FRONT_LEFT -> FRONT_LEFT_REVERSED
        HardwareNames.Drive.FRONT_RIGHT -> FRONT_RIGHT_REVERSED
        HardwareNames.Drive.BACK_LEFT -> BACK_LEFT_REVERSED
        HardwareNames.Drive.BACK_RIGHT -> BACK_RIGHT_REVERSED
        HardwareNames.Intake.MOTOR -> INTAKE_REVERSED
        HardwareNames.Shooter.LEFT_MOTOR -> SHOOTER_LEFT_REVERSED
        HardwareNames.Shooter.RIGHT_MOTOR -> SHOOTER_RIGHT_REVERSED
        else -> null
    }

    /** Analog encoder keys (Encoder Zeroer), or null for an encoder no code reads. */
    class EncoderKeys(val inverted: String, val maxVoltage: String, val zeroDeg: String)

    fun encoderKeys(encoderName: String): EncoderKeys? = when (encoderName) {
        HardwareNames.Turret.ENCODER -> EncoderKeys(TURRET_ANALOG_INVERTED, TURRET_ANALOG_MAX_VOLTAGE, TURRET_ANALOG_ZERO_SERVO_DEG)
        else -> null
    }

    val ALL: List<String> = listOf(
        SHOOTER_KS, SHOOTER_KV, SHOOTER_FEEDFORWARD_TUNED, SHOOTER_KA, SHOOTER_KP, SHOOTER_SPINUP_CURRENT_LIMIT_AMPS,
        SHOOTER_LEFT_REVERSED, SHOOTER_RIGHT_REVERSED,
        SHOOTER_JAM_STALL_FRACTION, SHOOTER_STALL_CURRENT_AMPS, SHOOTER_JAM_MIN_AMPS, SHOOTER_JAM_MS, SHOOTER_JAM_BLANKING_MS, SHOOTER_JAM_COOLDOWN_MS,
        SHOOTER_JAM_MAX_RETRIES, SHOOTER_OVERCURRENT_AMPS, SHOOTER_OVERCURRENT_MS,
        SHOT_SLIP_EFFICIENCY, SHOT_LAUNCH_ANGLE_DEG,
        INTAKE_JAM_THRESHOLD_AMPS, INTAKE_JAM_STALL_MS, INTAKE_JAM_BLANKING_MS, INTAKE_REVERSED,
        TURRET_MIRRORED, TURRET_RIGHT_TRIM, TURRET_CENTER_POSITION, TURRET_SOFT_MIN_DEG, TURRET_SOFT_MAX_DEG,
        TURRET_ESTIMATED_SPEED_DEG_PER_SEC, TURRET_ANALOG_INVERTED, TURRET_ANALOG_MAX_VOLTAGE,
        TURRET_ANALOG_ZERO_SERVO_DEG,
        FEEDER_OPEN_POSITION, FEEDER_CLOSED_POSITION, FEEDER_MIN_POSITION, FEEDER_MAX_POSITION, FEEDER_TRAVEL_SEC,
        DEPOLLINATOR_STOW_POSITION, DEPOLLINATOR_DEPLOY_POSITION, DEPOLLINATOR_MID_POSITION,
        DEPOLLINATOR_MIN_POSITION, DEPOLLINATOR_MAX_POSITION, DEPOLLINATOR_TRAVEL_SEC,
        DRIVE_STRAFE_MULTIPLIER,
        FRONT_LEFT_REVERSED, FRONT_RIGHT_REVERSED, BACK_LEFT_REVERSED, BACK_RIGHT_REVERSED,
        PEDRO_MAX_FORWARD_VELOCITY, PEDRO_MAX_STRAFE_VELOCITY, PEDRO_NATURAL_FORWARD_DECELERATION,
        PEDRO_NATURAL_STRAFE_DECELERATION, PEDRO_HEADING_BRAKE_LINEAR, PEDRO_HEADING_BRAKE_QUADRATIC,
        PEDRO_FORESIGHT_HEADING_P, PEDRO_FORWARD_BRAKE_LINEAR, PEDRO_FORWARD_BRAKE_QUADRATIC,
        PEDRO_STRAFE_BRAKE_LINEAR, PEDRO_STRAFE_BRAKE_QUADRATIC, PEDRO_FORWARD_TRANSLATIONAL_PRIMARY_P,
        PEDRO_FORWARD_TRANSLATIONAL_SECONDARY_P, PEDRO_STRAFE_TRANSLATIONAL_PRIMARY_P,
        PEDRO_STRAFE_TRANSLATIONAL_SECONDARY_P, PEDRO_COAST_KV, PEDRO_BRAKE_KV, PEDRO_FORESIGHT_TUNED,
        PEDRO_FORWARD_ENCODER_REVERSED, PEDRO_STRAFE_ENCODER_REVERSED, PEDRO_FORWARD_POD_Y, PEDRO_STRAFE_POD_X,
        PEDRO_CUSTOM_ENCODER_RESOLUTION_TICKS_PER_MM,
    ) + SHOOTER_LUT_DISTANCE + SHOOTER_LUT_RPM

    /**
     * Convert a gain per motor-encoder tick/s (what the flywheel tuner measures) to the Shooter's
     * gain per flywheel rpm. Works for kV, kA (per tick/s^2 to per rpm/s) and kP alike.
     */
    fun perTpsToPerFlywheelRpm(gainPerTps: Double): Double = gainPerTps * FlywheelMath.ticksPerSecFromRpm(1.0)

    fun secToMs(sec: Double): Double = sec * 1000.0
}
