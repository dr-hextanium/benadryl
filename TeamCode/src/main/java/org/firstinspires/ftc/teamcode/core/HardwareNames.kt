package org.firstinspires.ftc.teamcode.core

/**
 * Every robot configuration name, in one place. Nothing else in TeamCode may contain a hardware
 * name string literal.
 *
 * Device list from docs/CAD.md: 8 motors (4 drive, intake, spare, 2 shooter), 5 servos (2 turret,
 * feed gate, 2 Depollinator), Pinpoint, Limelight 3A, turret analog feedback. config/benadryl.xml
 * is the Robot Controller configuration with exactly these names (HardwareConfigTest enforces it);
 * docs/WIRING.md is the port table. One object per subsystem.
 */
object HardwareNames {
    /**
     * goBILDA 6000 rpm bare motors, 28 CPR (owner, Dec 21), 14:1 belts. The SDK has no bare-motor
     * type; the configuration uses goBILDA5202SeriesMotor, whose rated ticks/s (about 2786) matches
     * 6000 rpm x 28 CPR (2800). Its ticksPerRev does not, so never read ticksPerRev from these.
     */
    object Drive {
        const val FRONT_LEFT = "frontLeft"
        const val FRONT_RIGHT = "frontRight"
        const val BACK_LEFT = "backLeft"
        const val BACK_RIGHT = "backRight"
    }

    object Odometry {
        const val PINPOINT = "pinpoint"
    }

    object Intake {
        const val MOTOR = "intake"
    }

    /** The 8th motor (rear-low 6000 rpm, CAD open question 2). Unused until its role is known. */
    object Spare {
        const val MOTOR = "spareMotor"
    }

    object Shooter {
        const val LEFT_MOTOR = "shooterLeft"
        const val RIGHT_MOTOR = "shooterRight"
    }

    object Turret {
        const val SERVO_LEFT = "turretLeft"
        const val SERVO_RIGHT = "turretRight"

        /** Axon analog feedback (left turret servo's feedback wire) on an analog port. */
        const val ENCODER = "turretEncoder"
    }

    /** Intake stopper Axon: the metering gate that lets POLLEN into the turret chute one at a time. */
    object Gate {
        const val SERVO = "gate"
    }

    object Depollinator {
        const val ARM_LEFT = "armLeft"
        const val ARM_RIGHT = "armRight"
    }

    object Vision {
        const val LIMELIGHT = "limelight"
    }

    @Deprecated("Renamed to Shooter", ReplaceWith("HardwareNames.Shooter"))
    object Launcher {
        const val LEFT_MOTOR = Shooter.LEFT_MOTOR
        const val RIGHT_MOTOR = Shooter.RIGHT_MOTOR
    }

    @Deprecated("The feed device is the gate servo", ReplaceWith("HardwareNames.Gate"))
    object Feeder {
        const val SERVO = Gate.SERVO
    }

    /** Indicator light. Benadryl has none (FeedbackConfig.robotLightEnabled = false); not in config/benadryl.xml. */
    object Lights {
        const val LED = "led"
    }
}
