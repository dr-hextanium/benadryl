package org.firstinspires.ftc.teamcode.core

/**
 * Every robot configuration name, in one place. Nothing else in TeamCode may contain a hardware
 * name string literal.
 *
 * Device list from docs/CAD.md: 8 motors (4 drive, intake, spare, 2 shooter), 5 servos (2 turret,
 * feed gate, 2 Depollinator), Pinpoint, Limelight 3A, optional light. Make the Driver Station
 * configuration use exactly these names; one object per subsystem.
 */
object HardwareNames {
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

        /** Optional Axon analog feedback on an analog port. */
        const val ENCODER = "turretEncoder"
    }

    /** Intake stopper Axon that gates POLLEN into the flywheel. */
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

    /** Optional indicator light. */
    object Lights {
        const val LED = "led"
    }
}
