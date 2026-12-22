package org.firstinspires.ftc.teamcode.subsystem

import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.teamcode.core.HardwareNames
import org.firstinspires.ftc.teamcode.core.Robot
import org.firstinspires.ftc.teamcode.testfakes.FakeAnalogInput
import org.firstinspires.ftc.teamcode.testfakes.FakeServo
import org.firstinspires.ftc.teamcode.testfakes.FakeTimeSource
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test
import kotlin.math.abs
import kotlin.math.exp

/**
 * The real [Turret] driving a simulated servo pair that lags its command (first-order lag plus a
 * top speed below both the slew limit and the modeled speed), read back through a simulated Axon
 * analog wire. A lagging servo must never read as a jam.
 */
class TurretSimTest {
    private val clock = FakeTimeSource()
    private val left = FakeServo()
    private val right = FakeServo()
    private val analog = FakeAnalogInput()
    private val hardwareMap = object : HardwareMap(null, null) {
        @Suppress("UNCHECKED_CAST")
        override fun <T : Any?> tryGet(classOrInterface: Class<out T>?, deviceName: String?): T? = when (deviceName) {
            HardwareNames.Turret.SERVO_LEFT -> left as T
            HardwareNames.Turret.SERVO_RIGHT -> right as T
            HardwareNames.Turret.ENCODER -> analog as T
            else -> null
        }
    }

    private val savedSoftMin = TurretConfig.softMinDeg
    private val savedSoftMax = TurretConfig.softMaxDeg
    private val savedFixed = TurretConfig.fixedDeg
    private val savedAnalogInverted = TurretConfig.analogInverted
    private val savedZero = TurretConfig.analogZeroServoDeg

    /** Physical turret angle. */
    private var actualDeg = 0.0
    /** Simulated servo: top speed and lag; [blocked] freezes it. */
    private var servoSpeedDegPerSec = 300.0
    private var servoLagSec = 0.1
    private var blocked = false
    /** Wire the analog as if inverted relative to the config (wrong analogInverted / mirrored servo). */
    private var wireMirrored = false
    private var noise = 0.004

    private lateinit var turret: Turret
    private var sawJam = false

    @Before fun setUp() {
        Robot.warnings // touch the object
        turret = Turret(hardwareMap, clock)
        turret.reset()
    }

    @After fun restore() {
        TurretConfig.softMinDeg = savedSoftMin
        TurretConfig.softMaxDeg = savedSoftMax
        TurretConfig.fixedDeg = savedFixed
        TurretConfig.analogInverted = savedAnalogInverted
        TurretConfig.analogZeroServoDeg = savedZero
    }

    private fun writeAnalog() {
        noise = -noise
        analog.fakeVoltage = TurretFeedbackMonitor.expectedVolts(
            actualDeg, TurretConfig.analogZeroServoDeg, TurretConfig.ratio, TurretConfig.inverted,
            TurretConfig.analogInverted != wireMirrored, TurretConfig.analogMaxVoltage,
        ) + noise
    }

    /** [sec] of 20 ms loops; [each] runs before every loop (aim input). */
    private fun run(sec: Double, each: (() -> Unit)? = null) {
        val end = clock.now + sec
        while (clock.now < end - 1e-9) {
            val dt = 0.02
            clock.advance(dt)
            each?.invoke()
            writeAnalog()
            turret.read()
            turret.update()
            turret.write()
            sawJam = sawJam || turret.jammed
            if (!blocked && turret.started()) {
                val target = turret.mapping.turretDegFor(left.position)
                var move = (target - actualDeg) * (1.0 - exp(-dt / servoLagSec))
                val max = servoSpeedDegPerSec * dt
                move = move.coerceIn(-max, max)
                actualDeg += move
            }
        }
    }

    private fun Turret.started(): Boolean = left.position != 0.0 || right.position != 0.0

    private fun startAt(deg: Double) {
        actualDeg = deg
        run(0.1) // INIT: limp, nothing moves
        turret.start()
    }

    @Test fun startSeedsFromTheFirstAnalogReading() {
        TurretConfig.fixedDeg = 0.0
        startAt(50.0)
        run(0.02)
        // Seeded at 50, then one loop of modeled motion toward the 0 command (8 deg at 400 deg/s).
        assertEquals("estimate starts where the turret is", 50.0 - 8.0, turret.estimatedDeg, 1.0)
        assertEquals("the command is not moved by the reading", 0.0, turret.commandDeg, 1e-9)
        run(2.0)
        assertFalse(sawJam)
        assertFalse(turret.feedbackRejected)
        assertEquals(0.0, actualDeg, 1.0)
    }

    @Test fun laggingServoThroughA355DegreeSwingIsNeverAJam() {
        TurretConfig.softMinDeg = -178.0
        TurretConfig.softMaxDeg = 178.0
        TurretConfig.fixedDeg = 0.0
        startAt(0.0)
        run(1.0)
        TurretConfig.fixedDeg = -177.5
        run(2.0)
        assertTrue("tracked after agreeing at 0 and -177.5", turret.feedback.tracked)
        TurretConfig.fixedDeg = 177.5
        run(0.5)
        assertTrue("servo lags the command mid-swing", abs(turret.commandDeg - actualDeg) > 10.0)
        run(2.5)
        assertFalse(sawJam)
        assertFalse(turret.feedbackRejected)
        assertEquals(177.5, actualDeg, 1.0)
        assertTrue(turret.atTarget)
    }

    @Test fun robotRotatingInAimIsNeverAJam() {
        TurretConfig.fixedDeg = 0.0
        startAt(0.0)
        run(1.0)
        turret.requestedMode = TurretMode.AIM
        var heading = 0.0
        // Target straight left of the field frame; the robot first holds still at -60 deg turret.
        run(1.5) { turret.aimAt(60.0, heading) }
        assertTrue(turret.feedback.tracked)
        // Spin at 120 deg/s for 2 s: the command sweeps 240 deg, the servo lags it.
        run(2.0) {
            heading += 120.0 * 0.02
            turret.aimAt(60.0, heading)
        }
        assertFalse(sawJam)
        assertFalse(turret.feedbackRejected)
        // Rotation stops; something blocks the turret: judging resumes and it is a jam.
        blocked = true
        heading -= 40.0 // short move, no unwind
        run(1.5) { turret.aimAt(60.0, heading) }
        assertTrue(sawJam)
    }

    @Test fun obstructionAfterAgreeingAtCenterIsAJamThatBlocksTheFeed() {
        TurretConfig.fixedDeg = 0.0
        startAt(0.0)
        run(1.0)
        assertFalse(turret.feedback.tracked)
        blocked = true
        TurretConfig.fixedDeg = 15.0
        var openWhileBlocked = false
        run(1.0) { openWhileBlocked = openWhileBlocked || (turret.atTarget && abs(actualDeg - turret.goalDeg) > 5.0) }
        assertTrue(sawJam)
        assertFalse(turret.feedbackRejected)
        assertFalse("feed gate opened on a blocked turret", openWhileBlocked)
        assertFalse(turret.atTarget)
    }

    @Test fun wrongAnalogInversionIsImplausibleWithAHintNotAJam() {
        wireMirrored = true
        TurretConfig.fixedDeg = 0.0
        startAt(0.0)
        run(1.0)
        assertFalse(turret.feedbackRejected)
        TurretConfig.fixedDeg = 40.0
        run(2.0)
        assertFalse(sawJam)
        assertEquals(TurretFeedbackFault.IMPLAUSIBLE, turret.feedback.fault)
        assertEquals(TurretFeedbackHint.MIRRORED, turret.feedback.hint)
        assertTrue(Robot.warnings.any { it.contains("analogInverted") })
    }

    @Test fun wrongAnalogInversionWithACalibratedZeroStillHintsMirrored() {
        TurretConfig.analogZeroServoDeg = 100.0
        wireMirrored = true
        TurretConfig.fixedDeg = 0.0
        startAt(0.0)
        run(1.0)
        TurretConfig.fixedDeg = 40.0
        run(2.0)
        assertFalse(sawJam)
        assertEquals(TurretFeedbackFault.IMPLAUSIBLE, turret.feedback.fault)
        assertEquals(TurretFeedbackHint.MIRRORED, turret.feedback.hint)
    }
}
