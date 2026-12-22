package org.firstinspires.ftc.teamcode.opmode.teleop

import org.firstinspires.ftc.teamcode.input.FakeClock
import org.firstinspires.ftc.teamcode.input.Pad
import org.firstinspires.ftc.teamcode.input.PadSnapshot
import org.firstinspires.ftc.teamcode.input.PadSource
import org.firstinspires.ftc.teamcode.input.PadTuning
import org.firstinspires.ftc.teamcode.input.StickShape
import org.firstinspires.ftc.teamcode.subsystem.IntakeMode
import org.firstinspires.ftc.teamcode.subsystem.ShotPreset
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test

class DriverControlsTest {
    private val clock = FakeClock()
    private val gp1 = PadSnapshot()
    private val gp2 = PadSnapshot()
    private val linear = PadTuning(leftStick = StickShape(0.0, 0.0), rightStick = StickShape(0.0, 0.0))
    private val driver = Pad(source(gp1), clock, linear)
    private val operator = Pad(source(gp2), clock, linear)
    private val controls = DriverControls(driver, operator)

    private fun source(state: PadSnapshot) = PadSource { into ->
        into.cross = state.cross; into.circle = state.circle; into.square = state.square; into.triangle = state.triangle
        into.l1 = state.l1; into.r1 = state.r1; into.l3 = state.l3; into.r3 = state.r3
        into.share = state.share; into.options = state.options
        into.dpadUp = state.dpadUp; into.dpadDown = state.dpadDown; into.dpadLeft = state.dpadLeft; into.dpadRight = state.dpadRight
        into.l2 = state.l2; into.r2 = state.r2
        into.leftX = state.leftX; into.leftY = state.leftY; into.rightX = state.rightX; into.rightY = state.rightY
    }

    private fun step(dt: Double = 0.02) {
        clock.advance(dt)
        driver.read()
        operator.read()
        controls.update(clock.now)
    }

    /** Press and release a button over two loops. */
    private fun tap(set: (Boolean) -> Unit) {
        set(true); step()
        set(false); step()
    }

    @Before
    fun defaults() {
        TeleopConfig.turretTrimStepDeg = 1.0
        TeleopConfig.turretTrimMaxDeg = 3.0
        TeleopConfig.rpmTrimStep = 50.0
        TeleopConfig.rpmTrimMax = 100.0
        TeleopConfig.automationChordSec = 1.0
        TeleopConfig.feedNeedsTurretOnTarget = true
        TeleopConfig.resetHoldSec = 0.3
    }

    @Test
    fun sticksMapToPedroSigns() {
        gp1.leftY = 0.5; gp1.leftX = 0.25; gp1.rightX = 0.4
        step()
        assertEquals(0.5, controls.forward, 1e-9)
        assertEquals(-0.25, controls.strafe, 1e-9)
        assertEquals(-0.4, controls.turn, 1e-9)
    }

    @Test
    fun crossHeldIsPollenAssistAndOperatorCrossIsNot() {
        assertFalse(controls.pollenAssist)
        gp1.cross = true; step()
        assertTrue(controls.pollenAssist)
        step()
        assertTrue("held, not a tap", controls.pollenAssist)
        gp1.cross = false; step()
        assertFalse(controls.pollenAssist)
        gp2.cross = true; step()
        assertFalse(controls.pollenAssist)
    }

    @Test
    fun outtakeWinsOverIntake() {
        gp1.l2 = 1.0; step()
        assertEquals(IntakeMode.IN, controls.intakeMode)
        gp1.l1 = true; step()
        assertEquals(IntakeMode.OUT, controls.intakeMode)
        gp1.l1 = false; gp1.l2 = 0.0; step()
        assertEquals(IntakeMode.STOP, controls.intakeMode)
    }

    @Test
    fun squareCyclesTheFallbackLadderAndWraps() {
        assertEquals(AimMode.AIM, controls.aimMode)
        tap { gp1.square = it }
        assertEquals(AimMode.FIXED, controls.aimMode)
        tap { gp1.square = it }
        assertEquals(AimMode.MANUAL, controls.aimMode)
        tap { gp1.square = it }
        assertEquals(AimMode.AIM, controls.aimMode)
    }

    @Test
    fun trimsStepClampAndPersistAcrossShots() {
        repeat(5) { tap { gp1.dpadLeft = it } }
        assertEquals(3.0, controls.turretTrimDeg, 1e-9)
        tap { gp1.dpadRight = it }
        assertEquals(2.0, controls.turretTrimDeg, 1e-9)
        repeat(3) { tap { gp1.dpadDown = it } }
        assertEquals(-100.0, controls.rpmTrim, 1e-9)
        gp1.r2 = 1.0; step(); gp1.r2 = 0.0; step()
        assertEquals(2.0, controls.turretTrimDeg, 1e-9)
        assertEquals(-100.0, controls.rpmTrim, 1e-9)
    }

    @Test
    fun automationChordTogglesOncePerHold() {
        gp1.options = true; gp1.share = true
        step(0.5)
        assertFalse(controls.automationOff)
        var toggles = 0
        repeat(100) {
            step(0.05)
            if (controls.automationToggled) toggles++
        }
        assertEquals(1, toggles)
        assertTrue(controls.automationOff)

        gp1.share = false; step()
        gp1.share = true
        repeat(30) { step(0.05) }
        assertFalse(controls.automationOff)
    }

    @Test
    fun oneButtonOfTheChordAloneDoesNothing() {
        gp1.options = true
        repeat(100) { step(0.05) }
        assertFalse(controls.automationOff)
    }

    @Test
    fun automationOffDropsAimToFixedButKeepsManual() {
        gp1.options = true; gp1.share = true
        repeat(30) { step(0.05) }
        gp1.options = false; gp1.share = false; step()
        assertEquals(AimMode.AIM, controls.aimMode)
        assertEquals(AimMode.FIXED, controls.effectiveAimMode)
        tap { gp1.square = it }
        tap { gp1.square = it }
        assertEquals(AimMode.MANUAL, controls.effectiveAimMode)
    }

    @Test
    fun aimFeedsOnlyWithValidAimAndSettledTurret() {
        assertFalse(controls.feedRequested(aimValid = true, turretOnTarget = true))
        gp1.r2 = 1.0; step()
        assertFalse(controls.feedRequested(aimValid = false, turretOnTarget = true))
        assertFalse(controls.feedRequested(aimValid = true, turretOnTarget = false))
        assertTrue(controls.feedRequested(aimValid = true, turretOnTarget = true))
        gp1.r2 = 0.0; step()
        assertFalse(controls.feedRequested(aimValid = true, turretOnTarget = true))
    }

    @Test
    fun fixedModeFeedsWithoutAim() {
        tap { gp1.square = it }
        gp1.r2 = 1.0; step()
        assertTrue(controls.feedRequested(aimValid = false, turretOnTarget = false))
    }

    @Test
    fun gamepad2ManualFeedOnlyWhenAllowed() {
        gp2.r2 = 1.0; step()
        assertFalse(controls.feedRequested(aimValid = false, turretOnTarget = false))
        assertFalse(controls.feedRequested(aimValid = false, turretOnTarget = false, manualFeedAllowed = false))
        assertTrue(controls.feedRequested(aimValid = false, turretOnTarget = false, manualFeedAllowed = true))
    }

    @Test
    fun manualFeedAllowedOnTimeoutDegradedOrFeederOverride() {
        assertFalse(controls.manualFeedAllowed(spinUpTimedOut = false, shooterDegraded = false))
        assertTrue(controls.manualFeedAllowed(spinUpTimedOut = true, shooterDegraded = false))
        assertTrue(controls.manualFeedAllowed(spinUpTimedOut = false, shooterDegraded = true))
        gp2.l1 = true; step()
        tap { gp2.triangle = it }
        gp2.l1 = false; step()
        assertTrue(controls.isForceManual(Override.FEEDER))
        assertTrue(controls.manualFeedAllowed(spinUpTimedOut = false, shooterDegraded = false))
    }

    @Test
    fun shotRpmUsesTableOnlyInValidAimPlusTrim() {
        tap { gp1.dpadUp = it }
        assertEquals(2550.0, controls.shotRpm(2500.0, 2600.0, aimValid = true), 1e-9)
        assertEquals(2650.0, controls.shotRpm(2500.0, 2600.0, aimValid = false), 1e-9)
        assertEquals(2650.0, controls.shotRpm(Double.NaN, 2600.0, aimValid = true), 1e-9)
        tap { gp1.square = it }
        assertEquals(2650.0, controls.shotRpm(2500.0, 2600.0, aimValid = true), 1e-9)
    }

    @Test
    fun gamepad2PresetsAndModifiedOverrides() {
        tap { gp2.dpadUp = it }
        assertEquals(ShotPreset.FAR, controls.preset)

        gp2.l1 = true; step()
        tap { gp2.cross = it }
        assertTrue(controls.isForceManual(Override.INTAKE))
        tap { gp2.dpadUp = it }
        assertTrue(controls.isForceManual(Override.DEPOLLINATOR))
        assertEquals("modified dpad is not a preset", ShotPreset.FAR, controls.preset)
        gp2.l1 = false; step()

        gp2.r1 = true; step()
        tap { gp2.circle = it }
        assertTrue(controls.isDisabled(Override.SHOOTER))
        assertFalse(controls.isForceManual(Override.SHOOTER))
        tap { gp2.circle = it }
        assertFalse(controls.isDisabled(Override.SHOOTER))
        gp2.r1 = false; step()
    }

    @Test
    fun hiveToggleIsAnEdgeAndNotWhileModified() {
        gp2.triangle = true; step()
        assertTrue(controls.hiveToggleRequested)
        step()
        assertFalse(controls.hiveToggleRequested)
        gp2.triangle = false; gp2.l1 = true; step()
        gp2.triangle = true; step()
        assertFalse(controls.hiveToggleRequested)
        assertTrue(controls.isForceManual(Override.FEEDER))
    }

    @Test
    fun headingResetAndRelocalizeIgnoreATap() {
        var fired = false
        gp1.r3 = true; gp1.l3 = true
        repeat(5) {
            step()
            fired = fired || controls.headingResetRequested || controls.relocalizeRequested
        }
        gp1.r3 = false; gp1.l3 = false; step()
        assertFalse(fired)
    }

    @Test
    fun headingResetAndRelocalizeFireOncePerHold() {
        var resets = 0
        var relocalizes = 0
        gp1.r3 = true; gp1.l3 = true
        repeat(60) {
            step()
            if (controls.headingResetRequested) resets++
            if (controls.relocalizeRequested) relocalizes++
        }
        assertEquals(1, resets)
        assertEquals(1, relocalizes)
        gp1.r3 = false; gp1.l3 = false; step()
        gp1.r3 = true
        repeat(20) {
            step()
            if (controls.headingResetRequested) resets++
        }
        assertEquals(2, resets)
    }

    @Test
    fun triangleTogglesDepollinator() {
        tap { gp1.triangle = it }
        assertTrue(controls.depollinatorDeployed)
        tap { gp1.triangle = it }
        assertFalse(controls.depollinatorDeployed)
    }
}
