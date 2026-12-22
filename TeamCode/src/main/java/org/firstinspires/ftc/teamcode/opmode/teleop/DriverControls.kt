package org.firstinspires.ftc.teamcode.opmode.teleop

import com.bylazar.configurables.annotations.Configurable
import org.firstinspires.ftc.teamcode.core.Tunables
import org.firstinspires.ftc.teamcode.field.AimGate
import org.firstinspires.ftc.teamcode.input.Button
import org.firstinspires.ftc.teamcode.input.Pad
import org.firstinspires.ftc.teamcode.subsystem.IntakeMode
import org.firstinspires.ftc.teamcode.subsystem.ShotPreset

/** Driver-control tunables. Keys `teleop.<field>`. Layout is in docs/CONTROLS.md. */
@Configurable
object TeleopConfig {
    @JvmField var turretTrimStepDeg = 1.0
    @JvmField var turretTrimMaxDeg = 10.0
    @JvmField var rpmTrimStep = 50.0
    @JvmField var rpmTrimMax = 400.0

    /** options+share held this long toggles all automation. */
    @JvmField var automationChordSec = 1.0

    /** L3 relocalize and R3 heading reset fire once per hold of at least this long (a bump never resets). */
    @JvmField var resetHoldSec = 0.3

    /** In AIM, R2 feeds only once the turret reports it is on target. */
    @JvmField var feedNeedsTurretOnTarget = true

    /** In AIM, the turret tracks the up CELL even while R2 is released, so shots start sooner. */
    @JvmField var preAim = true

    /** Shooter idles between shots (spun down to [org.firstinspires.ftc.teamcode.subsystem.ShooterConfig.idleRpm]). */
    @JvmField var idleBetweenShots = true

    /** Auto handoff pose and HIVE state older than this are ignored. */
    @JvmField var handoffMaxAgeSec = 180.0

    @JvmField var teleopLengthSec = 120.0

    /**
     * L3 relocalize pose, red-authored (blue is rotated 180 deg): robot back flat against the red
     * side wall (x = 1.47 + 9 in half length), centered on the LOADING ZONE (y 95.9 to 118.6),
     * facing +x. Change if the robot is not 18 in long.
     */
    @JvmField var relocalizeX = 10.47
    @JvmField var relocalizeY = 107.25
    @JvmField var relocalizeHeadingDeg = 0.0

    /** Full subsystem telemetry instead of the 5 driver lines (also toggled by gamepad2 options). */
    @JvmField var debugTelemetry = false

    /**
     * Shot verdict debounce ([AimGate]): a shot counts as in
     * range after [rangeEnterMs] valid, out after [rangeExitMs] invalid, and the verdict never
     * flips faster than [rangeMinToggleMs]. The last valid rpm is held while briefly out.
     */
    @JvmField var rangeEnterMs = 100.0
    @JvmField var rangeExitMs = 250.0
    @JvmField var rangeMinToggleMs = 400.0

    /** Copies the range debounce into [into] (no allocation; called every loop). */
    fun rangeGate(into: AimGate.Config) {
        into.enterMs = rangeEnterMs
        into.exitMs = rangeExitMs
        into.minToggleMs = rangeMinToggleMs
    }

    init {
        Tunables.register("teleop.turretTrimStepDeg", ::turretTrimStepDeg)
        Tunables.register("teleop.turretTrimMaxDeg", ::turretTrimMaxDeg)
        Tunables.register("teleop.rpmTrimStep", ::rpmTrimStep)
        Tunables.register("teleop.rpmTrimMax", ::rpmTrimMax)
        Tunables.register("teleop.automationChordSec", ::automationChordSec)
        Tunables.register("teleop.resetHoldSec", ::resetHoldSec)
        Tunables.register("teleop.feedNeedsTurretOnTarget", ::feedNeedsTurretOnTarget)
        Tunables.register("teleop.preAim", ::preAim)
        Tunables.register("teleop.idleBetweenShots", ::idleBetweenShots)
        Tunables.register("teleop.handoffMaxAgeSec", ::handoffMaxAgeSec)
        Tunables.register("teleop.teleopLengthSec", ::teleopLengthSec)
        Tunables.register("teleop.relocalizeX", ::relocalizeX)
        Tunables.register("teleop.relocalizeY", ::relocalizeY)
        Tunables.register("teleop.relocalizeHeadingDeg", ::relocalizeHeadingDeg)
        Tunables.register("teleop.debugTelemetry", ::debugTelemetry)
        Tunables.register("teleop.rangeEnterMs", ::rangeEnterMs)
        Tunables.register("teleop.rangeExitMs", ::rangeExitMs)
        Tunables.register("teleop.rangeMinToggleMs", ::rangeMinToggleMs)
    }
}

/** Turret fallback ladder the driver cycles with SQUARE. */
enum class AimMode {
    AIM, FIXED, MANUAL;

    val next: AimMode get() = entries[(ordinal + 1) % entries.size]
}

/** Subsystems gamepad2 can force to manual or turn off. */
enum class Override { INTAKE, SHOOTER, TURRET, FEEDER, DEPOLLINATOR, DRIVE, VISION }

/**
 * options+share chord: fires once when both have been held for the hold time, re-arms only after
 * either is released, so holding on never toggles twice. With `b = true` it is a single-button
 * hold (L3 relocalize, R3 heading reset).
 */
class ChordHold {
    private var since = Double.NaN
    private var fired = false

    /** True on the one loop the chord completes. */
    fun update(a: Boolean, b: Boolean, nowSec: Double, holdSec: Double): Boolean {
        if (!(a && b)) {
            since = Double.NaN
            fired = false
            return false
        }
        if (since.isNaN()) since = nowSec
        if (fired || nowSec - since < holdSec) return false
        fired = true
        return true
    }
}

/**
 * Pure driver-control state machine: turns two [Pad]s into intents. No hardware, no subsystem
 * references, so every mapping is unit tested; [DriverControlled] applies the intents.
 *
 * Call [update] once per loop after both pads were read. Edge intents (`*Requested`, toggles)
 * are true for exactly that loop. Trims and modes persist for the whole OpMode.
 */
class DriverControls(private val driver: Pad, private val operator: Pad) {
    private val chord = ChordHold()
    private val headingResetHold = ChordHold()
    private val relocalizeHold = ChordHold()

    // ---- driving (gamepad1) ----
    /** Pedro teleop signs: forward +, strafe left +, turn counter-clockwise +. */
    var forward = 0.0
        private set
    var strafe = 0.0
        private set
    var turn = 0.0
        private set
    var slow = false
        private set

    /** R3 held for [TeleopConfig.resetHoldSec]: true once per hold. */
    var headingResetRequested = false
        private set

    /** L3 held for [TeleopConfig.resetHoldSec]: true once per hold. */
    var relocalizeRequested = false
        private set

    /** Cross held: rotate toward the nearest POLLEN while the left stick translates (when POLLEN vision is on). */
    var pollenAssist = false
        private set

    // ---- scoring (gamepad1) ----
    var intakeMode = IntakeMode.STOP
        private set

    /** R2 held: aim, spin for distance, feed when ready. */
    var shooting = false
        private set

    /** The driver's choice on the fallback ladder. See [effectiveAimMode] for what runs. */
    var aimMode = AimMode.AIM
        private set
    var aimModeChanged = false
        private set
    var turretTrimDeg = 0.0
        private set
    var rpmTrim = 0.0
        private set
    var depollinatorDeployed = false
        private set

    // ---- automation kill switch (gamepad1 options+share) ----
    var automationOff = false
        private set
    var automationToggled = false
        private set

    // ---- gamepad2 ----
    var preset = ShotPreset.NEAR
        private set

    /** Manual turret stick, positive counter-clockwise. Used in MANUAL. */
    var manualTurret = 0.0
        private set

    /** Manual depollinator stick (only acts while that subsystem is forced manual). */
    var manualArm = 0.0
        private set

    /** gamepad2 L2 held: spin the shooter at the preset without gamepad1. */
    var manualSpin = false
        private set

    /**
     * gamepad2 R2 held: open the gate as soon as the wheel is spinning, at speed or not. Acts only
     * while [manualFeedAllowed].
     */
    var manualFeed = false
        private set
    var hiveToggleRequested = false
        private set
    var clearFaultsRequested = false
        private set
    var debugToggleRequested = false
        private set

    private val forceManual = BooleanArray(Override.entries.size)
    private val disabled = BooleanArray(Override.entries.size)

    fun isForceManual(target: Override): Boolean = forceManual[target.ordinal]

    fun isDisabled(target: Override): Boolean = disabled[target.ordinal]

    /**
     * What the turret actually runs: with automation off, AIM drops to FIXED (MANUAL stays MANUAL).
     */
    val effectiveAimMode: AimMode
        get() = if (automationOff && aimMode == AimMode.AIM) AimMode.FIXED else aimMode

    /** Shooter wanted this loop (gamepad1 SHOOT or gamepad2 manual spin). */
    val wantsSpin: Boolean get() = shooting || manualSpin

    /**
     * gamepad2 manual feed is a fallback, not a second trigger: allowed only after the shooter
     * timed out spinning up, while it runs DEGRADED (open loop), or with the FEEDER override on.
     */
    fun manualFeedAllowed(spinUpTimedOut: Boolean, shooterDegraded: Boolean): Boolean =
        spinUpTimedOut || shooterDegraded || isForceManual(Override.FEEDER)

    fun update(nowSec: Double) {
        updateDriver(nowSec)
        updateOperator()
    }

    /**
     * Gate request for the gamepad1 SHOOT path. In AIM the shot must also be valid and, if
     * [TeleopConfig.feedNeedsTurretOnTarget], the turret settled. The [org.firstinspires.ftc.teamcode.subsystem.Feeder]
     * still adds its own at-speed interlock on top of this. gamepad2 manual feed counts only when
     * [manualFeedAllowed] (see [DriverControls.manualFeedAllowed]).
     */
    fun feedRequested(aimValid: Boolean, turretOnTarget: Boolean, manualFeedAllowed: Boolean = false): Boolean {
        if (manualFeed && manualFeedAllowed) return true
        if (!shooting) return false
        if (effectiveAimMode != AimMode.AIM) return true
        return aimValid && (turretOnTarget || !TeleopConfig.feedNeedsTurretOnTarget)
    }

    /**
     * Flywheel target: the distance table in a valid AIM, else the gamepad2 preset; plus the
     * driver's trim. Never below zero.
     */
    fun shotRpm(tableRpm: Double, presetRpm: Double, aimValid: Boolean): Double {
        val useTable = effectiveAimMode == AimMode.AIM && aimValid && tableRpm.isFinite() && tableRpm > 0.0
        return ((if (useTable) tableRpm else presetRpm) + rpmTrim).coerceAtLeast(0.0)
    }

    private fun updateDriver(nowSec: Double) {
        val p = driver
        forward = p.leftStick.y.value
        strafe = -p.leftStick.x.value
        turn = -p.rightStick.x.value
        slow = p.r1.isDown
        pollenAssist = p.cross.isDown
        headingResetRequested = headingResetHold.update(p.r3.isDown, true, nowSec, TeleopConfig.resetHoldSec)
        relocalizeRequested = relocalizeHold.update(p.l3.isDown, true, nowSec, TeleopConfig.resetHoldSec)

        // Outtake wins over intake: it is the unjam.
        intakeMode = when {
            p.l1.isDown -> IntakeMode.OUT
            p.l2.isDown -> IntakeMode.IN
            else -> IntakeMode.STOP
        }
        shooting = p.r2.isDown

        aimModeChanged = p.square.pressed
        if (aimModeChanged) aimMode = aimMode.next
        if (p.triangle.pressed) depollinatorDeployed = !depollinatorDeployed

        val trimStep = TeleopConfig.turretTrimStepDeg
        val trimMax = TeleopConfig.turretTrimMaxDeg
        if (p.dpadLeft.pressed) turretTrimDeg = (turretTrimDeg + trimStep).coerceIn(-trimMax, trimMax)
        if (p.dpadRight.pressed) turretTrimDeg = (turretTrimDeg - trimStep).coerceIn(-trimMax, trimMax)
        val rpmMax = TeleopConfig.rpmTrimMax
        if (p.dpadUp.pressed) rpmTrim = (rpmTrim + TeleopConfig.rpmTrimStep).coerceIn(-rpmMax, rpmMax)
        if (p.dpadDown.pressed) rpmTrim = (rpmTrim - TeleopConfig.rpmTrimStep).coerceIn(-rpmMax, rpmMax)

        automationToggled = chord.update(p.options.isDown, p.share.isDown, nowSec, TeleopConfig.automationChordSec)
        if (automationToggled) automationOff = !automationOff
    }

    private fun updateOperator() {
        val p = operator
        manualTurret = -p.rightStick.x.value
        manualArm = p.leftStick.y.value
        manualSpin = p.l2.isDown
        manualFeed = p.r2.isDown

        val manualModifier = p.l1.isDown
        val offModifier = p.r1.isDown
        val modified = manualModifier || offModifier

        hiveToggleRequested = !modified && p.triangle.pressed
        clearFaultsRequested = !modified && p.share.pressed
        debugToggleRequested = !modified && p.options.pressed
        if (!modified && p.dpadUp.pressed) preset = ShotPreset.FAR
        if (!modified && p.dpadDown.pressed) preset = ShotPreset.NEAR

        if (!modified) return
        val flags = if (offModifier) disabled else forceManual
        toggleOn(p.cross.pressed, flags, Override.INTAKE)
        toggleOn(p.circle.pressed, flags, Override.SHOOTER)
        toggleOn(p.square.pressed, flags, Override.TURRET)
        toggleOn(p.triangle.pressed, flags, Override.FEEDER)
        toggleOn(p.dpadUp.pressed, flags, Override.DEPOLLINATOR)
        toggleOn(p.dpadDown.pressed, flags, Override.DRIVE)
        toggleOn(p.dpadLeft.pressed, flags, Override.VISION)
    }

    private fun toggleOn(pressed: Boolean, flags: BooleanArray, target: Override) {
        if (pressed) flags[target.ordinal] = !flags[target.ordinal]
    }
}
