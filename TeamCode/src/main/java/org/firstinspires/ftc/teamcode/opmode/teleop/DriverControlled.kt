package org.firstinspires.ftc.teamcode.opmode.teleop

import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.command.vision.VisionRelocalize
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.Automation
import org.firstinspires.ftc.teamcode.core.Globals
import org.firstinspires.ftc.teamcode.core.OpModeBase
import org.firstinspires.ftc.teamcode.core.OpModeGroup
import org.firstinspires.ftc.teamcode.core.Robot
import org.firstinspires.ftc.teamcode.feedback.Feedback
import org.firstinspires.ftc.teamcode.feedback.FeedbackEvent
import org.firstinspires.ftc.teamcode.feedback.IndicatorLights
import org.firstinspires.ftc.teamcode.feedback.IndicatorPalette
import org.firstinspires.ftc.teamcode.field.AimGate
import org.firstinspires.ftc.teamcode.field.AimSolution
import org.firstinspires.ftc.teamcode.field.AimSolver
import org.firstinspires.ftc.teamcode.field.CellRole
import org.firstinspires.ftc.teamcode.field.FieldMap
import org.firstinspires.ftc.teamcode.field.FieldPose
import org.firstinspires.ftc.teamcode.field.HiveTipDetector
import org.firstinspires.ftc.teamcode.field.HiveTracker
import org.firstinspires.ftc.teamcode.field.HiveVoteFilter
import org.firstinspires.ftc.teamcode.field.StartSpot
import org.firstinspires.ftc.teamcode.input.Pad
import org.firstinspires.ftc.teamcode.subsystem.Depollinator
import org.firstinspires.ftc.teamcode.subsystem.Drive
import org.firstinspires.ftc.teamcode.subsystem.Feeder
import org.firstinspires.ftc.teamcode.subsystem.Guarded
import org.firstinspires.ftc.teamcode.subsystem.Health
import org.firstinspires.ftc.teamcode.subsystem.Intake
import org.firstinspires.ftc.teamcode.subsystem.PollenAssist
import org.firstinspires.ftc.teamcode.subsystem.Shooter
import org.firstinspires.ftc.teamcode.subsystem.Turret
import org.firstinspires.ftc.teamcode.subsystem.TurretMode
import org.firstinspires.ftc.teamcode.subsystem.Vision
import org.firstinspires.ftc.teamcode.subsystem.VisionConfig
import org.firstinspires.ftc.teamcode.subsystem.VisionMode

/**
 * Match teleop. One driver on gamepad1; gamepad2 is fallbacks and manual overrides only. The
 * button layout lives in [DriverControls] and docs/CONTROLS.md.
 *
 * Start pose: the auto handoff pose (Globals, written through PoseGuard at auto stop) if valid
 * and fresh, else the alliance's audience-wall start. Field-centric "forward" is the alliance's
 * driver direction. The HIVE state also carries over from auto.
 *
 * Automation off (gamepad1 options+share held): AIM drops to FIXED turret and NEAR/FAR preset
 * speed, intake jam auto-reverse off (intake forced manual), vision relocalization stopped.
 * Driving, manual controls and the at-speed feed interlock keep working.
 */
abstract class DriverControlled : OpModeBase() {
    protected abstract val alliance: Alliance

    override val telemetryIntervalMs: Long = 250L
    override val compactTelemetry: Boolean get() = matchRunning && !debugTelemetry

    private lateinit var driverPad: Pad
    private lateinit var operatorPad: Pad
    private lateinit var controls: DriverControls
    private lateinit var drive: Drive
    private lateinit var intake: Intake
    private lateinit var shooter: Shooter
    private lateinit var feeder: Feeder
    private lateinit var turret: Turret
    private lateinit var depollinator: Depollinator
    private lateinit var vision: Vision
    private lateinit var hive: HiveTracker
    private lateinit var hiveVotes: HiveVoteFilter
    private val tipDetector = HiveTipDetector()
    private lateinit var visionRelocalize: VisionRelocalize

    private val aimSolver = AimSolver()
    private val aim = AimSolution()
    /** Debounced in-range verdict and held rpm (range edges and envelope gaps chatter). */
    private val aimGate = AimGate()
    /** Full shot validity (in range, right side, reachable): gates table speed and feeding. */
    private var aimValid = false

    /**
     * Turret tracking validity: only the pose has to be trustworthy. Being out of range or on the
     * wrong side is ordinary play, so the turret keeps pointing at the CELL instead of dropping to
     * FIXED and signalling a fallback every time.
     */
    private var turretAimValid = false
    private var debugTelemetry = false

    private var feedWanted = false
    private var matchRunning = false
    private var startSec = 0.0
    private var lastShotCount = 0
    private var hiveRestored = false

    private fun nowSec(): Double = System.nanoTime() / 1e9

    override fun onInit() {
        Globals.alliance = alliance
        debugTelemetry = TeleopConfig.debugTelemetry
        driverPad = Pad(gamepad1)
        operatorPad = Pad(gamepad2)
        controls = DriverControls(driverPad, operatorPad)

        val fallback = FieldMap.start(alliance, StartSpot.AUDIENCE_WALL)
        drive = Drive.createForTeleop(hardwareMap, fallback, (TeleopConfig.handoffMaxAgeSec * 1000).toLong())
        drive.setAlliance(alliance)
        Robot.follower = drive.follower
        if (!drive.startedFromHandoff) Robot.warn("no auto pose: started at ${alliance.name} audience wall, hold L3 at the LOADING ZONE")

        intake = Intake(hardwareMap)
        shooter = Shooter(hardwareMap)
        feeder = Feeder(hardwareMap, shooter)
        turret = Turret(hardwareMap)
        depollinator = Depollinator(hardwareMap)
        vision = Vision(hardwareMap)
        Robot.register(drive, intake, shooter, feeder, turret, depollinator, vision)
        visionRelocalize = VisionRelocalize(vision, drive)

        hive = HiveTracker(alliance)
        val saved = Globals.restoreHiveState((TeleopConfig.handoffMaxAgeSec * 1000).toLong())
        hiveRestored = saved != null
        if (saved != null) hive.restore(if (saved.startCellUp) CellRole.START_UP else CellRole.START_DOWN, saved.flips)
        tipDetector.rebase(hive)
        hiveVotes = HiveVoteFilter(alliance)

        Feedback.attach(gamepad1, IndicatorLights.fromConfig(hardwareMap), gamepad2)
        Feedback.setSteady(if (alliance == Alliance.RED) IndicatorPalette.ALLIANCE_RED_RGB else IndicatorPalette.ALLIANCE_BLUE_RGB)
    }

    override fun onStart() {
        matchRunning = true
        startSec = nowSec()
        drive.startTeleop()
        shooter.idleEnabled = TeleopConfig.idleBetweenShots
        lastShotCount = shooter.shotCount
        Robot.scheduler.schedule(visionRelocalize)
    }

    override fun beforeUpdate() {
        val now = nowSec()
        driverPad.read()
        operatorPad.read()
        val c = controls
        c.update(now)

        Automation.disabled = c.automationOff
        if (c.automationToggled) Feedback.signal(FeedbackEvent.FALLBACK_ENGAGED)
        if (c.debugToggleRequested) debugTelemetry = !debugTelemetry
        applyOverrides(c)

        // Drive. POLLEN assist: hold cross to turn toward the nearest POLLEN while translating.
        val assisting = c.pollenAssist && VisionConfig.pollenEnabled && Automation.enabled && vision.usable
        vision.mode = if (assisting) VisionMode.POLLEN else VisionMode.TAGS
        val assistTurn = if (assisting && vision.pollenFresh()) {
            PollenAssist.turn(vision.pollen.txDeg, VisionConfig.assistKpPerDeg, VisionConfig.assistMaxTurn, VisionConfig.assistDeadbandDeg)
        } else {
            Double.NaN
        }
        drive.slowMode = c.slow
        drive.drive(c.forward, c.strafe, PollenAssist.blend(c.turn, assistTurn, VisionConfig.assistOverride))
        if (c.headingResetRequested) {
            drive.resetHeading()
            Feedback.signal(FeedbackEvent.HEADING_RESET)
        }
        if (c.relocalizeRequested) {
            drive.relocalize(relocalizePose())
            Feedback.signal(FeedbackEvent.LOCALIZATION_RESET)
        }

        // Intake and arm
        intake.mode = c.intakeMode
        if (c.depollinatorDeployed) depollinator.deploy() else depollinator.stow()
        depollinator.nudge(c.manualArm)

        // HIVE
        if (c.hiveToggleRequested) hive.manualToggle(now)
        if (Automation.enabled && VisionConfig.tagHeightsEnabled && vision.usable && vision.observedTagCount > 0) {
            VisionConfig.hiveFilter(hiveVotes.config)
            hiveVotes.onFrame(vision.observedTagIds, vision.observedTagZIn, vision.observedTagRangeIn, vision.observedTagCount, now, hive)
        }
        hive.update(now)
        if (tipDetector.update(hive)) signalHiveTipped()

        // Aim
        aimSolver.solve(drive.x, drive.y, drive.headingRad, hive.upCell, aim, drive.velX, drive.velY)
        turretAimValid = aim.posePlausible && drive.poseValid && Automation.enabled
        TeleopConfig.rangeGate(aimGate.config)
        val rawRpm = if (aim.valid) shooter.rpmForDistance(aim.distanceIn, c.preset, aim.approachDeg) else Double.NaN
        // Outside the turret limits the turret parks at a limit and may read on target: never debounced.
        aimGate.update(now, aim.valid, !turretAimValid || aim.status == AimSolver.Status.OUTSIDE_TURRET_LIMITS, rawRpm)
        aimValid = turretAimValid && aimGate.valid
        when (c.effectiveAimMode) {
            AimMode.AIM -> if (c.shooting || TeleopConfig.preAim) {
                turret.requestedMode = TurretMode.AIM
                turret.aimAt(Math.toDegrees(aim.fieldRad) + c.turretTrimDeg, Math.toDegrees(drive.headingRad), turretAimValid)
            } else {
                // Not tracking: hold FIXED on purpose rather than let a stale aim signal a fallback.
                turret.requestedMode = TurretMode.FIXED
            }
            AimMode.FIXED -> turret.requestedMode = TurretMode.FIXED
            AimMode.MANUAL -> turret.requestedMode = TurretMode.MANUAL
        }
        turret.nudge(c.manualTurret)

        // Shooter and gate
        if (c.wantsSpin) {
            shooter.spinTo(c.shotRpm(aimGate.rpm, shooter.rpmFor(c.preset), aimValid))
        } else {
            shooter.stopShot()
        }
        val manualFeedAllowed = c.manualFeedAllowed(shooter.spinUpTimedOut, shooter.openLoop)
        feedWanted = c.feedRequested(aimValid, turret.atTarget, manualFeedAllowed)
        if (feedWanted) feeder.open() else feeder.close()
        // gamepad2 manual feed (only after a spin-up timeout, with the shooter DEGRADED, or with the
        // feeder override on): open as soon as the wheel spins, unless the feeder is turned off.
        feeder.forceManual = c.isForceManual(Override.FEEDER) || (c.manualFeed && manualFeedAllowed)

        if (c.clearFaultsRequested) {
            shooter.clearFault()
            intake.clearFault()
        }
    }

    override fun cycle() {
        val now = nowSec()
        val shots = shooter.shotCount
        if (shots > lastShotCount) {
            Feedback.signal(FeedbackEvent.SHOT_FIRED)
            repeat(shots - lastShotCount) { hive.onShotLanded(now) }
        }
        lastShotCount = shots

        // "Ready" only when the gate will actually open, so the rumble never lies.
        Feedback.report(FeedbackEvent.SHOT_READY, controls.shooting && shooter.canFeed && feedWanted)
        Feedback.report(FeedbackEvent.LOW_BATTERY, Robot.battery.isLow) // once per match (oncePerMatch)
        Feedback.matchTime(TeleopConfig.teleopLengthSec - (now - startSec))

        val visionWanted = Automation.enabled && !controls.isDisabled(Override.VISION)
        val scheduled = Robot.scheduler.isScheduled(visionRelocalize)
        if (visionWanted && !scheduled) Robot.scheduler.schedule(visionRelocalize)
        if (!visionWanted && scheduled) Robot.scheduler.cancel(visionRelocalize)

        Feedback.write()
    }

    override fun onStop() {
        matchRunning = false
        Automation.disabled = false
        if (::hive.isInitialized) Globals.saveHiveState(hive.upRole == CellRole.START_UP, hive.flips)
    }

    private fun applyOverrides(c: DriverControls) {
        apply(intake, c, Override.INTAKE, extraManual = Automation.disabled)
        apply(shooter, c, Override.SHOOTER)
        apply(turret, c, Override.TURRET)
        apply(depollinator, c, Override.DEPOLLINATOR)
        apply(drive, c, Override.DRIVE)
        apply(vision, c, Override.VISION)
        feeder.disabled = c.isDisabled(Override.FEEDER)
    }

    private fun apply(s: Guarded, c: DriverControls, target: Override, extraManual: Boolean = false) {
        s.forceManual = c.isForceManual(target) || extraManual
        s.disabled = c.isDisabled(target)
    }

    /** Our HIVE just TIPPED (seen by vision): the aim target switched CELLS. */
    private fun signalHiveTipped() = Feedback.signal(FeedbackEvent.HIVE_TIPPED)

    private fun relocalizePose(): FieldPose = FieldMap.forAlliance(
        alliance,
        FieldPose(TeleopConfig.relocalizeX, TeleopConfig.relocalizeY, Math.toRadians(TeleopConfig.relocalizeHeadingDeg)),
    )

    override fun telemetry(telemetry: Telemetry) {
        if (!matchRunning) {
            initTelemetry(telemetry)
            return
        }
        driverTelemetry(telemetry)
    }

    private fun initTelemetry(t: Telemetry) {
        t.addLine("${alliance.name} teleop  pose: ${if (drive.startedFromHandoff) "from auto" else "FALLBACK, hold L3 at LOADING ZONE"}  hive: ${if (hiveRestored) "from auto" else "start state"}")
        for (line in CONTROL_HINT) t.addLine(line)
    }

    /** The five match lines: mode, shooter, HIVE, faults, loop. */
    private fun driverTelemetry(t: Telemetry) {
        val c = controls
        t.addLine(
            "${alliance.name} ${c.effectiveAimMode}" +
                (if (c.slow) " SLOW" else "") +
                (if (drive.robotCentric) " ROBOT-CENTRIC" else "") +
                (if (drive.bypassing) " DIRECT DRIVE (hold R3 facing away to re-seed)" else "") +
                (if (Automation.disabled) "  !! AUTOMATION OFF" else ""),
        )
        val ready = if (shooter.canFeed) "READY" else if (c.wantsSpin) "spinning" else "idle"
        val aimNote = if (c.effectiveAimMode == AimMode.AIM && !aimValid) " no aim: ${aim.status}" else ""
        t.addLine(
            "Shot $ready %.0f/%.0f rpm  trim %+.0f rpm %+.1f deg  %s%s".format(
                shooter.measuredRpm, shooter.targetRpm, c.rpmTrim, c.turretTrimDeg, c.preset, aimNote,
            ),
        )
        val role = if (hive.upRole == CellRole.START_UP) "start-up" else "start-down"
        t.addLine(
            "Hive up $role ${hive.upCell.fieldSide}  conf ${hive.confidence(nowSec())}  shots ${hive.shotsInCell}" +
                (if (hive.conflict) "  vision disagrees" else "") +
                (if (!vision.usable) "  no vision" else ""),
        )
        t.addLine("Faults: ${faults()}")
        t.addLine("Loop %.0f Hz  worst %.0f ms".format(loopTimer.hz, loopTimer.worstMs))
    }

    private fun faults(): String {
        val parts = ArrayList<String>()
        for (s in Robot.subsystems) {
            val g = s as? Guarded ?: continue
            if (g.health != Health.OK) parts.add("${s.javaClass.simpleName} ${g.health}")
        }
        if (shooter.spinUpTimedOut) parts.add("spin-up timeout: gp2 R2 feeds")
        else if (shooter.openLoop) parts.add("shooter open loop: gp2 R2 feeds")
        if (Robot.battery.isLow) parts.add("LOW BATT %.1f V".format(Robot.battery.volts))
        if (loopTimer.isSlow) parts.add("SLOW LOOP")
        if (Robot.warnings.isNotEmpty()) parts.add("${Robot.warnings.size} warn")
        return if (parts.isEmpty()) "none" else parts.joinToString(", ")
    }

    private companion object {
        val CONTROL_HINT = arrayOf(
            "L2 intake  L1 unjam  R2 hold SHOOT  R1 slow  hold R3 heading  hold L3 relocalize  hold X pollen",
            "Square aim AIM/FIXED/MANUAL  Triangle arm  dpad L/R turret trim, U/D rpm trim",
            "gp2: L1+btn manual, R1+btn off, dpad U/D FAR/NEAR, Triangle hive, Share clear",
        )
    }
}

@TeleOp(name = "Teleop Red", group = OpModeGroup.MATCH)
class DriverControlledRed : DriverControlled() {
    override val alliance = Alliance.RED
}

@TeleOp(name = "Teleop Blue", group = OpModeGroup.MATCH)
class DriverControlledBlue : DriverControlled() {
    override val alliance = Alliance.BLUE
}
