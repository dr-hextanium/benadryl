package org.firstinspires.ftc.teamcode.auto.sim

import org.firstinspires.ftc.teamcode.auto.AutoPaths
import org.firstinspires.ftc.teamcode.auto.AutoTargets
import org.firstinspires.ftc.teamcode.auto.AutoTiming
import org.firstinspires.ftc.teamcode.auto.ShotEnvelope
import org.firstinspires.ftc.teamcode.auto.builder.AutoConfig
import org.firstinspires.ftc.teamcode.auto.builder.AutoStep
import org.firstinspires.ftc.teamcode.auto.builder.HiveTarget
import org.firstinspires.ftc.teamcode.auto.builder.PickupSpot
import org.firstinspires.ftc.teamcode.auto.builder.Preset
import org.firstinspires.ftc.teamcode.auto.builder.Presets
import org.firstinspires.ftc.teamcode.auto.builder.StartPosition
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.field.CellRole
import org.firstinspires.ftc.teamcode.field.FieldSide
import org.junit.Test
import java.io.File

/**
 * Regenerates docs/AUTO.md: `AUTO_REPORT=1 ./gradlew :TeamCode:testDebugUnitTest --tests '*AutoSimReport*'`.
 * Skipped otherwise (it runs tens of thousands of simulated autos).
 */
class AutoSimReport {
    private fun f0(v: Double) = if (v.isFinite()) "%.0f".format(v) else "-"
    private fun f1(v: Double) = "%.1f".format(v)

    /** Legal distance intervals at [approachDeg] (1 in steps), e.g. "36-64, 75-134"; "none". */
    private fun legalIntervals(m: org.firstinspires.ftc.teamcode.control.ShotModel, approachDeg: Double): String {
        val parts = ArrayList<String>()
        var start = Double.NaN
        var last = Double.NaN
        var d = 20.0
        while (d <= 175.0) {
            if (m.isLegal(d, approachDeg)) {
                if (start.isNaN()) start = d
                last = d
            } else if (!start.isNaN()) {
                parts += "%.0f-%.0f".format(start, last)
                start = Double.NaN
            }
            d += 1.0
        }
        if (!start.isNaN()) parts += "%.0f-%.0f".format(start, last)
        return if (parts.isEmpty()) "none" else parts.joinToString(", ")
    }
    private fun f2(v: Double) = "%.2f".format(v)
    private fun stepsText(steps: List<AutoStep>) = steps.joinToString(" > ") { it.label }
    private fun params(p: Preset) = if (p.needsTuning) SimParams.TUNED else SimParams.UNTUNED

    @Test
    fun write() {
        if (System.getenv("AUTO_REPORT") == null) return
        val md = StringBuilder()
        val presets = Preset.values().filter { it != Preset.CUSTOM }
        val runs = 300
        val fts = AutoTiming.firstTipShots

        fun presetRows(): String {
            val sb = StringBuilder()
            sb.append("| Preset | Start (red frame) | Steps | Exp. pts | P10 | TIP rate | LEAVE / PARK | Mean / worst time (s) | G402 / keep-out margin (in) | Head start | Down-CELL risk | Max safe delay (s) |\n")
            sb.append("|---|---|---|---|---|---|---|---|---|---|---|---|\n")
            for (p in presets) {
                val start = p.defaultStart(Alliance.RED)!!
                val steps = Presets.stepsFor(p)
                val config = AutoConfig(start, 0.0, p, steps)
                val sc = Scenario.of(Alliance.RED, config)
                val st = SimEval.evaluate(Alliance.RED, config, sc, params(p), runs, fts)
                val cand = StartCandidate(p.name, sc.start, sc.leave)
                val delay = if (steps.first() is AutoStep.Wait) "-" else f1(AutoOptimizer.maxSafeDelay(p, steps, cand, params(p), fts, 40))
                sb.append("| ${p.label} | ${start.label} ${cand.describe()} | ${stepsText(steps)} | ${f2(st.meanPoints)} | ${f1(st.p10Points)} | ${f2(st.tipRate)} | ${f2(st.leaveRate)} / ${f2(st.parkRate)} | ${f1(st.meanFinish)} / ${f1(st.worstFinish)} | ${f1(st.minG402)} / ${f1(st.minKeepOut)} | ${f2(st.meanHeadStart)} | ${f2(st.downCellRate)} | $delay |\n")
            }
            return sb.toString()
        }

        fun startRows(): Triple<String, Int, List<String>> {
            val cands = AutoOptimizer.startCandidates()
            val sb = StringBuilder()
            val best = ArrayList<String>()
            sb.append("| Preset | Side | Rank | Start (red frame) | Exp. pts | Worst time (s) | G402 / keep-out margin (in) |\n|---|---|---|---|---|---|---|\n")
            for (p in listOf(Preset.LEAVE_PARK, Preset.PRELOAD_TIP_PARK, Preset.GARDEN_TIP_PARK)) {
                var top: Ranked? = null
                for (side in FieldSide.values()) {
                    val r = AutoOptimizer.rankStarts(p, Presets.stepsFor(p), cands.filter { it.side == side }, params(p), fts, quickRuns = 16, keep = 4, fullRuns = 150)
                    r.take(3).forEachIndexed { i, x ->
                        sb.append("| ${p.label} | $side | ${i + 1} | ${x.candidate.describe()} | ${f2(x.stats.meanPoints)} | ${f1(x.stats.worstFinish)} | ${f1(x.stats.minG402)} / ${f1(x.stats.minKeepOut)} |\n")
                    }
                    val first = r.firstOrNull()
                    if (first != null && (top == null || AutoOptimizer.order.compare(first, top) < 0)) top = first
                }
                if (top != null) best += "${p.label}: ${top.candidate.side} half, **${top.candidate.describe()}**, ${f2(top.stats.meanPoints)} expected points, worst ${f1(top.stats.worstFinish)} s."
            }
            return Triple(sb.toString(), cands.size, best)
        }

        val m = org.firstinspires.ftc.teamcode.control.ShotEnvelope.model
        val upPts = ShotEnvelope.safeFacingPoints(Alliance.RED, CellRole.START_UP, 1.0)
        val downPts = ShotEnvelope.safeFacingPoints(Alliance.RED, CellRole.START_DOWN, 1.0)
        val farUp = upPts.maxOf { it[0] }
        val farDown = downPts.maxOf { it[0] }
        val reachUp = ShotEnvelope.reachableEnvelope(upPts)
        val reachDown = ShotEnvelope.reachableEnvelope(downPts)

        // ---- shot model tables ----
        val envRows = StringBuilder()
        val slips = doubleArrayOf(0.35, 0.40, 0.45, 0.50, 0.55, 0.60, 0.65, 0.70, 0.75)
        val angles = doubleArrayOf(55.0, 56.0, 57.0, 58.0, 59.0, 60.0, 61.0)
        envRows.append("| Slip \\ launch | " + angles.joinToString(" | ") { "%.0f deg".format(it) } + " |\n")
        envRows.append("|---|" + angles.joinToString("") { "---|" } + "\n")
        val reachRowsTable = StringBuilder(envRows.toString())
        AutoSimCiTest.withModel({}) {
            for (sl in slips) {
                val a1 = StringBuilder("| ${f2(sl)} |")
                val a2 = StringBuilder("| ${f2(sl)} |")
                for (a in angles) {
                    m.slipEfficiency = sl
                    m.launchAngleDeg = a
                    a1.append(" ${legalIntervals(m, 0.0)} |")
                    val r = ShotEnvelope.reachableEnvelope(upPts)
                    a2.append(if (r[0].isNaN()) " none |" else " ${f0(r[0])}-${f0(r[1])} |")
                }
                envRows.append(a1).append("\n")
                reachRowsTable.append(a2).append("\n")
            }
        }
        val windowRows = StringBuilder("| Distance (in) | Window straight on (rpm) | Center | Width | Width 45 deg off-axis |\n|---|---|---|---|---|\n")
        var dd = 35.0
        while (dd <= 150.0) {
            val lo = m.windowLowRpm(dd)
            val hi = m.windowHighRpm(dd)
            windowRows.append("| ${f0(dd)} | ${if (lo.isFinite() && hi > lo) "${f0(lo)}-${f0(hi)}" else "none"} | ${f0(m.flywheelRpm(dd))} | ${f0(m.windowWidthRpm(dd))} | ${f0(m.windowWidthRpm(dd, 45.0))} |\n")
            dd += if (dd < 70.0) 5.0 else 10.0
        }
        val eRows = StringBuilder("| Wall restitution | Straight-on envelope (in) | Reachable from our half (in) | Window at 50 in (rpm) |\n|---|---|---|---|\n")
        AutoSimCiTest.withModel({}) {
            for (e in doubleArrayOf(0.0, 0.3, 0.5, 0.7, 0.9)) {
                m.wallRestitution = e
                val r = ShotEnvelope.reachableEnvelope(upPts)
                eRows.append("| ${f1(e)} | ${legalIntervals(m, 0.0)} | ${if (r[0].isNaN()) "none" else "${f0(r[0])}-${f0(r[1])}"} | ${f0(m.windowWidthRpm(50.0))} |\n")
            }
        }

        val defaultRows = presetRows()
        val (startTable, candCount, bestStarts) = startRows()
        val shotPoses = CellRole.values().joinToString("; ") { r ->
            val pose = AutoTargets.shoot(Alliance.RED, r)
            if (pose == null) "$r none" else {
                val cell = org.firstinspires.ftc.teamcode.field.FieldMap.cellOpening(Alliance.RED, r)
                "$r (%.1f, %.1f), %.0f in, %.0f deg off-axis, %.0f rpm window".format(
                    pose.x, pose.y, ShotEnvelope.distanceIn(pose.x, pose.y, cell), ShotEnvelope.approachDeg(pose.x, pose.y, cell),
                    m.windowWidthRpm(ShotEnvelope.distanceIn(pose.x, pose.y, cell), ShotEnvelope.approachDeg(pose.x, pose.y, cell)),
                )
            }
        }

        val orderRows = StringBuilder()
        val ftsRows = StringBuilder()
        val P = AutoStep.ScorePreload(HiveTarget.AUTO)
        val T = AutoStep.TipHive(HiveTarget.AUTO)
        val G = AutoStep.Collect(PickupSpot.GARDEN)
        val S = AutoStep.Collect(PickupSpot.SPILL_FIRST_TIP)
        val L = AutoStep.Collect(PickupSpot.LOADING_ZONE)
        val K = AutoStep.Park
        val orders = listOf(
            listOf(P, K), listOf(P, G, T, K), listOf(P, L, T, K), listOf(P, T, G, T, K), listOf(P, G, T, L, T, K),
            listOf(P, S, T, K), listOf(P, S, T, G, T, K), listOf(P, G, T, S, T, K), listOf(P, Wait1, S, T, G, T, K),
        )
        val c = StartCandidate("aud", AutoTargets.start(Alliance.RED, StartPosition.NEAR_WALL_AUDIENCE), AutoTargets.leave(Alliance.RED, StartPosition.NEAR_WALL_AUDIENCE))
        orderRows.append("| Steps | Exp. pts | Worst time (s) | Runs with a violation | Near-miss rate | Max controlled | Head start | Notes |\n|---|---|---|---|---|---|---|---|\n")
        for (o in orders) {
            val st = SimEval.evaluate(Alliance.RED, AutoOptimizer.config(Preset.CUSTOM, o, FieldSide.AUDIENCE), c.scenario(Alliance.RED), SimParams.TUNED, 200, fts)
            orderRows.append("| ${stepsText(o)} | ${f2(st.meanPoints)} | ${f1(st.worstFinish)} | ${st.violationRuns} | ${f2(st.nearRate)} | ${st.maxControlled} | ${f2(st.meanHeadStart)} | ${(st.firstViolations.take(1) + st.nearKinds.take(2)).joinToString("; ")} |\n")
        }
        ftsRows.append("| First-TIP shots | TIP rate | Exp. pts (T1) | Down-CELL launches in T2 |\n|---|---|---|---|\n")
        for (n in listOf(3, 4)) {
            val t1 = SimEval.evaluate(Alliance.RED, AutoOptimizer.config(Preset.PRELOAD_TIP_PARK, Presets.preloadTipPark(), FieldSide.AUDIENCE), c.scenario(Alliance.RED), SimParams.UNTUNED, runs, n)
            val t2 = SimEval.evaluate(Alliance.RED, AutoOptimizer.config(Preset.GARDEN_TIP_PARK, Presets.gardenTipPark(), FieldSide.AUDIENCE), c.scenario(Alliance.RED), SimParams.TUNED, runs, n)
            ftsRows.append("| $n | ${f2(t1.tipRate)} | ${f2(t1.meanPoints)} | ${f2(t2.downCellRate)} |\n")
        }

        val p = SimParams.TUNED
        md.append(HEADER.trimIndent()).append("\n\n")
        md.append("## 1. Verdict\n\n")
        md.append(
            "- **AUTO can TIP from our half.** The shot model (`control.ShotModel`, section 2) lets a ball enter the up CELL while still rising, as long as it crosses the tilted opening moving inward, clear of the lip, and stays in the CELL. " +
                "With the CAD launch (58 deg, slip 0.5) a safe pose on our half scores into START_UP from ${f1(reachUp[0])} to ${f1(reachUp[1])} in and into START_DOWN from ${f1(reachDown[0])} to ${f1(reachDown[1])} in (farthest safe facing pose: ${f1(farUp)} / ${f1(farDown)} in). " +
                "`auto.shotDistanceIn` = ${f1(AutoPaths.shotDistanceIn)} in, the middle of that reachable band. Shot poses: $shotPoses.\n",
        )
        md.append("- The old rule (ball must arrive descending 20 to 45 deg, so 74 to 150 in) was a heuristic. It put every shot past the 64 in our half can reach and made every preset worth LEAVE + PARK = 8.\n")
        md.append("- Every preset is legal (no violation) on both alliances under timing noise of +/-20%, with the default model and with no envelope at all (`AutoSimCiTest`).\n")
        md.append("- Optimal starts (red frame; blue is the 180 deg rotation, so red's audience half is blue's far half), from section 4:\n")
        for (line in bestStarts) md.append("  - $line\n")
        md.append("- SWARM RP (alliance LEAVE + PARK >= 16): we give at most 8 in AUTO plus 5 for TELEOP PARK = 13, so the partner must supply at least 3 (its LEAVE).\n")
        md.append("- Everything hangs on slip (section 2): at 0.35 the wheel cannot reach the CELL at all; from 0.40 up our half always has a band, but past it (TELEOP range) the straight-on envelope depends strongly on slip and launch angle. Measure both first (Shot Table Tuner).\n\n")

        md.append("## 2. Shot model\n\n")
        md.append("Point-mass ball (radius ${f1(m.ballRadiusIn)} in, drag ${if (m.dragPerIn > 0.0) m.dragPerIn.toString() else "off"}), launched at `shot.launchAngleDeg` from ${f1(m.exitHeightIn)} in. It scores when it (1) stays ${f1(m.ballRadiusIn + m.edgeMarginIn)} in clear of every opening edge until it is through, (2) crosses the opening plane (${f0(m.openingWidthIn)} x ${f0(m.openingHeightIn)} in, tilted ${f0(m.openingTiltDeg)} deg, bottom edge ${f1(m.openingBottomIn)} in) inside the opening shrunk by that clearance, moving inward (velocity . outward normal < 0), and (3) stays in the ${f0(m.cellDepthIn)} in deep box: wall bounces keep ${f1(m.wallRestitution)} of the into-wall speed, and the ball must reach the CELL floor before its center comes back out. ")
        md.append("A distance is in the envelope when its rpm window (capped at ${f0(m.maxRpm)}) is at least `shot.minWindowRpm` = ${f0(m.minWindowRpm)} rpm wide (twice the 80 rpm ready tolerance). The shooter's rpm for a distance is the window center.\n\n")
        md.append("### Default model (58 deg, slip 0.5)\n\n").append(windowRows).append("\n")
        md.append("Straight on, the window is widest at 40 to 60 in (300 to 440 rpm) and about 160 rpm from 65 in out: past about 65 in a fast ball hits the back wall hard enough to bounce back out. Off-axis shots see a deeper box and keep wider windows.\n\n")
        md.append("### Straight-on envelope (in) by slip efficiency and launch angle\n\n").append(envRows).append("\n")
        md.append("### Reachable from our half (START_UP, any facing safe pose, in)\n\n").append(reachRowsTable).append("\n")
        md.append("### Wall restitution (58 deg, slip 0.5)\n\n").append(eRows).append("\n")
        md.append("Reading: slip 0.35 cannot reach the opening under the 3800 rpm cap at any angle. From 0.40 up (0.45 at 55 deg) our half always has a band, from 32 to 55 in out to the 63 in our half reaches. Higher slip lowers the rpm, so the same ball-speed window spans fewer rpm and the robust band narrows. Bouncier walls (restitution 0.7 and up) let fast shots bounce back out and shrink the window. Tune slip and launch angle with the Shot Table Tuner before trusting any number here.\n\n")

        md.append("## 3. Presets\n\n")
        md.append("$runs Monte Carlo runs each, red (blue is identical by rotation; asserted in CI). T0/T1 on the untuned drive profile (path speed capped at 0.5 until `pedro.foresightTuned`), T2/T3 tuned. Worst time is the slowest of all runs and the all-+20% corner. Max safe delay: longest start delay that keeps the points, no violation and a worst case of at most 29 s. The make rate per POLLEN is the base rate times the shot quality at the launch pose (0 outside the envelope, 0.5 at the robust margin, 1 at twice it).\n\n")
        md.append(defaultRows).append("\n")
        md.append("## 4. Start search\n\n")
        md.append("$candCount G304-legal red start poses: every 2 in along the legal wall segments, headings 0/90/180/270, each with a Leave target 14 in straight off the wall. Legal means the 18 in cube touches a wall, is fully on our half, clear of the FLOWERS, the LOADING ZONE and the GARDEN POLLEN, and passes the planner's SideGuard rule. Ranked by robust score (expected points minus 2 x near-miss rate, minus 5 if the worst case passes 29 s), ties by margins then worst time.\n\n")
        md.append(startTable).append("\n")
        md.append("### Step orderings (audience start, tuned, 200 runs)\n\n").append(orderRows).append("\n")
        md.append(
            "Reading: one AUTO TIP is the ceiling. A second TIP needs about 8 POLLEN in an empty CELL and one cycle carries 4, so T2/T3 buy a TELEOP head start (POLLEN already in the up CELL), not AUTO points. " +
                "Every spill sweep breaks G407: the intake cannot swallow NECTAR (3.6 in) and pushes it while holding POLLEN. T3 therefore sweeps the LOADING ZONE (a no-show partner's preloads) instead.\n\n",
        )
        md.append("### First-TIP shot count (AutoTiming.firstTipShots)\n\n").append(ftsRows).append("\nThe tracker counts shots fired, not made. Firing all 4 preloads (the default now) raises the TIP rate and lowers the chance a later TipHive launches at a CELL that is still down.\n\n")
        md.append(PICKUPS.trimIndent()).append("\n\n")
        md.append("## 6. Simulator assumptions\n\n| Item | Value | Source |\n|---|---|---|\n")
        md.append("| Forward / strafe top speed | ${f1(p.forwardInPerSec)} / ${f1(p.forwardInPerSec * p.strafeRatio)} in/s | 60% of the 92 in/s CAD free speed |\n")
        md.append("| Accel / decel | ${f1(p.accelInPerSec2)} / ${f1(p.decelInPerSec2)} in/s^2, rest to rest per segment | under the 85 in/s^2 Foresight placeholder |\n")
        md.append("| Turn rate | ${f1(p.turnDegPerSec)} deg/s, heading linear in path progress | Pedro linear interpolation |\n")
        md.append("| Untuned cap | path speed x 0.5 | `Constants.untunedMaxPathSpeed` |\n")
        md.append("| Spin-up / aim settle / gate / shot interval | ${p.spinUpSec} / ${p.aimSettleSec} / ${p.gateTravelSec} / ${p.shotIntervalSec} s | Shooter, Feeder tunables |\n")
        md.append("| Make rate | ${p.makeProb} per POLLEN x shot quality (0 outside the envelope, 0.5 at the robust margin, 1 at twice it) | estimate, `ShotModel.quality` |\n")
        md.append("| TIP threshold, first CELL | 3 (85%), 4 (12%), 5 (3%) POLLEN | GAME.md 2.2 |\n")
        md.append("| TIP threshold, empty CELL | 8 (70%), 9 (20%), 10 (10%) | GAME.md 2.2 |\n")
        md.append("| TIP time / late-shot disruption | ${p.tipSec} s / ${p.disruptProb} | GAME.md 2.1 note |\n")
        md.append("| Intake take / wall-ball assist | ${p.ingestProb} / ${p.wallAssistProb} | CAD.md, open question 4 |\n")
        md.append("| Partner no-show | ${p.noShowProb} | estimate |\n")
        md.append("| Foul call when launching at a DOWN CELL | ${p.downCellFoulProb} x 20 | G417 |\n")
        md.append("| Noise | each family (drive, shoot, intake, TIP) uniform x0.8 to x1.2 per run | task spec |\n\n")
        md.append(CHECKS.trimIndent()).append("\n")
        File("../docs/AUTO.md").writeText(md.toString())
    }

    private val Wait1 = AutoStep.Wait(1.0)

    companion object {
        const val HEADER = """
            # AUTO.md: starts, tiers, pickups (generated)

            Generated by `AutoSimReport` (TeamCode/src/test/.../auto/sim). Regenerate with:

            ```
            AUTO_REPORT=1 JAVA_HOME=/opt/homebrew/opt/openjdk@21/libexec/openjdk.jdk/Contents/Home ./gradlew :TeamCode:testDebugUnitTest --tests '*AutoSimReport*'
            ```

            The simulator runs the real `AutoPlanCompiler` output (watchdog, park reserve, match-clock waits) with the real `TimedStep`, `DriveTo`, `AutoPlanner` routes, `ConfirmTip` and auto `HiveTracker`. Only the drive, shooter and intake are modeled. Numbers are only as good as section 6.
        """

        const val PICKUPS = """
            ## 5. Pickup spots (`PickupSpot`, `FieldMap`, `AutoPaths`)

            | Spot | Elements (FieldMap) | Robot poses (AutoPaths, red) | Status |
            |---|---|---|---|
            | GARDEN | `gardenPollen`: 4 POLLEN against the audience wall from our corner, touching (spacing INFERRED) | approach (20, 26), pickup (10.6, 14.5), heading 270 | Usable only if the Depollinator pulls wall-hugging POLLEN into the roller: the front standoffs stop the roller about 1.2 in short of them (CAD open questions 1, 4) |
            | LZ no-show preloads | `loadingZonePreloads`: 4 down the middle of our LOADING ZONE (placement INFERRED) | approach (30, 108), pickup (16, 108), heading 180 | Empty unless the partner is a no-show; dry feed makes the empty case cheap |
            | Spill, 1st TIP | `spillZone(START_UP)`: CELL x span, 22 in out from the down opening (INFERRED); POLLEN roll further | approach (56, 14), pickup (56, 38), heading 90 | Not in any preset: fails G407 (pushes NECTAR) and the approach sits in the landing zone (G409) |
            | Spill, 2nd TIP | `spillZone(START_DOWN)` | approach (56, 122), pickup (56, 106), heading 270 | Same; and AUTO never makes a 2nd TIP |
            | FLOWER bottoms | `flowerRetrieval` | none | Skipped: the planner's FLOWER keep-out (footprint + 1 in + envelope) keeps the intake about 10 in away, and the Depollinator sits 4 in ahead of the intake (G418 allows bottom removal only) |
        """

        const val CHECKS = """
            ## 7. Checks the simulator runs every tick

            - G402: the 24 x 18 in R105 envelope strictly on our half (near-miss under 1 in).
            - HIVE frame feet and FLOWER footprints: real body (CAD: 12.96 in front, 7.53 in rear, 13.6 in wide) never touches (near-miss under 1 in).
            - Walls: real body never through a wall once moving.
            - G304 at start: 18 in cube touching a wall, own half, clear of FLOWERS, LOADING ZONE and GARDEN POLLEN, exactly 4 preloads.
            - G407: held plus pushed elements at most 4 (more than 1 s at 5, or 6 at any moment, is a violation).
            - G409: a spilled element landing on the robot (near-miss).
            - 30 s: the compiled plan must be finished.
            - Shot envelope (`ShotModel`): a launch outside it is a violation and cannot score.
            - Scoring at 30 s: LEAVE if the real body is 0.5 in off every wall; PARK if it overlaps the LOADING ZONE by 0.5 in. TIPs that start by 30 s and finish in the transition count.

            Fixes made because the simulator found them:
            - `AutoPlanner` never wall-checked turning segments (a turn toward the GARDEN swept the long side through the side wall). It now sweeps the actual headings, both turn directions.
            - The spill pickup put the real front 0.56 in from the HIVE feet (the CAD front is 0.96 in past the planner's 12 in envelope). Moved.
            - A shooting step with fewer POLLEN than planned waited out its whole feed deadline (no ball sensor). `DryFeedWatch` ends it after 0.8 s of open gate with no shot.
            - Firing 3 of 4 preloads at the first CELL tipped it 53% of the time; firing 4 gives about 79%.
            - A Collect after a shot that never happened would push a 5th element (G407). `HeldEstimate` skips Collect until the robot is believed empty.
            - Plan waits used FTCLib's wall-clock `WaitCommand`; they now use the match clock (`MatchWait`), the same clock as the watchdog.

            Open risks (not modeled away):
            - With the Limelight up, the AUTO HiveTracker takes tag votes: a TIP seen flips it, still UP 1.2 s after the last shot re-targets the same CELL, and a count never flips it while vision is looking. Without vision (and in the simulator, which has none) it still flips on shots counted, so a failed first TIP then means a later TipHive launches at a CELL that is still down (G417 risk).
            - The shot model is geometry plus guesses (slip, restitution, no spin, no drag). Its rpm numbers are a seed; measured points from the Shot Table Tuner replace them.
            - Real body is 20.5 in long as modeled, over the 18 in start cube (CAD open question 1).
        """
    }
}
