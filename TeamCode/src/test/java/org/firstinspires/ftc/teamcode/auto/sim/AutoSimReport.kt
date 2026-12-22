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
    private val reach = Triple(50.0, 40.0, 70.0)

    private fun f1(v: Double) = "%.1f".format(v)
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

        fun startRows(): Pair<String, Int> {
            val cands = AutoOptimizer.startCandidates()
            val sb = StringBuilder()
            sb.append("| Preset | Side | Rank | Start (red frame) | Exp. pts | Worst time (s) | G402 / keep-out margin (in) |\n|---|---|---|---|---|---|---|\n")
            for (p in listOf(Preset.LEAVE_PARK, Preset.PRELOAD_TIP_PARK, Preset.GARDEN_TIP_PARK)) {
                for (side in FieldSide.values()) {
                    val r = AutoOptimizer.rankStarts(p, Presets.stepsFor(p), cands.filter { it.side == side }, params(p), fts, quickRuns = 16, keep = 4, fullRuns = 150)
                    r.take(3).forEachIndexed { i, x ->
                        sb.append("| ${p.label} | $side | ${i + 1} | ${x.candidate.describe()} | ${f2(x.stats.meanPoints)} | ${f1(x.stats.worstFinish)} | ${f1(x.stats.minG402)} / ${f1(x.stats.minKeepOut)} |\n")
                    }
                }
            }
            return sb.toString() to cands.size
        }

        // ---- default envelope ----
        val farUp = ShotEnvelope.farthestSafeDistance(Alliance.RED, CellRole.START_UP)
        val farDown = ShotEnvelope.farthestSafeDistance(Alliance.RED, CellRole.START_DOWN)
        val defaultRows = presetRows()

        // ---- reachable envelope (hypothetical) ----
        var reachRows = ""
        var startTable = ""
        var candCount = 0
        val orderRows = StringBuilder()
        val ftsRows = StringBuilder()
        var shotPoses = ""
        AutoSimCiTest.withEnvelope(reach.first, reach.second, reach.third) {
            shotPoses = CellRole.values().joinToString("; ") { r ->
                val p = AutoTargets.shoot(Alliance.RED, r)!!
                "$r (%.1f, %.1f), %.0f in".format(p.x, p.y, ShotEnvelope.distanceIn(p.x, p.y, org.firstinspires.ftc.teamcode.field.FieldMap.cellOpening(Alliance.RED, r)))
            }
            reachRows = presetRows()
            val (t, n) = startRows()
            startTable = t
            candCount = n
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
        }

        val p = SimParams.TUNED
        md.append(HEADER.trimIndent()).append("\n\n")
        md.append("## 1. Verdict\n\n")
        md.append(
            "- **No AUTO TIP is possible with the current shooter model.** It scores only from ${f1(AutoPaths.shotDistanceMinIn)} to ${f1(AutoPaths.shotDistanceMaxIn)} in (horizontal, opening center) on the side the opening faces. " +
                "The farthest any safe pose on our half gets is ${f1(farUp)} in from our START_UP CELL and ${f1(farDown)} in from START_DOWN (our corner). " +
                "So `ShotEnvelope.bestPose` finds nothing, shooting steps abort without launching, and every preset scores LEAVE + PARK = 8 at best. " +
                "Fix on the shooter side: a hood or a lower launch angle that scores at 40 to 70 in. Section 4 shows what the presets are worth then.\n",
        )
        md.append("- Every preset is legal (no violation) on both alliances under timing noise of +/-20%, for both envelopes (`AutoSimCiTest`).\n")
        md.append("- Optimal starts (red frame; blue is the 180 deg rotation, so red's audience half is blue's far half):\n")
        md.append("  - T0 and the T0 delay presets: far half, **(14.5, 133.5) heading 270**, on the far wall between the red corner and FLOWER F1, right above the LOADING ZONE. LEAVE + PARK takes about 1 s of driving.\n")
        md.append("  - T1 to T3: audience half, **(10.5, 20.5) heading 90**, on the side wall below FLOWER F3 and clear of the GARDEN. Best start for every shooting tier once a shot is reachable (section 3).\n")
        md.append("- SWARM RP (alliance LEAVE + PARK >= 16): we give at most 8 in AUTO plus 5 for TELEOP PARK = 13, so the partner must supply at least 3 (its LEAVE).\n\n")
        md.append("## 2. Presets, default shooter envelope (${f1(AutoPaths.shotDistanceMinIn)} to ${f1(AutoPaths.shotDistanceMaxIn)} in)\n\n")
        md.append("$runs Monte Carlo runs each, red (blue is identical by rotation; asserted in CI). T0/T1 on the untuned drive profile (path speed capped at 0.5 until `pedro.foresightTuned`), T2/T3 tuned. Worst time is the slowest of all runs and the all-+20% corner. Max safe delay: longest start delay that keeps the points, no violation and a worst case of at most 29 s.\n\n")
        md.append(defaultRows).append("\n")
        md.append("## 3. Start search\n\n")
        md.append("$candCount G304-legal red start poses: every 2 in along the legal wall segments, headings 0/90/180/270, each with a Leave target 14 in straight off the wall. Legal means the 18 in cube touches a wall, is fully on our half, clear of the FLOWERS, the LOADING ZONE and the GARDEN POLLEN, and passes the planner's SideGuard rule. Ranked by robust score (expected points minus 2 x near-miss rate, minus 5 if the worst case passes 29 s), ties by margins then worst time. Ranked with the reachable envelope of section 4 (with the default one every start ties at 8).\n\n")
        md.append(startTable).append("\n")
        md.append("## 4. If the shot reaches our half (hypothetical envelope ${f1(reach.second)} to ${f1(reach.third)} in, 50 preferred)\n\n")
        md.append("Shot poses found: $shotPoses.\n\n")
        md.append(reachRows).append("\n")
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
        md.append("| Make rate | ${p.makeProb} per POLLEN, inside the envelope; 0 outside | estimate |\n")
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
            - Shot envelope: a launch outside it is a violation and cannot score.
            - Scoring at 30 s: LEAVE if the real body is 0.5 in off every wall; PARK if it overlaps the LOADING ZONE by 0.5 in. TIPs that start by 30 s and finish in the transition count.

            Fixes made because the simulator found them:
            - `AutoPlanner` never wall-checked turning segments (a turn toward the GARDEN swept the long side through the side wall). It now sweeps the actual headings, both turn directions.
            - The spill pickup put the real front 0.56 in from the HIVE feet (the CAD front is 0.96 in past the planner's 12 in envelope). Moved.
            - A shooting step with fewer POLLEN than planned waited out its whole feed deadline (no ball sensor). `DryFeedWatch` ends it after 0.8 s of open gate with no shot.
            - Firing 3 of 4 preloads at the first CELL tipped it 53% of the time; firing 4 gives about 79%.
            - A Collect after a shot that never happened would push a 5th element (G407). `HeldEstimate` skips Collect until the robot is believed empty.
            - Plan waits used FTCLib's wall-clock `WaitCommand`; they now use the match clock (`MatchWait`), the same clock as the watchdog.

            Open risks (not modeled away):
            - HiveTracker flips on shots counted, not TIPs seen. When the first TIP fails, a later TipHive launches at a CELL that is still down (G417 risk). Feeding vision to the tracker in AUTO would close this.
            - Real body is 20.5 in long as modeled, over the 18 in start cube (CAD open question 1).
        """
    }
}
