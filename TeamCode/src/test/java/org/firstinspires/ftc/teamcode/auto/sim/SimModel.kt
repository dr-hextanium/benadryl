package org.firstinspires.ftc.teamcode.auto.sim

import org.firstinspires.ftc.teamcode.auto.Angle
import org.firstinspires.ftc.teamcode.auto.PathFollower
import org.firstinspires.ftc.teamcode.auto.PlannedPath
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.Field
import org.firstinspires.ftc.teamcode.field.CellRole
import org.firstinspires.ftc.teamcode.field.FieldMap
import org.firstinspires.ftc.teamcode.field.FieldPose
import org.firstinspires.ftc.teamcode.field.Rect
import org.firstinspires.ftc.teamcode.testfakes.FakeTimeSource
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin
import kotlin.math.sqrt
import kotlin.random.Random

/**
 * Offline AUTO simulator: physical and timing assumptions. Every number is a conservative reading
 * of docs/CAD.md, docs/GAME.md and the subsystem tunables; docs/AUTO.md lists them with sources.
 * Pure Kotlin, no SDK.
 */
data class SimParams(
    /** Forward top speed (in/s): 60% of the 92 in/s CAD free speed (load, voltage, Foresight margin). */
    val forwardInPerSec: Double = 55.0,
    /** Strafe top speed as a fraction of forward (mecanum, PEDRO.md 8.2). */
    val strafeRatio: Double = 0.8,
    /** Acceleration and braking (in/s^2): under the 85 in/s^2 Foresight placeholder. */
    val accelInPerSec2: Double = 60.0,
    val decelInPerSec2: Double = 60.0,
    val turnDegPerSec: Double = 180.0,
    /** Path speed cap: 1.0 tuned, 0.5 while pedro.foresightTuned is false (Constants.untunedMaxPathSpeed). */
    val pathSpeedCap: Double = 1.0,
    /** Final convergence after the profile ends, before the arrival gate can pass (s). */
    val convergeSec: Double = 0.2,
    /** Flywheel 0 to NEAR preset (s). */
    val spinUpSec: Double = 1.0,
    /** Turret on target after the robot is still (s). */
    val aimSettleSec: Double = 0.25,
    /** Gate travel (FeederConfig.travelSec). */
    val gateTravelSec: Double = 0.15,
    /** Shot to shot while the gate is open: shot interval plus flywheel recovery (s). */
    val shotIntervalSec: Double = 0.40,
    /** Launch to arrival in the CELL (s). */
    val flightSec: Double = 0.3,
    /** Chance one launched POLLEN enters the up CELL. */
    val makeProb: Double = 0.85,
    /** Threshold reached to HIVE at rest, contents on the TILES (s). */
    val tipSec: Double = 1.5,
    /** Chance a POLLEN arriving at a tipping HIVE stops the TIP (10.5.1 note). */
    val disruptProb: Double = 0.10,
    /** Chance one POLLEN in the intake mouth is taken in. */
    val ingestProb: Double = 0.85,
    /**
     * Chance the Depollinator pulls a wall-hugging POLLEN (GARDEN row) into the roller. The front
     * standoffs stop the roller 1.2 in short of a ball against the wall (CAD.md), so without it the
     * GARDEN yields nothing. Assumed, CAD open question 4.
     */
    val wallAssistProb: Double = 0.7,
    /** Chance a partner is a no-show and its preloads sit in our LOADING ZONE. */
    val noShowProb: Double = 0.03,
    /** POLLEN in the first CELL (3 NECTAR) that TIP it: value to probability (GAME.md 2.2). */
    val firstTipThreshold: Map<Int, Double> = mapOf(3 to 0.85, 4 to 0.12, 5 to 0.03),
    /** POLLEN that TIP an empty CELL. */
    val emptyTipThreshold: Map<Int, Double> = mapOf(8 to 0.70, 9 to 0.20, 10 to 0.10),
    /** Chance a MAJOR FOUL is called once a POLLEN is launched at a down CELL (G417). */
    val downCellFoulProb: Double = 0.25,
    /** Elements controlled at once (held plus pushed) that G407 allows. */
    val maxControl: Int = 4,
) {
    companion object {
        val TUNED = SimParams()
        val UNTUNED = SimParams(pathSpeedCap = 0.5)
    }
}

/** Time multipliers per family, 1.0 nominal; the CI corners are 0.8 and 1.2. */
data class Noise(val drive: Double = 1.0, val shoot: Double = 1.0, val intake: Double = 1.0, val tip: Double = 1.0) {
    companion object {
        val NOMINAL = Noise()
        val FAST = Noise(0.8, 0.8, 0.8, 0.8)
        val SLOW = Noise(1.2, 1.2, 1.2, 1.2)

        fun random(rng: Random, spread: Double = 0.2): Noise {
            fun r() = 1.0 + (rng.nextDouble() * 2.0 - 1.0) * spread
            return Noise(r(), r(), r(), r())
        }
    }
}

/** Real robot body from CAD.md, robot frame: forward is +f, left is +l, center = drivetrain center. */
object Body {
    const val FRONT_IN = 12.96 // front standoffs (Depollinator pivot)
    const val REAR_IN = 7.53
    const val HALF_WIDTH_IN = 6.8
    /** Intake mouth: ball centers between these forward offsets are in reach of the roller. */
    const val INTAKE_NEAR_IN = 5.5
    const val INTAKE_FAR_IN = 10.35
    const val INTAKE_HALF_IN = 6.1

    /** Axis-aligned bounds of the real body at a pose (exact at multiples of 90 deg). */
    fun bounds(x: Double, y: Double, h: Double): Rect {
        val c = cos(h)
        val s = sin(h)
        var xMin = Double.POSITIVE_INFINITY
        var xMax = Double.NEGATIVE_INFINITY
        var yMin = Double.POSITIVE_INFINITY
        var yMax = Double.NEGATIVE_INFINITY
        for (f in doubleArrayOf(-REAR_IN, FRONT_IN)) {
            for (l in doubleArrayOf(-HALF_WIDTH_IN, HALF_WIDTH_IN)) {
                val px = x + f * c - l * s
                val py = y + f * s + l * c
                xMin = min(xMin, px); xMax = max(xMax, px); yMin = min(yMin, py); yMax = max(yMax, py)
            }
        }
        return Rect(xMin, xMax, yMin, yMax)
    }

    /** Robot frame (forward, left) of a field point. */
    fun toRobot(x: Double, y: Double, h: Double, px: Double, py: Double): Pair<Double, Double> {
        val dx = px - x
        val dy = py - y
        return Pair(dx * cos(h) + dy * sin(h), -dx * sin(h) + dy * cos(h))
    }
}

/** Gap (in) between two rects; negative is overlap depth (smaller axis). */
fun separation(a: Rect, b: Rect): Double {
    val gx = max(b.xMin - a.xMax, a.xMin - b.xMax)
    val gy = max(b.yMin - a.yMax, a.yMin - b.yMax)
    return if (gx < 0 && gy < 0) max(gx, gy) else max(gx, gy)
}

/** Overlap (in) of [a] with [b] on the smaller axis; <= 0 is none. */
fun overlap(a: Rect, b: Rect): Double =
    min(min(a.xMax, b.xMax) - max(a.xMin, b.xMin), min(a.yMax, b.yMax) - max(a.yMin, b.yMin))

/** Smallest gap from [r] to the inner wall faces; negative is through a wall. */
fun wallGap(r: Rect): Double = min(
    min(r.xMin - Field.WALL_INNER_MIN, Field.WALL_INNER_MAX - r.xMax),
    min(r.yMin - Field.WALL_INNER_MIN, Field.WALL_INNER_MAX - r.yMax),
)

/**
 * A [PathFollower] that drives the planned polyline with a rest-to-rest trapezoid per segment
 * (conservative: Pedro's pathSkip keeps momentum through chains). Turning segments take at least
 * the turn time. [advance] moves it to the clock's time.
 */
class SimFollower(start: FieldPose, private val p: SimParams, private val noise: Noise, private val clock: FakeTimeSource) :
    PathFollower {
    private class Seg(val a: FieldPose, val b: FieldPose, val dist: Double, val vmax: Double, val t0: Double, val dur: Double, val stretch: Double)

    var px = start.x
        private set
    var py = start.y
        private set
    var ph = start.headingRad
        private set
    private var speed = 0.0
    private var turn = 0.0
    private var segs: List<Seg> = emptyList()
    private var endAt = Double.NaN
    var moved = false
        private set
    var following = false
        private set

    override val poseValid: Boolean get() = true
    override val x: Double get() = px
    override val y: Double get() = py
    override val headingRad: Double get() = ph
    override val speedInPerSec: Double get() = speed
    override val turnRateRadPerSec: Double get() = turn

    override fun follow(path: PlannedPath, maxPower: Double) {
        val now = clock.now
        val pts = listOf(FieldPose(px, py, ph)) + path.waypoints.drop(1)
        val out = ArrayList<Seg>()
        var t = now
        val cap = min(maxPower, p.pathSpeedCap).coerceIn(0.05, 1.0)
        for (i in 0 until pts.size - 1) {
            val a = pts[i]
            val b = pts[i + 1]
            val dist = hypot(b.x - a.x, b.y - a.y)
            val dir = Math.atan2(b.y - a.y, b.x - a.x)
            val turning = abs(Angle.wrap(b.headingRad - a.headingRad)) > 1e-6
            val phi = if (turning) Math.PI / 2 else dir - a.headingRad
            val vf = p.forwardInPerSec
            val vs = p.forwardInPerSec * p.strafeRatio
            val vdir = 1.0 / sqrt((cos(phi) / vf).let { it * it } + (sin(phi) / vs).let { it * it })
            val vmax = vdir * cap
            val tProfile = trapezoidTime(dist, vmax)
            val tTurn = abs(Angle.wrap(b.headingRad - a.headingRad)) / Math.toRadians(p.turnDegPerSec)
            val nominal = max(tProfile, tTurn)
            val dur = nominal * noise.drive
            out += Seg(a, b, dist, vmax, t, dur, if (tProfile > 0) dur / tProfile else 1.0)
            t += dur
        }
        segs = out
        endAt = t
        following = true
    }

    override fun stop() {
        segs = emptyList()
        following = false
        speed = 0.0
        turn = 0.0
    }

    override fun setPose(pose: FieldPose) {
        px = pose.x; py = pose.y; ph = pose.headingRad
    }

    fun advance() {
        val now = clock.now
        if (!following) {
            speed = 0.0; turn = 0.0
            return
        }
        val seg = segs.firstOrNull { now < it.t0 + it.dur } ?: run {
            val last = segs.lastOrNull()
            if (last != null) setPose(last.b)
            // Converging on the end: still creeping, so the arrival gate waits.
            val converging = now < endAt + p.convergeSec * noise.drive
            speed = if (converging) 4.0 else 0.0
            turn = 0.0
            if (!converging) following = false
            return
        }
        val local = (now - seg.t0) / seg.stretch
        val s = trapezoidDistance(seg.dist, seg.vmax, local)
        val f = if (seg.dist > 1e-9) s / seg.dist else (now - seg.t0) / seg.dur
        val nx = seg.a.x + (seg.b.x - seg.a.x) * f
        val ny = seg.a.y + (seg.b.y - seg.a.y) * f
        val dh = Angle.wrap(seg.b.headingRad - seg.a.headingRad)
        // Heading is linear in path progress (Pedro linear interpolation); a pure turn in time.
        val nh = seg.a.headingRad + dh * min(1.0, f)
        speed = trapezoidSpeed(seg.dist, seg.vmax, local) / seg.stretch
        turn = if (abs(dh) > 1e-9) dh / seg.dur else 0.0
        if (hypot(nx - px, ny - py) > 1e-6) moved = true
        px = nx; py = ny; ph = nh
    }

    private fun trapezoidTime(d: Double, v: Double): Double {
        if (d <= 0.0) return 0.0
        val a = p.accelInPerSec2
        val b = p.decelInPerSec2
        val dRamp = v * v / (2 * a) + v * v / (2 * b)
        return if (d >= dRamp) v / a + v / b + (d - dRamp) / v else {
            val vp = sqrt(2 * d * a * b / (a + b))
            vp / a + vp / b
        }
    }

    private fun peak(d: Double, v: Double): Double {
        val a = p.accelInPerSec2
        val b = p.decelInPerSec2
        return min(v, sqrt(2 * d * a * b / (a + b)))
    }

    private fun trapezoidDistance(d: Double, v: Double, t: Double): Double {
        if (d <= 0.0) return 0.0
        val a = p.accelInPerSec2
        val b = p.decelInPerSec2
        val vp = peak(d, v)
        val t1 = vp / a
        val d1 = vp * t1 / 2
        val d3 = vp * vp / (2 * b)
        val t2 = (d - d1 - d3) / vp
        return when {
            t <= 0 -> 0.0
            t < t1 -> a * t * t / 2
            t < t1 + t2 -> d1 + vp * (t - t1)
            else -> {
                val td = min(t - t1 - t2, vp / b)
                min(d, d1 + vp * t2 + vp * td - b * td * td / 2)
            }
        }
    }

    private fun trapezoidSpeed(d: Double, v: Double, t: Double): Double {
        if (d <= 0.0) return 0.0
        val a = p.accelInPerSec2
        val b = p.decelInPerSec2
        val vp = peak(d, v)
        val t1 = vp / a
        val t2 = (d - vp * t1 / 2 - vp * vp / (2 * b)) / vp
        return when {
            t < t1 -> a * t
            t < t1 + t2 -> vp
            else -> max(0.0, vp - b * (t - t1 - t2))
        }
    }
}

enum class Kind { POLLEN, NECTAR }

class Element(var x: Double, var y: Double, val kind: Kind, val availableAt: Double) {
    var gone = false
    var tried = false
}

/**
 * Ground truth: the HIVE (which CELL is up, contents, TIPs), loose elements on our half, and what
 * the robot holds. The robot's [org.firstinspires.ftc.teamcode.field.HiveTracker] only believes.
 */
class World(val alliance: Alliance, val p: SimParams, val noise: Noise, val rng: Random) {
    var up: CellRole = FieldMap.INITIAL_UP
        private set
    private val pollen = mutableMapOf(CellRole.START_UP to 0, CellRole.START_DOWN to 0)
    private val nectar = mutableMapOf(CellRole.START_UP to 3, CellRole.START_DOWN to 0)
    private var threshold = sample(p.firstTipThreshold)
    private var tipStart = Double.NaN
    private var tipEnd = Double.NaN
    private val inFlight = ArrayList<Triple<Double, CellRole, Double>>()

    /** TIPs whose threshold was reached by 30 s and that completed (AUTO, 10.5.B). */
    var tips = 0
        private set
    var downCellShots = 0
        private set
    var disrupted = 0
        private set
    var held = 4
    val elements = ArrayList<Element>()
    val events = ArrayList<String>()

    /** POLLEN landing in a spill while the robot is under it (G409 catch risk). */
    val spillLandings = ArrayList<Pair<Double, Element>>()

    init {
        for (v in FieldMap.gardenPollen(alliance)) elements += Element(v.x, v.y, Kind.POLLEN, 0.0)
        if (rng.nextDouble() < p.noShowProb) {
            for (v in FieldMap.loadingZonePreloads(alliance)) elements += Element(v.x, v.y, Kind.POLLEN, 0.0)
        }
    }

    fun pollenIn(role: CellRole): Int = pollen.getValue(role)

    val tipping: Boolean get() = !tipEnd.isNaN()

    /** [scorable] false: launched outside the shot envelope, so it cannot enter (tip chance 0). */
    /** [quality] is the shot model's 0..1 forgiveness at the launch pose (0 outside the envelope). */
    fun launch(now: Double, aimed: CellRole, quality: Double) {
        inFlight += Triple(now + p.flightSec, aimed, quality)
    }

    fun update(now: Double) {
        val it = inFlight.iterator()
        while (it.hasNext()) {
            val (at, aimed, quality) = it.next()
            if (at > now) continue
            it.remove()
            if (quality > 0.0) arrive(at, aimed, quality)
        }
        if (!tipEnd.isNaN() && now >= tipEnd) completeTip(now)
    }

    private fun arrive(at: Double, aimed: CellRole, quality: Double) {
        if (tipping) {
            if (rng.nextDouble() < p.disruptProb) {
                events += "%.2f TIP disrupted by a late POLLEN".format(at)
                disrupted++
                tipStart = Double.NaN
                tipEnd = Double.NaN
            }
            return
        }
        if (aimed != up) {
            downCellShots++
            events += "%.2f POLLEN launched at the DOWN CELL $aimed".format(at)
            return
        }
        if (rng.nextDouble() >= p.makeProb * quality) return
        pollen[up] = pollen.getValue(up) + 1
        if (pollen.getValue(up) >= threshold) {
            tipStart = at
            tipEnd = at + p.tipSec * noise.tip
            events += "%.2f TIP starts (${pollen.getValue(up)} POLLEN)".format(at)
        }
    }

    private fun completeTip(now: Double) {
        val old = up
        if (tipStart <= 30.0) tips++
        events += "%.2f TIP done, $old spills".format(now)
        up = old.other
        val zone = FieldMap.spillZone(alliance, old)
        // POLLEN roll on: spread 6 in further out than NECTAR.
        val outward = if (zone.centerY < 72.0) -1.0 else 1.0
        repeat(pollen.getValue(old)) {
            val e = Element(
                zone.xMin + rng.nextDouble() * (zone.xMax - zone.xMin),
                spillY(zone, outward, 6.0), Kind.POLLEN, now + 0.5,
            )
            elements += e
            spillLandings += Pair(now + 0.5, e)
        }
        repeat(nectar.getValue(old)) {
            val e = Element(zone.xMin + rng.nextDouble() * (zone.xMax - zone.xMin), spillY(zone, outward, 0.0), Kind.NECTAR, now + 0.5)
            elements += e
            spillLandings += Pair(now + 0.5, e)
        }
        pollen[old] = 0
        nectar[old] = 0
        // The new up CELL was down, so no POLLEN reached it: it needs a full load.
        threshold = sample(p.emptyTipThreshold)
        tipStart = Double.NaN
        tipEnd = Double.NaN
    }

    private fun spillY(zone: Rect, outward: Double, extra: Double): Double {
        val lo = zone.yMin - if (outward < 0) extra else 0.0
        val hi = zone.yMax + if (outward > 0) extra else 0.0
        return lo + rng.nextDouble() * (hi - lo)
    }

    private fun sample(dist: Map<Int, Double>): Int {
        var r = rng.nextDouble() * dist.values.sum()
        for ((k, w) in dist) {
            r -= w
            if (r <= 0) return k
        }
        return dist.keys.last()
    }
}
