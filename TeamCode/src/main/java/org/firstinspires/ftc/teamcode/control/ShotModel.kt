package org.firstinspires.ftc.teamcode.control

import org.firstinspires.ftc.teamcode.core.Robot
import java.util.concurrent.atomic.AtomicInteger
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

// StrictMath, not Math: the checked-in table (ShotModelTable) must come out bit-identical on any
// desktop CPU and on the Control Hub.
private fun sin(x: Double): Double = StrictMath.sin(x)
private fun cos(x: Double): Double = StrictMath.cos(x)

/**
 * Physics model of a fixed-hood shot into the up-CELL opening: which flywheel speeds score from a
 * given horizontal distance and approach angle. Pure, inches and seconds, allocation-free per
 * query once a row of the cache is built.
 *
 * Shooter (docs/CAD.md follow-up, Dec 21): launch [launchAngleDeg] 58 +/- 3 deg above horizontal,
 * ball center leaves [exitHeightIn] 13.8 in above the floor. Ball exit speed is [slipEfficiency]
 * times the wheel surface speed ([wheelDiameterMm] wheel).
 *
 * CELL (docs/GAME.md 3.5): the opening is a [openingWidthIn] x [openingHeightIn] rectangle whose
 * plane is tilted [openingTiltDeg] from horizontal, bottom edge [openingBottomIn] above the floor,
 * outward normal 30 deg above horizontal, toward the shooter. Behind it the CELL is a box
 * [cellDepthIn] deep.
 *
 * A shot scores when the ball (a point mass, radius [ballRadiusIn], optional quadratic drag
 * [dragPerIn]):
 * 1. never comes within [ballRadiusIn] + [edgeMarginIn] of an edge of the opening before it is
 *    through (the lower lip, the top edge, the sides);
 * 2. crosses the opening plane inside the opening shrunk by that clearance, moving inward
 *    (velocity . outward normal < 0: pitched up less than 60 deg when straight on);
 * 3. stays in the box afterwards: it may hit the back wall, the top or the sides (each bounce keeps
 *    [wallRestitution] of the speed into that wall) but must reach the CELL floor before its
 *    center comes back out through the opening.
 *
 * Distances are horizontal, launch point to the opening center. The approach angle is between the
 * horizontal shot direction and the opening's horizontal outward normal (0 = straight on).
 *
 * The geometry does not depend on the slip: a shot is a ball speed. So the cache stores, per
 * (distance, approach angle), the scoring window in ball speed, and rpm windows are that divided
 * by slip x wheel circumference. Changing `shot.slipEfficiency`, `shot.maxRpm` or
 * `shot.minWindowRpm` costs nothing; changing geometry rebuilds the cache.
 *
 * Building the cache is 15 x 80 window solves (seconds on a Control Hub), so it is precomputed:
 * [ShotModelTable] (generated, checked in) holds it for the default geometry, keyed by
 * [geometryHash]. A standalone model (tests, simulator, tuners) builds rows lazily on the calling
 * thread. The robot's shared model runs [startNonBlocking]: it loads the table when the hash
 * matches, else builds on a background thread, and a query NEVER solves on the calling thread:
 * a row not built yet reads as no window (out of range; the shooter falls back to its presets).
 * Regenerate the table after changing a geometry default (README, "Shot table").
 *
 * Robustness: a distance is in the envelope ([isLegal]) when its rpm window, capped at [maxRpm],
 * is at least [minWindowRpm] wide (default 160 rpm: twice the shooter's 80 rpm ready tolerance).
 */
class ShotModel {
    // ---- Launcher ----
    @JvmField var launchAngleDeg = 58.0
    @JvmField var exitHeightIn = 13.8
    @JvmField var wheelDiameterMm = 72.0
    /** Ball speed / wheel surface speed. 0.5 is the usual guess for one wheel against a fixed hood. */
    @JvmField var slipEfficiency = 0.5
    /** Highest rpm the envelope may ask for: 95% of the 4000 rpm flywheel free speed. */
    @JvmField var maxRpm = 3800.0

    // ---- Ball and air ----
    /** POLLEN is 2.8 in across. */
    @JvmField var ballRadiusIn = 1.4
    /** Quadratic drag, 1/in: acceleration -dragPerIn x |v| x v. 0 = off (the default). */
    @JvmField var dragPerIn = 0.0

    // ---- CELL opening and box (docs/GAME.md 3.5) ----
    @JvmField var openingBottomIn = 53.5
    @JvmField var openingHeightIn = 14.0
    @JvmField var openingWidthIn = 20.0
    @JvmField var openingTiltDeg = 60.0
    @JvmField var cellDepthIn = 12.0
    /** Extra clearance from the opening edges on top of the ball radius (frame, lip thickness). */
    @JvmField var edgeMarginIn = 0.0
    /** Share of the into-wall speed a bounce off a CELL wall keeps. */
    @JvmField var wallRestitution = 0.5

    // ---- Robustness ----
    /** Narrowest rpm window that counts as in the envelope. */
    @JvmField var minWindowRpm = 160.0

    enum class Outcome { SCORES, SHORT, LONG, WIDE, LIP, STEEP, BOUNCED_OUT }

    /** Copies every tunable field from [other] (the cache follows on the next query). */
    fun copyFrom(other: ShotModel) {
        launchAngleDeg = other.launchAngleDeg
        exitHeightIn = other.exitHeightIn
        wheelDiameterMm = other.wheelDiameterMm
        slipEfficiency = other.slipEfficiency
        maxRpm = other.maxRpm
        ballRadiusIn = other.ballRadiusIn
        dragPerIn = other.dragPerIn
        openingBottomIn = other.openingBottomIn
        openingHeightIn = other.openingHeightIn
        openingWidthIn = other.openingWidthIn
        openingTiltDeg = other.openingTiltDeg
        cellDepthIn = other.cellDepthIn
        edgeMarginIn = other.edgeMarginIn
        wallRestitution = other.wallRestitution
        minWindowRpm = other.minWindowRpm
    }

    // ---- rpm <-> ball speed ----

    /** Ball exit speed (in/s) per flywheel rpm; NaN when slip or wheel are unusable. */
    val inPerSecPerRpm: Double
        get() {
            val circumferenceIn = PI * wheelDiameterMm / 25.4
            return if (slipEfficiency > 0.0 && circumferenceIn > 0.0) slipEfficiency * circumferenceIn / 60.0 else Double.NaN
        }

    fun exitSpeedInPerSec(rpm: Double): Double = rpm * inPerSecPerRpm

    fun rpmForSpeed(speedInPerSec: Double): Double = speedInPerSec / inPerSecPerRpm

    // ---- Single shots ----

    /** Where a ball launched at [rpm] from [distanceIn] and [approachDeg] ends up. */
    @JvmOverloads
    fun simulate(distanceIn: Double, rpm: Double, approachDeg: Double = 0.0): Outcome {
        syncGeometry()
        return run(distanceIn, approachDeg, exitSpeedInPerSec(rpm), false)
    }

    @JvmOverloads
    fun scores(distanceIn: Double, rpm: Double, approachDeg: Double = 0.0): Boolean =
        simulate(distanceIn, rpm, approachDeg) == Outcome.SCORES

    /**
     * Exact scoring window in ball speed (in/s) at [distanceIn], [approachDeg], solved now (no
     * cache): writes [out] = (low, high), NaN when nothing scores. The largest contiguous window.
     */
    fun solveSpeedWindow(distanceIn: Double, approachDeg: Double, out: DoubleArray) {
        syncGeometry()
        solveWindow(distanceIn, approachDeg)
        out[0] = winLo
        out[1] = winHi
    }

    // ---- Cached envelope (allocation-free once a row is built) ----

    /** Lowest scoring rpm at [distanceIn], [approachDeg]; NaN when nothing scores. */
    @JvmOverloads
    fun windowLowRpm(distanceIn: Double, approachDeg: Double = 0.0): Double {
        if (!lookup(distanceIn, approachDeg)) return Double.NaN
        return rpmForSpeed(lookLo)
    }

    /** Highest scoring rpm, capped at [maxRpm]; NaN when nothing scores. */
    @JvmOverloads
    fun windowHighRpm(distanceIn: Double, approachDeg: Double = 0.0): Double {
        if (!lookup(distanceIn, approachDeg)) return Double.NaN
        return min(rpmForSpeed(lookHi), maxRpm)
    }

    /** Width of the scoring rpm window (0 when there is none or [maxRpm] cuts it off). */
    @JvmOverloads
    fun windowWidthRpm(distanceIn: Double, approachDeg: Double = 0.0): Double {
        val lo = windowLowRpm(distanceIn, approachDeg)
        val hi = windowHighRpm(distanceIn, approachDeg)
        return if (lo.isFinite() && hi.isFinite() && hi > lo) hi - lo else 0.0
    }

    /** Flywheel rpm for [distanceIn]: the center of the scoring window. NaN when nothing scores. */
    @JvmOverloads
    fun flywheelRpm(distanceIn: Double, approachDeg: Double = 0.0): Double {
        val lo = windowLowRpm(distanceIn, approachDeg)
        val hi = windowHighRpm(distanceIn, approachDeg)
        return if (lo.isFinite() && hi.isFinite() && hi > lo) 0.5 * (lo + hi) else Double.NaN
    }

    /** In the envelope: a scoring window at least [minWindowRpm] wide. */
    @JvmOverloads
    fun isLegal(distanceIn: Double, approachDeg: Double = 0.0): Boolean {
        val w = windowWidthRpm(distanceIn, approachDeg)
        return w > 0.0 && w >= minWindowRpm
    }

    /**
     * How forgiving the shot is, 0..1: 0 outside the envelope, 0.5 at the robust margin, 1 at
     * twice the margin or wider. The auto simulator scales its make rate by this.
     */
    @JvmOverloads
    fun quality(distanceIn: Double, approachDeg: Double = 0.0): Double {
        val w = windowWidthRpm(distanceIn, approachDeg)
        if (!(w > 0.0) || w < minWindowRpm) return 0.0
        if (!(minWindowRpm > 0.0)) return 1.0
        return min(1.0, w / (2.0 * minWindowRpm))
    }

    /** Shortest straight-on ([approachDeg]) distance in the envelope, inches; NaN when none. */
    val minRangeIn: Double get() = range(0.0, true)

    /** Longest straight-on distance in the envelope, inches; NaN when none. */
    val maxRangeIn: Double get() = range(0.0, false)

    @JvmOverloads
    fun minRangeIn(approachDeg: Double = 0.0): Double = range(approachDeg, true)

    @JvmOverloads
    fun maxRangeIn(approachDeg: Double = 0.0): Double = range(approachDeg, false)

    /**
     * Builds every cache row now, on the calling thread (seconds on a Control Hub unless the
     * table loads); for init-time tuners only. Loads [ShotModelTable] first when it matches.
     */
    fun prepare() {
        syncGeometry()
        if (!rowsAllBuilt()) adoptTable()
        for (r in 0 until ROWS) if (!rowBuilt[r]) computeRow(r)
    }

    // =============================================================================================
    // Precomputed table and background build (the robot's shared model).

    @Volatile private var nonBlocking = false
    @Volatile private var published: Published? = null
    /** Tests: the background build waits while this is true. */
    @Volatile internal var holdBackgroundBuild = false
    /** Tests: the background build throws on its first row. */
    @Volatile internal var failBuildForTest = false
    private val buildGeneration = AtomicInteger()

    /** Tests: background builds started since construction. */
    @Volatile internal var buildsStarted = 0
        private set

    /**
     * Called on the build thread right after a build for the current geometry finishes, with the
     * build's own fully built model (a private copy: safe to query from that thread). AUTO warms
     * its shot poses here so the loop never searches.
     */
    @Volatile var onBuildDone: ((ShotModel) -> Unit)? = null

    /** Rows built in the background, published one at a time (lo/hi written before [rowsDone]). */
    private class Published(@JvmField val key: DoubleArray, @JvmField val gen: Int) {
        @JvmField val lo = DoubleArray(ROWS * COLS) { Double.NaN }
        @JvmField val hi = DoubleArray(ROWS * COLS) { Double.NaN }
        @Volatile @JvmField var rowsDone = 0
        @Volatile @JvmField var done = false
        @Volatile @JvmField var failed = false
        @Volatile @JvmField var thread: Thread? = null
    }

    /** True while queries never solve on the calling thread ([startNonBlocking]). */
    val isNonBlocking: Boolean get() = nonBlocking

    /**
     * The current geometry cannot be built: a non-finite field, or the background build threw.
     * Every query then reads as no window, so the shooter uses its presets.
     */
    val buildFailed: Boolean
        get() {
            syncGeometry()
            if (unbuildable) return true
            val p = published ?: return false
            return p.failed && p.key.contentEquals(geomKey)
        }

    /** Tests: the build for the current geometry completed. */
    internal val buildFinished: Boolean
        get() {
            val p = published ?: return false
            return p.done && p.key.contentEquals(geomKey)
        }

    /** Tests: a build thread is still alive. */
    internal val buildRunning: Boolean get() = published?.thread?.isAlive == true

    /**
     * Robot mode, call at init: load [ShotModelTable] if its hash matches this geometry, else
     * build every row on a background thread (unless a build for this geometry is already running
     * or finished). From now on no query solves on the calling thread; unbuilt rows read as no
     * window until the build publishes them. A later geometry change (tuning) loads the table
     * again or starts a new background build. Returns true if everything is ready now.
     */
    fun startNonBlocking(): Boolean {
        nonBlocking = true
        syncGeometry()
        ensureBuilt()
        return isReady
    }

    /** OpMode stop: a running build exits at its next row; the next [startNonBlocking] restarts it. */
    fun abandonBuild() {
        val p = published ?: return
        if (!p.done && !p.failed) buildGeneration.incrementAndGet()
    }

    /** Every row is available for the current geometry (always true for a standalone model). */
    val isReady: Boolean
        get() {
            syncGeometry()
            if (!nonBlocking) return true
            for (r in 0 until ROWS) if (!rowReady(r)) return false
            return true
        }

    /** Blocks (init only) until [isReady] or [timeoutMs] passes. Returns [isReady]. */
    fun awaitReady(timeoutMs: Long): Boolean {
        val deadline = System.nanoTime() + timeoutMs * 1_000_000L
        while (!isReady) {
            if (System.nanoTime() >= deadline) return false
            try {
                Thread.sleep(10)
            } catch (e: InterruptedException) {
                Thread.currentThread().interrupt()
                return isReady
            }
        }
        return true
    }

    /**
     * Hash of everything the cached windows depend on: the 11 geometry fields, the grid and
     * solver constants and the table format. [ShotModelTable.HASH] is this for the defaults.
     */
    fun geometryHash(): Long {
        syncGeometry()
        var h = FNV_OFFSET
        h = mix(h, TABLE_FORMAT.toDouble())
        for (i in 0 until GEOM_FIELDS) h = mix(h, geomKey[i])
        h = mix(h, MIN_DIST_IN); h = mix(h, MAX_DIST_IN); h = mix(h, COL_STEP_IN)
        h = mix(h, ROW_STEP_DEG); h = mix(h, MAX_APPROACH_DEG); h = mix(h, G); h = mix(h, DT)
        h = mix(h, MAX_STEPS.toDouble()); h = mix(h, SPEED_MAX); h = mix(h, SAMPLES.toDouble())
        h = mix(h, BISECT_ITERS.toDouble()); h = mix(h, REFINE_ITERS.toDouble())
        return h
    }

    /** Solves every row on the calling thread, ignoring [ShotModelTable] (the regeneration and match test). */
    fun solveCache(lo: DoubleArray, hi: DoubleArray) {
        syncGeometry()
        for (r in 0 until ROWS) computeRow(r)
        System.arraycopy(cacheLo, 0, lo, 0, ROWS * COLS)
        System.arraycopy(cacheHi, 0, hi, 0, ROWS * COLS)
    }

    private fun rowsAllBuilt(): Boolean {
        for (r in 0 until ROWS) if (!rowBuilt[r]) return false
        return true
    }

    /**
     * The one place a background build starts (robot mode): nothing for an unbuildable geometry
     * or one whose rows are all here, the table when it matches, else a build unless one for this
     * geometry is running, finished or failed.
     */
    private fun ensureBuilt() {
        if (!nonBlocking || unbuildable || rowsAllBuilt()) return
        if (adoptTable()) return
        val p = published
        if (p != null && p.key.contentEquals(geomKey) && (p.done || p.failed || p.gen == buildGeneration.get())) return
        startBuild()
    }

    /** Loads [ShotModelTable] into the cache if its hash matches the current geometry. */
    private fun adoptTable(): Boolean {
        if (geometryHash() != ShotModelTable.HASH) return false
        val t = PrecomputedShotTable.data ?: return false
        System.arraycopy(t.lo, 0, cacheLo, 0, ROWS * COLS)
        System.arraycopy(t.hi, 0, cacheHi, 0, ROWS * COLS)
        rowBuilt.fill(true)
        rangeDone.fill(false)
        buildGeneration.incrementAndGet() // a build for another geometry is no longer wanted
        return true
    }

    private fun startBuild() {
        buildsStarted++
        val gen = buildGeneration.incrementAndGet()
        val snapshot = ShotModel()
        snapshot.copyFrom(this)
        val pub = Published(geomKey.copyOf(), gen)
        published = pub
        val thread = Thread({ runBuild(snapshot, pub, gen) }, "ShotModelBuild")
        thread.isDaemon = true
        thread.priority = Thread.MIN_PRIORITY
        pub.thread = thread
        thread.start()
    }

    /** Build thread body. Never throws: an uncaught throw on any thread kills the RC app. */
    private fun runBuild(snapshot: ShotModel, pub: Published, gen: Int) {
        try {
            for (r in 0 until ROWS) {
                while (holdBackgroundBuild && buildGeneration.get() == gen) Thread.sleep(5)
                if (buildGeneration.get() != gen) return
                if (failBuildForTest) throw IllegalStateException("test failure")
                snapshot.syncGeometry()
                snapshot.computeRow(r)
                System.arraycopy(snapshot.cacheLo, r * COLS, pub.lo, r * COLS, COLS)
                System.arraycopy(snapshot.cacheHi, r * COLS, pub.hi, r * COLS, COLS)
                pub.rowsDone = r + 1
            }
            pub.done = true
        } catch (e: InterruptedException) {
            return
        } catch (e: Throwable) {
            pub.failed = true
            warn("shot table build failed (${e.javaClass.simpleName}): shooter presets until shot.* changes")
            return
        }
        if (buildGeneration.get() != gen) return
        try {
            onBuildDone?.invoke(snapshot)
        } catch (e: Throwable) {
            warn("shot pose warm-up failed (${e.javaClass.simpleName})")
        }
    }

    private fun warn(message: String) {
        try {
            Robot.warn(message)
        } catch (e: Throwable) {
            // Never let a warning take down the build thread.
        }
    }

    /**
     * Row [r] usable now: built, or (standalone) solved here, or (non-blocking) copied from the
     * background build once it is published for this geometry. A failed build reads as no window.
     */
    private fun rowReady(r: Int): Boolean {
        if (rowBuilt[r]) return true
        if (!nonBlocking) {
            computeRow(r)
            return true
        }
        val p = published ?: return false
        if (!p.key.contentEquals(geomKey)) return false
        if (p.failed) {
            java.util.Arrays.fill(cacheLo, r * COLS, (r + 1) * COLS, Double.NaN)
            java.util.Arrays.fill(cacheHi, r * COLS, (r + 1) * COLS, Double.NaN)
            rowBuilt[r] = true
            return true
        }
        if (p.rowsDone <= r) return false
        System.arraycopy(p.lo, r * COLS, cacheLo, r * COLS, COLS)
        System.arraycopy(p.hi, r * COLS, cacheHi, r * COLS, COLS)
        rowBuilt[r] = true
        return true
    }

    /**
     * Fills [distances] and [rpms] with points spread evenly across the straight-on envelope (window
     * centers), for seeding the shot table. Returns how many were written (0 without an envelope).
     */
    fun seed(distances: DoubleArray, rpms: DoubleArray): Int {
        val n = minOf(distances.size, rpms.size)
        val lo = minRangeIn
        val hi = maxRangeIn
        if (n == 0 || !lo.isFinite() || !hi.isFinite()) return 0
        var written = 0
        for (i in 0 until n) {
            val d = if (n == 1) lo else lo + (hi - lo) * i / (n - 1)
            val rpm = flywheelRpm(d)
            if (!rpm.isFinite()) continue
            distances[written] = d
            rpms[written] = rpm
            written++
        }
        return written
    }

    // =============================================================================================
    // Geometry state, refreshed when a geometry field changes.

    private val geomKey = DoubleArray(GEOM_FIELDS) { Double.NaN }
    private var tw = 0.0 // up-the-plane unit vector (w, z)
    private var tz = 0.0
    private var nw = 0.0 // outward normal (w, z)
    private var nz = 0.0
    private var halfH = 0.0
    private var halfW = 0.0
    private var centerZ = 0.0
    private var clear = 0.0
    private var cosLaunch = 0.0
    private var sinLaunch = 0.0

    // Cache: per approach row, per distance column, ball-speed window.
    private val rowBuilt = BooleanArray(ROWS)
    private val cacheLo = DoubleArray(ROWS * COLS)
    private val cacheHi = DoubleArray(ROWS * COLS)

    // Range cache (depends on everything).
    private val rangeKey = DoubleArray(RANGE_FIELDS) { Double.NaN }
    private val rangeMin = DoubleArray(ROWS) { Double.NaN }
    private val rangeMax = DoubleArray(ROWS) { Double.NaN }
    private val rangeDone = BooleanArray(ROWS)

    private var geomSynced = false
    /** A geometry field is NaN or infinite: no window anywhere, never built or hashed against the table. */
    private var unbuildable = false

    private fun same(a: Double, b: Double): Boolean =
        java.lang.Double.doubleToLongBits(a) == java.lang.Double.doubleToLongBits(b)

    private fun syncGeometry() {
        val k = geomKey
        // Bit equality, so a NaN field compares equal to itself and the key settles (no re-entry).
        if (geomSynced && same(k[0], launchAngleDeg) && same(k[1], exitHeightIn) && same(k[2], ballRadiusIn) &&
            same(k[3], dragPerIn) && same(k[4], openingBottomIn) && same(k[5], openingHeightIn) &&
            same(k[6], openingWidthIn) && same(k[7], openingTiltDeg) && same(k[8], cellDepthIn) &&
            same(k[9], edgeMarginIn) && same(k[10], wallRestitution)
        ) return
        geomSynced = true
        k[0] = launchAngleDeg; k[1] = exitHeightIn; k[2] = ballRadiusIn; k[3] = dragPerIn
        k[4] = openingBottomIn; k[5] = openingHeightIn; k[6] = openingWidthIn; k[7] = openingTiltDeg
        k[8] = cellDepthIn; k[9] = edgeMarginIn; k[10] = wallRestitution
        rangeDone.fill(false)
        unbuildable = false
        for (i in 0 until GEOM_FIELDS) if (!k[i].isFinite()) unbuildable = true
        if (unbuildable) {
            // Unbuildable: every row is "built" with no window, so nothing solves, waits or builds.
            cacheLo.fill(Double.NaN)
            cacheHi.fill(Double.NaN)
            rowBuilt.fill(true)
            buildGeneration.incrementAndGet()
            if (nonBlocking) warn("shot.* geometry is not finite: shooter presets until it is fixed")
            return
        }
        val tilt = Math.toRadians(openingTiltDeg)
        tw = cos(tilt)
        tz = sin(tilt)
        nw = -tz
        nz = tw
        halfH = 0.5 * openingHeightIn
        halfW = 0.5 * openingWidthIn
        centerZ = openingBottomIn + halfH * tz
        clear = ballRadiusIn + max(0.0, edgeMarginIn)
        val a = Math.toRadians(launchAngleDeg)
        cosLaunch = cos(a)
        sinLaunch = sin(a)
        rowBuilt.fill(false)
        // Robot mode: never solve here. Reload the table or build in the background.
        ensureBuilt()
    }

    private fun syncRange() {
        syncGeometry()
        val k = rangeKey
        val ips = inPerSecPerRpm
        if (k[0] == ips && k[1] == maxRpm && k[2] == minWindowRpm && k[3] == geomKey[0] && k[4] == geomKey[1] &&
            k[5] == geomKey[2] && k[6] == geomKey[3] && k[7] == geomKey[4] && k[8] == geomKey[5] &&
            k[9] == geomKey[6] && k[10] == geomKey[7] && k[11] == geomKey[8] && k[12] == geomKey[9] && k[13] == geomKey[10]
        ) return
        k[0] = ips; k[1] = maxRpm; k[2] = minWindowRpm
        for (i in 0 until GEOM_FIELDS) k[3 + i] = geomKey[i]
        rangeDone.fill(false)
    }

    private fun range(approachDeg: Double, wantMin: Boolean): Double {
        syncRange()
        val a = abs(approachDeg)
        if (!a.isFinite() || a > MAX_APPROACH_DEG) return Double.NaN
        val r = (a / ROW_STEP_DEG + 0.5).toInt().coerceIn(0, ROWS - 1)
        if (!rangeDone[r]) {
            // The scan reads rows r0 and r0 + 1; not built yet (robot mode): unknown, not cached.
            val r0 = min(r, ROWS - 2)
            if (!rowReady(r0) || !rowReady(r0 + 1)) return Double.NaN
            var lo = Double.NaN
            var hi = Double.NaN
            val phi = r * ROW_STEP_DEG
            var d = MIN_DIST_IN
            while (d <= MAX_DIST_IN + 1e-9) {
                if (isLegal(d, phi)) {
                    if (lo.isNaN()) lo = d
                    hi = d
                }
                d += RANGE_STEP_IN
            }
            rangeMin[r] = lo
            rangeMax[r] = hi
            rangeDone[r] = true
        }
        return if (wantMin) rangeMin[r] else rangeMax[r]
    }

    // Lookup scratch (bilinear across the four surrounding cache cells).
    private var lookLo = Double.NaN
    private var lookHi = Double.NaN

    private fun lookup(distanceIn: Double, approachDeg: Double): Boolean {
        syncGeometry()
        val a = abs(approachDeg)
        if (!distanceIn.isFinite() || !a.isFinite() || !(inPerSecPerRpm > 0.0)) return false
        if (distanceIn < MIN_DIST_IN || distanceIn > MAX_DIST_IN || a > MAX_APPROACH_DEG) return false
        val fc = (distanceIn - MIN_DIST_IN) / COL_STEP_IN
        val fr = a / ROW_STEP_DEG
        val c0 = min(fc.toInt(), COLS - 2)
        val r0 = min(fr.toInt(), ROWS - 2)
        val u = fc - c0
        val v = fr - r0
        if (!rowReady(r0) || !rowReady(r0 + 1)) return false
        val i00 = r0 * COLS + c0
        val i01 = i00 + 1
        val i10 = i00 + COLS
        val i11 = i10 + 1
        val lo00 = cacheLo[i00]
        val lo01 = cacheLo[i01]
        val lo10 = cacheLo[i10]
        val lo11 = cacheLo[i11]
        if (lo00.isNaN() || lo01.isNaN() || lo10.isNaN() || lo11.isNaN()) return false
        lookLo = (1 - v) * ((1 - u) * lo00 + u * lo01) + v * ((1 - u) * lo10 + u * lo11)
        lookHi = (1 - v) * ((1 - u) * cacheHi[i00] + u * cacheHi[i01]) + v * ((1 - u) * cacheHi[i10] + u * cacheHi[i11])
        return lookHi > lookLo
    }

    private fun computeRow(r: Int) {
        val phi = r * ROW_STEP_DEG
        for (c in 0 until COLS) {
            solveWindow(MIN_DIST_IN + c * COL_STEP_IN, phi)
            cacheLo[r * COLS + c] = winLo
            cacheHi[r * COLS + c] = winHi
        }
        rowBuilt[r] = true
    }

    // =============================================================================================
    // Window search in ball speed.

    private var winLo = Double.NaN
    private var winHi = Double.NaN
    private val sampleOk = BooleanArray(SAMPLES)

    private fun solveWindow(distanceIn: Double, approachDeg: Double) {
        winLo = Double.NaN
        winHi = Double.NaN
        if (!distanceIn.isFinite() || !(distanceIn > 0.0) || !approachDeg.isFinite()) return
        // The crossing height on the opening plane rises with speed: bracket the speeds whose ball
        // center crosses inside the (shrunk) opening, then sample for the other failure modes.
        val sLow = -halfH + clear
        val sHigh = halfH - clear
        if (sLow >= sHigh) return
        if (!(probe(distanceIn, approachDeg, SPEED_MAX) >= sLow)) return
        val vA = bisectCrossing(distanceIn, approachDeg, sLow)
        val vB = if (probe(distanceIn, approachDeg, SPEED_MAX) > sHigh) bisectCrossing(distanceIn, approachDeg, sHigh) else SPEED_MAX
        if (!(vB > vA)) return
        val step = (vB - vA) / (SAMPLES - 1)
        for (i in 0 until SAMPLES) sampleOk[i] = run(distanceIn, approachDeg, vA + i * step, false) == Outcome.SCORES
        var bestStart = -1
        var bestLen = 0
        var i = 0
        while (i < SAMPLES) {
            if (!sampleOk[i]) {
                i++
                continue
            }
            var j = i
            while (j + 1 < SAMPLES && sampleOk[j + 1]) j++
            if (j - i + 1 > bestLen) {
                bestLen = j - i + 1
                bestStart = i
            }
            i = j + 1
        }
        if (bestStart < 0) return
        val first = bestStart
        val last = bestStart + bestLen - 1
        var lo = vA + first * step
        var hi = vA + last * step
        if (first > 0) lo = refineEdge(distanceIn, approachDeg, vA + (first - 1) * step, lo)
        if (last < SAMPLES - 1) hi = refineEdge(distanceIn, approachDeg, vA + (last + 1) * step, hi)
        winLo = min(lo, hi)
        winHi = max(lo, hi)
    }

    /** Bisect between a failing speed [bad] and a scoring speed [good]; returns the scoring side. */
    private fun refineEdge(d: Double, phi: Double, bad: Double, good: Double): Double {
        var b = bad
        var g = good
        repeat(REFINE_ITERS) {
            val mid = 0.5 * (b + g)
            if (run(d, phi, mid, false) == Outcome.SCORES) g = mid else b = mid
        }
        return g
    }

    private fun bisectCrossing(d: Double, phi: Double, target: Double): Double {
        var lo = 0.0
        var hi = SPEED_MAX
        repeat(BISECT_ITERS) {
            val mid = 0.5 * (lo + hi)
            if (probe(d, phi, mid) >= target) hi = mid else lo = mid
        }
        return hi
    }

    /** Height along the opening plane where the ball center first crosses it; -inf if never. */
    private fun probe(d: Double, phi: Double, speed: Double): Double {
        run(d, phi, speed, true)
        return probeS
    }

    // =============================================================================================
    // Trajectory: exact parabola steps without drag, midpoint steps with drag.

    private var probeS = Double.NEGATIVE_INFINITY

    private fun run(distanceIn: Double, approachDeg: Double, speed: Double, probeOnly: Boolean): Outcome {
        probeS = Double.NEGATIVE_INFINITY
        if (!distanceIn.isFinite() || !speed.isFinite() || !(speed > 0.0) || !approachDeg.isFinite()) return Outcome.SHORT
        val phi = Math.toRadians(approachDeg)
        val cp = cos(phi)
        val sp = sin(phi)
        // Local frame: w = inward horizontal (toward the CELL), y = lateral, z = up; origin at the
        // opening center.
        var pw = -distanceIn * cp
        var py = -distanceIn * sp
        var pz = exitHeightIn - centerZ
        val vh = speed * cosLaunch
        var vw = vh * cp
        var vy = vh * sp
        var vz = speed * sinLaunch
        val dt = DT
        val k = if (dragPerIn > 0.0) dragPerIn else 0.0
        val e = wallRestitution.coerceIn(0.0, 1.0)
        val r = ballRadiusIn
        val bottomZ = -halfH * tz
        var crossed = false
        var steps = 0
        while (steps < MAX_STEPS) {
            steps++
            // Step.
            val qw: Double
            val qy: Double
            val qz: Double
            val uw: Double
            val uy: Double
            val uz: Double
            if (k == 0.0) {
                qw = pw + vw * dt
                qy = py + vy * dt
                qz = pz + vz * dt - 0.5 * G * dt * dt
                uw = vw
                uy = vy
                uz = vz - G * dt
            } else {
                val s0 = sqrt(vw * vw + vy * vy + vz * vz)
                val mw = vw - 0.5 * dt * k * s0 * vw
                val my = vy - 0.5 * dt * k * s0 * vy
                val mz = vz - 0.5 * dt * (G + k * s0 * vz)
                val sm = sqrt(mw * mw + my * my + mz * mz)
                uw = vw - dt * k * sm * mw
                uy = vy - dt * k * sm * my
                uz = vz - dt * (G + k * sm * mz)
                qw = pw + mw * dt
                qy = py + my * dt
                qz = pz + mz * dt
            }
            if (!crossed) {
                val f0 = nw * pw + nz * pz
                val f1 = nw * qw + nz * qz
                if (!probeOnly && min(abs(f0), abs(f1)) <= clear + 1e-9 || (!probeOnly && f0 > 0.0 && f1 <= 0.0)) {
                    if (edgeDistance(pw, py, pz, qw, qy, qz) < clear) return Outcome.LIP
                }
                if (f0 > 0.0 && f1 <= 0.0) {
                    val f = f0 / (f0 - f1)
                    val cw = pw + f * (qw - pw)
                    val cy = py + f * (qy - py)
                    val cz = pz + f * (qz - pz)
                    val xw = vw + f * (uw - vw)
                    val xz = vz + f * (uz - vz)
                    val s = tw * cw + tz * cz
                    probeS = s
                    if (probeOnly) return Outcome.SHORT
                    if (nw * xw + nz * xz >= 0.0) return Outcome.STEEP
                    if (s < -halfH + clear) return Outcome.SHORT
                    if (s > halfH - clear) return Outcome.LONG
                    if (abs(cy) > halfW - clear) return Outcome.WIDE
                    crossed = true
                } else if (uz < 0.0 && qz < bottomZ - clear) {
                    return Outcome.SHORT // falling and below the lip: it can never cross upward
                }
                pw = qw; py = qy; pz = qz
                vw = uw; vy = uy; vz = uz
                continue
            }
            // Inside the box: s along the opening (floor at -halfH), q depth behind the opening.
            pw = qw; py = qy; pz = qz
            vw = uw; vy = uy; vz = uz
            val s = tw * pw + tz * pz
            val q = -(nw * pw + nz * pz)
            if (q < 0.0) return Outcome.BOUNCED_OUT
            if (s <= -halfH + r) return Outcome.SCORES
            if (q >= cellDepthIn - r) {
                val into = -(nw * vw + nz * vz) // speed toward the back wall
                if (into > 0.0) {
                    vw += (1 + e) * into * nw
                    vz += (1 + e) * into * nz
                }
            }
            if (s >= halfH - r) {
                val up = tw * vw + tz * vz
                if (up > 0.0) {
                    vw -= (1 + e) * up * tw
                    vz -= (1 + e) * up * tz
                }
            }
            if (abs(py) >= halfW - r && py * vy > 0.0) vy = -e * vy
        }
        // Still in the box after the time limit: trapped. Never crossed: short.
        return if (crossed) Outcome.SCORES else Outcome.SHORT
    }

    /** Smallest distance from the ball's path segment to the four opening edges. */
    private fun edgeDistance(aw: Double, ay: Double, az: Double, bw: Double, by: Double, bz: Double): Double {
        val lw = -halfH * tw
        val lz = -halfH * tz
        val hw = halfH * tw
        val hz = halfH * tz
        var d = segSeg(aw, ay, az, bw, by, bz, lw, -halfW, lz, lw, halfW, lz) // lower lip
        d = min(d, segSeg(aw, ay, az, bw, by, bz, hw, -halfW, hz, hw, halfW, hz)) // top edge
        d = min(d, segSeg(aw, ay, az, bw, by, bz, lw, -halfW, lz, hw, -halfW, hz)) // sides
        d = min(d, segSeg(aw, ay, az, bw, by, bz, lw, halfW, lz, hw, halfW, hz))
        return d
    }

    companion object {
        const val G = 386.088
        const val DT = 0.002
        const val MAX_STEPS = 1500
        const val SPEED_MAX = 800.0
        const val SAMPLES = 32
        const val BISECT_ITERS = 12
        const val REFINE_ITERS = 8

        const val MIN_DIST_IN = 12.0
        const val MAX_DIST_IN = 170.0
        const val COL_STEP_IN = 2.0
        const val COLS = ((MAX_DIST_IN - MIN_DIST_IN) / COL_STEP_IN).toInt() + 1
        const val ROW_STEP_DEG = 5.0
        const val MAX_APPROACH_DEG = 70.0
        const val ROWS = (MAX_APPROACH_DEG / ROW_STEP_DEG).toInt() + 1
        const val RANGE_STEP_IN = 0.5

        private const val GEOM_FIELDS = 11
        private const val RANGE_FIELDS = 3 + GEOM_FIELDS

        /** Bump when the cache layout or the solver changes in a way the constants do not show. */
        const val TABLE_FORMAT = 1
        private const val FNV_OFFSET = -0x340d631b7bdddcdbL // 0xcbf29ce484222325
        private const val FNV_PRIME = 0x100000001b3L

        private fun mix(h: Long, v: Double): Long {
            var x = h
            var bits = java.lang.Double.doubleToLongBits(v)
            for (i in 0 until 8) {
                x = (x xor (bits and 0xff)) * FNV_PRIME
                bits = bits ushr 8
            }
            return x
        }

        /** Distance between segments P0P1 and Q0Q1 (Ericson, Real-Time Collision Detection 5.1.9). */
        @JvmStatic
        fun segSeg(
            p0x: Double, p0y: Double, p0z: Double, p1x: Double, p1y: Double, p1z: Double,
            q0x: Double, q0y: Double, q0z: Double, q1x: Double, q1y: Double, q1z: Double,
        ): Double {
            val d1x = p1x - p0x; val d1y = p1y - p0y; val d1z = p1z - p0z
            val d2x = q1x - q0x; val d2y = q1y - q0y; val d2z = q1z - q0z
            val rx = p0x - q0x; val ry = p0y - q0y; val rz = p0z - q0z
            val a = d1x * d1x + d1y * d1y + d1z * d1z
            val e = d2x * d2x + d2y * d2y + d2z * d2z
            val f = d2x * rx + d2y * ry + d2z * rz
            var s: Double
            var t: Double
            if (a <= 1e-12 && e <= 1e-12) {
                s = 0.0
                t = 0.0
            } else if (a <= 1e-12) {
                s = 0.0
                t = (f / e).coerceIn(0.0, 1.0)
            } else {
                val c = d1x * rx + d1y * ry + d1z * rz
                if (e <= 1e-12) {
                    t = 0.0
                    s = (-c / a).coerceIn(0.0, 1.0)
                } else {
                    val b = d1x * d2x + d1y * d2y + d1z * d2z
                    val denom = a * e - b * b
                    s = if (denom > 1e-12) ((b * f - c * e) / denom).coerceIn(0.0, 1.0) else 0.0
                    t = (b * s + f) / e
                    if (t < 0.0) {
                        t = 0.0
                        s = (-c / a).coerceIn(0.0, 1.0)
                    } else if (t > 1.0) {
                        t = 1.0
                        s = ((b - c) / a).coerceIn(0.0, 1.0)
                    }
                }
            }
            val dx = p0x + d1x * s - (q0x + d2x * t)
            val dy = p0y + d1y * s - (q0y + d2y * t)
            val dz = p0z + d1z * s - (q0z + d2z * t)
            return sqrt(dx * dx + dy * dy + dz * dz)
        }
    }
}

/**
 * The robot's shot model: one shared [ShotModel] whose fields are the tunables (`shot.<field>`,
 * registered by ShooterConfig). The shooter seeds its distance table and presets from it, AimSolver
 * range-checks against it, and AUTO places its shooting poses inside it.
 */
object ShotEnvelope {
    @JvmField val model = ShotModel()

    /**
     * Robot init (the Shooter calls it): the precomputed table if it matches `shot.*`, else a
     * background build; queries never solve in the loop from then on ([ShotModel.startNonBlocking]).
     */
    fun prepare(): Boolean = model.startNonBlocking()

    val minRangeIn: Double get() = model.minRangeIn
    val maxRangeIn: Double get() = model.maxRangeIn
}
