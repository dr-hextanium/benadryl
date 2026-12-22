package org.firstinspires.ftc.teamcode.auto

import kotlin.math.hypot

/**
 * Path-end gate on MEASURED state: position error, heading error, speed and turn rate all inside
 * tolerance, continuously for [settleSec]. Pedro's isBusy() goes false on loose constraints while
 * the robot still creeps (PEDRO.md 4.2), so it is not an input here. Pure and allocation-free.
 */
class ArrivalGate {
    private var insideSinceSec = Double.NaN

    var arrived: Boolean = false
        private set

    fun reset() {
        insideSinceSec = Double.NaN
        arrived = false
    }

    @Suppress("LongParameterList")
    fun update(
        nowSec: Double,
        posErrIn: Double,
        headingErrRad: Double,
        speedInPerSec: Double,
        turnRateRadPerSec: Double,
        posTolIn: Double,
        headingTolRad: Double,
        speedTolInPerSec: Double,
        turnTolRadPerSec: Double,
        settleSec: Double,
    ): Boolean {
        val inside = posErrIn.isFinite() && headingErrRad.isFinite() && speedInPerSec.isFinite() &&
            turnRateRadPerSec.isFinite() &&
            posErrIn <= posTolIn && Math.abs(headingErrRad) <= headingTolRad &&
            speedInPerSec <= speedTolInPerSec && Math.abs(turnRateRadPerSec) <= turnTolRadPerSec
        if (!inside) {
            insideSinceSec = Double.NaN
            arrived = false
            return false
        }
        if (insideSinceSec.isNaN()) insideSinceSec = nowSec
        arrived = nowSec - insideSinceSec >= settleSec
        return arrived
    }
}

/**
 * Stuck detection: the robot moved less than [minMoveIn] over [windowSec] while still more than
 * [nearEndIn] from the end of its path. A pose that cannot be read counts as no progress.
 */
class ProgressWatch(
    @JvmField var windowSec: Double = 0.7,
    @JvmField var minMoveIn: Double = 1.0,
    @JvmField var nearEndIn: Double = 3.0,
) {
    private var anchorX = Double.NaN
    private var anchorY = Double.NaN
    private var anchorSec = 0.0

    var stuck: Boolean = false
        private set

    fun reset(nowSec: Double, x: Double, y: Double) {
        anchorX = x
        anchorY = y
        anchorSec = nowSec
        stuck = false
    }

    /** Returns true once stuck (latched until [reset]). */
    fun update(nowSec: Double, x: Double, y: Double, distToEndIn: Double): Boolean {
        if (stuck) return true
        if (distToEndIn.isFinite() && distToEndIn <= nearEndIn) {
            reset(nowSec, x, y)
            return false
        }
        val moved = if (x.isFinite() && y.isFinite() && anchorX.isFinite()) hypot(x - anchorX, y - anchorY) else 0.0
        if (moved >= minMoveIn) {
            reset(nowSec, x, y)
            return false
        }
        if (!anchorX.isFinite() && x.isFinite()) {
            anchorX = x
            anchorY = y
        }
        if (nowSec - anchorSec >= windowSec) stuck = true
        return stuck
    }
}

/** A step deadline. Non-finite or non-positive timeouts expire immediately (fail safe). */
class Deadline {
    private var startSec = 0.0
    private var timeoutSec = 0.0

    fun start(nowSec: Double, timeoutSec: Double) {
        startSec = nowSec
        this.timeoutSec = timeoutSec
    }

    fun elapsed(nowSec: Double): Double = nowSec - startSec

    fun expired(nowSec: Double): Boolean =
        !timeoutSec.isFinite() || timeoutSec <= 0.0 || nowSec - startSec >= timeoutSec
}

/**
 * Ends a feed that has run dry: [dry] once the gate has been open (measured, [update]'s gateOpen)
 * for [update]'s limitSec in total since the last counted shot, or since [reset]. Time with the gate
 * closed (aiming, spinning up, moving) does not count. Pure and allocation-free.
 */
class DryFeedWatch {
    private var lastSec = Double.NaN
    private var openSec = 0.0

    var dry: Boolean = false
        private set

    fun reset(nowSec: Double) {
        lastSec = nowSec
        openSec = 0.0
        dry = false
    }

    fun update(nowSec: Double, gateOpen: Boolean, shotCounted: Boolean, limitSec: Double) {
        val dt = if (lastSec.isNaN()) 0.0 else (nowSec - lastSec).coerceAtLeast(0.0)
        lastSec = nowSec
        if (shotCounted) {
            openSec = 0.0
        } else if (gateOpen) {
            openSec += dt
        }
        dry = openSec >= limitSec
    }
}

/**
 * POLLEN on board, counted in software (the robot has no ball sensor, docs/CAD.md). Starts at the
 * 4 preloads; a shooting step subtracts its counted shots (0 after a dry feed); a Collect is
 * assumed to fill the robot (worst case for G407). [collectGate] aborts a Collect while anything
 * may still be on board, so the intake never pushes a 5th element (G407: no more than 4 at once).
 */
class HeldEstimate(var count: Int = PRELOADS) {
    /** First phase of a Collect: aborts it unless the robot is believed empty. */
    inner class Gate(private val label: String) : com.arcrobotics.ftclib.command.CommandBase(), StepPhase {
        override var abortReason: String? = null
            private set
        var ran = false
            private set

        override fun initialize() {
            ran = count <= 0
            abortReason = if (ran) null else "$label skipped: may still hold $count POLLEN (G407)"
        }

        override fun isFinished(): Boolean = true
    }

    fun collectGate(label: String): Gate = Gate(label)

    fun afterShoot(counted: Int, ranDry: Boolean) {
        count = if (ranDry) 0 else (count - counted).coerceAtLeast(0)
    }

    fun afterCollect(gate: Gate) {
        if (gate.ran) count = PRELOADS
    }

    companion object {
        const val PRELOADS = 4
    }
}
