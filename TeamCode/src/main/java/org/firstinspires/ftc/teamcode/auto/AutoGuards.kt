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
