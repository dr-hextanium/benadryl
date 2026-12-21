package org.firstinspires.ftc.teamcode.core.io

import com.bylazar.configurables.annotations.Configurable
import org.firstinspires.ftc.teamcode.core.Tunables

/** Cached-output tunables. Keys `io.<field>`. */
@Configurable
object IoConfig {
    /**
     * Servo and CR-servo targets that have not changed are re-sent at least this often, so a
     * servo the hub dropped (brownout, ESD, hub reset) gets its command back. 0 = never.
     * Motor `setPower` is not re-sent: the SDK swallows a same-value write (docs/LOOP_TIME.md).
     */
    @JvmField var keepaliveMs = 250.0

    init {
        Tunables.register("io.keepaliveMs", ::keepaliveMs)
    }

    /** True when a write last sent at [lastWriteSec] is due again at [nowSec]. */
    internal fun keepaliveDue(lastWriteSec: Double, nowSec: Double): Boolean {
        val period = keepaliveMs / 1000.0
        return period > 0.0 && nowSec - lastWriteSec >= period
    }
}
