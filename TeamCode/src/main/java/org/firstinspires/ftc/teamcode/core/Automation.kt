package org.firstinspires.ftc.teamcode.core

/**
 * Global automation kill switch. When [disabled], every automatic behavior (auto-aim, heading
 * lock, auto-feed, jam auto-reverse) must fall back to its manual path; plain driving and manual
 * controls keep working. Bound to gamepad1 options+share held (see docs/ARCHITECTURE.md
 * Failsafes). Re-armed at every OpMode init so a stale flag never carries into a match.
 */
object Automation {
    @JvmField
    var disabled: Boolean = false

    val enabled: Boolean get() = !disabled
}
