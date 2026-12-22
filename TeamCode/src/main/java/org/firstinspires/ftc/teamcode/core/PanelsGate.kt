package org.firstinspires.ftc.teamcode.core

import java.io.File

/**
 * The one switch for FTControl Panels (and its Configurables plugin), persisted in
 * [RobotFiles.PANELS]. Default OFF: a missing or unreadable file is off. R704D prohibits Wi-Fi
 * dashboards in matches, so the robot only serves Panels after Util > "Panels On/Off" turned it on.
 *
 * How the flag reaches the library (fullpanels 1.0.21, read from the jar):
 * - Panels starts itself at app launch, not per OpMode: `Panels.attachEventLoop` is an SDK
 *   `@OnCreateEventLoop` hook. It builds the web server (port 8001) and the socket (port 8002) and
 *   starts them only if SharedPreferences "FTControl Panels" / "autoEnable" is true (default true).
 *   Before that it instantiates the app's `PanelsConfig` subclass, and when its `isDisabled` is true
 *   it forces "autoEnable" to false ([TeamPanelsConfig] returns `!isEnabled()`).
 * - Plugins load at the same point; a plugin whose config subclass says `isEnabled = false` is
 *   skipped ([TeamConfigurablesConfig]: Configurables follows the flag).
 * - At runtime `Panels.enable()` / `Panels.disable()` set "autoEnable" and start or stop both
 *   servers at once ([PanelsSwitch]); plugin registration only changes at the next app start.
 *
 * Pure (no Android): tests use a temp [file].
 */
object PanelsGate {
    fun isEnabled(file: File = File(RobotFiles.PANELS)): Boolean = try {
        file.isFile && file.readText().trim().equals(ON, ignoreCase = true)
    } catch (e: Exception) {
        false
    }

    /** Persists [on]; false if the file could not be written. */
    fun setEnabled(on: Boolean, file: File = File(RobotFiles.PANELS)): Boolean =
        RobotFiles.writeAtomically(file, (if (on) ON else OFF) + "\n")

    /**
     * Whether the Configurables plugin was allowed to load at this app start (set when Panels
     * builds [TeamConfigurablesConfig]). It stays loaded until the next restart, flag or not.
     */
    @Volatile
    @JvmStatic
    var configurablesLoadedAtBoot = false

    /** True when an OpMode of [group] must keep Panels stopped: Match OpModes with the flag off. */
    fun mustStayOff(group: String?, enabled: Boolean): Boolean = group == OpModeGroup.MATCH && !enabled

    const val ON = "on"
    const val OFF = "off"
}
