package org.firstinspires.ftc.teamcode.core

import com.bylazar.configurables.ConfigurablesPluginConfig
import com.bylazar.panels.Panels
import com.bylazar.panels.PanelsConfig
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.eventloop.opmode.TeleOp

/**
 * Panels' own config hook: found by class scan and instantiated at app start (needs a public
 * no-arg constructor, so a class, not an object). Disabled unless [PanelsGate] is on, which makes
 * Panels write "autoEnable" = false and leave its servers stopped. See [PanelsGate].
 */
class TeamPanelsConfig : PanelsConfig() {
    override var isDisabled: Boolean
        get() = !PanelsGate.isEnabled()
        set(_) {}
}

/** Configurables plugin config: the plugin is skipped at app start unless [PanelsGate] is on. */
class TeamConfigurablesConfig : ConfigurablesPluginConfig() {
    init {
        PanelsGate.configurablesLoadedAtBoot = PanelsGate.isEnabled()
    }

    override var isEnabled: Boolean
        get() = PanelsGate.isEnabled()
        set(_) {}
}

/** Starts or stops the Panels servers now. Never throws (no Panels in unit tests). */
object PanelsSwitch {
    /** Returns false if Panels could not be reached. */
    fun apply(on: Boolean): Boolean = try {
        if (on) Panels.enable() else Panels.disable()
        true
    } catch (t: Throwable) {
        false
    }

    /**
     * R704D, called at every OpMode init right after Robot.init: a Match OpMode ([opMode]'s
     * `@TeleOp`/`@Autonomous` group) stops the Panels servers when the flag is off, and warns if
     * Configurables loaded at boot (only a restart unloads it); with the flag on it warns instead.
     * Other groups are left alone.
     */
    fun enforceForMatch(opMode: Any) {
        val c = opMode.javaClass
        val group = c.getAnnotation(TeleOp::class.java)?.group ?: c.getAnnotation(Autonomous::class.java)?.group
        if (group != OpModeGroup.MATCH) return
        val on = PanelsGate.isEnabled()
        if (!PanelsGate.mustStayOff(group, on)) {
            Robot.warn("Panels is ON (R704D): run Util > Panels On/Off before a match")
            return
        }
        apply(false)
        if (PanelsGate.configurablesLoadedAtBoot) Robot.warn("Panels off but Configurables still loaded: Restart Robot before a match (R704D)")
    }

    /** Clients connected to the Panels socket right now, or 0. */
    fun clients(): Int = try {
        Panels.clientsCount
    } catch (t: Throwable) {
        0
    }
}
