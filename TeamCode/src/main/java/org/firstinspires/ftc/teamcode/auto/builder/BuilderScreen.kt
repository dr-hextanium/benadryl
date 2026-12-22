package org.firstinspires.ftc.teamcode.auto.builder

import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.core.Alliance

/**
 * Renders [MenuState] as HTML telemetry rows. The caller must set
 * `telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML)` once. [render] is pure; [show]
 * pushes to the driver station at most every [minIntervalMs], and only when something changed or
 * [refreshMs] passed.
 */
class BuilderScreen(
    private val minIntervalMs: Long = 100,
    private val refreshMs: Long = 500,
) {
    private var lastState: MenuState? = null
    private var lastExtra: List<String> = emptyList()
    private var lastShownMs = Long.MIN_VALUE / 2

    fun show(telemetry: Telemetry, state: MenuState, nowMs: Long, extra: List<String> = emptyList()) {
        val elapsed = nowMs - lastShownMs
        if (elapsed < minIntervalMs) return
        if (state == lastState && extra == lastExtra && elapsed < refreshMs) return
        lastState = state
        lastExtra = extra
        lastShownMs = nowMs
        for (line in render(state)) telemetry.addLine(line)
        for (line in extra) telemetry.addLine(line)
        telemetry.update()
    }

    companion object {
        private const val RED = "#FF4040"
        private const val BLUE = "#4080FF"
        private const val GREEN = "#40D040"
        private const val AMBER = "#FFB000"
        private const val GREY = "#909090"
        private const val CURSOR_BG = "#404040"
        private const val BAR_CELLS = 30

        fun allianceColor(alliance: Alliance): String = if (alliance == Alliance.RED) RED else BLUE

        fun render(state: MenuState): List<String> {
            val lines = ArrayList<String>()
            val color = allianceColor(state.alliance)
            val report = PlanValidator.validate(state.config)

            if (state.locked) {
                lines += "<big><b><font color=\"$GREEN\">READY</font></b></big>" +
                    " <font color=\"$color\"><b>${state.alliance.name}</b></font>"
                lines += if (state.unlockProgress > 0.0) {
                    "<font color=\"$AMBER\">Unlocking ${progressBar(state.unlockProgress, 10)}</font>"
                } else {
                    "<small><font color=\"$GREY\">Hold OPTIONS 1.5 s to unlock</font></small>"
                }
            } else {
                val title = if (state.editingSteps) "Steps editor" else state.section.label
                lines += "<big><b><font color=\"$color\">${state.alliance.name}</font> " +
                    "<font color=\"$color\">${esc(title)}</font></b></big>"
            }

            if (!state.locked && state.editingSteps) {
                renderSteps(state, lines)
            } else if (!state.locked) {
                for (section in Section.values()) {
                    lines += row(section == state.section, section.label, sectionValue(state, section, report))
                }
            }

            lines += summary(state)
            lines += timeBar(report)
            for (warning in report.warnings) {
                val c = when (warning.severity) {
                    Severity.ERROR -> RED
                    Severity.WARN -> AMBER
                    Severity.INFO -> GREY
                }
                lines += "<font color=\"$c\">${warning.severity.name}: ${esc(warning.message)}</font>"
            }
            if (!state.locked) lines += "<small><font color=\"$GREY\">${esc(hint(state))}</font></small>"
            return lines
        }

        private fun renderSteps(state: MenuState, lines: MutableList<String>) {
            val steps = state.config.steps
            if (steps.isEmpty()) {
                lines += "<i><font color=\"$GREY\">No steps. TRIANGLE inserts one.</font></i>"
                return
            }
            steps.forEachIndexed { i, step ->
                lines += row(
                    i == state.stepCursor,
                    "${i + 1}.",
                    "${esc(step.label)} <font color=\"$GREY\">${formatSec(StepTimes.estimate(step))}</font>",
                )
            }
        }

        private fun sectionValue(state: MenuState, section: Section, report: PlanReport): String {
            val config = state.config
            return when (section) {
                Section.ALLIANCE ->
                    "<font color=\"${allianceColor(state.alliance)}\">${state.alliance.name}</font>"
                Section.START -> {
                    val best = config.preset.defaultStart(state.alliance)
                    if (best == null || best == config.startPosition) {
                        esc(config.startPosition.label)
                    } else {
                        "${esc(config.startPosition.label)} <font color=\"$AMBER\">(optimal: ${esc(best.label)})</font>"
                    }
                }
                Section.DELAY -> formatSec(config.startDelaySec)
                Section.PRESET -> state.previewPreset?.takeIf { it != config.preset }?.let {
                    "${esc(config.preset.label)} <font color=\"$AMBER\">&#8594; ${esc(it.label)}${tuningTag(it)}: " +
                        "${esc(previewPlan(it, state))} (X applies)</font>"
                } ?: (esc(config.preset.label) + tuningTag(config.preset))
                Section.STEPS -> "${config.steps.size} steps"
                Section.REVIEW -> if (report.hasErrors) {
                    "<font color=\"$RED\">check warnings</font>"
                } else {
                    "<font color=\"$GREEN\">X to lock</font>"
                }
            }
        }

        /** Amber NEEDS TUNING after a preset that is not field-tested yet ([Preset.awaitingTuning]). */
        private fun tuningTag(preset: Preset): String =
            if (preset.awaitingTuning) " <font color=\"$AMBER\"><b>NEEDS TUNING</b></font>" else ""

        private fun previewPlan(preset: Preset, state: MenuState): String {
            val steps = if (preset == Preset.CUSTOM) state.customSteps ?: state.config.steps else Presets.stepsFor(preset)
            return if (steps.isEmpty()) "(empty)" else steps.joinToString(" > ") { it.label }
        }

        private fun row(selected: Boolean, label: String, value: String): String =
            if (selected) {
                "<span style=\"background-color:$CURSOR_BG\"><b>&#9654; ${esc(label)}</b> $value</span>"
            } else {
                "&nbsp;&nbsp;&nbsp;${esc(label)} $value"
            }

        private fun summary(state: MenuState): String {
            val config = state.config
            val plan = if (config.steps.isEmpty()) "(empty)" else config.steps.joinToString(" > ") { it.label }
            return "<small><font color=\"$GREY\">${esc(config.startPosition.label)}, delay " +
                "${formatSec(config.startDelaySec)}, ${esc(config.preset.label)}: ${esc(plan)}</font></small>"
        }

        private fun timeBar(report: PlanReport): String {
            val fraction = report.totalSec / report.budgetSec
            val c = when {
                report.overBudget -> RED
                report.totalSec > report.budgetSec - StepTimes.parkReserveSec -> AMBER
                else -> GREEN
            }
            return "<tt><font color=\"$c\">${progressBar(fraction, BAR_CELLS)}</font></tt> " +
                "${formatSec(report.totalSec)} / ${formatSec(report.budgetSec)}" +
                " <font color=\"$GREY\">(max ${formatSec(report.worstCaseSec)})</font>"
        }

        private fun progressBar(fraction: Double, cells: Int): String {
            val filled = (fraction * cells).toInt().coerceIn(0, cells)
            return "[" + "#".repeat(filled) + ".".repeat(cells - filled) + "]"
        }

        private fun hint(state: MenuState): String = if (state.editingSteps) {
            "Dpad move/edit, X kind, TRIANGLE add, SQUARE delete, O back, OPTIONS lock"
        } else {
            "Dpad up/down section, left/right value, X select, OPTIONS lock"
        }

        private fun esc(text: String): String =
            text.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")
    }
}
