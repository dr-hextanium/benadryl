package org.firstinspires.ftc.teamcode.auto.builder

import org.firstinspires.ftc.teamcode.core.Alliance

/**
 * Input-agnostic menu state machine. The opmode maps buttons to [MenuAction] on press edges and
 * calls [BuilderMenu.tick] every loop with the raw lock button state for the hold-to-unlock timer.
 *
 * Top level: Up/Down picks a section, Left/Right changes its value, Select advances (Steps: opens
 * the step editor, Review: locks). On Preset, Left/Right only previews ([MenuState.previewPreset]);
 * Select applies the previewed preset, and leaving the section discards it, so browsing never
 * destroys a plan. Hand-edited steps are kept in [MenuState.customSteps] and come back whenever
 * the Custom preset is applied. Step editor: Up/Down moves, Left/Right changes the step's
 * parameter, Select cycles the step kind, Insert adds a step after the cursor, Delete removes,
 * Back leaves. Locked: every action is ignored; only holding the lock button for
 * [UNLOCK_HOLD_SEC] unlocks.
 */
enum class Section(val label: String) {
    ALLIANCE("Alliance"),
    START("Start"),
    DELAY("Delay"),
    PRESET("Preset"),
    STEPS("Steps"),
    REVIEW("Review"),
}

enum class MenuAction { UP, DOWN, LEFT, RIGHT, SELECT, BACK, INSERT, DELETE, LOCK }

data class MenuState(
    val alliance: Alliance = Alliance.RED,
    val config: AutoConfig = AutoConfig(),
    val section: Section = Section.ALLIANCE,
    val editingSteps: Boolean = false,
    val stepCursor: Int = 0,
    val locked: Boolean = false,
    /** Lock button must be released after locking before a hold can count toward unlock. */
    val unlockArmed: Boolean = false,
    val unlockHoldStartSec: Double = Double.NaN,
    val unlockProgress: Double = 0.0,
    /** Preset shown on the Preset row but not applied yet; null when none is pending. */
    val previewPreset: Preset? = null,
    /** Last hand-edited plan, restored when Custom is applied. Null until the first hand edit. */
    val customSteps: List<AutoStep>? = null,
)

object BuilderMenu {
    const val UNLOCK_HOLD_SEC = 1.5
    const val WAIT_STEP_SEC = 0.5
    const val MIN_WAIT_SEC = 0.5
    const val MAX_WAIT_SEC = 25.0

    fun handle(state: MenuState, action: MenuAction): MenuState {
        if (state.locked) return state
        if (action == MenuAction.LOCK) return lock(state)
        return if (state.editingSteps) handleStepEditor(state, action) else handleTop(state, action)
    }

    /** Call every loop. [lockDown] is the raw (not edge) state of the lock button. */
    fun tick(state: MenuState, lockDown: Boolean, nowSec: Double): MenuState {
        if (!state.locked) return state
        if (!lockDown) {
            return if (state.unlockArmed && state.unlockProgress == 0.0 && state.unlockHoldStartSec.isNaN()) {
                state
            } else {
                state.copy(unlockArmed = true, unlockHoldStartSec = Double.NaN, unlockProgress = 0.0)
            }
        }
        if (!state.unlockArmed) return state
        val start = if (state.unlockHoldStartSec.isNaN()) nowSec else state.unlockHoldStartSec
        val held = nowSec - start
        return if (held >= UNLOCK_HOLD_SEC) {
            state.copy(
                locked = false,
                unlockArmed = false,
                unlockHoldStartSec = Double.NaN,
                unlockProgress = 0.0,
            )
        } else {
            state.copy(unlockHoldStartSec = start, unlockProgress = held / UNLOCK_HOLD_SEC)
        }
    }

    private fun lock(state: MenuState): MenuState = state.copy(
        locked = true,
        previewPreset = null,
        editingSteps = false,
        section = Section.REVIEW,
        unlockArmed = false,
        unlockHoldStartSec = Double.NaN,
        unlockProgress = 0.0,
    )

    private fun handleTop(state: MenuState, action: MenuAction): MenuState = when (action) {
        MenuAction.UP -> state.copy(section = state.section.shift(-1), previewPreset = null)
        MenuAction.DOWN -> state.copy(section = state.section.shift(1), previewPreset = null)
        MenuAction.LEFT -> adjustSection(state, -1)
        MenuAction.RIGHT -> adjustSection(state, 1)
        MenuAction.SELECT -> when (state.section) {
            Section.STEPS -> state.copy(
                editingSteps = true,
                stepCursor = state.stepCursor.coerceIn(0, maxOf(0, state.config.steps.size - 1)),
            )
            Section.REVIEW -> lock(state)
            Section.PRESET -> state.previewPreset?.let { applyPreset(state, it) }
                ?: state.copy(section = state.section.shift(1))
            else -> state.copy(section = state.section.shift(1))
        }
        else -> state
    }

    private fun adjustSection(state: MenuState, dir: Int): MenuState {
        val config = state.config
        return when (state.section) {
            Section.ALLIANCE -> {
                // The preset's optimized start is alliance-relative; keep it following the alliance
                // unless the start was changed by hand.
                val next = state.alliance.shift(dir)
                val followsPreset = config.preset.defaultStart(state.alliance) == config.startPosition
                val start = if (followsPreset) config.preset.defaultStart(next)!! else config.startPosition
                state.copy(alliance = next, config = config.copy(startPosition = start))
            }
            Section.START -> state.withConfig(config.copy(startPosition = config.startPosition.shift(dir)))
            Section.DELAY -> {
                val delay = (config.startDelaySec + dir * AutoConfig.DELAY_STEP_SEC)
                    .coerceIn(0.0, AutoConfig.MAX_START_DELAY_SEC)
                state.withConfig(config.copy(startDelaySec = delay))
            }
            Section.PRESET -> state.copy(previewPreset = (state.previewPreset ?: config.preset).shift(dir))
            Section.STEPS, Section.REVIEW -> state
        }
    }

    private fun handleStepEditor(state: MenuState, action: MenuAction): MenuState {
        val steps = state.config.steps
        val cursor = state.stepCursor
        return when (action) {
            MenuAction.UP -> state.copy(stepCursor = (cursor - 1).coerceAtLeast(0))
            MenuAction.DOWN -> state.copy(stepCursor = (cursor + 1).coerceAtMost(maxOf(0, steps.size - 1)))
            MenuAction.LEFT, MenuAction.RIGHT -> {
                val step = steps.getOrNull(cursor) ?: return state
                val dir = if (action == MenuAction.LEFT) -1 else 1
                state.withSteps(steps.replaced(cursor, adjustStep(step, dir)), cursor)
            }
            MenuAction.SELECT -> {
                val step = steps.getOrNull(cursor) ?: return state
                state.withSteps(steps.replaced(cursor, nextKind(step)), cursor)
            }
            MenuAction.INSERT -> {
                val at = if (steps.isEmpty()) 0 else cursor + 1
                val updated = steps.toMutableList().apply { add(at, AutoStep.Wait(1.0)) }
                state.withSteps(updated, at)
            }
            MenuAction.DELETE -> {
                if (steps.isEmpty()) return state
                val updated = steps.toMutableList().apply { removeAt(cursor) }
                state.withSteps(updated, cursor.coerceAtMost(maxOf(0, updated.size - 1)))
            }
            MenuAction.BACK -> state.copy(editingSteps = false)
            MenuAction.LOCK -> lock(state)
        }
    }

    private fun adjustStep(step: AutoStep, dir: Int): AutoStep = when (step) {
        is AutoStep.Wait -> AutoStep.Wait((step.sec + dir * WAIT_STEP_SEC).coerceIn(MIN_WAIT_SEC, MAX_WAIT_SEC))
        is AutoStep.ScorePreload -> AutoStep.ScorePreload(step.target.shift(dir))
        is AutoStep.Collect -> AutoStep.Collect(step.spot.shift(dir))
        is AutoStep.TipHive -> AutoStep.TipHive(step.target.shift(dir))
        AutoStep.Leave, AutoStep.Park -> step
    }

    /** Wait -> Leave -> ScorePreload -> Collect -> TipHive -> Park -> Wait. */
    private fun nextKind(step: AutoStep): AutoStep = when (step) {
        is AutoStep.Wait -> AutoStep.Leave
        AutoStep.Leave -> AutoStep.ScorePreload(HiveTarget.AUTO)
        is AutoStep.ScorePreload -> AutoStep.Collect(PickupSpot.GARDEN)
        is AutoStep.Collect -> AutoStep.TipHive(HiveTarget.AUTO)
        is AutoStep.TipHive -> AutoStep.Park
        AutoStep.Park -> AutoStep.Wait(1.0)
    }

    /**
     * Apply [preset]: its steps, or the saved hand-edited steps for CUSTOM, and its optimized start
     * for the current alliance (CUSTOM keeps the start). Start can still be changed afterwards.
     */
    private fun applyPreset(state: MenuState, preset: Preset): MenuState {
        val steps = if (preset == Preset.CUSTOM) state.customSteps ?: state.config.steps else Presets.stepsFor(preset)
        val start = preset.defaultStart(state.alliance) ?: state.config.startPosition
        return state.copy(
            config = state.config.copy(preset = preset, steps = steps, startPosition = start),
            previewPreset = null,
            stepCursor = 0,
        )
    }

    private fun MenuState.withConfig(config: AutoConfig): MenuState = copy(config = config)

    /** Any hand edit turns the plan into CUSTOM and is remembered, so no preset can lose it. */
    private fun MenuState.withSteps(steps: List<AutoStep>, cursor: Int): MenuState =
        copy(config = config.copy(preset = Preset.CUSTOM, steps = steps), stepCursor = cursor, customSteps = steps)

    private fun <T> List<T>.replaced(index: Int, value: T): List<T> =
        toMutableList().apply { set(index, value) }
}

internal inline fun <reified E : Enum<E>> E.shift(dir: Int): E {
    val values = enumValues<E>()
    return values[Math.floorMod(ordinal + dir, values.size)]
}
