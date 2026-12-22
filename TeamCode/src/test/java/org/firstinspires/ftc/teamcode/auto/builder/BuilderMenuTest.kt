package org.firstinspires.ftc.teamcode.auto.builder

import org.firstinspires.ftc.teamcode.core.Alliance
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class BuilderMenuTest {
    private fun MenuState.press(vararg actions: MenuAction): MenuState =
        actions.fold(this) { s, a -> BuilderMenu.handle(s, a) }

    @Test
    fun upDownMovesSectionsAndWraps() {
        val s = MenuState()
        assertEquals(Section.START, s.press(MenuAction.DOWN).section)
        assertEquals(Section.REVIEW, s.press(MenuAction.UP).section)
    }

    @Test
    fun leftRightChangesValues() {
        val s = MenuState()
        assertEquals(Alliance.BLUE, s.press(MenuAction.RIGHT).alliance)
        val delayed = s.copy(section = Section.DELAY).press(MenuAction.RIGHT, MenuAction.RIGHT, MenuAction.RIGHT)
        assertEquals(1.5, delayed.config.startDelaySec, 1e-9)
        assertEquals(0.0, delayed.press(MenuAction.LEFT, MenuAction.LEFT, MenuAction.LEFT, MenuAction.LEFT).config.startDelaySec, 1e-9)
    }

    @Test
    fun presetLeftRightOnlyPreviewsAndSelectApplies() {
        val s = MenuState(section = Section.PRESET, config = AutoConfig(preset = Preset.LEAVE_PARK, steps = Presets.leavePark()))
        val previewed = s.press(MenuAction.RIGHT)
        assertEquals(Preset.PRELOAD_TIP_PARK, previewed.previewPreset)
        assertEquals(Preset.LEAVE_PARK, previewed.config.preset)
        assertEquals(Presets.leavePark(), previewed.config.steps)
        val applied = previewed.press(MenuAction.SELECT)
        assertEquals(Preset.PRELOAD_TIP_PARK, applied.config.preset)
        assertEquals(Presets.preloadTipPark(), applied.config.steps)
        assertEquals(null, applied.previewPreset)
        assertEquals(Section.PRESET, applied.section)
    }

    @Test
    fun leavingPresetSectionDiscardsPreview() {
        val s = MenuState(section = Section.PRESET).press(MenuAction.RIGHT, MenuAction.DOWN)
        assertEquals(null, s.previewPreset)
        assertEquals(Preset.LEAVE_PARK, s.config.preset)
        assertEquals(Presets.leavePark(), s.config.steps)
    }

    @Test
    fun customStepsSurvivePresetBrowsingAndAreRestored() {
        // Hand-edit: insert a wait, making the plan CUSTOM.
        var s = MenuState(section = Section.STEPS).press(MenuAction.SELECT, MenuAction.INSERT, MenuAction.BACK)
        val custom = s.config.steps
        assertEquals(Preset.CUSTOM, s.config.preset)
        // Browse presets without applying: nothing lost.
        s = s.press(MenuAction.UP, MenuAction.RIGHT, MenuAction.RIGHT, MenuAction.LEFT, MenuAction.DOWN)
        assertEquals(custom, s.config.steps)
        // Apply another preset, then go back to CUSTOM: the hand-edited steps return.
        s = s.press(MenuAction.UP, MenuAction.RIGHT, MenuAction.SELECT)
        assertTrue(s.config.preset != Preset.CUSTOM)
        assertTrue(s.config.steps != custom)
        while (s.previewPreset != Preset.CUSTOM) s = s.press(MenuAction.RIGHT)
        s = s.press(MenuAction.SELECT)
        assertEquals(Preset.CUSTOM, s.config.preset)
        assertEquals(custom, s.config.steps)
    }

    @Test
    fun stepEditorInsertDeleteAndCycle() {
        var s = MenuState(section = Section.STEPS).press(MenuAction.SELECT)
        assertTrue(s.editingSteps)
        val before = s.config.steps.size
        s = s.press(MenuAction.INSERT)
        assertEquals(before + 1, s.config.steps.size)
        assertEquals(1, s.stepCursor)
        assertEquals(AutoStep.Wait(1.0), s.config.steps[1])
        assertEquals(Preset.CUSTOM, s.config.preset)

        s = s.press(MenuAction.RIGHT)
        assertEquals(AutoStep.Wait(1.5), s.config.steps[1])
        s = s.press(MenuAction.SELECT)
        assertEquals(AutoStep.Leave, s.config.steps[1])

        s = s.press(MenuAction.DELETE)
        assertEquals(before, s.config.steps.size)
        s = s.press(MenuAction.BACK)
        assertFalse(s.editingSteps)
    }

    @Test
    fun deleteOnEmptyAndInsertIntoEmpty() {
        var s = MenuState(editingSteps = true, config = AutoConfig(preset = Preset.CUSTOM, steps = emptyList()))
        s = s.press(MenuAction.DELETE, MenuAction.UP, MenuAction.LEFT)
        assertTrue(s.config.steps.isEmpty())
        s = s.press(MenuAction.INSERT)
        assertEquals(listOf<AutoStep>(AutoStep.Wait(1.0)), s.config.steps)
        assertEquals(0, s.stepCursor)
    }

    @Test
    fun lockIgnoresEverything() {
        val locked = MenuState().press(MenuAction.LOCK)
        assertTrue(locked.locked)
        for (action in MenuAction.values()) assertEquals(locked, locked.press(action))
    }

    @Test
    fun selectOnReviewLocks() {
        assertTrue(MenuState(section = Section.REVIEW).press(MenuAction.SELECT).locked)
    }

    @Test
    fun unlockNeedsReleaseThenFullHold() {
        var s = MenuState().press(MenuAction.LOCK)
        // Still holding the button that locked: never unlocks.
        s = BuilderMenu.tick(s, lockDown = true, nowSec = 0.0)
        s = BuilderMenu.tick(s, lockDown = true, nowSec = 5.0)
        assertTrue(s.locked)

        s = BuilderMenu.tick(s, lockDown = false, nowSec = 5.1)
        s = BuilderMenu.tick(s, lockDown = true, nowSec = 6.0)
        s = BuilderMenu.tick(s, lockDown = true, nowSec = 7.0)
        assertTrue(s.locked)
        assertTrue(s.unlockProgress > 0.5)

        // Releasing early resets the hold.
        s = BuilderMenu.tick(s, lockDown = false, nowSec = 7.1)
        assertEquals(0.0, s.unlockProgress, 0.0)
        s = BuilderMenu.tick(s, lockDown = true, nowSec = 8.0)
        s = BuilderMenu.tick(s, lockDown = true, nowSec = 9.0)
        assertTrue(s.locked)
        s = BuilderMenu.tick(s, lockDown = true, nowSec = 9.5)
        assertFalse(s.locked)
    }

    @Test
    fun tickDoesNothingWhenUnlocked() {
        val s = MenuState()
        assertEquals(s, BuilderMenu.tick(s, lockDown = true, nowSec = 10.0))
    }

    @Test
    fun applyingPresetSetsItsOptimalStartForTheAlliance() {
        for (alliance in Alliance.values()) {
            var s = MenuState(alliance = alliance, section = Section.PRESET)
            while (s.previewPreset != Preset.PRELOAD_TIP_PARK) s = s.press(MenuAction.RIGHT)
            s = s.press(MenuAction.SELECT)
            assertEquals(Preset.PRELOAD_TIP_PARK.defaultStart(alliance), s.config.startPosition)
        }
    }

    @Test
    fun startFollowsAllianceUntilChangedByHand() {
        val red = MenuState(
            config = AutoConfig(
                startPosition = Preset.PRELOAD_TIP_PARK.defaultStart(Alliance.RED)!!,
                preset = Preset.PRELOAD_TIP_PARK,
                steps = Presets.preloadTipPark(),
            ),
        )
        val blue = red.press(MenuAction.RIGHT)
        assertEquals(Alliance.BLUE, blue.alliance)
        assertEquals(Preset.PRELOAD_TIP_PARK.defaultStart(Alliance.BLUE), blue.config.startPosition)
        // A hand-picked start is kept across an alliance change.
        val hand = blue.copy(section = Section.START).press(MenuAction.RIGHT)
        assertTrue(hand.config.startPosition != blue.config.startPosition)
        val back = hand.copy(section = Section.ALLIANCE).press(MenuAction.RIGHT)
        assertEquals(hand.config.startPosition, back.config.startPosition)
    }
}
