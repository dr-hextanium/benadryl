package org.firstinspires.ftc.teamcode.opmode.tune.common

/** Cyclic index over [size] items. With zero items [index] stays 0 and nothing moves. */
class MenuSelector(size: Int) {
    var size = size
        private set

    var index = 0
        private set

    fun next() {
        if (size > 0) index = (index + 1) % size
    }

    fun previous() {
        if (size > 0) index = (index - 1 + size) % size
    }

    /** Moves by [step] (negative goes back), wrapping at both ends. */
    fun move(step: Int) {
        if (size > 0) index = ((index + step) % size + size) % size
    }

    /** Changes the item count, keeping the index in range. */
    fun resize(newSize: Int) {
        size = newSize.coerceAtLeast(0)
        index = if (size == 0) 0 else index.coerceIn(0, size - 1)
    }
}
