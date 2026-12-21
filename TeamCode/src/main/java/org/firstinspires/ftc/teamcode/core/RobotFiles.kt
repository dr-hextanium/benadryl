package org.firstinspires.ftc.teamcode.core

import java.io.File

/** Every file the robot persists lives under [ROOT] on the Control Hub. */
object RobotFiles {
    const val ROOT = "/sdcard/FIRST/benadryl"
    const val TUNING = "$ROOT/tuning.json"
    const val POSE = "$ROOT/pose.json"
    const val HIVE = "$ROOT/hive.json"

    /**
     * Write [text] to [file] atomically: a temp file, then a rename, so a power cut mid-write
     * leaves the previous contents intact. Returns false on any I/O failure; never throws.
     */
    fun writeAtomically(file: File, text: String): Boolean = try {
        file.parentFile?.mkdirs()
        val tmp = File(file.path + ".tmp")
        tmp.writeText(text)
        if (!tmp.renameTo(file)) {
            // Some filesystems refuse rename over an existing file.
            file.delete()
            tmp.renameTo(file)
        } else {
            true
        }
    } catch (e: Exception) {
        false
    }
}
