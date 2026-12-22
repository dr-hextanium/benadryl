package org.firstinspires.ftc.teamcode.core

import java.io.File
import java.io.FileOutputStream

/** Every file the robot persists lives under [ROOT] on the Control Hub. */
object RobotFiles {
    const val ROOT = "/sdcard/FIRST/benadryl"
    const val TUNING = "$ROOT/tuning.json"
    const val POSE = "$ROOT/pose.json"
    const val HIVE = "$ROOT/hive.json"
    /** Shot Table Tuner points, one `distanceIn,rpm,made,approachDeg` line per shot. */
    const val SHOTS = "$ROOT/shots.csv"
    /** Panels on/off flag (Util > Panels On/Off): "on" or "off"; missing means off. */
    const val PANELS = "$ROOT/panels.txt"

    /**
     * Write [text] to [file] atomically: a temp file, flushed to the device (fsync), then a rename,
     * so a power cut mid-write leaves either the previous or the new contents, never an empty file.
     * Returns false on any I/O failure; never throws.
     */
    fun writeAtomically(file: File, text: String): Boolean = try {
        file.parentFile?.mkdirs()
        val tmp = File(file.path + ".tmp")
        FileOutputStream(tmp).use { out ->
            out.write(text.toByteArray(Charsets.UTF_8))
            out.flush()
            out.fd.sync()
        }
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
