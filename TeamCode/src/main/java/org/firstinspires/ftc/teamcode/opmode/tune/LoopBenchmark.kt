package org.firstinspires.ftc.teamcode.opmode.tune

import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DistanceSensor
import com.qualcomm.robotcore.hardware.IMU
import com.qualcomm.robotcore.hardware.NormalizedColorSensor
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit

/**
 * Measures loop time for every bulk caching mode, with and without motor writes and I2C reads,
 * using whatever devices the active configuration has. Every loop reads position and velocity of
 * all motors. Writes are zero power, so nothing moves. Original bulk modes are restored on stop.
 */
@TeleOp(name = "Loop Benchmark", group = "Util")
class LoopBenchmark : LinearOpMode() {
    private class Row(val mode: LynxModule.BulkCachingMode, val writes: Boolean, val i2c: Boolean) {
        var meanMs = Double.NaN
        var p95Ms = Double.NaN
        var maxMs = Double.NaN
        var skipped = false
    }

    private lateinit var hubs: List<LynxModule>
    private lateinit var motors: List<DcMotorEx>
    private lateinit var i2cReads: List<() -> Unit>
    private val samples = LongArray(LOOPS)

    override fun runOpMode() {
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE)
        telemetry.msTransmissionInterval = TELEMETRY_INTERVAL_MS

        hubs = hardwareMap.getAll(LynxModule::class.java)
        motors = hardwareMap.getAll(DcMotorEx::class.java).distinctBy { System.identityHashCode(it) }
        i2cReads = collectI2cReads().take(MAX_I2C_DEVICES)
        val originalModes = hubs.map { it.bulkCachingMode }

        val rows = LynxModule.BulkCachingMode.entries.flatMap { mode ->
            listOf(false, true).flatMap { writes -> listOf(false, true).map { i2c -> Row(mode, writes, i2c) } }
        }

        telemetry.addLine("Loop Benchmark")
        telemetry.addLine("${hubs.size} hubs, ${motors.size} motors, ${i2cReads.size} I2C devices")
        telemetry.addLine("$LOOPS loops per row after $WARMUP warm-up. Zero-power writes only.")
        telemetry.addLine("Press START to run. Cross reruns.")
        telemetry.update()
        waitForStart()

        try {
            var run = true
            while (opModeIsActive()) {
                if (run) {
                    runAll(rows)
                    run = false
                }
                showResults(rows)
                if (gamepad1.cross) {
                    while (opModeIsActive() && gamepad1.cross) idle()
                    run = true
                }
                idle()
            }
        } finally {
            motors.forEach { it.power = 0.0 }
            hubs.forEachIndexed { i, hub -> hub.bulkCachingMode = originalModes[i] }
        }
    }

    private fun collectI2cReads(): List<() -> Unit> {
        val reads = mutableListOf<() -> Unit>()
        val seen = HashSet<Int>()
        hardwareMap.getAll(IMU::class.java).forEach { imu ->
            if (seen.add(System.identityHashCode(imu))) reads += { imu.robotYawPitchRollAngles }
        }
        hardwareMap.getAll(NormalizedColorSensor::class.java).forEach { sensor ->
            if (seen.add(System.identityHashCode(sensor))) reads += { sensor.normalizedColors }
        }
        hardwareMap.getAll(DistanceSensor::class.java).forEach { sensor ->
            if (seen.add(System.identityHashCode(sensor))) reads += { sensor.getDistance(DistanceUnit.MM) }
        }
        return reads
    }

    private fun runAll(rows: List<Row>) {
        rows.forEachIndexed { index, row ->
            if (!opModeIsActive()) return
            telemetry.addLine("Running ${index + 1}/${rows.size}: ${label(row)}")
            telemetry.update()
            measure(row)
        }
    }

    private fun measure(row: Row) {
        if ((row.writes && motors.isEmpty()) || (row.i2c && i2cReads.isEmpty())) {
            row.skipped = true
            return
        }
        row.skipped = false
        hubs.forEach { it.bulkCachingMode = row.mode }
        val manual = row.mode == LynxModule.BulkCachingMode.MANUAL

        var previous = System.nanoTime()
        for (i in -WARMUP until LOOPS) {
            if (!opModeIsActive()) return
            if (manual) hubs.forEach { it.clearBulkCache() }
            for (motor in motors) {
                motor.currentPosition
                motor.velocity
            }
            if (row.writes) for (motor in motors) motor.power = 0.0
            if (row.i2c) for (read in i2cReads) read()
            val now = System.nanoTime()
            if (i >= 0) samples[i] = now - previous
            previous = now
        }

        val sorted = samples.copyOf().apply { sort() }
        row.meanMs = samples.average() / NANOS_PER_MS
        row.p95Ms = sorted[(LOOPS * 95 / 100).coerceAtMost(LOOPS - 1)] / NANOS_PER_MS
        row.maxMs = sorted.last() / NANOS_PER_MS
    }

    private fun showResults(rows: List<Row>) {
        telemetry.addLine("${motors.size} motors read every loop, ${i2cReads.size} I2C devices")
        telemetry.addLine("%-7s %-3s %-3s %7s %7s %7s".format("mode", "wr", "i2c", "mean", "p95", "max"))
        rows.forEach { row ->
            val flags = "%-7s %-3s %-3s".format(row.mode.name, yesNo(row.writes), yesNo(row.i2c))
            if (row.skipped) {
                telemetry.addLine("$flags  skipped (no devices)")
            } else {
                telemetry.addLine("$flags %7.2f %7.2f %7.2f".format(row.meanMs, row.p95Ms, row.maxMs))
            }
        }
        telemetry.addLine("Times in ms. Cross reruns.")
        telemetry.update()
    }

    private fun label(row: Row) =
        "${row.mode.name}, writes ${yesNo(row.writes)}, i2c ${yesNo(row.i2c)}"

    private fun yesNo(value: Boolean) = if (value) "Y" else "N"

    private companion object {
        const val LOOPS = 150
        const val WARMUP = 15
        const val MAX_I2C_DEVICES = 4
        const val TELEMETRY_INTERVAL_MS = 250
        const val NANOS_PER_MS = 1_000_000.0
    }
}
