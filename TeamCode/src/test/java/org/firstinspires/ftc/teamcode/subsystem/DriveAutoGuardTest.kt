package org.firstinspires.ftc.teamcode.subsystem

import com.pedropathing.algorithm.Algorithm
import com.pedropathing.drivetrain.DrivePowers
import com.pedropathing.drivetrain.Drivetrain
import com.pedropathing.follower.Follower
import com.pedropathing.localization.Localizer
import com.pedropathing.localization.MotionState
import com.pedropathing.math.Pose
import com.pedropathing.math.Vector2D
import com.pedropathing.math.Velocity
import com.pedropathing.paths.PathTracker
import com.qualcomm.robotcore.hardware.DcMotor
import org.firstinspires.ftc.teamcode.testfakes.FakeDcMotorEx
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test
import kotlin.math.PI

/**
 * The drive's pose guard in auto, on a real Pedro [Follower] with a fake localizer and drivetrain.
 * Each [loop] runs the Robot order: Drive read, update, write, then one follower update.
 */
class DriveAutoGuardTest {
    private class FakeLocalizer : Localizer {
        var current = Pose(40.0, 32.0, PI / 2)
        override fun setPose(pose: Pose) {
            current = pose
        }
        override fun state(): MotionState = MotionState.ofVelocity(current, Velocity.zero())
        override fun update() {}
        override fun reset() {}
    }

    private class FakeDrivetrain : Drivetrain {
        val drives = ArrayList<DrivePowers>()
        var stops = 0
        override fun drive(powers: DrivePowers, manual: Boolean) {
            drives += powers
        }
        override fun maxScaling(current: DrivePowers, delta: DrivePowers): Double = 1.0
        override fun stop() {
            stops++
        }
        override fun stop(brake: Boolean) {
            stops++
        }
        override fun debug(): MutableMap<String, Any> = HashMap()
        override fun interpolateVelocity(xRadius: Double, yRadius: Double, theta: Double): Double = 1.0
    }

    /** Hold drives straight at the target from the measured pose: a NaN pose gives NaN powers. */
    private class HoldAlgorithm : Algorithm {
        override fun calculatePath(drivetrain: Drivetrain, pathTracker: PathTracker, state: MotionState, deltaTime: Double) =
            DrivePowers.zero()
        override fun calculateHold(drivetrain: Drivetrain, target: Pose, state: MotionState, useScaling: Boolean, deltaTime: Double) =
            DrivePowers(target.x() - state.pose().x(), target.y() - state.pose().y(), target.heading() - state.pose().heading())
        override fun completion() = 0.0
        override fun closestPose(): Pose = Pose.zero()
        override fun closestTangent(): Vector2D = throw NotImplementedError()
        override fun closestNormal(): Vector2D = throw NotImplementedError()
        override fun curvature() = 0.0
        override fun remainingDistance() = 0.0
        override fun atParametricEnd() = false
        override fun reset() {}
        override fun isBusy() = false
        override fun debug(): MutableMap<String, Any> = HashMap()
    }

    private val localizer = FakeLocalizer()
    private val drivetrain = FakeDrivetrain()
    private val follower = Follower(localizer, drivetrain, HoldAlgorithm())
    private val motors = Array(4) { FakeDcMotorEx() }
    private val drive = Drive(follower, DirectMecanum(motors[0], motors[1], motors[2], motors[3]))
    private val start = Pose(40.0, 32.0, PI / 2)
    private val target = Pose(50.0, 32.0, PI / 2)

    private fun loop() {
        drive.read()
        drive.update()
        drive.write()
        follower.update()
    }

    private fun startAuto() {
        drive.reset()
        drive.relocalize(start)
        drive.start()
    }

    private fun drivesSince(mark: Int) = drivetrain.drives.subList(mark, drivetrain.drives.size)

    private fun allFinite(p: DrivePowers) = p.forward().isFinite() && p.strafe().isFinite() && p.turn().isFinite()

    @Before
    fun setUp() {
        DriveConfig.poseRecoverLoops = 25
        DriveConfig.maxPoseJumpIn = 3.0
        DriveConfig.resumeLoops = 25
    }

    @Test
    fun healthyAutoPoseLetsPedroHold() {
        startAuto()
        follower.hold(target)
        repeat(10) { loop() }
        assertEquals(10, drivetrain.drives.size)
        assertTrue(drive.poseValid)
        assertEquals("HOLD", follower.mode().name)
    }

    @Test
    fun relocalizeAtAutoStartAfterInitReadsDoesNotTrip() {
        drive.reset()
        localizer.current = Pose(0.0, 0.0, 0.0) // Pinpoint boot pose, read during INIT
        repeat(5) { loop() }
        drive.relocalize(start)
        drive.start()
        follower.hold(target)
        repeat(30) { loop() }
        assertTrue(drive.poseValid)
        assertEquals(30, drivetrain.drives.size)
    }

    @Test
    fun nanPoseInAutoStopsPedroAndZeroesWheelsTheSameLoop() {
        startAuto()
        follower.hold(target)
        repeat(5) { loop() }
        val writesBefore = motors.sumOf { it.powerWrites }
        val mark = drivetrain.drives.size
        val stopsBefore = drivetrain.stops
        localizer.current = Pose(Double.NaN, Double.NaN, Double.NaN)
        loop()
        assertTrue("no Pedro drive on the NaN pose", drivesSince(mark).isEmpty())
        assertTrue("Pedro wrote zeros", drivetrain.stops > stopsBefore)
        assertEquals("IDLE", follower.mode().name)
        assertTrue("wheels zeroed directly", motors.sumOf { it.powerWrites } > writesBefore)
        motors.forEach { assertEquals(0.0, it.power, 0.0) }
        assertFalse(drive.poseValid)

        // A step that starts motion while the pose is still bad is overridden before Pedro drives.
        follower.hold(target)
        repeat(20) { loop() }
        assertTrue(drivesSince(mark).isEmpty())
        assertEquals("IDLE", follower.mode().name)
    }

    @Test
    fun nanHeadingAloneInAutoStops() {
        startAuto()
        follower.hold(target)
        repeat(5) { loop() }
        val mark = drivetrain.drives.size
        localizer.current = Pose(40.0, 32.0, Double.NaN)
        repeat(5) { loop() }
        assertTrue(drivesSince(mark).isEmpty())
        assertFalse(drive.poseValid)
    }

    @Test
    fun sensorDropoutRecoversOnceThePoseIsBackAndSettled() {
        startAuto()
        follower.hold(target)
        repeat(5) { loop() }
        localizer.current = Pose(Double.NaN, Double.NaN, Double.NaN)
        repeat(3) { loop() }
        localizer.current = start
        repeat(DriveConfig.poseRecoverLoops - 1) { loop() }
        assertFalse("still settling", drive.poseValid)
        repeat(2) { loop() }
        assertTrue("dropout without a jump recovers", drive.poseValid)
        val mark = drivetrain.drives.size
        follower.hold(target)
        repeat(5) { loop() }
        assertEquals("Pedro drives again", 5, drivesSince(mark).size)
        assertTrue(drivesSince(mark).all(::allFinite))
    }

    @Test
    fun teleportInAutoHoldsStillForTheRestOfAuto() {
        startAuto()
        follower.hold(target)
        repeat(5) { loop() }
        val mark = drivetrain.drives.size
        localizer.current = Pose(70.0, 60.0, PI / 2) // finite, plausible, 40 in away
        loop()
        assertTrue(drivesSince(mark).isEmpty())
        assertEquals("IDLE", follower.mode().name)
        motors.forEach { assertEquals(0.0, it.power, 0.0) }
        repeat(200) {
            follower.hold(target)
            loop()
        }
        assertFalse("a teleported pose is never trusted again in auto", drive.poseValid)
        assertTrue(drivesSince(mark).isEmpty())
    }

    @Test
    fun relocalizeClearsTheAutoHalt() {
        startAuto()
        repeat(5) { loop() }
        localizer.current = Pose(70.0, 60.0, PI / 2)
        repeat(5) { loop() }
        assertFalse(drive.poseValid)
        drive.relocalize(start)
        repeat(DriveConfig.poseRecoverLoops + 1) { loop() }
        assertTrue(drive.poseValid)
    }

    @Test
    fun visionRelocalizeMidAutoIsNotATeleport() {
        startAuto()
        follower.hold(target)
        repeat(10) { loop() }
        val mark = drivetrain.drives.size
        drive.relocalize(Pose(start.x() + 3.5, start.y() - 2.0, start.heading() + 0.03)) // a small vision correction
        repeat(10) { loop() }
        assertTrue("a relocalize is an excused jump, never the auto teleport latch", drive.poseValid)
        assertEquals(10, drivesSince(mark).size)
    }

    @Test
    fun directMecanumRestoresTheZeroPowerModeItFound() {
        motors.forEach { it.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.FLOAT }
        val direct = DirectMecanum(motors[0], motors[1], motors[2], motors[3])
        direct.engage()
        motors.forEach { assertEquals(DcMotor.ZeroPowerBehavior.BRAKE, it.zeroPowerBehavior) }
        direct.drive(0.5, 0.0, 0.0)
        direct.release()
        motors.forEach {
            assertEquals("Pedro's cached mode is true again", DcMotor.ZeroPowerBehavior.FLOAT, it.zeroPowerBehavior)
            assertEquals(0.0, it.power, 0.0)
        }
    }

    @Test
    fun teleopFallbackResumeRestoresPedroZeroPowerMode() {
        motors.forEach { it.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.FLOAT }
        DriveConfig.resumeLoops = 3
        drive.reset()
        drive.relocalize(start)
        drive.start()
        drive.startTeleop()
        repeat(3) { loop() }
        localizer.current = Pose(Double.NaN, Double.NaN, Double.NaN)
        repeat(3) { loop() }
        assertTrue(drive.bypassing)
        motors.forEach { assertEquals(DcMotor.ZeroPowerBehavior.BRAKE, it.zeroPowerBehavior) }
        localizer.current = start
        repeat(10) { loop() }
        assertFalse(drive.bypassing)
        motors.forEach { assertEquals(DcMotor.ZeroPowerBehavior.FLOAT, it.zeroPowerBehavior) }
        DriveConfig.resumeLoops = 25
    }
}
