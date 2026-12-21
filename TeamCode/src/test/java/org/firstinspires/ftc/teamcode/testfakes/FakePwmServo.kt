package org.firstinspires.ftc.teamcode.testfakes

import com.qualcomm.robotcore.hardware.PwmControl
import com.qualcomm.robotcore.hardware.Servo

/** [FakeServo] that also implements [PwmControl] and counts position writes. */
class FakePwmServo(private val inner: FakeServo = FakeServo()) : Servo by inner, PwmControl {
    var writes = 0
        private set
    private var enabled = true
    private var range = PwmControl.PwmRange.defaultRange
    private var pulseWidthUs = 1500.0

    override fun setPosition(position: Double) {
        writes++
        inner.position = position
    }

    override fun setPwmRange(range: PwmControl.PwmRange) { this.range = range }
    override fun getPwmRange(): PwmControl.PwmRange = range
    override fun setPwmEnable() { enabled = true }
    override fun setPwmDisable() { enabled = false }
    override fun isPwmEnabled(): Boolean = enabled
    override fun setPulseWidth(pulseWidth: Double) { pulseWidthUs = pulseWidth }
    override fun getPulseWidth(): Double = pulseWidthUs
}
