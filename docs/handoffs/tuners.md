# Handoff: opmode/tune utility opmodes

## Done
- Read docs/ARCHITECTURE.md (tune opmodes go in opmode/tune/, group "Util" or "Tune", no robot subsystem deps, no Panels needed).
- Read reference opmodes in ~/StudioProjects/jimmy-2/.../opmode/debug (MotorMapper.kt, ServoDebugger.kt) for style. Do NOT copy their HardwareNames/Names usage (generic only).
- Confirmed repo has no FTC SDK jars locally. Verified API names against the SDK sample sources in /Users/hextanium/dev/biobuzz/FtcRobotController/src/main/java/org/firstinspires/ftc/robotcontroller/external/samples/ and reference repos.
- No files created yet. No gradle run. Nothing committed.

## Verified import paths (from SDK samples)
- com.qualcomm.hardware.lynx.LynxModule (BulkCachingMode OFF/AUTO/MANUAL, setBulkCachingMode, clearBulkCache, getCurrent(CurrentUnit.AMPS) seen in refs)
- com.qualcomm.hardware.rev.RevHubOrientationOnRobot (for IMU.Parameters)
- com.qualcomm.robotcore.hardware: AnalogSensor, DigitalChannel, DistanceSensor, NormalizedColorSensor, ColorSensor, IMU, Gamepad, Servo, DcMotor, DcMotorEx, HardwareDevice, CRServo, VoltageSensor, TouchSensor
- com.qualcomm.robotcore.util: ElapsedTime, Range
- com.qualcomm.hardware.rev.Rev2mDistanceSensor, RevBlinkinLedDriver
- Not yet verified (grep of samples failed on a complex regex): LynxModule.getInputVoltage, LynxModule.serialNumber, LynxModule.nullableFirmwareVersion, PwmControl API, AnalogInput.getMaxVoltage, Gamepad touchpad fields and gamepad.type, Gamepad.setLedColor. Check ConceptGamepadTouchpad.java, ConceptGamepadRumble.java, ConceptRevLED.java, ConceptVoltageAnalog or SensorDigitalTouch samples before writing code.

## Left (not started)
- Files to create:
  - opmode/tune/common/TuningStore.kt (org.json, path /sdcard/FIRST/benadryl/tuning.json, flat key:number, merge never clobbers, atomic write via tmp+rename, refuse to write if existing file is corrupt)
  - opmode/tune/common/Edge.kt (edge-detected button + PS4-named PadEdges: cross=a, circle=b, square=x, triangle=y; options=start, share=back)
  - opmode/tune/common/MenuSelector.kt (cyclic index selector)
  - opmode/tune/common/DevicePicker.kt (hardwareMap.getAll(type), dedupe by identity, names via hardwareMap.getNamesOf(device))
  - opmode/tune/common/TelemetryMenu.kt (rows with ">" highlight, controls line shown always)
  - ServoTuner.kt, ServoSweep.kt, MotorMapper.kt, MotorDirectionWizard.kt, SensorDashboard.kt, LoopBenchmark.kt, GamepadTester.kt, EncoderZeroer.kt, HubStatus.kt (all @TeleOp in package org.firstinspires.ftc.teamcode.opmode.tune)

## Design decisions made
- ServoTuner: left stick X = prev/next servo (edge, threshold 0.5); dpad up/down = +/- fine step, dpad left/right = +/- coarse (10x fine); LB/RB cycle fine step presets; cross = save "<servo>.<slot>"; circle = cycle slot (open, closed, min, max, mid, home); triangle/square = capture sweep MIN/MAX; left stick button = toggle min/max sweep; start (options) = PWM enable/disable; back (share) = PWM range toggle (500-2500 vs 600-2400). Write servo only on change.
- ServoSweep: left stick X select; dpad up/down moves max endpoint, left/right moves min endpoint; LB/RB cycle period; cross start/stop; triangle wave (constant speed).
- MotorDirectionWizard: spin + power for ~0.5 s then wait; cross = correct (saves "<name>.reversed" = false), circle = flip (true), triangle = re-spin, square = skip, back = previous. Saves per answer. Booleans written as JSON true/false, which conflicts with the "String->Double" wording: flag this in the report.
- LoopBenchmark: 3 bulk modes x {0, N} motor writes x {0, M} I2C reads = 12 rows, 150 loops each, skip warm-up. Writes are zero power. Restore original bulk mode on stop. Set telemetry.msTransmissionInterval to about 250 ms.
- HubStatus: I2C bus speed is not confirmed in the SDK API. Show measured I2C read cost instead and flag it to the orchestrator unless an API is verified.
- IMU in SensorDashboard: call imu.initialize with default RevHubOrientationOnRobot(UP, FORWARD) in init, and say so on telemetry.

## Next
1. Grep the sample files listed above (use plain grep -rn, not ugrep with complex patterns) to verify the unverified APIs.
2. Write common/ helpers, then the 9 opmodes.
3. Do not run gradle. Report under 150 words: files created, plus the booleans-vs-numbers conflict and the I2C speed gap.

## Files touched
- /Users/hextanium/dev/biobuzz/.foreman-handoff.md (this file)
- None else.
