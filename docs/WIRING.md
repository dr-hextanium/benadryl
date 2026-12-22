# WIRING.md: hubs, ports and the robot configuration

The Robot Controller configuration is `config/benadryl.xml`. Its names are exactly the ones in `TeamCode/.../core/HardwareNames.kt`, and `HardwareConfigTest` fails the build if the two drift apart. The ports below are placeholders chosen for a sensible layout: wire the robot to match this table, or change the XML (and this table) to match how the robot is wired. Names must not change.

Hubs: 1 Control Hub (address 173) plus 1 Expansion Hub (address 2) on RS-485.

| Device | Name | Hub | Port | Configured type | Notes |
|---|---|---|---|---|---|
| Front left drive | `frontLeft` | Control Hub | motor 0 | goBILDA 5202/3/4 series | goBILDA 6000 rpm bare, 28 CPR |
| Back left drive | `backLeft` | Control Hub | motor 1 | goBILDA 5202/3/4 series | same |
| Front right drive | `frontRight` | Control Hub | motor 2 | goBILDA 5202/3/4 series | same |
| Back right drive | `backRight` | Control Hub | motor 3 | goBILDA 5202/3/4 series | same |
| Shooter left | `shooterLeft` | Expansion Hub 2 | motor 0 | goBILDA 5202/3/4 series | 6000 rpm bare; flywheel encoder read from this port |
| Shooter right | `shooterRight` | Expansion Hub 2 | motor 1 | goBILDA 5202/3/4 series | 6000 rpm bare |
| Intake | `intake` | Expansion Hub 2 | motor 2 | goBILDA 5202/3/4 series | 6000 rpm bare |
| Spare (rear-low motor) | `spareMotor` | Expansion Hub 2 | motor 3 | goBILDA 5202/3/4 series | role unknown (CAD open question 2) |
| Turret servo left | `turretLeft` | Control Hub | servo 0 | Servo (full range, 500-2500 us) | Axon Mini, programmed 355 deg |
| Turret servo right | `turretRight` | Control Hub | servo 1 | Servo (full range, 500-2500 us) | Axon Mini, programmed 355 deg |
| Intake stopper / feed gate | `gate` | Control Hub | servo 2 | Servo (full range, 500-2500 us) | Axon Mini, metering gate into the turret chute |
| Turret feedback | `turretEncoder` | Control Hub | analog 0 | Analog Input | left turret Axon's white feedback wire |
| Depollinator left | `armLeft` | Expansion Hub 2 | servo 0 | Servo (full range, 500-2500 us) | Axon Mini |
| Depollinator right | `armRight` | Expansion Hub 2 | servo 1 | Servo (full range, 500-2500 us) | Axon Mini |
| Odometry computer | `pinpoint` | Control Hub | I2C bus 1 | goBILDA Pinpoint | bus 0 is the Control Hub's internal IMU |
| Camera | `limelight` | Control Hub | USB 3.0 port | Ethernet device (Limelight 3A) | |

Why this layout:
- Drive motors on the Control Hub: Pedro reads and writes them every loop.
- Both turret servos and the turret feedback on the same hub, so they share one bulk read.
- Pinpoint on I2C bus 1, so it never shares a bus with the internal IMU.
- No robot light. Feedback is the gamepad lightbar and rumble (`FeedbackConfig.robotLightEnabled = false`).

Things to know:
- **Motor type.** The SDK has no type for the goBILDA 6000 rpm bare motor. "goBILDA 5202/3/4 series" rates about 2786 ticks/s, close to the real 6000 rpm x 28 CPR = 2800 ticks/s. Every motor here runs RUN_WITHOUT_ENCODER, so the type only matters to tuners that read the rated speed. Its ticks-per-rev (2786) is wrong for a bare motor (28), so never let a tuner take ticks-per-rev from it.
- **Servo type.** The Axons are configured as "Servo (full range)" (500 to 2500 us), which matches the Axon's programmed range, so positions 0 to 1 cover the full 355 deg. The plain "Servo" type is 600 to 2400 us. With it, 0 to 1 would cover only 90% of the range and the turret's degree math would be wrong.
- **Turret feedback.** The code assumes the analog wire is connected. If it is not, the turret notices (no device, a stuck or frozen voltage, or readings that never match the command) and falls back to open loop, with one triple rumble (FALLBACK_ENGAGED). To turn feedback off on purpose, set `turret.analogEnabled` to false.
- **Limelight entry.** The Limelight's serial number and IP address are written as the usual Control Hub defaults. If the Driver Station does not see the Limelight, open the configuration, Scan, name the Ethernet device `limelight`, and Save.
- **Expansion Hub address.** It must be 2. Set it with the REV Hardware Client if it is not.

## Installing the configuration

1. Connect the laptop to the robot's Wi-Fi, then run:
   ```
   adb connect 192.168.43.1:5555
   adb push config/benadryl.xml /sdcard/FIRST/
   ```
   If the robot is plugged into the laptop with USB, skip `adb connect`.
2. On the Driver Station: menu (three dots) -> Configure Robot. `benadryl` is now in the list. Tap **Activate** next to it.
3. Go back, then menu -> Restart Robot. The top of the Driver Station shows `benadryl` as the active configuration.
4. Check with the opmodes in Util and Tune: **Hub Status** (every device found), **Motor Mapper** (each name spins the right motor), and **Motor Direction Wizard**.

To edit a port, either change the XML and push it again (then run the unit tests, which check the names and ports), or edit it on the Driver Station and pull the file back into the repo:
```
adb pull /sdcard/FIRST/benadryl.xml config/benadryl.xml
```
