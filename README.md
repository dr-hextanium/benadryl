# 🐝 BENADRYL

**Robot code for BIOBUZZ 2026-27 (FTC): it launches POLLEN at HIVES, and it is the only antihistamine on the field.**

Competition: **January 16, 2027**. Kotlin, FTC SDK 12.0, Pedro Pathing 3.0.2, Panels, Limelight 3A.

> [!CAUTION]
> **Turret cable wrap: read before the first drive.** The code assumes the turret spins freely (no cable wrap limit). It uses 350 of the servo's 355 degrees, about **+/-201 deg of turret** (+/-200.9). The soft limits default to +/-720 deg (wide open), so servo travel is the only limit.
> If any wire runs through the turret, set the soft limits **before driving**. Keys: `turret.softMinDeg` and `turret.softMaxDeg` (turret degrees, negative and positive). Set them with **Servo Tuner** (slots `limit min (deg)` and `limit max (deg)` on `turretLeft`) or by editing tuning.json (section 6.2).

## Table of contents

1. [Open questions (answer these first)](#1-open-questions-answer-these-first)
2. [What this robot does](#2-what-this-robot-does)
3. [Setup from zero](#3-setup-from-zero)
4. [Bring-up checklist (first power-on)](#4-bring-up-checklist-first-power-on)
5. [Tuning walkthrough](#5-tuning-walkthrough)
6. [How tuning.json works](#6-how-tuningjson-works)
7. [Driving](#7-driving)
8. [Autonomous](#8-autonomous)
9. [Match day and pit troubleshooting](#9-match-day-and-pit-troubleshooting)
10. [Code map](#10-code-map)
11. [Docs index](#11-docs-index)

---

## 1. Open questions (answer these first)

These are unanswered. The code runs on the default in the right column, so nothing blocks you, but each default is a guess.

| # | Question | Default the code uses | Why it matters |
|---|---|---|---|
| 1 | **Start fold.** How does the Depollinator stow for the 18 in start cube (R102)? | Stow at the **full end of its travel** (`depollinator.stowPosition`, code default 0.05). CAD says the swing is modeled at 100 deg, which leaves the robot **18.3 in**, 0.3 in over the cube. It needs about **105 to 110 deg** of swing (about 17.5 in). | **Check before inspection**: measure the robot in the cube with the arm stowed. |
| 2 | **Depollinator role.** What is it for? | Best guess: a floor rake that pulls POLLEN out of FLOWER bottoms (G418 allows removal from the bottom only). No code relies on it in the presets. | Decides whether T2/T3 GARDEN pickup can work (docs/AUTO.md section 5). |
| 3 | **Intake stopper positions.** The role is confirmed: a metering gate into the turret chute. The open and closed angles are not. | `feeder.closedPosition` 0.30, `feeder.openPosition` 0.60 (placeholders). | Wrong values jam POLLEN or leak shots. Set them with Servo Tuner. |
| 4 | **Spare motor (`spareMotor`).** What does the rear-low 6000 rpm motor drive? | Nothing. It is configured but unused. | CAD open question 2. |
| 5 | **POLLEN capacity vs the G407 limit of 4 elements.** | **Not enforced.** There is no sensor, so the code counts nothing held. The planner only estimates. | The driver must not hold more than 4. |
| 6 | **Hub port assignments.** | The placeholder layout in docs/WIRING.md and config/benadryl.xml. | Wire the robot to the table, or edit the XML to match the robot. Names must not change. |
| 7 | **LEAVE + PARK wall rule.** Must the robot be off the wall to score LEAVE? | Autos end in the LOADING ZONE but **off the wall** (0.5 in clear of every wall). | Wrong assumption loses 8 points per auto. |
| 8 | **Limelight angle.** The CAD mount points 55 deg up. It sees HIVE tags but **never sees floor POLLEN**. Re-angle to enable the POLLEN finder? | POLLEN features are off (`vision.pollenEnabled` = false). | Only one Limelight is legal (R702). Re-pitching costs tag coverage (docs/LIMELIGHT.md). |
| 9 | **Shot slip efficiency (`shot.slipEfficiency`).** The #1 unknown. | 0.5 (a guess). Every shot rpm in the table is derived from it. | **Measure this first** (section 5, step 6). |
| 10 | **Shot envelope.** Where can the robot legally score from? | Recalculated with an aperture model (`control.ShotModel`): a ball may enter the up CELL still rising if it crosses the 60 deg opening moving inward, clear of the lip, and stays in the CELL. With the CAD launch (58 deg, slip 0.5) it scores from **36 in** out, so our half reaches 36 to 64 in. **AUTO can TIP**: T1 expects about 23.6 points (TIP rate 0.78) shooting from 50 in. It hangs on the real slip (none at 0.35, a band on our half from 0.40 up) and launch angle (docs/AUTO.md section 2). | Measure slip and launch angle with **Shot Table Tuner** (section 5, step 6) before trusting T1 to T3. |

> [!IMPORTANT]
> Until questions 9 and 10 are settled, use **Safe Leave+Park** or **T0 Leave + park** in real matches. The shooting tiers are built and tested in simulation, but they abort shooting steps when no legal shot pose exists.

---

## 2. What this robot does

**30-second version.** Benadryl is a mecanum robot with a servo-driven turret carrying one flywheel. The driver intakes POLLEN off the floor, holds R2, and the turret aims at the up CELL of our HIVE, the flywheel spins to the right rpm for the distance, and the gate feeds one POLLEN at a time once the wheel is at speed. Enough POLLEN in a CELL tips the HIVE. Autonomous also scores LEAVE and PARK.

The robot only ever touches POLLEN. It never handles FLOWERS or NECTAR.

### Subsystems

| Subsystem | Hardware | What it does |
|---|---|---|
| Drive | 4 goBILDA 6000 rpm motors, 14:1 belts, 104 mm mecanum, goBILDA Pinpoint | Field-centric drive. Pedro Pathing for autos. |
| Intake | 1 motor, full-width front roller | Floor pickup. Jam detection with auto reverse. |
| Gate (feeder) | 1 Axon Mini (`gate`) | Meters POLLEN from the intake into the turret chute. Opens only when the wheel is at speed. |
| Shooter | 2 motors on one flywheel (4000 rpm max), fixed hood, 58 deg launch | Spins to a distance-based rpm, with speed, jam, stall and current protection. |
| Turret | 2 ganged Axon Minis, 1.148 deg per servo deg, analog feedback | Aims at the up CELL. Falls back to open loop if feedback fails. |
| Depollinator | 2 Axon Minis (`armLeft`, `armRight`) | Front arm. Triangle toggles stow and deploy. |
| Vision | Limelight 3A, chassis-mounted | Reads HIVE tag heights to see which CELL is up, and corrects odometry. Optional. |
| Feedback | Gamepad lightbar and rumble | The robot has no LEDs. |

### Fallback philosophy

Every automatic behavior has a simpler fallback, and the driver can force any of them.

| Layer | Auto | Fixed | Manual |
|---|---|---|---|
| Aim | AIM (turret tracks the CELL from the pose) | FIXED (turret straight) | MANUAL (gamepad2 right stick) |
| Shooter rpm | Distance table | Preset NEAR or FAR | Open loop power (kS + kV x rpm once the Flywheel Auto Tune ran, else the preset powers) |
| Feed | At speed and on target | At speed | gamepad2 R2 feeds regardless |
| Drive | Field-centric | Robot-centric | n/a |

### Failsafes in plain words

- **A missing device never crashes an OpMode.** It logs a warning, disables that feature, and the robot still drives.
- **Bad sensor data is rejected** (NaN, out of range, frozen, impossible jumps) and the next simpler mode takes over, with one amber triple rumble.
- **Lost heading or pose:** auto-aim freezes to FIXED, and drive goes robot-centric (`DIRECT DRIVE`) until good loops return.
- **The shooter never feeds below speed.** It also cuts out on overspeed, jam, stall or overcurrent, and retries a limited number of times.
- **Intake jams reverse automatically**, retry a few times, then stop and rumble.
- **Servos are clamped** to soft limits and slew-limited.
- **Autos have per-step timeouts, stuck detection, and a 30 s watchdog** that parks. They never cross to the opponent side (G402).
- **Nothing moves in INIT** (G403, G404).
- **Low battery** turns off the flywheel idle and scales the intake.
- **Slow loops shed vision and current reads** first.
- **Corrupt tuning.json is quarantined** and the last good copy restored.
- **Automation off:** gamepad1 Options + Share held 1 s turns every automatic behavior off.

---

## 3. Setup from zero

### 3.1 Software

1. Install **Android Studio** (current stable).
2. Use **JDK 21**: either install it, or use Android Studio's bundled JBR (Settings > Build > Gradle > Gradle JDK).
3. Clone the repo and open the folder in Android Studio:
   ```
   git clone <repo-url> biobuzz
   ```
4. Wait for **Gradle sync** to finish. The first sync downloads a lot.
5. Confirm it builds:
   ```
   ./gradlew :TeamCode:assembleDebug
   ```
   On Windows use `gradlew.bat`. If Gradle complains about Java, point `JAVA_HOME` at a JDK 21.

### 3.2 Connect and install

1. Power the robot and connect the laptop to the **Control Hub Wi-Fi**.
2. Connect adb:
   ```
   adb connect 192.168.43.1:5555
   ```
   Skip this if the Control Hub is plugged in over USB.
3. Install the app: press **Run** in Android Studio, or:
   ```
   ./gradlew :TeamCode:installDebug
   ```
4. Push the robot configuration:
   ```
   adb push config/benadryl.xml /sdcard/FIRST/
   ```
5. On the Driver Station: menu (three dots) > **Configure Robot** > tap **Activate** next to `benadryl`. Then menu > **Restart Robot**. The Driver Station header should show `benadryl`.

### 3.3 Wire the robot

Wire to the table in **docs/WIRING.md**. The ports there are placeholders, so either wire the robot to match, or edit `config/benadryl.xml` to match the robot and push it again. **Names must never change** (`HardwareConfigTest` fails the build if the XML and `core/HardwareNames.kt` drift).

| Hub | Gets |
|---|---|
| Control Hub (address 173) | 4 drive motors (0 to 3), turret servos (0, 1), gate (servo 2), turret analog feedback (analog 0), Pinpoint (I2C bus 1), Limelight (USB 3.0) |
| Expansion Hub (address **2**) | Shooter left and right (0, 1), intake (2), spare (3), Depollinator arms (servos 0, 1) |

> [!WARNING]
> The Expansion Hub address must be **2**. Set it with the REV Hardware Client if it is not.
> The Axons must be configured as **Servo (full range)** (500 to 2500 us) and programmed for 355 deg. The XML already does the first part.

### 3.4 Limelight

Full detail in **docs/LIMELIGHT.md**. The short version:

1. Open the Limelight web UI: http://limelight.local:5801 (or http://172.29.0.1:5801 over USB).
2. Slot 0, AprilTag pipeline: Fiducial Markers, family 36h11, tag size 82.55 mm, ID filter 30-45, **Full 3D targeting ON**.
3. Upload the field map `config/biobuzz.fmap` (3D tab), or press cross in **Limelight Check** to upload it.
4. Camera pose in robot space: forward 0.1374 m, right 0, up 0.2182 m, pitch 55, yaw 0.
5. Slot 1 (yellow POLLEN color pipeline) only matters if the camera is re-angled to see the floor.
6. Verify with **Limelight Check** (section 5, step 8).

> [!TIP]
> The robot works without the Limelight. If it is missing, vision features switch off and the driver sets the HIVE with gamepad2 triangle.

### 3.5 Panels

Panels is the live-edit web dashboard for `@Configurable` values. It is **off by default** (R704D).

1. Run **Panels On/Off** (Util) and press cross (ON). The servers start at once. Press circle for OFF. The choice is saved in `/sdcard/FIRST/benadryl/panels.txt` and survives restarts.
2. Restart Robot after every change. The Configurables plugin (live tunable editing) only loads or unloads at app start: after ON it appears, after OFF it is gone only once you restart. **Always Restart Robot after turning Panels OFF before a match.**
3. Connect the laptop to the robot Wi-Fi and open **http://192.168.43.1:8001**. Port 8001 is the Panels web server and 8002 its websocket (fullpanels 1.0.21, `Panels.restartServers`).
4. Pedro **AutoTune** is a different tool, on a different port: **http://192.168.43.1:10158** (section 5, step 2).

How the switch works: Panels starts itself when the app starts (an SDK `@OnCreateEventLoop` hook), not per OpMode. It starts its servers only if its own SharedPreferences flag `autoEnable` is true. Our `TeamPanelsConfig` (a `PanelsConfig` subclass the library finds by class scan) reports disabled while our flag is off, which forces `autoEnable` off at every start. `TeamConfigurablesConfig` keeps the Configurables plugin from loading. **Panels On/Off** calls `Panels.enable()` or `Panels.disable()`.

> [!WARNING]
> **Panels is for tuning only.** Rule **R704D** prohibits Wi-Fi dashboards in matches. With the flag off, every Match OpMode (Teleop Red/Blue, Builder Auto, Safe Leave+Park) also stops the Panels servers at init (`PanelsSwitch.enforceForMatch`). With the flag on, Match OpModes show `!! Panels is ON`; with the flag off but Configurables still loaded from boot they show `!! Panels off but Configurables still loaded`. Turn it OFF and Restart Robot before you queue.

> [!NOTE]
> Panels edits are **live only**. They are lost when the OpMode restarts. To keep a value, a tuner saves it, or you edit tuning.json (section 6).

---

## 4. Bring-up checklist (first power-on)

Run these in order from the Driver Station OpMode list. Wheels up on blocks for anything that spins a motor.

- [ ] **Hub Status** (Util): both hubs found, voltages sane, every I2C device reads, no missing device.
- [ ] **Motor Mapper** (Util): each configured name spins the motor you expect. Fix wiring or the XML if not.
- [ ] **Motor Direction Wizard** (Tune): answer `correct` or `reversed` for each motor. Saves `frontLeft.reversed`, `frontRight.reversed`, `backLeft.reversed`, `backRight.reversed` (and others).
- [ ] **Sensor Dashboard** (Util): Pinpoint heading and position change when you move the robot, analog turret feedback reads a voltage that moves with the turret.
- [ ] **Gamepad Tester** (Util): every PS4 button, stick and trigger shows up. Test rumble and LED here too (Share cycles tests, Options repeats).
- [ ] **Encoder Zeroer** (Util): turret analog feedback. Put the turret at CENTER, press cross to save `turret.analogZeroServoDeg`. Circle flips direction (`turret.analogInverted`). Square after a full sweep saves `turret.analogMaxVoltage`.
- [ ] **Servo Tuner** (Tune): set every servo slot below. Nothing moves until START and then the dpad. Pick the servo with left stick left/right, cross saves to the current slot, circle changes slot.

  | Servo (config name) | Slot | Key saved |
  |---|---|---|
  | `gate` | `open` | `feeder.openPosition` |
  | `gate` | `closed` | `feeder.closedPosition` |
  | `gate` | `min`, `max` | `feeder.minPosition`, `feeder.maxPosition` |
  | `armLeft` | `stow` | `depollinator.stowPosition` |
  | `armLeft` | `deploy` | `depollinator.deployPosition` |
  | `armLeft` | `mid` | `depollinator.midPosition` |
  | `armLeft` | `min`, `max` | `depollinator.minPosition`, `depollinator.maxPosition` |
  | `turretLeft` | `center` | `turret.centerPosition` |
  | `turretLeft` | `limit min (deg)`, `limit max (deg)` | `turret.softMinDeg`, `turret.softMaxDeg` |
  | turret pair (touchpad) | `mirror + trim` | `turret.mirrored`, `turret.rightTrim` |

  The right arm and right turret servo follow the left ones. For the turret, press **touchpad** for PAIR mode so both servos move together, set `mirror + trim` first, then center and limits.
- [ ] **Depollinator stow check:** with the arm stowed, measure the robot in the 18 in cube (open question 1).
- [ ] **Loop Benchmark** (Util): note the loop time. If the drive loop is over budget, see section 9.

> [!TIP]
> **Servo Sweep** (Tune) sweeps one servo back and forth at a set speed. It is for checking travel and binding, and saves nothing.

---

## 5. Tuning walkthrough

Do these **in order**. Each step names its OpMode, what to watch, where the result goes, and when you are done. Tuners that save write to tuning.json automatically (section 6).

> [!IMPORTANT]
> Use a **fresh battery**, competition wheels on real tiles, and every mechanism mounted. Pedro's Foresight values are only valid at the battery voltage you tuned at. Re-run step 2 after any change to weight, wheels or battery type.

- [ ] **1. Drive feedforward.** OpMode: **Drive Feedforward Tune** (Tune). Needs about 2 m of clear floor forward and right. Hold to run.
  - Looks for: smooth traverses out and back, forward and strafe settled speeds. Pick the Pinpoint as the speed source.
  - Saves: `drive.strafeMultiplier` (strafe kV over forward kV).
  - Done when: it finishes without an abort and `drive.strafeMultiplier` was saved (it needs a Pinpoint as the speed source).

- [ ] **2. Pedro Pathing.** OpMode: **Pedro Tuning (AutoTune)** (Pedro). It shows the URL. Open **http://192.168.43.1:10158** on the laptop. Leave the Driver Station alone while a procedure runs, apart from Stop. Clear 6 ft in every direction and keep a hand on Stop.
  1. **Mecanum.** Answer whether each wheel spun forward or reversed. Saves `frontLeft.reversed` and the other three.
  2. **Pinpoint.** Keep the name `pinpoint` and pod type **SWING_ARM**. Push forward, then left, to find pod directions. Run offsets AUTOMATIC. Check the saved offsets against CAD: `pedro.forwardPodY` about **+2.52** and `pedro.strafePodX` about **-5.69**. Check the strafe sign carefully (Pedro issue #185).
  3. **Tests > Odometry Test**: every line must say Good. Then **Localization Test**: push the robot 96 in along a tape measure. If it reads off by a ratio, set `customEncoderResolutionTicksPerMm` in `pedroPathing/Constants.kt` to `13.26291 * reported / actual`.
  4. **Foresight** (15 to 25 min): heading braking, heading tuner, top speeds, deceleration, braking, translational. Accept default distances unless short on space (braking needs at least 15 in). Run it 2 to 3 times and keep a typical run, because each run overwrites the last. Sets `pedro.foresightTuned`.
  5. **Tests > Hold Test, Line Test (48 in), Curve Test, Interpolation Test.**
  6. Run a real auto 10 times from full speed and mark landing spots with tape.
  - Saves: `pedro.*` keys (every one is listed in `opmode/tune/auto/common/TunerKeys.kt`).
  - Done when: Odometry Test all Good, 96 in push reads within 1 in, and the landing spots are **under 1 in and under 3 deg**.

  > [!WARNING]
  > Until Foresight has saved (`pedro.foresightTuned`), the Foresight numbers are another robot's and every auto path is capped at half speed. Do not run real autos before it.

  If stops overshoot, set `brakeAggression` slightly under 1 in Constants.kt. Details: docs/TUNING_PEDRO.md.

  > [!TIP]
  > Panels check (Pedro issue #188): turn Panels on first (Util > **Panels On/Off**, then Restart Robot). On day one change `drive.slowScale` in Panels and confirm the robot reacts. If edits do not apply, do not trust Panels. Edit tuning.json instead.

- [ ] **3. Flywheel.** OpMode: **Flywheel Auto-Tune** (Tune). Hold to run. Watch that the ball would exit outward before turning on "Save directions".
  - Looks for: clean steps, no overcurrent or overspeed abort, encoder agreeing with both motors.
  - Saves: `shooter.kS`, `shooter.kV`, `shooter.feedforwardTuned` (open-loop shots then use kS + kV x rpm for any target instead of the preset powers), `shooter.kA`, `shooter.kP`, optionally `shooter.spinUpCurrentLimitAmps`, and with "Save directions" `shooter.leftReversed`, `shooter.rightReversed`.
  - Done when: the wheel reaches a target rpm and holds it within `shooter.readyToleranceRpm`, and the recovery dip after a shot is small and fast.

- [ ] **4. Turret.** Do the bring-up items first (Encoder Zeroer, Servo Tuner center and limits).
  1. **Servo Timing Tune** (Tune), target turret. Set A and B to two real turret positions. Hold RIGHT BUMPER to run. With the analog feedback picked it measures automatically.
     - Saves: `turret.estimatedSpeedDegPerSec`.
  2. In **Teleop Red**, hold R2 near the HIVE and watch the aim. Use dpad left and right (turret trim +/- 1 deg, max 10) to correct a steady error. A big steady error means a wrong `turret.centerPosition`.
  - Done when: AIM keeps the turret on the up CELL as you drive, and the turret does not jam (TURRET_JAM long red rumble).
  - Jams are judged only once the command has held still for `turret.settleMs` (300 ms) and the lag-modeled estimate (`turret.estimatedSpeedDegPerSec`, `turret.estimatedLagMs`) says it arrived, so a swing or AIM while the robot turns never jams. False jams after a stop: raise `turret.settleMs`.
  - The servos are limp in INIT; at START the open-loop estimate starts from the first analog reading, so arrival is judged on the real move.
  - The feedback counts as tracking only after agreeing at two angles `turret.analogTrackMinDeg` (30) apart. If the Driver Station shows `turret feedback IMPLAUSIBLE: reading is mirrored`, flip `turret.analogInverted` (or move the feedback wire to the other servo); other IMPLAUSIBLE hints point at `turret.analogZeroServoDeg` (re-run Encoder Zeroer). The turret then runs open loop until restart.

- [ ] **5. Gate and Depollinator timing.** OpMode: **Servo Timing Tune** (Tune), targets gate and Depollinator.
  - Saves: `feeder.travelSec`, `depollinator.travelSec`.
  - Done when: the gate reports open and closed without the code waiting too long or too short.

- [ ] **6. Shooter slip efficiency and shot table.** OpMode: **Shot Table Tuner** (Tune). Needs the flywheel (step 3) and gate (step 5) tuned, and POLLEN to shoot.
  1. Pick the distance source with triangle. MANUAL: place the robot square to the CELL, measure the horizontal distance from the turret axis to the opening center, and dial it with dpad left and right (hold L1 for 6 in steps). ODOMETRY: start at the red audience wall (or after an auto), push or drive the robot (sticks, slow) and the distance to the chosen up CELL comes from the pose. Share picks the CELL. Point the robot at the CELL: the turret stays forward.
  2. L3 sets the rpm to the model's window center. R1 spins the flywheel, hold R2 to feed one ball. Dpad up and down change the rpm by 25 (hold L1: 100).
  3. After each shot press circle (made) or square (missed). Touchpad undoes the last mark. Sweep the rpm across the window at 3 or more distances (on our half 40 to 64 in, plus any TELEOP range you use) so both makes and misses are recorded. Points are kept in `/sdcard/FIRST/benadryl/shots.csv` across sessions (hold L1 + touchpad to clear).
  4. Options fits the model to the shots. R3 also fits the launch angle (55 to 61 deg). The fit reads like "slip 0.540, launch 58.0 deg, agrees with 41 of 44 shots".
  5. Cross saves `shot.slipEfficiency` (plus `shot.launchAngleDeg` when fitted) and the makes as `shooter.lutD0..5` / `shooter.lutRpm0..5` (nearby makes merged, unused slots cleared).
  - Done when: the fit agrees with nearly every shot, and shots score from every distance with rpm trim at 0 in **Teleop Red**.
  - `shooter.nearDistanceIn` (50 in) and `shooter.farDistanceIn` (90 in) are the gamepad2 NEAR/FAR presets used when AIM is off. Their rpm is the model's window center at that distance, so they follow the fitted slip.
  - Afterwards regenerate docs/AUTO.md (command at its top) so the AUTO numbers use the measured slip.
  - Slip, `shot.maxRpm` and `shot.minWindowRpm` changes are free. A changed **geometry** tunable (`shot.launchAngleDeg`, `shot.exitHeightIn`, `shot.opening*`, `shot.cellDepthIn`, `shot.ballRadiusIn`, `shot.dragPerIn`, `shot.edgeMarginIn`, `shot.wallRestitution`) no longer matches the precomputed shot table: the robot builds it in the background (a few seconds; the Driver Station warns), and until it is done AIM reads out of range and the shooter uses the NEAR/FAR presets. A fitted launch angle triggers this too. To make it instant again, put the value in the `ShotModel` default and regenerate the table (section 10.4).

- [ ] **7. Intake jam.** OpMode: **Intake Jam Tune** (Tune). Three runs: FREE (empty), LOADED (feed POLLEN continuously, press cross), STALL (wedge the rollers, hands clear).
  - Saves: `intake.jamThresholdAmps`, `intake.jamStallMs`, `intake.jamBlankingMs`.
  - Done when: a real jam reverses the intake and normal intaking never false-triggers.

- [ ] **8. Limelight check.** OpMode: **Limelight Check** (Util). Never drives. Press START so vision reads. Work through the 8 steps in docs/LIMELIGHT.md "Verify on the robot": link, field map, tag heights, botpose, DOWN rejection, TIP, MT2 (leave `vision.useMt2` off), POLLEN.
  - Cross uploads the field map. Circle toggles TAGS and POLLEN. Square snaps odometry to the vision pose (for comparison).
  - Done when: tag heights read within 2 in of 49.8 (UP) or 35.5 (DOWN), and the botpose is within 2 in and 2 deg of a tape-measured spot.
  - If tag heights are off by a steady 2 in or more, adjust `vision.camPitchDeg` or `vision.camHeightIn`, not the tolerance.

- [ ] **9. Feedback check.** OpMode: **Gamepad Tester** (Util). Share cycles rumble and LED tests, Options repeats the current one. This proves the controller rumble and lightbar work. The match cues themselves (section 7.3) fire during **Teleop Red**.

- [ ] **10. Loop time.** OpMode: **Loop Benchmark** (Util). Done when the drive loop is inside budget (docs/LOOP_TIME.md). If it is over, set `motorCachingThreshold` back to 0.01 in `pedroPathing/Constants.kt`.

### Full-field verification

Run each auto tier on a real field, both alliances, one at a time. Do not move to the next until the last one lands correctly.

- [ ] **Safe Leave+Park**: leaves the wall, parks in the LOADING ZONE, ends off the wall.
- [ ] **T0 Leave + park** and **Leave only** from the **Far half** start.
- [ ] **T0 Delay + park**: waits 15 s, then leaves and parks.
- [ ] **T1 Preload tip + park**: only meaningful once a legal shot pose exists (open question 10). Check that it either shoots or aborts the shooting step cleanly and still parks.
- [ ] **T2 and T3**: show `NEEDS TUNING` on the driver station until you set `auto.advancedTuned` to true (section 6.2). Set it only after T1 works and the garden pickup is checked.
- [ ] Repeat each auto 5 times. No G402 crossing, no wall contact, finished inside 30 s.

---

## 6. How tuning.json works

### 6.1 The basics

- Every tuner saves to **`/sdcard/FIRST/benadryl/tuning.json`** on the Control Hub.
- Every OpMode **loads it at init over the Kotlin defaults**. You never copy numbers into code by hand.
- It is one flat JSON object of numbers and booleans, keys like `shooter.kV`.
- **It survives reinstalling the code.** It lives on the hub's storage, not in the app. It is lost if you wipe the hub's storage or replace the hub.
- Writes are atomic (temp file, fsync, rename). Every good write also refreshes `tuning.json.bak`.
- **A corrupt file never blocks a save.** It is moved aside as `tuning.corrupt-<timestamp>.json` and the `.bak` is restored. You see one notice in telemetry.
- The same folder also holds `pose.json` and `hive.json` (the auto-to-teleop handoff).

### 6.2 Back up, restore, and edit by hand

Back up after **every** tuning session, and commit the copy.

1. Pull it into the repo:
   ```
   adb pull /sdcard/FIRST/benadryl/tuning.json config/tuning.json
   ```
2. Commit it:
   ```
   git add config/tuning.json
   git commit -m "Back up tuning.json"
   ```
3. Restore onto a hub (new hub, wiped storage):
   ```
   adb push config/tuning.json /sdcard/FIRST/benadryl/tuning.json
   ```

To set a value by hand (for example `turret.softMaxDeg`, `shot.slipEfficiency`, `auto.advancedTuned`):

1. `adb pull /sdcard/FIRST/benadryl/tuning.json config/tuning.json`
2. Edit the key in `config/tuning.json`. Keep it valid JSON: numbers and `true` or `false`, no comments.
3. `adb push config/tuning.json /sdcard/FIRST/benadryl/tuning.json`
4. Restart the OpMode, so it loads.

> [!WARNING]
> Pushing a file overwrites the whole thing. Always pull first, so you edit the latest version.

> [!NOTE]
> Panels edits do **not** persist. Use Panels to find a value live, then write it into tuning.json.

---

## 7. Driving

One driver on **gamepad1** (PS4). **gamepad2** is fallbacks and manual overrides only. OpModes: **Teleop Red** and **Teleop Blue** (group Match).

### 7.1 gamepad1 (driver)

| Input | Action |
|---|---|
| Left stick | Drive, field-centric. Forward is away from your ALLIANCE AREA |
| Right stick X | Rotate |
| **L2** hold | Intake |
| **L1** hold | Outtake and unjam (wins over L2) |
| **R2** hold | **SHOOT**: aim, spin to the distance rpm, gate feeds only at speed and on target. Release: gate closes, flywheel returns to idle |
| **R1** hold | Slow, precise drive |
| **R3** hold 0.3 s | Heading reset: the way the robot faces becomes forward |
| **L3** hold 0.3 s | Relocalize: robot back flat on your side wall, centered on your LOADING ZONE, facing the field |
| Triangle | Depollinator stow or deploy |
| Square | Aim mode: AIM, then FIXED, then MANUAL, then AIM |
| Dpad left and right | Turret trim +/- 1 deg (AIM only, max 10). Kept all match |
| Dpad up and down | Flywheel trim +/- 50 rpm (max 400). Kept all match |
| Cross hold | POLLEN assist (needs `vision.pollenEnabled`, off by default) |
| **Options + Share held 1 s** | **Disable all automation.** Again to turn it back on |

> [!TIP]
> Automation off means: AIM runs as FIXED, flywheel uses the gamepad2 preset, intake jam auto-reverse is off, vision and POLLEN assist are stopped. Driving, manual controls and the never-feed-below-speed interlock keep working.

### 7.2 gamepad2 (operator, fallbacks only)

| Input | Action |
|---|---|
| Right stick X | Manual turret (when aim is MANUAL or the turret is forced manual) |
| Left stick Y | Manual Depollinator (when forced manual) |
| L2 hold | Spin the flywheel at the preset |
| R2 hold | Manual feed. Works only after a spin-up timeout, with the shooter in open loop, or with the FEEDER override on |
| Dpad up and down | Preset FAR and NEAR |
| Triangle | Flip which CELL is up (when tracking is wrong) |
| **Share** | **Clear faults** (shooter cutoff, intake jam give-up) |
| Options | Debug telemetry on and off |

Overrides: hold **L1** plus a button to force that subsystem **manual**, or **R1** plus a button to turn it **off** (R1 wins).

| Button | Subsystem | Forced manual means |
|---|---|---|
| Cross | Intake | Raw power, no jam logic |
| Circle | Shooter | Open loop |
| Square | Turret | MANUAL stick |
| Triangle | Feeder | Feed when spinning, not only at speed |
| Dpad up | Depollinator | Left stick moves it |
| Dpad down | Drive | Robot-centric |
| Dpad left | Vision | No relocalization |

### 7.3 Rumbles and light colors

The cue plays as a rumble on the controller plus a **gamepad lightbar** color. Higher priority cues interrupt lower ones.

| Event | Rumble | Lightbar | Means |
|---|---|---|---|
| INTAKE_JAM | Long | Red | Jam auto-reverse gave up. Clear with gamepad2 Share |
| SHOOTER_FAULT | Long | Red | Shooter cutoff (jam, stall, overcurrent). gamepad2 Share clears |
| TURRET_JAM | Long | Red | Turret stopped short of its command. It holds, then retries |
| AUTO_END | Long | White | Autonomous finished |
| FALLBACK_ENGAGED | Triple | Amber | A subsystem fell back (turret feedback lost, Limelight dropped, automation toggled, bad pose) |
| LOW_BATTERY | Double | Orange | Battery sagged (once per match). Flywheel idle off |
| LOCALIZATION_RESET | Double | Light blue | L3 relocalize done |
| HIVE_TIPPED | Tap then long | Violet | Vision saw our HIVE TIP and the aim switched CELLS (once per TIP) |
| HEADING_RESET | Single | Blue | R3 heading reset done |
| TIME_60 | Double | Yellow | 60 s left |
| TIME_20 | Triple | Red-pink | 20 s left |
| SHOT_READY | Single | Green | Wheel just reached speed with R2 held |
| SHOT_FIRED | Single | Green-cyan | A shot was counted |
| HOLDING_FULL | Double | White | Defined, but not fired by the current code |

### 7.4 Driver telemetry

Match telemetry is five lines, every 250 ms:

| Line | Shows |
|---|---|
| 1 | Alliance and aim mode, plus `SLOW`, `ROBOT-CENTRIC`, `DIRECT DRIVE`, `!! AUTOMATION OFF` |
| 2 | `Shot READY / spinning / idle`, measured and target rpm, trims, preset, and why aim is invalid |
| 3 | Which HIVE CELL is up, confidence, shots counted, `vision disagrees`, `no vision` |
| 4 | `Faults:` list, or `none` |
| 5 | Loop rate in Hz and worst loop in ms |

Init shows where the start pose came from (`from auto` or `FALLBACK, hold L3 at LOADING ZONE`). Full subsystem detail: gamepad2 Options, or set `teleop.debugTelemetry` true.

---

## 8. Autonomous

Two OpModes in group Match.

| OpMode | Use |
|---|---|
| **Builder Auto** | The normal auto. Pick everything on the Driver Station in INIT. |
| **Safe Leave+Park** | The **fallback**. Drive only: LEAVE then PARK. No builder, no mechanisms. If the follower is dead it drives straight forward open loop for 0.8 s to score LEAVE and skips PARK. |

### 8.1 Builder Auto, step by step

All on **gamepad1** in INIT. Nothing moves in INIT.

1. Select **Builder Auto** and press INIT.
2. Dpad up and down moves between sections: **Alliance, Start, Delay, Preset, Steps, Review**.
3. Dpad left and right changes the value.
4. Cross selects. Circle goes back.
5. To hand-edit steps: choose **Steps**, then dpad moves and edits, cross changes the step kind, **triangle inserts**, **square deletes**, circle exits.
6. Read **Review**: it shows the estimated time bar and any warnings (ERROR, WARN, INFO).
7. Press **Options** to **lock**. The screen shows a green `READY` and the alliance color. Hold **Options for 1.5 s** to unlock.
8. Press START.

The plan is saved on lock and on start, and reloads next INIT.

### 8.2 Presets (tiers)

| Preset | Start (red frame) | Steps | Use when |
|---|---|---|---|
| **Leave only** | Far half | Leave | Debugging, or you only need 3 points |
| **T0 Leave + park** | Far half | Leave, Park | **Default for real matches today.** About 1 s of driving |
| **T0 Delay + park** | Far half | Wait 15 s, Leave, Park | The partner needs the lane first |
| **T1 Preload tip + park** | Audience half | Score preload, Park | After the shot is tuned (section 5, step 6). About 23.6 expected points |
| **T1 Delay + tip + park** | Audience half | Wait 8 s, Score preload, Park | T1, but the partner goes first |
| **T2 Tip + garden + park** | Audience half | T1, then Collect GARDEN, Tip hive, Park | After T1 works. Shows `NEEDS TUNING` until `auto.advancedTuned` is true |
| **T3 Tip + garden + LZ** | Audience half | T2, then sweep the LOADING ZONE, Tip hive, Park | Same as T2. Helps if the partner is a no-show |
| **Custom** | Any | Your own steps | Hand-built plans |

> [!IMPORTANT]
> Per the simulator (docs/AUTO.md) with the default shot model: T1 shoots from 50 in on our half and expects **23.6 points** (TIP rate 0.78), T2 and T3 about 22.6 (one AUTO TIP is the ceiling, they buy TELEOP head start). T0 scores 8. Use T1 only after the Shot Table Tuner has measured slip (section 5, step 6): at slip 0.35 nothing reaches the CELL.

### 8.3 Start positions

The Start section offers two absolute sides. Blue is the 180 deg rotation of red, so red's audience half is blue's far half. Poses below are in the red frame (Pedro inches).

| Side | Pose (x, y, heading) | Used by |
|---|---|---|
| **Far half** | (14.5, 133.5), 270 deg: on the far wall, above the LOADING ZONE | Leave only, T0 presets |
| **Audience half** | (10.5, 20.5), 90 deg: on the side wall below FLOWER F3, clear of the GARDEN | T1, T2, T3 |

The start is a robot-reference pose, so place the robot **exactly** there with the 18 in cube touching the wall. Wrong placement means wrong paths.

### 8.4 Safe Leave+Park controls

In INIT on gamepad1: **dpad left and right** pick the alliance, **dpad up and down** pick the start wall. Defaults come from the builder's saved plan.

### 8.5 Match-day auto checklist

- [ ] Correct **alliance** and **start side** on the screen, and the screen says `READY`.
- [ ] The robot sits exactly on the start pose, with the cube touching the wall.
- [ ] Exactly the preloads you planned are loaded (4 POLLEN for T1 to T3).
- [ ] The Depollinator is stowed and fits the cube.
- [ ] Partner agreed on who goes where (lane and CELL).
- [ ] If anything looks wrong, switch to **Safe Leave+Park**.

---

## 9. Match day and pit troubleshooting

### 9.1 Match-day checklist

- [ ] Fresh, charged battery (Foresight is tuned at charged voltage). Swap it in.
- [ ] Robot config `benadryl` is active, **Hub Status** shows every device.
- [ ] tuning.json backed up and committed (section 6.2).
- [ ] Heading and pose: press **R3** facing away from you, **L3** at the LOADING ZONE before teleop if auto did not run.
- [ ] Turret centered, wires clear, soft limits set if wires cross the turret.
- [ ] Gate and Depollinator move to stow, deploy, open and closed without binding.
- [ ] Flywheel spins up and gate feeds on gamepad1 R2.
- [ ] Both gamepads connected, rumble works, PS4 pad numbered 1 and 2.
- [ ] Limelight lit and **Limelight Check** reads tags (or accept vision off).
- [ ] **Panels OFF** (Util > Panels On/Off shows OFF, then Restart Robot; no `!! Panels` line at init) and the laptop off the robot Wi-Fi (R704D).
- [ ] Robot fits the 18 in cube with the Depollinator stowed.

### 9.2 Pit troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| Drive feels robot-centric, or the robot spins when you push forward | Heading lost or wrong | Point the robot away from you and hold **R3**. If it says `DIRECT DRIVE`, the pose was bad: hold R3 facing away to re-seed |
| Telemetry shows `ROBOT-CENTRIC` | Drive forced manual (gamepad2 L1 + dpad down) | Toggle it back |
| Turret not aiming | A fallback is engaged (FALLBACK_ENGAGED amber triple), or aim is FIXED or MANUAL | Check telemetry `Faults:`. Press **square** to return to AIM. Check the turret analog wire |
| Turret hits a stop, or a wire pulls | Soft limits wide open | Set `turret.softMinDeg` and `turret.softMaxDeg` (CAUTION box at the top) |
| Turret jitters or misses by a fixed amount | Analog zero or direction wrong | Re-run **Encoder Zeroer**, then **Servo Tuner** center |
| Shooter will not feed | Not at speed, not on target, or a fault | Wait for the green SHOT_READY tap. Press gamepad2 **Share** to clear faults. After a spin-up timeout, gamepad2 **R2** feeds manually |
| Shooter feeds but misses | Slip efficiency or table off | Re-do tuning step 6. Use dpad rpm trim in the match |
| Shooter cut out mid-match | Overcurrent, jam or stall protection | gamepad2 **Share**. Check for a stuck POLLEN |
| Intake stopped and rumbled long | Jam gave up | gamepad2 **Share**, then L1 to outtake |
| tuning.json corrupt | Power cut during a write, or hand edit | Handled: it is quarantined as `tuning.corrupt-<time>.json` and the `.bak` is restored. Check the telemetry notice. Restore your committed copy if you need to (section 6.2) |
| Values not what you tuned | tuning.json missing or wiped | `adb push config/tuning.json /sdcard/FIRST/benadryl/tuning.json` |
| Limelight missing or flaky | Cable, boot, or config | Amber triple rumble in teleop. Vision features stop and return by themselves. Check the USB cable, the config name `limelight`, and Limelight Check |
| Wrong HIVE targeted | Vision disagrees or tracker wrong | gamepad2 **triangle** flips the up CELL |
| Loops slow (`SLOW LOOP`) | Too many hub commands, or a hub on a weak cable | Run **Loop Benchmark**. Check the RS-485 cable. The loop sheds vision and current reads on its own. Section 5 step 10 |
| Auto shows `NEEDS TUNING` | T2 or T3 not marked tuned | Finish step 5 of verification, then set `auto.advancedTuned` |
| Auto drifts or overshoots | Pedro or Pinpoint not tuned | Re-run Pedro steps. Check `pedro.foresightTuned` and the pod offsets |
| Auto paths are slow | `pedro.foresightTuned` is false (half speed cap) | Run Foresight |
| Robot will not move in an OpMode | Missing device or `Automation` stuck off | Check Hub Status, then Options + Share to toggle automation |
| Gradle build fails | Wrong Java | Use JDK 21, set `JAVA_HOME` |

---

## 10. Code map

Root package: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`

```
core/            Robot singleton, OpModeBase, Tunables (tuning.json), HardwareNames, Globals, LoopTimer
core/io/         Cached motor and servo wrappers (skip redundant writes)
input/           PS4 gamepad layer: edge detection, hold timers
feedback/        Rumble and lightbar cue engine (debounced, priority based)
control/         Pure math (shot model, filters, profiles). Unit tested
subsystem/       Drive, Intake, Shooter, Feeder (gate), Turret, Depollinator, Vision
command/         FTCLib commands per subsystem
field/           Field map, HIVE tracking, tag classification, aim solver, wall rules
auto/            Paths, planner, step runner, shot envelope
auto/builder/    Driver-station auto builder: model, presets, menu, screen, plan compiler
pedroPathing/    Pedro Constants and the AutoTune OpMode
opmode/teleop/   Teleop Red and Teleop Blue, DriverControls (button mapping)
opmode/auto/     Builder Auto and Safe Leave+Park
opmode/tune/     Util and Tune OpModes
opmode/tune/auto/  The self-tuners (flywheel, drive, intake jam, servo timing)
```

Other folders: `config/` (robot configuration, Limelight field map), `docs/` (everything written down), `TeamCode/src/test/` (unit tests).

### 10.1 OpMode list

| Group | OpMode names |
|---|---|
| Match | Teleop Red, Teleop Blue, Builder Auto, Safe Leave+Park |
| Pedro | Pedro Tuning (AutoTune) |
| Tune | Motor Direction Wizard, Servo Tuner, Servo Sweep, Servo Timing Tune, Drive Feedforward Tune, Flywheel Auto-Tune, Intake Jam Tune, Position Mechanism Auto-Tune, Shot Table Tuner |
| Util | Hub Status, Motor Mapper, Sensor Dashboard, Gamepad Tester, Encoder Zeroer, Limelight Check, Loop Benchmark, Panels On/Off |

**Position Mechanism Auto-Tune** shows results only and saves nothing: Benadryl has no motor-driven position mechanism.

### 10.2 Where things live

| Need | Go to |
|---|---|
| Hardware names (the only place) | `core/HardwareNames.kt` |
| Wiring table | `docs/WIRING.md` and `config/benadryl.xml` |
| Controller mapping | `opmode/teleop/DriverControls.kt` |
| Pedro constants | `pedroPathing/Constants.kt` |
| Tuned values on the robot | `/sdcard/FIRST/benadryl/tuning.json` |
| Tuner key names | `opmode/tune/auto/common/TunerKeys.kt` |

### 10.3 Add a tunable

1. Put the value in the subsystem's `@Configurable` config object as a `@JvmField var`.
2. Register it in that object's `init` block. The key must look like `subsystem.name`:
   ```kotlin
   @Configurable
   object LauncherConfig {
       @JvmField var kV = 0.0004
       init { Tunables.register("launcher.kV", ::kV) }
   }
   ```
3. If a tuner OpMode should write it, add a constant in `TunerKeys.kt` and save with `Tunables.save("launcher.kV", value)`. `TunerKeysTest` checks that tuner keys are real registered keys.
4. Do not hard-code hardware names. Add them to `HardwareNames.kt` and `config/benadryl.xml` together.

### 10.4 Tests

```
./gradlew :TeamCode:testDebugUnitTest
```

Tests check, among other things, that `config/benadryl.xml` matches `HardwareNames`, that the Limelight field map matches `FieldMap`, and that every auto preset is rule-legal in the simulator on both alliances.

**Shot table.** `control/ShotModelTable.kt` is generated: the shot model's rpm windows for the default `shot.*` geometry, loaded at init in about 2 ms instead of solving 1200 shots on the Control Hub. `ShotModelTableTest` fails when it no longer matches the model (a geometry default, a grid constant or the solver changed). Regenerate it, then run the tests again and commit the file:

```
./gradlew :TeamCode:testDebugUnitTest --tests '*ShotModelTableTest*' -PregenShotTable=true
./gradlew :TeamCode:testDebugUnitTest
```

---

## 11. Docs index

| Doc | What is in it |
|---|---|
| [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) | The contract: owner rules, failsafe list, package layout, conventions |
| [docs/CAD.md](docs/CAD.md) | Software-facing robot spec from the CAD, plus owner answers and follow-up measurements |
| [docs/WIRING.md](docs/WIRING.md) | Hub ports, the robot configuration, how to install it |
| [docs/CONTROLS.md](docs/CONTROLS.md) | Full driver and operator controls, feedback, telemetry |
| [docs/TUNING_PEDRO.md](docs/TUNING_PEDRO.md) | Pedro AutoTune checklist (Foresight, pods, tests) |
| [docs/PEDRO.md](docs/PEDRO.md) | Pedro Pathing research, version decision (section 8), constants |
| [docs/LIMELIGHT.md](docs/LIMELIGHT.md) | Limelight setup, pipelines, field map, on-robot verification |
| [docs/AUTO.md](docs/AUTO.md) | Generated: start search, preset results, pickup spots, simulator assumptions |
| [docs/LOOP_TIME.md](docs/LOOP_TIME.md) | Loop-time techniques and the Panels legality rule (R704D) |
| [docs/GAME.md](docs/GAME.md) | The game as a software spec: field frame, HIVE, scoring, rules |
| [docs/LESSONS.md](docs/LESSONS.md) | Lessons from earlier teams' code |
| [docs/handoffs/](docs/handoffs/) | Design handoffs for the feedback system and the tuner OpModes |
| [docs/cad/](docs/cad/) | Raw BOM and a picture of the full robot |
