# CAD.md: software-facing robot spec

Source: Onshape "Biobuzz v1 - REVISED", assembly "Full Robot" (doc 2dfa2f313ea5ccf7ed464f20, workspace Main), read 2026-12-21 via the Onshape REST API (BOM, assembly occurrences, precise part bounding boxes, mates, Master part studio sketch dimensions). Raw flat BOM: `docs/cad/bom.txt`. Picture: `docs/cad/full-robot-iso.jpg`.

Confidence tags: **[CAD]** read directly from a sketch dimension, mate or BOM. **[derived]** computed from bounding boxes or transforms, about ±0.1 in. **[guess]** inferred, owner must confirm (see Open questions).

## Frames and conventions

- CAD assembly frame: **+x = robot right, +y = robot forward (intake side), +z = up.** [derived: the "Right dt" sub-assembly sits at +x and the intake at +y]
- Floor plane is at CAD z = 5.48 in. [derived: wheel center z 7.53 minus 52 mm wheel radius; the Master part studio origin is also at z 5.48]
- **Robot reference center = drivetrain center = CAD (x 1.44, y 6.50)**, the midpoint of the four mecanum wheel axles. All offsets below are given from this point in robot terms: forward/back, left/right, and height above the floor.
- Master part studio variables: `ground_clearance = 10 mm`, `intake_compression = 5 mm`, `plate_thickness = 1/8 in`, `pod_thickness = 56 mm`.

## Overall size vs the 18 in start cube (R102)

| Axis | Extent | Notes |
|---|---|---|
| Width (x) | ~13.6 in (intake side guards -5.37..8.24) | Wheels span -4.73..7.61. Inside 18 in. [derived] |
| Height (z) | 16.26 in (floor to the top of the shooter side plates) | Inside 18 in. [derived] |
| Length (y) | **~20.5 in** (wheel rollers -1.03 to the front 64 mm standoffs at 19.46) | **Over 18 in as modeled.** The front standoffs carry the Depollinator pivot. The intake side guards end at 15.45. See Open question 1. [derived] |

The Master studio has "Topdown Sizing" and "Sideview Sizing" sketches, each an 18 in box. [CAD]

## Control system

- **2 hubs.** The BOM lists 2x "Control Hub" models, read as 1 Control Hub plus 1 Expansion Hub. They are mounted vertically on the inside of each drive side plate. [CAD, the hub type is a guess]
- Power switch: REV-31-1387, top rear-left. [CAD]
- **Motors: 8 real, at the R503 limit of 8.** 4 drive, 2 intake (or 1 intake plus 1 transfer), 2 shooter. The BOM lists 9 motor bodies, but "Drive + Intake > YellowJacket <1>" and "Drive + Intake > 6000rpm Motor <1>" sit in the same place, so they look like one motor modeled twice. See Open question 2.
- **Servos: 5.** 2 Depollinator (Axon Mini), 1 intake gate/stopper (Axon Mini), 2 turret (Axon Mini). Under the R503 limit of 8. [CAD; the BOM text says "Max Servo" but the instances are "Mini Servo - 25t spline (AXON)"]

## Drivetrain

- **Mecanum, 4x goBILDA 104 mm mecanum wheels**, belt driven. [CAD]
- Motors: 4x goBILDA bare motor (BOM "Bare Motor (without axle)", modeled as "Simplified goBILDA Motor", 1/8 in round output shaft), **goBILDA 6000 rpm bare motor, 28 CPR**. [owner, Dec 21]
- Reduction is **14:1** in two belt stages: [CAD, sketch "Drivetrain Profile"]
  - Stage 1: 20T GT2 on the motor to a 70T GT2 intermediate pulley, 104-tooth GT2-2 belt (3.5:1).
  - Stage 2: 20T HTD3 to an 80T HTD3 wheel pulley, 110-tooth GT2-3 belt (4:1).
- Theoretical free speed: 6000 / 14 = 428.6 rpm at the wheel, which is about **92 in/s (2.33 m/s)**. 28 x 14 = 392 ticks per wheel revolution (not used, Pinpoint does localization).
- Wheel axle positions: left x -3.97, right x 6.85, so **track width 10.82 in** (axle-center to axle-center across). Rear axle y 1.86, front axle y 11.13, so **wheelbase 9.27 in**. [derived]
- Motor layout: each side has two motors stacked fore-aft near y 5.75 and y 7.24 at z 6.94, belted forward and back to the wheels. The Right dt motors are at x 3.87 and the Left dt motors at x -0.99. [derived; which motor drives which wheel must be confirmed with the MotorMapper opmode]

## Localization

- **goBILDA Pinpoint** odometry computer, mounted flat, its axes aligned with the robot (identity rotation), at CAD (0.53..2.10, 5.66..7.33, z 6.07..6.78). [CAD]
- **2x goBILDA swingarm odometry pods (3110-0001-0002, 32 mm omni)**, both at the rear of the robot: [derived from the omni-wheel bounding boxes]

| Pod | Rolls along | CAD center (x, y) | Offset from robot center |
|---|---|---|---|
| Forward (parallel) pod | y (forward) | (-1.08, 0.82) | **2.52 in LEFT**, 5.68 in behind |
| Strafe (perpendicular) pod | x (strafe) | (3.86, 0.82) | 2.42 in right, **5.69 in BEHIND** |

- In Pinpoint/Pedro terms (forward pod Y offset, left positive; strafe pod X offset, forward positive): **forwardPodY = +2.52 in, strafePodX = -5.69 in**. Encoder directions must be checked on the robot.
- IMU: the Pinpoint's internal IMU. No other IMU is used (the Control Hub IMU is available but not needed).

## Intake (POLLEN only)

- POLLEN is 2.8 in. The intake path is sized for a 2.8 in ball with 5 mm compression, about 14 in long, running from the floor at the front up and back to the turret center. [CAD, sketches "Intake Path" and "Intake"]
- Rollers: a full-width front roller (8x molded "Wheel" on a 335 mm shaft), left and right "Vector" wheels, and "Simba's Wheel" compliant wheels on 100 mm and 150 mm shafts that lift the ball. All are belt-coupled through 18T HTD5 pulleys and 40-tooth HTD5 belts, a 50T/35T compound, a 60T/50T/35T compound, and 160-tooth GT2 belts. [CAD]
- **Intake motor**: a 6000 rpm bare motor on the "Intake Motor Mount" (front right, high, CAD x 4.05..7.40, y 12.21..14.29). Its first stage is 20T to 60T GT2 (114-tooth belt), 3:1, followed by the compound stages. [CAD]
- Second intake-area motor: a 6000 rpm bare motor low at the rear center (CAD x -1.08..2.27, y 3.35..4.83, z 6.2..7.7), 20T GT2 into a 160-tooth belt to the 60T/50T/35T compound. It looks like a second stage of the intake or transfer. [guess, see Open question 2]
- **Intake stopper/gate**: 1 Axon Mini (with a goBILDA 1908 25T servo hub) on the left intake rail, next to the "Intake Stopper" part. It holds POLLEN back before the shooter. [guess on its role]
- Sensors in the intake: **none modeled.** There is no color, distance, beam-break or limit sensor in the CAD.

## Depollinator

- A pivoting front mechanism (a "Depollinator" bar with Left and Right Depollinator Arms) on revolutes at the front 64 mm standoffs. [CAD]
- It is driven by **2 Axon Minis** (left at CAD x -4.17..-2.83, right at x 5.70..7.04, both at y 10.3..11.1, z 11.3..13.4). Each drives through 16T to 16T HTD5 pulleys on a 73-tooth belt, 1:1, so arm angle equals servo angle. [CAD]
- The "Depollinator" sketch has a 100 deg angle dimension, probably the arm's swing range. [guess]
- Purpose unclear: it may knock or pull POLLEN out of FLOWER bottoms or a GARDEN. See Open question 4.

## Turret

- **Servo-driven turret on a lazy susan** (custom inner and outer races). The turret axis is at CAD (1.44, 7.10): **centered left-right, 0.60 in forward of the robot center.** [derived]
- Drive train: **2x Axon Mini** (ganged) on goBILDA low-profile servo hubs, each with an 80T hub-mount gear (MOD 0.8). Both mesh one 20T pinion (MOD 0.8, 8 mm REX). That shaft carries a 33T spur gear (MOD 1.5), which meshes the 115T turret ring gear (MOD 1.5). [CAD, sketch "Servo Turret" and planar/slider mates]
- **Turret angle = servo angle x (80/20) x (33/115) = 1.1478 x servo angle.** An Axon at 180 deg of travel gives about 207 deg of turret; at 355 deg (Axon max programmable range) it gives about 407 deg. [derived]
- Feedback: Axon analog position output, wired to an analog port (owner, Dec 21; see docs/WIRING.md). The code falls back to open loop on its own if the signal is missing or bad.
- Travel: Axons programmed for 355 deg, only the middle 350 used, so the turret covers 350 x 1.148 = about 401.8 deg (+/-200.9 from forward). No cable-wrap limit for now. [owner, Dec 21]
- The POLLEN feed passes vertically through the turret center. The lazy susan has an 88 mm inner diameter, and the turret top-view sketch has 88 and 140 mm diameters. [CAD]

## Shooter (on the turret)

- **Single flywheel stack**: 3x 72 mm SWYFT flywheels and 1x 72 mm goBILDA hogback wheel on one shaft (168 mm 8 mm REX standoff). The shaft axis runs along robot x when the turret faces forward. [CAD]
- **2x 6000 rpm bare motors (28 CPR)**, one on each side, each 20T GT2 to a 30T GT2 on the flywheel shaft (110-tooth belt). **Flywheel = 2/3 x motor speed, so 4000 rpm max.** [CAD, mates "20t <-> 6000rpm Motor", "20t <-> 30T"]
- Surface speed at 4000 rpm: 72 mm x pi x 66.7 rps = **about 15.1 m/s max**.
- Encoder: 28 x 1.5 = **42 ticks per flywheel revolution** (read from one shooter motor's port).
- **Bottom roller**: a 1 in AndyMark 40A wheel (plus 2 "Bottom Roller thing" parts) on a second shaft. It is driven from the flywheel shaft by 20T (8 mm REX) to 30T GT2, so roller rpm = 2/3 x flywheel rpm (no motor of its own). It sits just below and behind the flywheel and feeds the ball into the flywheel. [CAD]
- Guides: Back Guide, Front Guide and 2x Shooter Side Plate, from the "Final?" part studio.
- **Hood: fixed.** There is a "Hood" part in "Shooter Parts", but it is not in the Full Robot assembly and no hood servo is in the BOM. The sketch "new new shooter" has 15 deg and 30 deg angle dimensions, which are likely the launch-angle geometry. **Launch angle is unconfirmed**, see Open question 6. [guess]
- Flywheel axis height: **14.36 in above the floor** (CAD z 19.84). The flywheel top is 15.78 in above the floor, so the release point is about 14.4 to 15.8 in high. The axis is about 0.1 in behind the robot center fore-aft (it rotates with the turret). [derived]

## Camera

- **Limelight 3A**, on a "Limelight Mount" fastened to a drivetrain U-channel. **It is chassis-fixed and does not rotate with the turret.** [CAD mates]
- Body center: **centered left-right, 5.41 in forward of the robot center, 8.59 in above the floor.** [derived]
- Orientation: it faces forward (+y), tilted **up 55 deg above horizontal (35 deg from vertical)**. The "Limelight" sketch has a 35 deg angle. Derivation: the body's thin axis (its local z, the lens normal) maps to world (0, 0.574, 0.819). [derived; the sign assumes the lens is on the local +z face, so confirm, see Open question 7]
- The Limelight 3A is the only R702-legal vision coprocessor. It is the only vision sensor on the robot.

## Other sensors

None modeled: no color, distance, beam-break or limit switches, and no extra encoders. The Pinpoint (with its IMU) and the Limelight are the only sensors.

## Center of mass

Not reliable: the assembly mass properties carry no real mass data (materials are unset). Treat the center of mass as about the robot center, raised by the turret.

## Hardware budget (R503: max 8 motors, 8 servos)

| Type | Count | Items |
|---|---|---|
| Motors | 8 (if the duplicate theory holds) | 4 drive, 2 intake/transfer, 2 shooter flywheel |
| Servos | 5 | 2 turret (ganged), 2 Depollinator, 1 intake stopper |
| Sensors | 2 | Pinpoint (I2C), Limelight 3A (USB) |

## Owner answers (Dec 21)

- Q3: drive motors are goBILDA 6000 rpm bare motors, 28 CPR, with the 14:1 belts.
- Q5: turret Axons are programmed for 355 deg; the code uses only 350 (positions 0.007 to 0.993). Turret = 1.148 x servo, so about +/-200.9 deg. No cable limit for now; the soft limits default wide open and are tunable. Analog feedback is wired.
- Q8: the intake stopper is a metering gate into the turret chute.
- Q10: 1 Control Hub plus 1 Expansion Hub. Port layout and the configuration file: docs/WIRING.md and config/benadryl.xml.
- No robot LEDs: feedback is the gamepad lightbar and rumble only.
- Flywheel idles at a low tunable rpm (`shooter.idleRpm`, 1200) and turns idle off on a low battery (`shooter.lowBatteryIdleRpm` = 0).

## Open questions for the owner

1. **Start length looks like about 20.5 in** (rear wheel rollers to the front Depollinator standoffs at the front). Does the Depollinator or intake fold in for the start (R102 18 in cube)? Is there a stow position the code must command at INIT?
2. **Motor count:** the BOM has 9 motor bodies. Is "YellowJacket <1>" in "Drive + Intake" a duplicate of the rear "6000rpm Motor <1>"? What does that rear-low motor drive: the intake lower stage, a transfer, or the whole intake (with the front one a second intake stage)?
3. **Drive motors:** are they goBILDA 6000 rpm bare motors (28 CPR) with the 14:1 belt reduction?
4. **Depollinator:** what is it for, and what are its positions (stowed, deployed, any middle position)? Is the swing 100 deg?
5. **Turret feedback:** are the Axon Minis' analog position wires connected to analog ports? What Axon range is programmed (180 or 355 deg)? Is there a cable-wrap or hard-stop limit on turret travel?
6. **Launch angle:** is the hood fixed? At what exit angle (15 or 30 deg from where)? Is the "Hood" part in "Shooter Parts" going on the robot?
7. **Limelight pitch:** confirm it points forward and 55 deg up, and that it is chassis-mounted, not on the turret.
8. **Intake stopper servo:** confirm it is a gate that holds POLLEN before the shooter, and its open and closed positions.
9. **Sensors:** any plans for a color or distance sensor or beam break to count held POLLEN (for the G407 4-element limit)? None are in the CAD.
10. **Hubs:** confirm 1 Control Hub plus 1 Expansion Hub, and which motors and servos go on which hub (shooter and drive motors on the Control Hub are best for loop time).

## Follow-up measurements (Dec 21)

Method: Onshape REST API from the signed-in page. Sketch geometry from the Master part studio ("new new shooter", "Depollinator", "Intake Path"), the "Final?" shooter part studio, and Full Robot occurrence transforms. The intake part studio frame maps to the assembly as y_asm = y_master + 8.49 in, z_asm = z_master + 5.48 in (floor), checked by solving each rotating part's fixed point. Master z is height above the floor (flywheel axle sketch 14.29 in, assembly 14.36 in above the floor).

### 1. Shooter launch angle (fixed hood)
- The fixed hood is the **"Front Guide"** part in the "Final?" part studio, not the unused "Hood" in "Shooter Parts". Its inner face is a straight line at **57.7 deg above horizontal**. The sketch's 30 deg dimension reads as about 30 deg from vertical, so the design intent is about 60 deg.
- The ball (2.8 in) is drawn at release with its center 15 deg below the flywheel center (the 15 deg dimension). There the flywheel tangent is 74.9 deg, but the ball center is constrained to the hood line. It leaves flywheel contact just past this point and leaves the hood top about 0.4 in later.
- **Launch elevation: about 58 deg (+/- 3 deg) above horizontal.** Confidence: medium-high (geometry exact, release dynamics estimated).
- **Exit height** (ball center): 13.6 in above the floor at flywheel release, about 14.0 in where it leaves the hood.
- **Compression:** about 6 mm (0.24 in) total at the pinch (flywheel surface to hood face 2.56 in vs a 2.8 in ball). About 3 mm at the drawn release (1.3 mm on the wheel, 1.7 mm on the hood).
- Feed: a 1 in roller at the back of the chute pushes the ball (sitting at the turret center, 10.7 in master z) up into the flywheel and hood gap. A "Back Guide" part sits behind it.
- Implication: with a fixed ~58 deg launch, only flywheel speed varies with distance. At typical ranges the ball comes down steeply into the CELL; the distance to RPM table has to be measured.

### 2. Depollinator
- The arms **pivot on the front intake roller shaft** (master (y 6.4, z 3.67): 3.67 in above the floor, assembly y 14.89). The arms are 1:1 belt-driven from the servos at master (2.16, 7.34) with 16T HTD5 pulleys.
- The arm tip carries a 12 in wide bar (the 64 mm standoffs between the arms, which are what the earlier ~19.5 in front-length reading came from). It has a flat foot about 2.4 in long and 0.44 in thick.
- **Sketch pose = deployed:** the foot sits on the floor (bottom 0.06 in) about 4.1 in in front of the pivot (assembly y ~19.0), arm angle -38 deg. Arm reach is 5.15 in.
- **CAD assembly pose:** rotated 20.3 deg up from deployed, with the foot about 1.5 to 2.1 in off the floor and the tip at assembly y ~19.8.
- **Purpose (inferred, medium):** a low, thin floor rake in front of the intake roller. A foot under 0.5 in tall fits into a FLOWER's 3.55 in bottom retrieval opening (G418 allows POLLEN removal only from the bottom), and it can sweep POLLEN back toward the roller it pivots on. "Depollinator" means taking POLLEN out of FLOWERS.
- **Stow:** the 100 deg sketch dimension reads as the swing. Rotating 100 deg up from deployed puts the tip at assembly y ~17.3, which makes the start length about 18.3 in (rear wheel rollers at -1.03): **0.3 in over the 18 in cube.** About **105 to 110 deg** up from deployed brings the tip to y 16.5 to 17.0 and the length to about 17.5 in, which fits. The front roller (front at y 15.9) then limits the length.
- Max reach when horizontal: y 20.0, so the robot is about 21.1 in long. That is within the 24 in expansion limit (R105).

### 3. Intake stopper
- Fixed-point solve on its Full Robot transform puts the stopper's rotation axis at master (y -3.06, z 4.44): assembly y 5.43, 4.44 in above the floor, at the back of the intake.
- That is at the bend where the ball path turns from the forward ramp into the vertical chute that lifts the ball to the turret center (the path runs (1.98, 3.13) -> (-0.24, 4.83) -> (-1.39, 6.78) -> up to (-1.39, 9.89)).
- **Role (inferred, low-medium):** a gate that holds POLLEN in the intake ramp before it enters the vertical lift, metering balls into the turret and flywheel. In the CAD pose it is rotated -17.8 deg from its modeled orientation. Open and closed angles are not dimensioned, so set them with the ServoTuner.

### 4. Start configuration (18 in cube)
- Only the Depollinator has to fold. Stow it at least about 105 deg up from the floor (deployed) pose. Everything else fits: width 13.6 in, height 16.3 in, length without the Depollinator about 16.9 in (front roller y 15.9 to rear rollers -1.03).
- Two loose shims in Full Robot (at y -11.6 and -15.6) inflate the assembly bounding box. They are not real geometry.

### 5. Intake
- **Floor pickup only, at the front, full width** (front roller on a 335 mm shaft). The ball path starts on a floor ramp at master y 6.03 (assembly 14.5) and climbs under four 1.89 in compliant rollers and two 1.38 in back rollers to the turret center.
- The front roller bottom is 2.69 in above the floor vs a 2.8 in ball: 0.11 in (about 2.8 mm) squeeze at entry, before wheel compliance. Ground clearance variable: 10 mm.
