# Limelight 3A: setup, pipelines, verification

Code: `subsystem/Vision.kt` (adapter), `subsystem/VisionLogic.kt` (mount, gate, watchdog, POLLEN
math), `field/HiveTagClassifier.kt` (UP/DOWN, debounce, TIP edge), `field/LimelightFieldMap.kt`
(field map), `command/vision/VisionCommands.kt`, `opmode/tune/LimelightCheck.kt` (Util opmode).
Tunables: `VisionConfig`, keys `vision.*`.

## Read this first: POLLEN finding and the CAD mount

The CAD mount (docs/CAD.md) pitches the camera **55 deg up**. The Limelight 3A vertical FOV is
42 deg, so the lowest ray in the image is 55 - 21 = **34 deg above horizontal**. A POLLEN on the
floor (center 1.4 in up, lens 8.6 in up) is below horizontal, so **the camera can never see
floor POLLEN**. POLLEN in a FLOWER (ring at 21.5 in) is visible only within about 19 in.

So the POLLEN features (slot 1, the gamepad1 cross assist, `ApproachPollen`) ship **off**
(`vision.pollenEnabled = false`). `PollenFinder.floorInView` reports whether the configured mount
can see the floor at all (shown in Limelight Check). Enabling them needs a camera that looks
below horizontal (a second camera is not legal: R702 allows one Limelight). Re-pitching the one
camera trades away HIVE tag coverage (tags at 49.8 in need 34 to 55 deg of elevation from
30 to 60 in away). This is CAD open question 7.

## What vision does, and what happens without it

The robot works fully without the Limelight: odometry drives, the driver's gamepad2 triangle
sets the HIVE, aim runs from the odometry pose. Vision only adds:

| Feature | Default | Uses |
| --- | --- | --- |
| HIVE UP/DOWN from tag heights, TIP detection | on | slot 0, camera-space tag positions + `vision.cam*` mount. No odometry |
| MT1 relocalization when nearly still | on (teleop) | slot 0 botpose + uploaded field map + Limelight UI camera pose |
| Relocalization during an auto DriveTo path | off (`vision.relocalizeDuringPath`) | very-high-confidence `vision.path*` limits when on. Never while the drive holds on a lost or teleported pose |
| HIVE votes in AUTO | on | same tag heights; confirms or denies each TIP (docs/AUTO.md) |
| MegaTag2 | off (`vision.useMt2`) | needs the on-robot check below first |
| POLLEN finder, teleop assist, auto approach | off (`vision.pollenEnabled`) | slot 1 |

Failsafes:
- Absent at init: health ABSENT, nothing runs, no rumble.
- Disconnected (`isConnected` false), no update for `vision.noDataMs` (500 ms), or a result
  timestamp frozen for `vision.frozenMs` (1000 ms): every vision feature stops, one
  FALLBACK_ENGAGED (amber triple rumble), health DEGRADED. It comes back by itself after
  `vision.recoverMs` (500 ms) of good data. A camera still booting at init never signals.
- The SDK throws: back off 2 s and retry; after 5 throws, vision is off for the OpMode.
- gamepad2 R1+dpad left turns vision off, L1+dpad left forces it manual (both stop everything).
  Automation off (gamepad1 options+share) stops it too.
- Slow loops shed vision on alternate loops.

## HIVE tip detection

- Each tag's height above the TILES comes from its camera-space position (Limelight camera
  space: +X right, +Y down, +Z out of the lens) through the fixed mount:
  `z = camHeightIn + Z sin(pitch) - Y cos(pitch)`. Only positions are used: the SDK labels the
  per-tag angle array inconsistently.
- UP is 49.80 in, DOWN 35.53 in (GAME.md 3.6), 14 in apart. A tag within `vision.tagHeightToleranceIn`
  (4 in) of one of them is classified; anything between (a HIVE mid-TIP) is ignored.
- Per frame and per CELL of our HIVE: the median of that CELL's tags gives one vote, with
  confidence = height margin x range factor (`vision.tagMaxRangeIn`) x fraction of tags that agree.
  A CELL votes only after `vision.hiveMinFrames` (3) frames over `vision.hiveMinSpanMs` (150 ms)
  agree, then `HiveTracker` applies its own 0.75 s window, 6 votes and 80% supermajority.
- The driver's gamepad2 triangle still wins (HiveTracker rules unchanged).
- A vision-made flip of our HIVE fires one HIVE_TIPPED cue (tap then buzz, purple, 4 s
  cooldown). Manual toggles and shot counting never fire it.
- AUTO feeds the same votes to its tracker. Any frame with one of our HIVE tags (any height) is a
  "look": while vision looks, a shot count does not flip the CELL, vision decides; after
  `autoTiming.visionLookMaxBlockSec` (3 s) past the flip delay the count flips anyway. Still UP
  `autoTiming.tipSettleSec` (1.8 s) after the last counted shot means the TIP failed: the count
  clears and the next shooting step fires at the same CELL. Only sightings stamped after the
  settle time count toward that, so a slow TIP is not denied. With no look at all, the count flips
  after `autoTiming.countFlipDelaySec` as before. ConfirmTip waits up to
  `tipSettleSec` + the tracker's vote window (0.75 s) + `autoTiming.tipConfirmVisionMarginSec`
  (0.3 s), 2.85 s by default, while vision watches a TIP in progress, so a denial can still form.
- Teleop order is unchanged: manual > vision > counting (counting never flips in teleop).

## Relocalization (MegaTag1)

`Vision.shouldRelocalize` accepts the botpose only when all hold:
- **Every HIVE tag in the frame (both alliances) reads UP.** The field map has UP poses only; a
  DOWN tag in view would put the botpose off by about 14 in of height and 60 deg of tilt.
- 2+ tags, or 1 tag closer than `vision.singleTagMaxDistIn` (48 in avg distance); avg distance
  under `vision.maxAvgTagDistIn` (100 in).
- Latency under 80 ms, staleness under 150 ms, robot under 4 in/s and 20 deg/s.
- Correction under `vision.maxCorrectionIn` (24 in) and heading within
  `vision.maxHeadingCorrectionDeg` (10 deg) of odometry (outlier rejection; the Pinpoint IMU
  heading is trusted over a wild solve), and over 1 in or (multi-tag) 2 deg, else it only adds
  jitter. At most one per second.
- A single-tag solve moves x/y only and keeps the odometry heading (one 3.25 in tag's yaw is
  noisier than the IMU). Multi-tag solves set the heading too.
- During an auto DriveTo path (the runner's `PathActivity`, not Pedro's isBusy, which also covers the hold after arrival): refused unless `vision.relocalizeDuringPath`, then 2+ tags, under 60 in,
  correction under 4 in and 3 deg, under 12 in/s.

## Slot 0: AprilTag pipeline

In the Limelight web UI (connect the robot's Wi-Fi, http://limelight.local:5801 or
http://172.29.0.1:5801 over USB):

| Tab | Setting | Value |
| --- | --- | --- |
| Pipeline | Pipeline type | Fiducial Markers (AprilTag) |
| Pipeline | Slot | 0 (`vision.pipeline`) |
| Input | Resolution | 640x480 (50 fps). Use 1280x960 only if tags past 80 in are missed |
| Input | Exposure | as low as still detects tags under event lighting (start about 1500 us; motion blur kills tags at speed) |
| Input | Gain | raise only if the image is too dark after the exposure cut |
| Standard | Family | AprilTag Classic 36h11 |
| Standard | Tag size | 82.55 mm (3.25 in) |
| Standard | Detector downscale | 1 (raise to 2 if fps drops under 30) |
| Standard | ID filter | 30-45 (only the HIVE tags) |
| Standard | Quality threshold | default; raise if phantom tags appear |
| Advanced / 3D | Full 3D targeting | ON (fills per-tag camera-space poses; TIP detection AND relocalization need them, since the all-UP check reads them) |
| Advanced / 3D | Field map | `config/biobuzz.fmap` (upload in the UI, or press cross in Limelight Check) |
| Advanced / 3D | MegaTag2 | not needed (code keeps `vision.useMt2` off) |

Camera pose in robot space (3D tab, meters and degrees, from docs/CAD.md):

| Field | Value |
| --- | --- |
| LL Forward | 0.1374 (5.41 in) |
| LL Right | 0.0 |
| LL Up | 0.2182 (8.59 in) |
| LL Roll | 0 |
| LL Pitch | 55 (sign: see verification step 4) |
| LL Yaw | 0 |

This UI pose is used only by the Limelight's botpose. Tag heights and POLLEN math use the
`vision.camForwardIn`, `camLeftIn`, `camHeightIn`, `camPitchDeg` tunables (same numbers, inches).
Keep the two in agreement.

### Field map

`config/biobuzz.fmap` is generated from `FieldMap` (UP poses of IDs 30 to 45), type `ftc`,
family `apriltag3_36h11_classic`, size 82.55 mm, 4x4 row-major transforms in meters. Frame: the
FTC field frame of `FtcFieldFrame` (origin at the field center), so the botpose maps back to
Pedro with the same functions. Tag axes follow Limelight's map convention (checked against their
FRC 2024 example): +X out of the printed face, +Z the printed up edge. Regenerate after any
`FieldMap` change:

```
WRITE_FMAP=1 JAVA_HOME=/opt/homebrew/opt/openjdk@21/libexec/openjdk.jdk/Contents/Home ./gradlew :TeamCode:testDebugUnitTest --tests '*LimelightFieldMapTest*'
```

`LimelightFieldMapTest` fails when the file and `FieldMap` disagree.

## Slot 1: yellow POLLEN color pipeline (only with a mount that sees the floor)

| Tab | Setting | Value |
| --- | --- | --- |
| Pipeline | Pipeline type | Color (color blobs) |
| Pipeline | Slot | 1 (`vision.colorPipeline`) |
| Input | Resolution | 640x480 (90 fps) |
| Input | Exposure / gain | low enough that yellow is saturated, not white |
| Thresholding | Hue | 20 to 35 (start; widen with the eyedropper on a real POLLEN under event light) |
| Thresholding | Saturation | 120 to 255 |
| Thresholding | Value | 100 to 255 |
| Thresholding | Erosion / dilation | 1 / 2 |
| Contour filtering | Area | 0.05% to 40% (`vision.pollenMinAreaPct` filters again in code) |
| Contour filtering | Fullness | 50% to 100% (a ball is a filled circle; tape lines are not) |
| Contour filtering | Aspect ratio | 0.5 to 2.0 |
| Contour filtering | Sort mode | Largest |
| Contour filtering | Target grouping | Single target |
| Output | Targeting region | Center; crosshair at image center (tx/ty are angles from it) |

The code reads every color result, solves each ray's intercept with the plane 1.4 in up
(`PollenFinder.groundIntercept`, pinhole model), and picks the shortest ground range, or the
largest area when no ray reaches the floor. If the firmware reports no per-target list it uses
the primary tx/ty/ta.

Pipeline switching: the code sends `pipelineSwitch` on a mode change and resends it every
`vision.pipelineRetryMs` (500 ms) until results carry the new index. Frames still showing the old
index are dropped, so a switch never feeds color blobs to the HIVE logic or tags to the finder.
While slot 1 is active (cross held, or `ApproachPollen` looking), tag votes and relocalization
pause.

POLLEN tunables: `vision.pollenEnabled`, `pollenFreshMs` (250), `assistKpPerDeg` (0.02 turn per
deg), `assistMaxTurn` (0.5), `assistDeadbandDeg` (1.5), `assistOverride` (0.2 right stick takes
over). `ApproachPollen(vision, drive, driveTo, fallback, alliance)` looks for 0.6 s, drives a
standoff of 4 in short of the ball through the auto's own drive command, falls back to the fixed
pickup pose, ends after 4 s, and refuses targets off our own half (G402). It is not wired into
the auto runner yet.

## Verify on the robot

Run **Util > Limelight Check** (never drives; press start so vision reads).

1. **Link.** `link OK`, `usable true`, health OK. Unplug the USB: within 0.5 s it shows
   DISCONNECTED or NO_DATA; plug back in: usable again within about 1 s after the Limelight
   reboots. In teleop the same unplug gives one amber triple rumble.
2. **Field map.** Press cross: "field map uploaded to slot 0". Or upload `config/biobuzz.fmap`
   in the web UI 3D tab and check 16 tags appear at the HIVES in the 3D field view.
3. **Tag heights.** Put the robot about 30 in from a HIVE, facing it. Every visible tag line
   shows `z` within 2 in of 49.8 (UP) or 35.5 (DOWN), and the right UP/DOWN word for that CELL.
   A steady offset of 2 in or more means the mount is off: adjust `vision.camPitchDeg` (1 deg
   moves z by about 0.6 in per 35 in of range) or `vision.camHeightIn`, not the tolerance.
   Repeat at 60 in and from both sides of the field. If the error changes with where the tag sits
   in the image (top vs bottom) instead of staying constant, suspect the camera-space Y sign
   (code assumes +Y down), not the mount: stop and report.
4. **Botpose.** Place the robot on a tape-measured spot (for example the L3 relocalize spot)
   with only UP tags in view. `all-up true`, `MT1 true`, and the vision pose within 2 in and
   2 deg of the known spot. If x/y are right but the robot reads far off in height or tilt, the
   UI pitch sign is wrong: set LL Pitch to -55 and re-check. If x and y are swapped or mirrored,
   the field map frame is wrong: stop and report (do not hand-edit the map).
5. **DOWN rejection.** With a DOWN CELL's tags in view, `all-up false` and odometry is never
   snapped (square still lets you copy the pose by hand for comparison only).
6. **TIP.** Expect a delay, not an instant flip. From the red shooting side (camera around
   y = 35 to 40), the tipped CELL's tags drop to 35.5 in and turn to face the center line, about
   70 deg off the camera axis and partly behind the CELL body; the new UP CELL's tags face the far
   wall. So vision usually confirms a TIP only once the robot sees a CELL from a better angle.
   Test it: tip the HIVE by hand (field reset only), then in Limelight Check note which tag lines
   appear and their UP/DOWN calls (a) from the real shooting spot and (b) at the HIVE frame foot,
   and record which spots see DOWN tags. In teleop the driver's HIVE line flips and one blue
   tap plays once vision confirms. Press gamepad2 triangle: it flips back and stays (manual
   wins), no tap. Do not rely on vision to retarget mid-volley: the driver's triangle and the
   shot count stay the primary TIP signal.
7. **MT2 (before ever turning `vision.useMt2` on).** Drive a square with `useMt2` on in Limelight
   Check and compare MT1 vs MT2 at rest at four headings; MT2 must agree within 2 in. It depends
   on the yaw sign and offset the code uploads (`FtcFieldFrame.pedroToFtcHeading`).
8. **POLLEN (only if the mount can see the floor: `floor in view true`).** Circle switches to
   POLLEN; a ball 24 in ahead shows `ground true` and `fwd` within 2 in of 24, `left` sign
   positive for a ball on the robot's left.
