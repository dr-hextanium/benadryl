# BIOBUZZ (FTC 2026-27) software spec: POLLEN, HIVE TIP, LEAVE, PARK

Scope: a ROBOT that only handles POLLEN and scores by TIPPING its HIVE (LAUNCH into the up-facing CELL), plus LEAVE and PARK. FLOWER and NECTAR are covered only where the robot can break a rule by accident.

Sources (all read 2026-12-21):
- Competition Manual TU14 (full PDF, 175 pp, Dec 17 2026). Quoted as "manual X.Y" or rule ids. The HTML manual was not fetched separately; the PDF is the same TU14 text.
- Team Updates 00 to 14 (combined PDF), Event Field Setup Guide V1.0, Field Acceptance Checklist r26-27.3, Field Mitigation Guide r26-27.2.
- Official field CAD (STEP, Onshape export, 2026-09-09). Poses marked CAD below were computed from it with a custom STEP parser. CAD tolerance per manual 9.1 is +/- 1 in.
- Third-party material (Chief Delphi, simulators) is used only where marked and is never used for rules.

Marking: **INFERRED** means not stated in a rule or guide; derived from CAD, calibration data, or reasoning.

---

## 1. GARDEN

| Item | Value | Source |
|---|---|---|
| Definition | "an approximately 23 in. by 2 in. wide and infinitely tall volume defined by the outside edge of blue or red tape in opposite corners of the FIELD" | manual 9.3, glossary |
| Location | Red GARDEN: tile A1, along the audience wall in the red corner. Blue GARDEN: tile F6, along the far wall in the blue corner | Event Field Setup Guide 8.4; Checklist 3.5, 3.6 |
| Staging | 4 POLLEN in each GARDEN, in a line against the wall, starting in the corner nearest the ALLIANCE AREA | 10.3.1.A.ii, iii |
| Scoring | 1 point per POLLEN or NECTAR at least partially in the GARDEN, TELEOP only (Table 10-2) | 10.5.3, 10.5.5 |
| Assessed | At end of TELEOP, after ROBOTS and SCORING ELEMENTS are at rest | 10.5.A.E |
| Ownership | GARDENS are ALLIANCE specific; points go to the GARDEN's color "regardless of which ALLIANCE placed" the element. Not protected, either ALLIANCE may remove elements | 10.5.3 |

Relevance to us: worth almost nothing (1 pt per element). It is a source of 4 POLLEN per GARDEN. G402 limits AUTO use to your own side's GARDEN.

---

## 2. HIVE TIP mechanics

### 2.1 Rules

| Item | Text or value | Source |
|---|---|---|
| TIP definition | "The HIVE is considered TIPPED when: A. it moves from one stable state to the other stable state with the downwards-facing CELL becoming the upwards-facing CELL, and B. subsequently, the damper on the HIVE that was previously not contacting the frame begins to contact the frame." | 10.5.1, glossary TIP/TIPPED |
| Only legal way | "LAUNCHING into the upward-facing CELL is the only allowed way to earn a HIVE TIP." | 10.5.1 |
| Do not touch | G417: "ROBOTS may not manipulate the motion of the HIVE in any way other than by LAUNCHING SCORING ELEMENTS into an upward-facing CELL." Violation: VERBAL WARNING; MAJOR FOUL and YELLOW CARD per MATCH if STRATEGIC | G417 |
| Amount needed | Manual says only "enough POLLEN or NECTAR" (9.6, Section 8). No count or mass in any rule | 9.6 |
| Mid-tip hazard | "LAUNCHING at the downward-facing CELL while a HIVE is tipping may disrupt its movement and may result in the TIP not being achieved." Pause launching so the TIP is obvious | 10.5.1 note |
| Elements after TIP | Contents spill out of the now-down CELL onto the TILES. G409 note: "the POLLEN and NECTAR that spills out of a TIPPED HIVE to hit the TILE floor before it is collected by any ROBOT" | G409 note |
| Do not catch | G409: "may not catch or deflect a SCORING ELEMENT released by a TIPPED HIVE unless and until that SCORING ELEMENT contacts anything else besides that ROBOT." VERBAL WARNING; YELLOW CARD per MATCH if STRATEGIC. Waiting under the HIVE for a TIP (G409.A) is called out as STRATEGIC | G409 |
| Points | 20 per TIP in AUTO, 20 per TIP in TELEOP | Table 10-2 |
| Left in CELL | POLLEN or NECTAR left in an up-facing CELL at end of MATCH: 2 pts (TELEOP column) | 10.5.1, Table 10-2 |
| TIP assessment timing | Assessed "throughout the MATCH and continues until all SCORING ELEMENTS and ROBOTS have come to rest"; "HIVE TIPS that are complete prior to the start of TELEOP are assessed as part of AUTO." | 10.5.A, 10.5.B |
| Cap on TIPs | None found in any rule. Each tip flips the HIVE to the other state, so tips alternate indefinitely. **INFERRED**: unbounded | n/a |
| NECTAR unlock | Each TIP of an ALLIANCE's HIVE lets that ALLIANCE's humans enter one NECTAR via the LOADING ZONE (G426.A, G427) | G426 |

### 2.2 Tip threshold (field setup guide, not a rule)

Event Field Setup Guide section 12 and Field Mitigation Guide Appendix A. Each CELL is calibrated by ballast washers so that:

| Cell contents | Result | Requirement |
|---|---|---|
| 3 NECTAR + 1 POLLEN, 2nd POLLEN tossed in | No tip | Necessary |
| 3 NECTAR + 2 POLLEN, 3rd POLLEN gently placed | Tip | Preferred |
| 3 NECTAR + 2 POLLEN, 3rd POLLEN tossed in | Tip | Necessary |
| 0 NECTAR + 6 POLLEN, 7th tossed in | No tip | Necessary |
| 0 NECTAR + 7 POLLEN, 8th gently placed | Tip | Preferred |
| 0 NECTAR + 7 POLLEN, 8th tossed in | Tip | Necessary |

Checklist 2.3 to 2.6 test the same thresholds. Guide text: "[3] Pollen + [3] Nectar has less mass than [8] Pollen." So the trigger is MASS (torque about the pivot), not a count, and elements resting at the back of the CELL count less than elements near the opening ("Elements resting on the back face affect balance differently", Chief Delphi, third party). The guide gives no numeric tolerance; "some variation is expected" (Mitigation Guide section 3). A HIVE that tips at the wrong capacity is not automatically a "broken field element" for T201 replays (Mitigation Guide 2).

Consequences (**INFERRED**, from calibration, not a rule):
- First TIP from match start: the starting up-CELL already holds 3 NECTAR, so about 3 POLLEN tips it. One ROBOT's 4 preloads can earn an AUTO TIP.
- After a TIP the contents spill, so the new up-CELL is empty: plan on 8 POLLEN per further TIP (7 will not tip, 8 should).
- Mass proxy used by one third-party simulator: pollen 26 g, nectar 42 g (not official). Calibration rows imply 1 NECTAR is worth roughly 1.67 POLLEN.
- Field variance: one regional report of 8 POLLEN failing to tip (ruled a field fault, replay), another of tipping at 7. Treat 8 as the design count and 9 to 10 as margin.
- Measured by one team: about 4.8 s from POLLEN contact to scored TIP at 8 POLLEN (Chief Delphi, third party). There is no rule time limit.

### 2.3 Starting orientation

Constant, not randomized. Set by FIELD STAFF at every reset.

- Manual 10.3.1: "Each HIVE is tilted such that one CELL is pointed down, and the other CELL is pointed up, as shown. (An easy way to remember this is the CELL which 'points at' a FLOWER should be the one tilted down.)" Staging: "3 NECTAR in each upward-facing CELL of corresponding color."
- Event Field Setup Guide 11.1: "At the start of each match, the Hives should be tipped with the Cell of the Red Hive on the 'Audience' side of the field tilted up, and the Cell of the Blue Hive on the 'Scoring' side of the field tilted up."
- Matches Figure 10-2 and the CAD default state.

| Alliance | CELL up at start | CELL down at start | After 1st TIP | After 2nd TIP |
|---|---|---|---|---|
| Red | audience side (AprilTags 34-37) | scoring side (30-33) | scoring side up | audience side up |
| Blue | scoring side (AprilTags 42-45) | audience side (38-41) | audience side up | scoring side up |

"Scoring side" = the side of the FIELD opposite the audience (the far wall). The side you must launch from flips after every TIP. **The launch side alternates audience, far, audience, far.**

Open ruling (third party, Dec 7 coach-call summary): whether a TIP caused by accidental ROBOT contact (not a legal LAUNCH) scores is unconfirmed. G417.H says missing the CELL and hitting its sides is "likely not STRATEGIC" but does not say such a tip would score. Do not design around it.

---

## 3. Field geometry in a Pedro Pathing frame

### 3.1 Frame definition (USED THROUGHOUT)

Pedro default: inches, right-handed, heading 0 = +x, counterclockwise positive, (0,0) at a field corner (pedropathing.com coordinates page).

| Item | Definition |
|---|---|
| Origin (0,0) | The RED-side, AUDIENCE-side corner. Top-down view, audience at the bottom, red ALLIANCE AREA on the left (manual 9.5: "red ALLIANCE AREA is located on the left from the primary audience viewing direction"). This is the bottom-left corner of Figure 9-2 |
| +x | From the red side toward the blue side (left to right in Figure 9-2) |
| +y | From the audience wall toward the far ("scoring side") wall |
| z | Height above TILE top, +up |
| Heading | 0 deg = +x (toward blue). 90 deg = +y (away from audience). 180 deg = +x reversed (toward red). 270 deg = -y (toward audience) |
| Red half | x < 72 (tile columns A, B, C). Blue half: x > 72 (columns D, E, F). G402 |
| Tile grid | Columns A to F run left (red) to right (blue). Rows 1 to 6 run from the audience wall up. Figure 9-5. Tile seams fall on x or y = 24, 48, 72, 96, 120 (**INFERRED** from CAD tile extents) |

CAD to Pedro: `x_p = 72 + x_cad`, `y_p = 72 - z_cad`, `z = y_cad` (CAD is Y-up, origin at field center, audience at +z_cad, red at -x_cad).

### 3.2 Field is 180 degree symmetric, NOT mirror symmetric

Red and blue are related by rotation about (72, 72): `(x, y, h) -> (144 - x, 144 - y, h + 180 deg)`. Mirroring across x = 72 is wrong because red's up CELL starts on the audience side and blue's on the far side, red's LOADING ZONE is far-left and blue's is near-right, red's GARDEN is audience-left and blue's is far-right. Check: red tags 34-37 at y = 58.9, blue tags 42-45 at y = 85.1 (144 - 58.9 = 85.1).

### 3.3 Walls and size (important)

| Item | Value | Source |
|---|---|---|
| Nominal field | 144 x 144 in, "bounded by the inside surface of the walls" | manual 9.2 |
| CAD inner wall faces | x = +/-70.53 in from center, so Pedro **x = 1.47 and 142.53; y = 1.47 and 142.53**. Clear interior is **141.06 in**, not 144. Outer wall faces at +/-71.65 in (Pedro -0.35 and 144.35) | CAD (vertex-based), tolerance +/-1 in |
| Wall height | 11.64 in (11.83 with fasteners) | CAD |
| Tiles | 36 tiles, 24 x 24 x 0.59 in; edge tiles trimmed to about 22.7 in. Tile top is z = 0 | 9.2, CAD |

Keep Pedro 0..144 as the nominal frame, but a ROBOT touching a wall has its edge at 1.47 or 142.53. G304.C requires touching the wall at start, and LEAVE means no wall contact, so use real wall faces for start poses and clearance tests.

### 3.4 HIVE structure

| Item | Value | Source |
|---|---|---|
| Frame footprint | Centered on (72, 72). Foot bars: x = 47.27 to 96.73 (49.46 wide), y = 52.52 to 91.48 (38.95 deep). Frame feet are about 2.2 in tall; A-frame apex at z = 44.3 | 9.6.1; CAD |
| Pivot axis | Parallel to the x axis, at **y = 72, z = 43.95** | 9.6.1 ("axis 43.95 in. above the TILES"); CAD |
| HIVE centers on x | Red HIVE x = 59.26. Blue HIVE x = 84.76 (25.5 in apart, Figure 9-10) | 9.6.2; CAD |
| Rocker | Two stable states, +/-30 deg about horizontal. Tipping rotates the HIVE 60 deg about the pivot axis. Opposite CELLS on a straight arm | Fig 9-10; CAD |
| CELL separation | 18.84 in between CELLS, 42.91 in overall HIVE length; each CELL 12.04 in deep | Fig 9-9 |
| Cell overall x extent | Red HIVE x = 48.73 to 69.79. Blue HIVE x = 74.21 to 95.27 (mirror, **INFERRED**) | CAD vertices |
| Overhang | CELL bodies reach y = 46.9 to 97.1 (25 in from center) | CAD vertices |
| Lowest point of a down-CELL | **30.6 in** above TILES. ROBOT max height is 29 in (R105.A), so a ROBOT can drive under a down-CELL with about 1.6 in margin | Fig 9-10 (corrected in TU01); R105 |
| Highest point (up-CELL) | Top of opening 65.6 in; CELL body to 65.9 in | Fig 9-10; CAD |
| Damper | Blumotion damper per CELL; the TIP completes when the formerly free damper touches the frame (10.5.1.B) | CAD, 10.5.1 |

### 3.5 CELL openings

Geometry from manual figures 9-9, 9-10, 9-11 plus CAD. Opening: 20 in wide (along x), 14 in tall along the opening plane, 12 in deep (manual 9.6.2). The up-CELL opening plane is tilted 60 deg from horizontal; its normal points outward and **30 deg above horizontal** (check: 14 x cos 30 = 12.1 = 65.6 - 53.5). Bottom edge of the opening is 53.5 +/- 0.5 in above TILES when "upright" (Checklist 1.13). Horizontal positions below are **INFERRED** from CAD (+/- 1 in).

State: CELL UP

| CELL | Opening x range | Center (x, y, z) | Bottom edge mid (y, z) | Top apex mid (y, z) | Outward normal (nx, ny, nz) |
|---|---|---|---|---|---|
| Red audience CELL (up at start; up after 2nd TIP) | 49.26 to 69.26 | (59.26, 56.2, 59.5) | (52.5, 53.5) | (59.9, 65.6) | (0, -0.866, +0.5) faces the audience |
| Red scoring CELL (up after 1st TIP) | 49.26 to 69.26 | (59.26, 87.8, 59.5) | (91.5, 53.5) | (84.1, 65.6) | (0, +0.866, +0.5) faces the far wall |
| Blue scoring CELL (up at start; up after 2nd TIP) | 74.76 to 94.76 | (84.76, 87.8, 59.5) | (91.5, 53.5) | (84.1, 65.6) | (0, +0.866, +0.5) |
| Blue audience CELL (up after 1st TIP) | 74.76 to 94.76 | (84.76, 56.2, 59.5) | (52.5, 53.5) | (59.9, 65.6) | (0, -0.866, +0.5) |

State: CELL DOWN (the other CELL of each HIVE): opening faces outward and 30 deg BELOW horizontal, center about 38 in high, 21.3 in from the HIVE center line (y about 50.7 audience side, 93.3 far side). **INFERRED** by rotating the up pose 60 deg about the pivot axis. A ROBOT cannot launch into it, and launching at it during a tip may block the tip.

Launch geometry (**INFERRED**): a ball must enter moving against the outward normal. Ball velocity pitched up more than 60 deg cannot enter. A shot at 20 to 45 deg descending from the correct side enters, and so does a ball still rising (pitched under 60 deg) that clears the lower lip: the code checks the whole path against the opening, the lip and the 12 in deep CELL box (`control.ShotModel`, docs/AUTO.md section 2). The opening center is only about 15.8 in from the HIVE center line (y), so a ROBOT shooting from the audience side at y of about 20 to 45 is close to the frame feet (y = 52.5). Minimum shot distance is set by frame feet and the overhang.

### 3.6 AprilTags (ID 30 to 45)

Facts (manual 9.9, Figures 9-15 to 9-17, CAD):
- Family 36h11, 3.25 in square. Four tags per sticker ("Cluster"), 16 tags total.
- Sticker is 17 x 5 in, on the BOTTOM face of a CELL, facing the TILES, "with its bottom edge oriented towards the center of the FIELD" (9.9).
- Tag centers lie at -6.5, -2.75, +2.75, +6.5 in from the sticker's center line, in ID order as read upright; tag row center is 2.75 in above the sticker bottom edge (Figure 9-15).
- **The tags MOVE with the HIVE.** Each ID has an UP pose and a DOWN pose.
- Tag face normal is tilted: 60 deg below horizontal (30 deg from straight down), horizontal part pointing outward for an up-CELL.

IDs per CELL:

| IDs | CELL | State at match start |
|---|---|---|
| 30, 31, 32, 33 | Red, scoring (far) side | DOWN |
| 34, 35, 36, 37 | Red, audience side | UP |
| 38, 39, 40, 41 | Blue, audience side | DOWN |
| 42, 43, 44, 45 | Blue, scoring (far) side | UP |

Pedro poses (tag center, +/-1 in; z is height above TILES):

| ID | x | y UP | z UP | y DOWN | z DOWN |
|---|---|---|---|---|---|
| 30 | 65.76 | 85.10 | 49.80 | 83.61 | 35.53 |
| 31 | 62.01 | 85.10 | 49.80 | 83.61 | 35.53 |
| 32 | 56.51 | 85.10 | 49.80 | 83.61 | 35.53 |
| 33 | 52.76 | 85.10 | 49.80 | 83.61 | 35.53 |
| 34 | 52.76 | 58.90 | 49.80 | 60.39 | 35.53 |
| 35 | 56.51 | 58.90 | 49.80 | 60.39 | 35.53 |
| 36 | 62.01 | 58.90 | 49.80 | 60.39 | 35.53 |
| 37 | 65.76 | 58.90 | 49.80 | 60.39 | 35.53 |
| 38 | 78.26 | 58.90 | 49.80 | 60.39 | 35.53 |
| 39 | 82.01 | 58.90 | 49.80 | 60.39 | 35.53 |
| 40 | 87.51 | 58.90 | 49.80 | 60.39 | 35.53 |
| 41 | 91.26 | 58.90 | 49.80 | 60.39 | 35.53 |
| 42 | 91.26 | 85.10 | 49.80 | 83.61 | 35.53 |
| 43 | 87.51 | 85.10 | 49.80 | 83.61 | 35.53 |
| 44 | 82.01 | 85.10 | 49.80 | 83.61 | 35.53 |
| 45 | 78.26 | 85.10 | 49.80 | 83.61 | 35.53 |

Tag face normal (nx, ny, nz), unit vector pointing away from the tag toward the viewer:

| Tag group | UP state | DOWN state |
|---|---|---|
| Audience-side IDs (34-41) | (0, -0.5, -0.866), faces audience and down | (0, +0.5, -0.866), faces center line and down |
| Scoring-side IDs (30-33, 42-45) | (0, +0.5, -0.866), faces far wall and down | (0, -0.5, -0.866), faces center line and down |

Sticker "up" direction on the sticker plane points away from the field center line (bottom edge toward center), so IDs run left to right (ascending) as seen from below with the center line at the bottom of your view. In x this means ascending ID goes +x for 34-37 and 38-41, and -x for 30-33 and 42-45 (matches Figure 9-17).

Status: positions are from the CAD sticker part (am-5888-red1, red2, blue1, blue2) with tag offsets from Figure 9-15. DOWN poses were computed by rotating UP poses 60 deg about the pivot axis (y = 72, z = 43.95); the red scoring and blue audience stickers appear in CAD in the DOWN state and were rotated to get UP. Not independently measured on a real field.

Use in software:
- A HIVE state can be read from tag height, about 49.8 (up) vs 35.5 (down). Mona Shores (third party) detects a TIP by watching tags move or disappear.
- Only your own alliance's IDs matter for your TIP: red 30-37, blue 38-45. Each alliance scores its own HIVE color only (Table 10-2; G426.A).
- Up-state tags face outward and down at 60 deg below horizontal; a camera at wall height looking up about 35 to 50 deg from the correct side sees them. **INFERRED**.
- The official field resource page lists AprilTag production art and printable PDFs (apriltag-art, apriltag-us, apriltag-a4). The SDK default AprilTag library may not contain these IDs; build a custom library from the table above.

### 3.7 Zones, GARDENS, LOADING ZONES, ALLIANCE AREAS

CAD tape positions converted to Pedro. Manual sizes: LOADING ZONE about 23 x 11 in, GARDEN about 23 x 2 in, ALLIANCE AREA about 97 x 54 in (9.3). Tolerances: Checklist 3.2 to 3.8 give +/-0.125 in on tape placement, wall-to-tape LOADING ZONE depth 11 +/- 0.125 in.

| Zone | Pedro x range | Pedro y range | Notes |
|---|---|---|---|
| Red LOADING ZONE (tile A5) | 1.9 to 12.9 | 95.9 to 118.6 | Far-left. Adjacent to tile seams 4 and 5 (Checklist 3.2). PARK target for red |
| Blue LOADING ZONE (tile F2) | 131.1 to 142.1 | 25.4 to 48.1 | Near-right. PARK target for blue |
| Red GARDEN (tile A1) | 1.9 to 24.6 | 1.9 to 3.9 | Audience wall, red corner |
| Blue GARDEN (tile F6) | 119.4 to 142.1 | 140.1 to 142.1 | Far wall, blue corner |
| Red ALLIANCE AREA | -53.65 to 0.35 (outside the wall) | 24.6 to 119.4 | Drive team zone. 54 in deep, tape from seam 1 to seam 5 |
| Blue ALLIANCE AREA | 143.65 to 197.65 | 24.6 to 119.4 | |

LOADING ZONE rule use: PARK means "at least partially in its ALLIANCE'S LOADING ZONE" (10.5.4, TU14 text fixed a typo, no change in meaning). The LOADING ZONE is also where humans introduce NECTAR (G427) and is where no-show ROBOTS' preloads sit.

### 3.8 FLOWERS (avoidance)

Four FLOWERS on the perimeter wall. Top ring opening: 4 in diameter, 21.5 in above TILES; backstop top at about 22.65 in; retrieval opening 3.55 in tall at the bottom (9.7). Footprint is about 5.9 x 4.9 in against the wall plus a bracket. Positions are ring centers from CAD, +/-0.5 in (**INFERRED** center within ring).

| FLOWER | Wall | Ring center (x, y) | Footprint x, y | Half |
|---|---|---|---|---|
| F1 | Far wall | (48.6, 140.1) | 45.7 to 51.5, 137.6 to 142.5 | Red |
| F3 | Red side wall | (3.9, 48.6) | 1.4 to 6.4, 45.7 to 51.5 | Red |
| F2 | Audience wall | (95.4, 3.9) | 92.5 to 98.3, 1.5 to 6.4 | Blue |
| F4 | Blue side wall | (140.1, 95.4) | 137.6 to 142.6, 92.5 to 98.3 | Blue |

Rules that bite a POLLEN-only ROBOT:
- G304.D: at start the ROBOT may not contact or be in the scoring volume of a FLOWER.
- G418: POLLEN may only be removed "from the bottom of a FLOWER" and entered at the top. Pulling POLLEN through the side or shaking a FLOWER is STRATEGIC. Contacting the FLOWER while retrieving is allowed.
- G415: no grabbing, grasping, attaching to, entangling with, or suspending from any ARENA element.
- Each FLOWER starts with 4 POLLEN (16 total): POLLEN source for us. Retrieval opening is the only legal exit.

### 3.9 Starting zones (G304)

There is no marked starting zone. A ROBOT must be:

| Req | Rule |
|---|---|
| A | fully contained on its own ALLIANCE's half (columns A to C red, D to F blue). Red: x < 72 entirely. Blue: x > 72 |
| B | not attached to, entangled with, or suspended from any FIELD element |
| C | touching the FIELD perimeter wall |
| D | not contacting or in the scoring volume of a FLOWER |
| E | not in the LOADING ZONE |
| F | confined to its STARTING CONFIGURATION, 18 x 18 x 18 in (R102) |
| G | in contact with exactly 4 POLLEN pre-loads, fully on its own side |
| H | fully motionless following OpMode initialization |

Legal red start wall segments (**INFERRED** from G304 plus geometry): audience wall for 1.47 < x < 72 (the GARDEN is not a restricted zone); red side wall x = 1.47 for y outside the LOADING ZONE (95.9 to 118.6) and outside F3's footprint (45.7 to 51.5); far wall y = 142.53 for x < 72 outside F1 (45.7 to 51.5). Blue: rotate 180 deg about (72, 72).

Preload POLLEN: "4 pre-loaded in each ROBOT (16)" (10.3.1.A.iv). Preloads may be in or on the ROBOT or on the TILES contacting it. ROBOT overhang beyond the wall is not allowed (G304.A note).

### 3.10 Other obstacles and field facts

- Frame feet and legs block y = 52.5 to 91.5 at x = 47.3 to 96.7 up to the cells. Only the region under the down-CELL above the foot bars is passable at heights under 29 in (**INFERRED**).
- Perimeter straps sit about 6 in from centerline toward the audience and audience-left (Checklist 1.2). Under the tiles, not an obstacle.
- 40 POLLEN, 8 red and 8 blue NECTAR. POLLEN 2.8 in, NECTAR 3.6 in (9.8). NECTAR will be on the floor after each of our TIPs (3 staged NECTAR spill out of the first up-CELL). A ROBOT may control its own ALLIANCE's NECTAR but not the opponent's (G408).

---

## 4. LAUNCH, possession, AUTO restrictions

### 4.1 Definitions

| Term | Definition | Source |
|---|---|---|
| LAUNCH / LAUNCHING | "an action by a ROBOT in which the SCORING ELEMENT is shot into the air, propelled across the floor to a desired location or in a preferred direction, or thrown in a forceful way" | glossary |
| CONTROL | "an action by a ROBOT in which the SCORING ELEMENT is fully supported by or stuck in, on, or under the ROBOT or it intentionally pushes a SCORING ELEMENT to a desired location or in a preferred direction (i.e., herding). CONTROL requires contact with a ROBOT, either directly or transitively through other SCORING ELEMENTS." | glossary |
| Launch zone | **None.** No rule restricts where a ROBOT may launch from, other than G402 (AUTO side) and the hazards below. Searched all G, R, T rules for launch/shoot/projectile/energy: only G407.F, G417, T405.J (no launching during field calibration time) and construction limits R102, R105 mention it | manual search |

### 4.2 Possession G407

"A ROBOT may not simultaneously CONTROL more than 4 SCORING ELEMENTS." VERBAL WARNING; MAJOR FOUL and YELLOW CARD per MATCH if STRATEGIC. Counts POLLEN and NECTAR together. 5 or more is "under scrutiny"; 6 or more, or repeated greater-than-MOMENTARY control of 5 (MOMENTARY is under about 3 s), is likely STRATEGIC; repeated 5+ is STRATEGIC even with a "keep 4 and discard the rest" sorter. Elements LAUNCHED and no longer in contact are not CONTROL (G407.F). Design a hard 4-element cap in the intake (guards, sensors).

### 4.3 Hard constraints for launching and paths

| Rule | Constraint | Penalty |
|---|---|---|
| G402 | AUTO: stay on your own side (red x < 72, blue x > 72). Do not "disrupt AUTO for the opposing ALLIANCE": no CONTROL of elements on their side, no contact with their ROBOT. Deflected elements that cross are not penalized. "Navigating into the opposing ALLIANCE'S side of the FIELD during AUTO is a risky gameplay strategy that may be seen as STRATEGIC." | MAJOR FOUL per MATCH; plus YELLOW CARD if STRATEGIC |
| G403 | "Any powered movement of the ROBOT or any of its MECHANISMS is not allowed during the transition period between AUTO and TELEOP." Not powered: inertia, gravity, de-energizing. "If the INIT portion of the OpMode causes the ROBOT to violate this rule (powering actuators such that they move or twitch in any way), then the team should wait until TELEOP begins before pressing INIT." So **TELEOP OpMode init must not move or twitch any actuator** (no servo preset, no flywheel spin-up, no hold-position motor command that jerks); do not press INIT on the TELEOP OpMode during the 8 s transition if it does | VERBAL WARNING; MAJOR FOUL and YELLOW CARD per MATCH if STRATEGIC |
| G404 | No powered movement after end of TELEOP until the Head REFEREE signals. Press stop and set controllers down | VERBAL WARNING; as above |
| G405 | No deliberate ejection of SCORING ELEMENTS from the FIELD (directly or by bouncing off a FIELD element). Accidental misses are not deliberate | MAJOR FOUL per SCORING ELEMENT |
| G409 | Do not catch or deflect elements released by a TIPPED HIVE until they touch something else. Do not park under the HIVE waiting | VERBAL WARNING; YELLOW CARD if STRATEGIC |
| G412 | ROBOT or an element it controls may not disrupt anything outside the FIELD or contact a human outside it. Launches must not leave the FIELD toward people | DISABLED and VERBAL WARNING; YELLOW CARD per MATCH on later violations |
| G417 | No manipulating the HIVE motion except by LAUNCHING into the up-CELL. STRATEGIC examples: ramming the frame at high speed or repeatedly; deliberately launching at the outside bottom, sides, or top of a CELL; contacting a HIVE directly or through a CONTROLLED element; launching at an opponent's HIVE to impede its tip. Not STRATEGIC: accidentally bumping the frame while picking up POLLEN; missing a launch and hitting the CELL's outside | VERBAL WARNING; MAJOR FOUL and YELLOW CARD per MATCH if STRATEGIC |
| G411 | Do not corral more than 8 relevant SCORING ELEMENTS to deny the opponent (TU12 wording) | VERBAL WARNING; MAJOR FOUL and YELLOW CARD per MATCH if STRATEGIC |
| G421 | No PINNING an opponent for more than 3 s | MAJOR FOUL per instance |
| R105 / G416 | After start, ROBOT may expand but must stay inside 18 x 24 x 29 in (29 tall), enforced mechanically, no deliberate detaching | VERBAL WARNING; MAJOR FOUL per instance if STRATEGIC |
| G401 | No human interaction with the ROBOT during AUTO except pressing start or stop | VERBAL WARNING; MAJOR FOUL and YELLOW CARD if STRATEGIC |
| G305 | An OpMode must be selected and INITed before start; AUTO OpMode needs the 30 s timer enabled | MATCH will not start |

Foul sizes: MINOR FOUL = 5, MAJOR FOUL = 20 points to the opponent (Table 10-4). A MAJOR FOUL costs exactly one TIP.

Constraints on AUTO paths:
- Stay in x < 72 (red) or x > 72 (blue). The HIVE itself is entirely on each alliance's own side (red HIVE x = 48.7 to 69.8).
- Only your own-side POLLEN is available: for red, F1 (4), F3 (4), red GARDEN (4), the 4 preloads, and spilled elements after the first TIP. Opponent-side POLLEN is off limits.
- Stay out of the frame feet and out from under a tipping CELL. Do not let any mechanism touch the HIVE.
- LEAVE and PARK are scored at the END of AUTO (10.5.F), TELEOP PARK at the end of the MATCH (10.5.G).
- A TIP that finishes during the 8 s transition counts as AUTO (10.5.B), but you may not move any actuator then (G403). Elements already in flight and the HIVE's own motion are fine.

---

## 5. Scoring, RP, strategy

### 5.1 Table 10-2 rows relevant to us (TU14, manual 10.5.5)

| Achievement | AUTO | TELEOP | Criteria | Source |
|---|---|---|---|---|
| LEAVE | 3 | - | ROBOT "must move so that it is no longer contacting the perimeter wall" | 10.5.4 |
| PARK | 5 | 5 | ROBOT "must move so that it is at least partially in its ALLIANCE'S LOADING ZONE" | 10.5.4 |
| HIVE TIP | 20 each | 20 each | see 2.1 | 10.5.1 |
| POLLEN and/or NECTAR remaining in CELL | - | 2 (one award for the row, not per element; **INFERRED** from table wording) | at MATCH end, in up-facing CELL | 10.5.1 |
| GARDEN | - | 1 per element | at end of TELEOP | 10.5.3 |
| FLOWER owned, bottom NECTAR bonus | - | 2 per element, 5 | not us | 10.5.2 |

Assessment: LEAVE and AUTO PARK at end of AUTO (10.5.F). TELEOP PARK at end of MATCH (10.5.G).

**LEAVE vs AUTO PARK trap (INFERRED, plain reading of 10.5.4 and 10.5.F):** LEAVE requires no wall contact at the end of AUTO. The LOADING ZONE is bounded by the perimeter wall, so a ROBOT parked flush on the wall inside it earns PARK (5) but not LEAVE (3). To get both (8), end AUTO partially in the LOADING ZONE but NOT touching the wall (LOADING ZONE is 11 in deep, so there is room). Confirm with the Head REFEREE or Q&A if your design depends on it.

Fouls: Table 10-4 above.

### 5.2 Ranking points (Table 10-3, TU10)

| RP | Condition | Value |
|---|---|---|
| SWARM RP | Combined LEAVE + PARK points earned at or above threshold | 1 RP at 16 points (Regional Championship and all other events); FIRST Championship TBA |
| POLLINATOR 1 RP | Number of TIPS at or above threshold | 1 RP at 4 TIPS |
| POLLINATOR 2 RP | Number of TIPS at or above threshold | 1 RP at 7 TIPS |
| WIN / TIE | more / equal MATCH points | 3 / 1 RP |

Notes (**INFERRED**): thresholds are for the ALLIANCE total (both ROBOTS). One robot can make at most 3 + 5 + 5 = 13 LEAVE + PARK points, so SWARM needs the partner to contribute at least 3 more. Premier Events set their own thresholds. FIRST Championship thresholds are TBA.

### 5.3 Strategy note

- One TIP (20) = 4 PARKS (5) and 6.7 LEAVES (3). A full LEAVE + AUTO PARK + TELEOP PARK day is 13 points, about 0.65 of one TIP.
- First TIP is cheap (about 3 POLLEN, **INFERRED**) and can be done in AUTO with the 4 preloads: 20 + LEAVE 3 + AUTO PARK 5 = 28 AUTO points from one robot with zero opponent interaction. After that, each TIP costs about 8 POLLEN of throughput.
- 40 POLLEN exist in total and many start on the other side or in the opponent's GARDEN, so TIPS beyond the first two depend on recycling the spilled POLLEN from your own previous TIPS plus FLOWER and GARDEN POLLEN. POLLINATOR 2 (7 TIPS) needs about 3 + 6 x 8 = 51 POLLEN throws (**INFERRED**), so recycling is mandatory. Cycle time per TIP of about 5 s plus fetch time.
- Park in the last seconds: PARK is 5 and is assessed at the end of MATCH, so reserve about 8 to 12 s of teleop to reach the LOADING ZONE.
- NECTAR the robot ignores, but each own TIP unlocks 1 extra NECTAR for the human; this helps the partner robot, not us.
- Fouls: a MAJOR FOUL (20) equals one TIP. Do not shoot at the opposing HIVE and do not catch spilled elements.

---

## 6. Latest team updates (TU14, December 17, 2026)

| TU | Date | Relevant change |
|---|---|---|
| 14 | Dec 17 | 10.5.4 PARK wording typo fixed ("at least partially in the its ALLIANCE'S LOADING ZONE"); T201 MATCH replay text revised. No game-behavior change |
| 13 | Dec 10 | none |
| 12 | Dec 3 | G411 hoarding clarified: typical offensive gameplay (scoring in FLOWER or HIVE, CONTROLLED by ROBOT) is not a violation |
| 11 | Nov 26 | none |
| 10 | Nov 19 | Regional Championship RP thresholds added: SWARM 16, POLLINATOR 1 = 4 TIPS, POLLINATOR 2 = 7 TIPS (same as other events); Championship TBA |
| 09 | Nov 12 | G411 rewrite; Field Mitigation Guide to 26-27.2 (adds HIVE calibration appendix) |
| 08 | Nov 5 | G405 revised (ejection rule) |
| 07 | Oct 29 | G412, G419 revised |
| 06 | Oct 22 | G401 (stop button per T402), G402 AUTO side columns A to C red, D to F blue |
| 05 | Oct 15 | G407 (guards against holding more than 4) and G408 text |
| 03 | Oct 1 | Preload rule: 10.3.4 and G304.G require contact with exactly 4 pre-loaded POLLEN, on own side |
| 02 | Sep 24 | G420, G425 to G427 (NECTAR entry via LOADING ZONE, one per own TIP) |
| 01 | Sep 17 | Figure 9-10 corrected: "Bottom of HIVE above TILES" = 30.6 in |
| 00 | Sep 12 | Initial |

Field docs: Event Field Setup Guide V1.0 (9/12/2026), Field Acceptance Checklist r26-27.3 (10/31/2026), Field Mitigation Guide r26-27.2 (11/12/2026). Check ftc.game/qa and the "tu-latest" page before each event.

Open items for the Q&A system or Head REFEREE:
1. Does LEAVE score when the ROBOT ends AUTO inside the LOADING ZONE touching the wall (see 5.1)?
2. Does a tip caused by non-launch contact score (see 2.3)?
3. Is a TIP that completes within the 8 s transition credited as AUTO when launched in AUTO (10.5.B says yes by plain reading)?

---

## 7. Method and confidence

- CAD frame: Y-up, origin at field center on the tile top, +x toward blue, +z toward the audience. Tile extents +/-70.72 in, perimeter inner face +/-70.53 in, outer +/-71.65 in.
- STEP assembly parsed with a custom script (product tree, item-defined transformations). Vertex-only extents were used for the HIVE (lowest point 30.65 in agrees with the manual's 30.6) and the frame (+/-24.73 x +/-19.48 in agrees with 49.46 x 38.95). Cross-checks that passed: sticker is exactly 17 x 5 in; red and blue tag rows mirror through the field center; HIVE center-to-center 25.5 in; opening bottom 53.0 vs manual 53.5; opening top 65.8 vs 65.6; pivot axis 43.95 in.
- Everything marked INFERRED is derived and has not been checked against a real field. Real fields are modular and the manual states +/-1 in tolerance and event-to-event variation (9.1).
