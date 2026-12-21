# Pedro Pathing reference (as of 2026-12-21)

Scope: FTC path follower, tuned for accuracy and speed on a mecanum + goBILDA Pinpoint robot.
Sources are cloned in `/Users/hextanium/dev/ref/pedro/`. Do not read this as "Pedro 3 only": there are two incompatible API lines, and the team is on the older one.

## 0. Read this first: version fork

> **SUPERSEDED by section 8 (2026-12-21).** Biobuzz migrated to Pedro 3.0.2 on branch `pedro-3`. The "stay on 2.1.2" recommendation and the "about 20 open 3.x issues" count below are out of date; sections 2 to 6 now describe the 2.1.2 baseline (tag `pedro-2.1.2-baseline`) for reference and fallback only. Current setup: section 8.7.

| Line | Latest release | Artifacts | API style | Status |
|---|---|---|---|---|
| Pedro 2.x | v2.1.2 (2026-05-07) | `ftc`, `core`, `telemetry` | `FollowerConstants` / `MecanumConstants` / `PinpointConstants` / `PathConstraints` / `PredictiveBrakingCoefficients` | Team code (`jimmy-2`) is on this. No further 2.x releases since May. |
| Pedro 3.x | v3.0.2 (2026-10-15, "Latest" on GitHub) | `core`, `revhub`, `tuning` | Full rewrite: `Foresight` algorithm, `ForesightConfig`, `MecanumConfig`, `PinpointConfig`, `Paths`/`PoseFactory`, AutoTune web UI | Current docs site and Quickstart master are 3.x. Quickstart `Constants.create()` is a stub that returns `null`. 3.x has ~20 open issues (section 5). |

The task text named `ftc` + `telemetry`. Those only exist up to 2.1.2 / 1.0.0. The requested skeleton (FollowerConstants, MecanumConstants, PinpointConstants, PathConstraints) does not exist in 3.x (a `grep` of the v3.0.2 tree for `FollowerConstants|MecanumConstants|PinpointConstants|PathConstraints|centripetal|secondary` finds nothing; `holdEnd` survives only as a `ConfigVar` in `Follower.java:29`). Sections 2 to 6 therefore document **2.1.2**. Section 7 is a short "Pedro 3 delta". Recommendation: stay on 2.1.2 for this season; evaluate 3.x on a spare robot, since the 3.x docs themselves say Foresight tuning is still being reworked (issue #213, #179).

Citation format: `path:line @tag`. Path aliases:
- `core/` = `/Users/hextanium/dev/ref/pedro/PedroPathing-v2.1.2/core/src/main/java/com/pedropathing/`
- `ftc/` = `/Users/hextanium/dev/ref/pedro/PedroPathing-v2.1.2/ftc/src/main/java/com/pedropathing/ftc/`
- `jimmy/` = `~/StudioProjects/jimmy-2/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`
- `docs2/` = Pedro docs as of v2.1.2 era, `/Users/hextanium/dev/ref/pedro/Docs-v2-snapshot/content/docs/pathing/` (git `50c21b0`). The live pedropathing.com docs are 3.x only; the 2.x pages are recoverable only from the `Pedro-Pathing/Docs` git history.
- `docs3/` = `/Users/hextanium/dev/ref/pedro/Docs/content/docs/pathing/` (HEAD, 3.x).

Tags: [code] = read in source. [docs] = stated in docs. [inference] = my reasoning, not tested on a robot. Verify [inference] items with the Line test before trusting them.

---

## 1. Versions and gradle lines

Verified against Maven Central metadata (`repo1.maven.org/maven2/com/pedropathing/<artifact>/maven-metadata.xml`), 2026-12-21:

| Artifact | Latest on Central | Notes |
|---|---|---|
| `com.pedropathing:ftc` | 2.1.2 (2.1.0-beta.1, 2.1.0, 2.1.1, 2.1.2) | Pulls `core:2.1.2` and `kotlin-stdlib:2.1.20` transitively (POM). |
| `com.pedropathing:core` | 3.0.2 (2.1.2 also present) | Math/paths/follower, no hardware. |
| `com.pedropathing:telemetry` | 1.0.0 (only version ever published) | Source repo `Telemetry` says `version=1.0.1` in gradle.properties but 1.0.1 is not on Central. |
| `com.pedropathing:revhub` | 3.0.2 | 3.x hardware layer (replaces `ftc`). Pulls `core:3.0.2`, `kotlin-stdlib:2.3.21`. |
| `com.pedropathing:tuning` | 1.0.3 | 3.x AutoTune web UI; runtime deps `Sloth 0.3.2`, `revhub:3.0.1`. |

Repository: Pedro artifacts are on **Maven Central**, not on `repo.dairy.foundation` (that repo returns 404 for `com/pedropathing`). The docs installation page tells you to add the dairy repo anyway (`docs3/installation.mdx`); it is only needed for Sloth/Dairy libs.

**Team (Pedro 2.1.2), already in `~/StudioProjects/jimmy-2/build.dependencies.gradle:23-24`:**
```groovy
repositories { mavenCentral() }   // dairy/bylazar repos only for other libs (Panels, Sloth)
dependencies {
    implementation 'com.pedropathing:ftc:2.1.2'
    implementation 'com.pedropathing:telemetry:1.0.0'
}
```
**Pedro 3.0.2 (from `Quickstart/build.dependencies.gradle`, master @ d06a187):**
```groovy
dependencies {
    implementation 'com.pedropathing:revhub:3.0.2'
    implementation 'com.pedropathing:tuning:1.0.3'
}
```
Kotlin note [inference]: jimmy-2 uses Kotlin Gradle plugin 2.0.0 (`build.gradle:15`). 2.1.2 ships stdlib 2.1.20 (works today). 3.x ships stdlib 2.3.21; a 2.0.0 compiler will likely refuse metadata that new, so a 3.x move also means bumping the Kotlin plugin.

Source repos (all cloned): `PedroPathing` (main = post-3.0.2 unreleased, plus worktrees `PedroPathing-v2.1.2`, `PedroPathing-v3.0.2`), `Quickstart` (3.x), `Docs`, `Docs-v2-snapshot`, `Telemetry`, `AutoTune`.

---

## 2. How the follower works (2.1.2), one page, by constant

`Follower.update()` (`core/follower/Follower.java:486`) runs once per loop:
1. `PoseTracker.update()` calls `localizer.update()`; for Pinpoint that is one `odo.update()` I2C read (`ftc/localization/localizers/PinpointLocalizer.java:147`). Velocity is the Pinpoint's own velocity, not a finite difference (`core/localization/PoseTracker.java:238-241`).
2. Find the closest point on the current path: Newton iterations from 12 seed t-values (`core/geometry/BezierCurve.java:461-505`), analytic projection for `BezierLine` (`core/geometry/BezierLine.java:233-237`). Iterations capped by `BEZIER_CURVE_SEARCH_LIMIT` (default 10).
3. `ErrorCalculator` makes the translational error (closest point minus pose, `core/ErrorCalculator.java:70-76`), heading error (to the heading goal at the closest t, `:92-98`), and, PIDF mode only, a Kalman-filtered drive error (`:117-175`).
4. `VectorCalculator` makes three vectors (`core/VectorCalculator.java`): **drive** (along the path tangent), **heading** (rotation), **corrective** (translational + centripetal, perpendicular).
5. `Mecanum.calculateDrive` merges them with priority corrective > heading > drive; drive is scaled down if heading+corrective already use the power budget (`ftc/drivetrains/Mecanum.java:130-160`). Then optional voltage compensation, then clamp to `maxPower` (`:177-191`).
6. End-of-path logic (`Follower.java:537-596`): path "reaches parametric end" at closest-t >= `tValueConstraint`; for a chain, advance to the next path at that point (`:544-560`); on the last path start a timer, then finish when `timeout` elapsed **OR** (velocity < `velocityConstraint` AND translational < `translationalConstraint` AND heading < `headingConstraint`) (`:569-586`). Then `holdPoint` (if holdEnd) or `breakFollowing` (motors float, `Mecanum.java:215-221`).

**Two algorithms; the team uses predictive braking** (`usePredictiveBraking`, `FollowerConstants.java:124`; calling `.predictiveBrakingCoefficients(...)` flips it true, `:304-306`).

### 2.1 Predictive braking mode: what is live and what is inert
Live:
- `predictiveBrakingCoefficients(P, kLinear, kQuadratic)`: output power = `P * (remainingDistance - brakingDistance(v))`, `brakingDistance = kQuad*v*|v| + kLin*v` (`core/control/PredictiveBrakingController.java:41-51`). Drive vector: `core/VectorCalculator.java:196-203` (remaining arc length, speed along tangent). Translational correction: `:296-312`; at the path's parametric end it brakes in field x and y separately (`:297-306`), mid-path only on the path normal (`:308-311`). So P is both the approach gain and the hold stiffness. It is the only translational/drive gain.
- Heading PIDF `headingPIDFCoefficients(P,I,D,F)` and, if enabled, the secondary heading PIDF with `headingPIDFSwitch` (rad error below which secondary takes over, default pi/20 = 9 deg) (`VectorCalculator.java:240-251`, `FollowerConstants.java:45,87,93`).
- `centripetalScaling` x `mass` (kg, docs2 `tuning/setup.mdx`): `scaling*mass*v_tangent^2*curvature` (`VectorCalculator.java:356-368`). Docs say set 0 under predictive braking (`docs2 tuning/drive-algorithm/predictive/configuration.mdx` step 3).
- `holdPointTranslationalScaling` (0.45) and `holdPointHeadingScaling` (0.35): multiply the hold-at-end correction (`Follower.java:510`, `FollowerConstants.java:130,136`). Default hold is therefore a weakened controller.
- `automaticHoldEnd` (true): default `holdEnd` for `followPath(path)` (`FollowerConstants.java:194`, `Follower.java:276-278`).
- `turnHeadingErrorThreshold` (0.01 rad): `turn()/turnTo()` done criterion (`Follower.java:512`).
- `stuckVelocity / stuckTValueLow / stuckTValueHigh / stuckTimeout` (1 in/s, 0.1, 0.8, 500 ms): if speed stays under 1 in/s with closest-t in (0.1, 0.8) for 500 ms the path is treated as finished (`Follower.java:528-541`, `FollowerConstants.java:235-255`).
- `PathConstraints`: tValue, velocity, translational, heading, timeout (end logic above); `BEZIER_CURVE_SEARCH_LIMIT`.
- `MecanumConstants`: motor names/directions, `maxPower` (cap on all vectors, `Mecanum.java:114-119`), `motorCachingThreshold` (0.01; a wheel power is only re-sent if it changed by more than this or went to 0, `Mecanum.java:226-230`), `useVoltageCompensation / nominalVoltage / staticFrictionCoefficient` (default off, 12 V, 0.1; `MecanumConstants.java:34-36`).
- `PinpointConstants`: pod offsets, directions, resolution (`PinpointLocalizer.java:57-72`).

Inert when predictive braking is on [code]: drive PIDF + secondary drive PIDF + `drivePIDFSwitch`, the drive Kalman filter (`ErrorCalculator.java:184` returns 0 first), translational PIDFs + integrals + `translationalPIDFSwitch`, `brakingStrength`, `brakingStart` (the `PathBuilder.setBrakingStart` value only feeds the PIDF global-decel stopping distance, `ErrorCalculator.java:202-206`), `forward/lateralZeroPowerAcceleration` (used only at `ErrorCalculator.java:129-155,203`), `MecanumConstants.xVelocity/yVelocity` (read only through `drivetrain.xVelocity()` into the same PIDF-only code, `Follower.java:463`), `PredictiveBrakingCoefficients.maximumBrakingPower` (never read anywhere: `grep` finds only the definition and setter).

### 2.2 PIDF mode (alternative)
Drive vector = FilteredPIDF on a velocity error: target velocity `sqrt(-2*a*s)` with `a = ZPA * brakingStrength * 4`, minus the "zero power decay" (velocity the robot sheds coasting), per axis, Kalman filtered (`ErrorCalculator.java:117-175`; docs2 `reference/drive-vector-algorithm.mdx`). `drivePIDFSwitch` (20 in) hands over to the secondary drive PIDF (`VectorCalculator.java:209`). Translational PIDF acts on the perpendicular error with the along-track part removed, secondary below `translationalPIDFSwitch` (3 in) (`:314-339`). The F term is always added at non-zero error (`:326,335`). Chain deceleration types (`PathChain.java:32-38`): `LAST_PATH` (default; non-last paths run full power), `GLOBAL` (brake against whole-chain length; `ErrorCalculator.java:196-207`), `NONE` (never brake).

### 2.3 Path-chain behavior (both modes)
Default `LAST_PATH`: every non-final segment gets `maxPowerScaling` along the tangent (`VectorCalculator.java:192-194`) and the chain advances when closest-t crosses that segment's tValueConstraint (`Follower.java:537,544-560`). Only the last segment brakes. The `nextPathWithinBrakingDistance` early-advance is commented out (`Follower.java:533-538`).

`GLOBAL` (`.setGlobalDeceleration()`) is **live under predictive braking**: the full-power shortcut at `VectorCalculator.java:192` only fires for `LAST_PATH` on non-last segments or for `NONE`, so `GLOBAL` falls through to the predictive branch (`:196-203`) with `distanceRemainingBeforeStop = Follower.getTotalDistanceRemaining()`, which is the remaining length of the **whole chain** (`Follower.java:1189-1204`). Braking therefore begins during an earlier segment when the last segment is shorter than the braking distance. Under `LAST_PATH` the robot enters a short final segment at full speed and overshoots. `NONE` returns -1 and never brakes (`:1198-1200`).

---

## 3. Tuning procedure (order matters), Pedro 2.1.2 + predictive braking

Tuners live in the quickstart-style `Tuning` selectable opmode. The team's copy: `jimmy/pedroPathing/Tuning.java` (same tuner set as 2.1.x quickstart; Panels telemetry). Run each with the auto timer disabled. After a tuner, values shown on telemetry are temporary; copy them into `Constants`.

0. **Prep.** Fresh battery, same wheels/tiles as competition, bulk caching ok, robot weight final (add mechanisms first; redo steps 5-7 after any mass/CoM/wheel change). Follower creation resets the Pinpoint IMU and sleeps 300 ms, so keep the robot still at init (`PoseTracker.java:48-51`, `PinpointLocalizer.java:220-227`).
1. **Drivetrain.** Motor names and directions in `MecanumConstants`; set `maxPower(1.0)`. Mass in **kg** into `.mass()` (docs2 `tuning/setup.mdx`); only matters if `centripetalScaling != 0`.
2. **Localizer (Pinpoint).**
   a. Offsets: set `forwardPodY` and `strafePodX` to 0, run Localization > **Offsets Tuner** (`Tuning.java:1604-1655`; turn robot 180 deg by hand, read offsets in inches). Alternatively measure from the turning center with calipers (docs2 `tuning/localization/pinpoint.mdx`). Sign convention: forwardPodY positive to the left, strafePodX positive forward.
   b. Directions: Localization Test; push forward, x must increase; push left, y must increase. Else flip `forwardEncoderDirection` / `strafeEncoderDirection`.
   c. Verify scale: push the robot 96 in on a tape measure and spin 10x. If distance reads off by a ratio, the Pinpoint encoder resolution is wrong: `newTicksPerMM = oldTicksPerMM * reported / actual` [inference from `distance = ticks/resolution`] via `customEncoderResolution`. The Forward/Lateral/Turn tuners are optional for Pinpoint (`PinpointLocalizer.java:167-168` comment says none required). Do not set `yawScalar` unless you must; it overrides the factory IMU calibration (docs2 `pinpoint.mdx`).
3. **Max velocities** (Automatic > Forward Velocity, Lateral Velocity tuners, `Tuning.java:360,467`) give `xVelocity`, `yVelocity` in in/s. Under predictive braking they are inert (section 2.1); run them anyway (2 minutes) so a switch back to PIDF mode has sane values, and use them to set realistic path speeds.
4. **Heading PIDF** (Manual > Heading Tuner, `Tuning.java:1022`): the robot holds its heading; shove it, tune P until it returns fast without oscillation, add D for damping, F only as a stiction kick. If you enable the secondary PIDF, tune primary first (large errors), then secondary (errors under `headingPIDFSwitch`) (docs2 `tuning/heading.mdx`). Reference values from docs: `(1.5, 0, 0.1, 0)` (`docs2 predictive/configuration.mdx:193`).
5. **Predictive Braking Tuner** (Automatic > Predictive Braking Tuner, `Tuning.java:776-951`). Needs 4-5 ft of clear space. It drives forward/back for 1000 ms at powers {1,1,1,.9,.9,.8,.7,.6,.5,.4,.3,.2}, applies -0.2 power, records velocity vs stopping distance, fits a quadratic. Output: `kLinear`, `kQuadratic` (`Tuning.java:777-780,926-941`). Put in `new PredictiveBrakingCoefficients(kP, kLinear, kQuadratic)` with kP ~0.1. Heading drifting or the robot nose-lifting during the tuner is normal (docs2 `predictive/configuration.mdx`).
6. **kP** (Tests > Line, `Tuning.java:1176`): raise kP as high as possible without jitter at the stop; typical 0.05-0.3. Lower kP plus a higher kQuadratic gives earlier, smoother braking.
7. **Centripetal**: `centripetalScaling(0)` for predictive braking (docs2). Skip the centripetal tuner.
8. **Path constraints**: tValue 0.95-0.97, not below 0.9 (docs2 `predictive/configuration.mdx` step 4). Timeout and the three end constraints per section 4.
9. **Validate**: Line (48 in out and back), Triangle, Circle (`Tuning.java:1176,1312,1377`), then the real autos with a video and a tape-mark landing test. Re-run steps 5-6 when the battery is at match voltage if you see long/short stops.

### 3.1 Alternative: PIDF algorithm order
Zero Power Acceleration tuners (Forward/Lateral, `Tuning.java:569,675`; drive at 30 in/s then cut power, average deceleration; closer to max speed is better) -> Translational Tuner (`:953`) -> Heading Tuner -> Drive Tuner (`:1094`, set `brakingStrength` first) -> Centripetal Tuner (`:1243`: robot corrects to inside of curve => lower scaling; outside => raise) -> Line/Triangle/Circle. Optional: dual PIDFs (`useSecondary*`), Kalman covariances (`driveKalmanFilterModelCovariance` 6 / `DataCovariance` 1, `FollowerConstants.java:220-228`). The 2.1.0 release notes state predictive braking is easier and faster for most teams, but a heavily tuned PIDF setup (including undocumented constants) can be slightly faster on some robots.

### 3.2 What can be derived from measurement
| Constant | Measurement | Used when |
|---|---|---|
| `mass` | Bathroom scale, kg (subtract your weight if holding it) | Only if centripetal != 0 |
| `xVelocity`, `yVelocity` | Velocity tuners (full-power cruise, in/s) | PIDF mode only (see pitfall: also should define `frontLeftVector`) |
| `forward/lateralZeroPowerAcceleration` | ZPA tuners (negative in/s^2) | PIDF mode only |
| `kLinear`, `kQuadratic` | PredictiveBrakingTuner quadratic fit | Predictive mode |
| `forwardPodY`, `strafePodX` | Offsets Tuner or calipers | Always (Pinpoint) |
| Encoder resolution | Tape measure push test (formula in step 2c) | Always (only if off) |
| `frontLeftVector` | Normalized polar of `(xVelocity, -yVelocity)` (`MecanumConstants.java:16,22,241-242`) | Mecanum wheel mix, see pitfall 5.3 |
| kP, heading PIDF, centripetalScaling | Not derivable, empirical | |

### 3.3 Other localizers (all in `ftc/localization/`)
| Localizer | Constants class (`ftc/localization/constants/`) | Fields to set | Tuners needed |
|---|---|---|---|
| Pinpoint | `PinpointConstants` | `forwardPodY`, `strafePodX`, `distanceUnit`, `hardwareMapName`, `encoderResolution` or `customEncoderResolution`, `forward/strafeEncoderDirection`, optional `yawScalar` (`:67-107`) | Offsets Tuner (or calipers); direction check. Forward/Lateral/Turn multiplier tuners not required (`PinpointLocalizer.java:167-168`) |
| Two-wheel + IMU | `TwoWheelConstants` | `forwardTicksToInches`, `strafeTicksToInches`, `forwardPodY`, `strafePodX`, encoder directions, `imu` | Forward Tuner (48 in push), Lateral Tuner, Offsets Tuner (`Tuning.java:213,261,1611`) |
| Three-wheel | `ThreeWheelConstants` | `forward/strafe/turnTicksToInches`, `leftPodY`, `rightPodY`, `strafePodX`, 3 encoder directions | Forward, Lateral, **Turn** tuners (`Tuning.java:213,261,309`) |
| Three-wheel + IMU | `ThreeWheelIMUConstants` | as three-wheel plus `imu` | Forward, Lateral, Turn tuners |
| Drive encoders | `DriveEncoderConstants` | ticks-to-inches x3, four encoder directions, motor names | Forward, Lateral, Turn tuners; least accurate (wheel slip) |
| SparkFun OTOS | `OTOSConstants` | `hardwareMapName`, `linearUnit`, `angleUnit`, `offset`, `linearScalar`, `angularScalar` (`:18-40`) | Linear/angular scalar calibration from push + spin tests; docs2 `tuning/localization/otos.mdx` |
| OctoQuad | `OctoQuadConstants` | deadwheel ports/directions, `X/Y_TICKS_PER_MM`, `TCP_OFFSET_X/Y_MM`, `IMU_SCALAR`, `VEL_INTVL_MS`, I2C recovery (`:41-52`) | Scalar/offset calibration; `docs3/tuning/localization/octoquad.mdx` (no 2.x page) |

Multiplier tuners print `DISTANCE / (poseX / currentMultiplier)`: push the robot exactly `DISTANCE` in on a tape measure, average several trials, write the printed value into the constants (`Tuning.java:213-258`).

---

## 4. Hyperoptimization (each claim has a source)

Rank by expected gain for this team (predictive braking, separate single-segment chains, Pinpoint, timeout-terminated paths):

1. **Chain paths that do not need to stop.** Non-final segments run full power with no braking and hand over at t >= tValue (`VectorCalculator.java:192-194`; `Follower.java:537,544-560`) [code]. Docs: "predictive braking comes to a complete stop when using individual paths... use pathchains wherever you do not need to fully stop" (`docs2 predictive/configuration.mdx`, last section). Team autos build one-segment chains (`jimmy/opmode/auto/close/RedClosePaths.java`, every field is its own `PathChain`), so every segment fully brakes and then waits for the end logic. Candidates: `IntakeSpike -> ShootSpike`, `HitGate -> ReturnToShoot`. For chains whose last segment is short, add the no-arg `.setGlobalDeceleration()` (`PathBuilder.java:583-586`) so braking can start on the previous segment; avoid the 1-arg form, which mutates the shared static constraints (pitfall 5.3.3) and whose `brakingStart` is inert here. Use `addParametricCallback(t, runnable)` / `addTemporalCallback` / `addPoseCallback` to fire actions mid-chain (`core/paths/PathBuilder.java:453-480`) instead of `pause(...)` between commands. At sharp joins, lower the earlier segment's tValue (e.g. 0.9) to cut the corner, or build a smooth curve with `curveThrough` (`PathBuilder.java:117-146`) [inference on corner behavior; test].
2. **End-of-path dwell is mostly the timeout.** With the end constraints at 0.1 in/s, 0.1 in, 0.007 rad the AND-clause is almost never met, so a path ends `timeoutConstraint` ms after reaching tValue (`Follower.java:563-586`) [code; "almost never" is inference]. Docs claim all five criteria must be met; the code is `timeout OR (vel AND trans AND heading)`, and the t-value gate comes first (`docs2 reference/constraints.mdx` vs `Follower.java:537,569-586`). Levers: (a) timeout 100 -> 30-50 ms when the next command tolerates it; (b) loosen velocity (e.g. 2 in/s) and heading (e.g. 0.03 rad) so a settled robot exits early. The translational constraint is **cross-track**, not distance to the end: it compares the pose to `closestPose`, the nearest point on the path (`Follower.java:578-581`), so with the robot stopped just short of the end it is usually already satisfied; velocity and heading are what normally block an early exit [code]. With `holdEnd=true` the follower keeps correcting after `isBusy()` goes false (`Follower.java:505-517,590-593`), so exiting early costs little accuracy provided the hold is strong (next point) [inference].
   **Caveat:** the timer starts when closest-t crosses `tValueConstraint`, not when the robot has stopped (`Follower.java:563-566`). With tValue 0.97 under predictive braking the robot is still decelerating at that moment, so a short timeout (or loose velocity constraint) lets `isBusy()` drop while the robot is still moving. Team autos launch the next action right after a follow (e.g. `follow(paths.ShootSpike); add(OpenGate())` in `jimmy/opmode/auto/close/RedClose9.kt`). If you lower the timeout or loosen the constraints, gate shots on measured velocity and pose error (`follower.getVelocity().magnitude`, `follower.getPose()`), not on `isBusy()` alone.
3. **Hold strength.** `holdPoint` multiplies translational and heading correction by 0.45 / 0.35 by default (`Follower.java:510`; `FollowerConstants.java:130,136`). A shot taken while holding is aimed from a weakly held pose. Raise toward 1.0 and watch for jitter; or call `follower.holdPoint(pose, false)` (`Follower.java:249-251`) for no scaling [code]. Tradeoff is jitter and heat, test with the Line test then a hold test.
4. **Heading demand steals drive power.** Priority is corrective > heading > drive; drive is scaled to fit the remaining power (`Mecanum.java:136-153`) [code]. `HeadingInterpolator.linear(37deg, 315deg)` takes the short way, an 82 deg clockwise rotation (`core/paths/HeadingInterpolator.java:186-197`, checked; no long-way bug). Spread over `RedClosePaths.Preload` with heading P 1.0, the heading vector is large for most of the path (0.5 power at 30 deg error), so translation is slowed [inference]. Use `setLinearHeadingInterpolation(start, end, endTime)` with endTime < 1 (`PathBuilder.java:227-230`) or the 4-arg piecewise form (`:258-267`) so the rotation finishes before the end and the end-of-path stop is not also a heading settle; use `constant` or `tangent` when the shot does not need a precise heading until the stop. `setReversed()` for driving backwards (`:315-318`).
5. **Lines beat curves** when geometry allows [inference with code basis]: `BezierLine` has an exact closest point (`BezierLine.java:233-237`) and constant tangent, so the drive vector never rotates; the braking model was fit on straight drives (`Tuning.java:859-866`, robot-centric forward/back only) so lines match it exactly. Curves cost arc length, lateral grip (no centripetal when scaling is 0), and corrective vectors. With predictive braking, curvature only feeds centripetal (`VectorCalculator.java:360`), so curves are not penalized by CPU. Keep curves where they avoid an obstacle.
6. **Voltage compensation.** Off by default (`MecanumConstants.java:34`). Formula: `scale = (V0 - V0*k) / (V - V0^2*k/V)` with V0 = `nominalVoltage` (12), k = `staticFrictionCoefficient` (0.1), applied to all wheel powers before the max clamp (`Mecanum.java:177-182,278-281`). At 11 V it multiplies powers by ~1.11. Predictive braking constants are fit at one voltage; battery sag from 13 V to 11 V changes top speed and braking distance. If you enable it, run the PredictiveBrakingTuner with it enabled (the tuner goes through `runDrive/calculateDrive`, so compensation applies) [inference]. It adds a hub voltage read per loop (`Mecanum.java:275`); cost depends on the SDK and was not measured here.
7. **Loop time and pose latency.** Pose/velocity are as old as the last `follower.update()` (`PoseTracker.java:61-69`). At 60 in/s a 10 ms loop is 0.6 in of latency, 20 ms is 1.2 in [inference]. Pedro's PIDF D terms use raw `nanoTime` deltas (`core/control/PIDFController.java:76-86`), so the heading D term spikes if `update()` runs twice in one loop; exactly one `update()` per loop (the team's `PedroCommand` already does this, `jimmy/command/auto/PedroCommand.kt:15-19`). Predictive braking has no D or dt in the translational path, so it is insensitive to jitter but sensitive to latency. Auto already runs the follower every loop (`jimmy/hardware/Robot.kt:215-229`); keep it there. Measure loop time with debug telemetry.
8. **Pinpoint config.** `odo.update()` is one full register read per loop (`PinpointLocalizer.java:147`). Pod offsets: wrong offsets make position drift in proportion to rotation; verify by spinning in place 10x and checking pose drift (Offsets Tuner, `Tuning.java:1611`) [inference]. Leave `yawScalar` empty (factory calibration). Keep the Pinpoint on a 400 kHz I2C bus [external goBILDA guidance, not verified here].
9. **Stuck detection as a feature.** A stalled robot (under 1 in/s, closest t in 0.1-0.8) for 500 ms ends the path (`Follower.java:528-541`). For gate/wall pushes (`HitGate`), lowering `stuckTimeout` (500 -> 250) ends the push sooner; for any slow zone inside a path it can end the path early by accident (`FollowerConstants.java:235-255`) [code].
10. **Per-path max power.** `follower.setMaxPower(p)` or `followPath(chain, p, holdEnd)` (`Follower.java:127-130,308-325`). Predictive braking is power-independent in form (depends on velocity only) and the tuner sampled powers 0.2-1.0 (`Tuning.java:777-778`), so slowing a risky segment is safe [inference]. Note `setMaxPower` persists until changed (`Follower.java:55,127-129`).
11. **Secondary heading PIDF.** Only heading has a dual PIDF under predictive braking (`VectorCalculator.java:242-247`). See audit below: a secondary P of 0.02 against a primary of 1.0 is an unusual 50x drop at 9 deg.
12. **`motorCachingThreshold` (0.01).** A wheel only gets a new power if it moved more than 0.01 (`Mecanum.java:226-230`). Hold-at-end powers are small, so 0.01 quantizes them coarsely [inference]. Lowering to 0.003-0.005 gives finer holds at the cost of more hub writes per loop; measure loop time.
13. **tValue constraint.** Lower it (0.95-0.97) so actions fire sooner (`Curve.java:54-57`; docs2 `predictive/configuration.mdx` step 4); below 0.9 braking is cut short.
14. **Drive PIDF vs Kalman (PIDF mode only).** The Kalman filter smooths the raw velocity-error signal before the drive PIDF (`ErrorCalculator.java:164-174`); higher model-to-data covariance ratio trusts the previous estimate more (smoother, laggier) (`FollowerConstants.java:220-228`; docs2 `pidfs/drive.mdx`). Under predictive braking none of it runs.
15. **`brakingStrength` / `brakingStart` / global deceleration (PIDF mode only).** `brakingStrength` multiplies ZPA by `*4` in the target-velocity calc (`ErrorCalculator.java:131-148`); 1 equals the old ZPAM 4 (`docs2 reference/deceleration.mdx`). Lower to cut overshoot (steps of 0.25). `setGlobalDeceleration(brakingStart)` brakes against the whole chain and is recommended even for single paths in PIDF mode (docs2 `deceleration.mdx`). Under predictive braking `brakingStrength`/`brakingStart` are inert, but the no-arg `GLOBAL` deceleration mode is live and useful (section 2.3, item 1).
16. **`holdEnd=false`** frees the motors (float) and stops correcting (`Follower.java:594-596`, `Mecanum.java:215-221`); use it only before a long non-driving action where drift is acceptable.

### 4.1 Audit of the team's current config (`jimmy/pedroPathing/Constants.java`)
- Predictive braking is on (set by the `predictiveBrakingCoefficients` setter): `(P=0.1, kLin=0.049465, kQuad=0.001724)` is inside the documented range.
- `centripetalScaling(0.0)` is correct for predictive; `mass(10.4)` is therefore inert.
- `PathConstraints(0.97, 100, 1, 1)` binds to `(tValue, timeout ms, brakingStrength, brakingStart)` (`core/paths/PathConstraints.java:77-79`); brakingStrength/Start are inert; velocity/translational/heading constraints silently default to 0.1 / 0.1 / 0.007 [code]. So every path ends by the 100 ms timeout in practice.
- `xVelocity(76.983)` / `yVelocity(60.55)` are inert (predictive) and do not change the wheel mix (pitfall 5.3). Their ratio 0.787 vs the hardcoded default ratio 0.804 is only a 2% difference, so the practical effect is small.
- Heading: primary `(1.0, 0, 0, 0.04)`, secondary `(0.02, 0, 0, 0.04)`, switch at default 9 deg. Below 9 deg the output is `0.02*err + 0.04*sign` (max ~0.043 power, mostly feedforward) versus ~0.2 just above 9 deg [code arithmetic from `VectorCalculator.java:240-251`]. Expect a hard power drop at the switch and a constant-power creep or chatter at the final heading. Either remove the secondary (`useSecondaryHeadingPIDF(false)`) or retune it with the Heading Tuner. The explicit `.useSecondaryHeadingPIDF(true)` is redundant (the setter already sets it, `FollowerConstants.java:289`).
- Pinpoint: offsets in mm converted to inches, `strafeEncoderDirection(REVERSED)`; fine if the Localization Test agrees.
- Team coordinates in `RedClosePaths.java` reach x=176, outside the 144 in field. Confirm this is a deliberate custom origin: `Pose.mirror()` assumes a 141.5 in field (`core/geometry/Pose.java:301-304`).

---

## 5. Pitfalls and known bugs

### 5.1 Packaging and docs
- Quickstart `master` is Pedro 3, and `Constants.create()` returns `null` (`Quickstart/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/Constants.java`). Copying the Quickstart tuners into a 2.1.2 project does not compile.
- Docs installation page says to add the dairy maven repo and uses `tuning:1.0.0`; the real repo is Maven Central and Quickstart uses `tuning:1.0.3` (`docs3/installation.mdx`, `Docs/app/PedroImplementation.tsx`).
- Docs 3.x swerve example still imports 2.x classes (`com.pedropathing.control.*`, `VectorCalculator`) (`docs3/tuning/drivetrain/swerve/swerve-constants-example.mdx:10-14`).
- Docs say path completion needs "five criteria"; the code is `timeout OR (velocity AND translational AND heading)` after the t gate (`Follower.java:569-586`).
- Telemetry 1.0.1 exists only in source (`Telemetry/gradle.properties`), not on Central.

### 5.2 Version-specific bugs (open issues on `Pedro-Pathing/PedroPathing`, checked 2026-12-21)
> **SUPERSEDED by section 8.3** for the 3.x list (20 of 21 issues since 3.0.0 are closed; status per issue and the 3.0.2-only workarounds are there). The 2.1.x items below apply only to the 2.1.2 baseline.

2.1.x:
- #160: `follower.getPose()` returns (0,0,0) at the end of an OpMode in 2.1.x. Persist the pose yourself before stopping (e.g. in a `Globals` object) rather than reading it after stop.
- #155: `PoseTracker.setStartingPose` does not set the current pose; a first action of `turn()` heads toward (0,0). Call `follower.update()` once after `setStartingPose` (the team already does, `jimmy/hardware/Robot.kt:159-161`).
- #172: teleop centripetal correction is silently disabled by self-cancelling rolling buffers (`VectorCalculator.java:175-176`). Auto unaffected.
- #152: TwoWheelLocalizer pod-offset handling. Not relevant to Pinpoint.
3.x (not the team's version): #191 `isBusy()` stays true after Foresight finishes with `holdEnd=false`; #190 Foresight `coast()` uses the acceleration limit when combining decel limits; #189 integral `reset()` keeps accumulated value; #192 `Controller.sum()`/`PiecewiseController` drop the supplied derivative; #207 `PiecewiseInterpolator` NPE at t slightly above 1 (fixed on main, not released); #199 asymmetric heading lock in ManualDrive (fixed on main); #185 Pinpoint strafe pod offset sign and direction reversed vs 2.x (check both when porting constants); #180/#181/#176 `Path.linear()` heading start/end reversed; #200 `completion()` resets per curve; #179 Foresight tuning distances not matching movement; #197 tuner mis-configures Pinpoint; #188 Panels conflict. Main also changed "inconsistent accel ramping" (PR #210) and simplified Controllers (PR #211) after 3.0.2, so line numbers and behavior on `main` differ from the tag.

### 5.3 Code-level pitfalls in 2.1.2
1. **`MecanumConstants.xVelocity()/yVelocity()` do not update `frontLeftVector`** (`ftc/drivetrains/MecanumConstants.java:42-50,126-135` vs `:16,22,241-242`), and `Mecanum` builds its wheel mix from `frontLeftVector` at construction (`Mecanum.java:72-77`). The tuned x/y velocity ratio never reaches the wheel mix [code]. Fix in Constants (section 6, optional block). Impact depends on how far your ratio is from the default 81.34/65.43.
2. **`maximumBrakingPower` is dead** (`PredictiveBrakingCoefficients.java:12,43-48`): never read, so `withMaximumBrakingPower()` changes nothing in 2.1.2.
3. **Shared static constraints.** `FollowerBuilder.pathConstraints(...)` installs your object as the static `PathConstraints.defaultConstraints` (`FollowerBuilder.java:87-90`) and `follower.pathBuilder()` builds with it (`PathBuilder.java:58-60`). `PathBuilder.setBrakingStart` and `setGlobalDeceleration(x)` mutate that shared object (`PathBuilder.java:384-386,593-597`), so the change leaks into later paths and persists across OpModes in the same app process. Each `Path` copies constraints on add (`Path.java:653-655`), so `setTValueConstraint` etc. on a path are local. Forgetting `.pathConstraints(...)` gives tValue 0.995 (`PathConstraints.java:85`).
4. **4-arg `PathConstraints` hides defaults**: velocity 0.1, translational 0.1, heading 0.007, search 10 (`PathConstraints.java:77-79`). The 2-arg and 4-arg forms are the only short ones; use the 8-arg form (`:66`) to set everything.
5. **Hold is weak by default** (0.45/0.35) and the end-of-path timeout dominates (section 4 items 2 and 3).
6. **Stuck detector** can end a deliberately slow path (section 4 item 9).
7. **Follower construction resets the Pinpoint and blocks 300 ms** (`PoseTracker.java:48-51`, `PinpointLocalizer.java:220-227`). Do not construct a Follower in TeleOp expecting to keep the Auto pose; pass the pose through a static and `setStartingPose`.
8. **Motors float during auto** (`Mecanum.java:69,220`); holding relies on active power. `useBrakeModeInTeleOp` only affects `startTeleopDrive`. The PredictiveBrakingTuner uses brake mode (`Tuning.java:835`, `startTeleOpDrive(true)`) while the ZPA tuners use float (`Tuning.java:600`); auto path following commands negative power, so this matters only for exactly zero power [inference].
9. **PIDF F term is always added** at any non-zero error in translational PIDFs (`VectorCalculator.java:326,335`) and heading F uses turn direction (`:243,248`): large F values cause constant creep (jimmy's heading F 0.04).
10. **`PedroPathing` `Pose.mirror()`** defaults to a 141.5 in field, not 144 (`Pose.java:301-304`); v2.0.6 release notes.
11. **Chain heading goal is per-segment** unless global interpolation is set (`PathBuilder.java:212-215`); a segment change can step the heading goal.

---

## 6. Recommended `Constants.kt` skeleton (Pedro 2.1.2, Kotlin)

Notes: values marked `// jimmy-2` are the team's measured values; replace after re-tuning. Public static fields via `@JvmField` so Panels/Configurables and Java opmodes (`Tuning.java`) can see them. Imports match 2.1.2 packages as used in `jimmy/pedroPathing/Constants.java`.

```kotlin
package org.firstinspires.ftc.teamcode.pedroPathing

import com.pedropathing.control.PIDFCoefficients
import com.pedropathing.control.PredictiveBrakingCoefficients
import com.pedropathing.follower.Follower
import com.pedropathing.follower.FollowerConstants
import com.pedropathing.ftc.FollowerBuilder
import com.pedropathing.ftc.drivetrains.MecanumConstants
import com.pedropathing.ftc.localization.constants.PinpointConstants
import com.pedropathing.geometry.Pose
import com.pedropathing.math.Vector
import com.pedropathing.paths.PathConstraints
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit

object Constants {

    // ---------------------------------------------------------------- FollowerConstants
    @JvmField
    val followerConstants: FollowerConstants = FollowerConstants()
        // Heading PIDF (P, I, D, F). Primary handles errors above headingPIDFSwitch.
        //   P: rad error -> power. Start 1.0-1.5, raise until oscillation, back off 20%.
        //   D: damping; docs example (1.5, 0, 0.1, 0). I: leave 0.
        //   F: min power kick in turn direction (stiction). Keep <= 0.02 or the robot creeps at the target.
        .headingPIDFCoefficients(PIDFCoefficients(1.0, 0.0, 0.0, 0.02))
        // Secondary heading PIDF, active when |headingError| < headingPIDFSwitch.
        // Remove this block (and leave useSecondaryHeadingPIDF false) unless tuned with Heading Tuner.
        // NOTE: calling the setter turns the secondary on automatically.
        // .secondaryHeadingPIDFCoefficients(PIDFCoefficients(0.8, 0.0, 0.05, 0.02))
        // .headingPIDFSwitch(Math.PI / 20)           // rad; default 9 deg

        // Predictive braking (PredictiveBrakingTuner -> kLinear, kQuadratic; Line test -> kP).
        // Setter turns usePredictiveBraking on. This REPLACES drive PIDF, translational PIDF,
        // drive Kalman, brakingStrength, brakingStart, zero power accelerations.
        //   P: hold/approach gain 0.05-0.3 (raise until jitter at the stop).
        //   kLinear: velocity-proportional braking distance (back-EMF, viscous), tuner output.
        //   kQuadratic: v^2 braking distance (sliding friction), tuner output.
        .predictiveBrakingCoefficients(PredictiveBrakingCoefficients(0.1, 0.049465, 0.001724)) // jimmy-2
        // maximumBrakingPower: dead in 2.1.2 (never read), do not bother.

        // Centripetal correction: 0 for predictive braking (docs). Used only if != 0.
        .centripetalScaling(0.0)
        // Robot mass in KILOGRAMS, only used by centripetal.
        .mass(10.4)                                    // jimmy-2

        // Hold-at-end scaling. Multiplies correction once a path finishes with holdEnd (default 0.45 / 0.35).
        // Higher = stiffer hold for shooting accuracy; too high = jitter. Test with a hold test.
        .holdPointTranslationalScaling(0.45)
        .holdPointHeadingScaling(0.35)
        // true: followPath(path) holds the end by default.
        .automaticHoldEnd(true)
        // turn()/turnTo() finish threshold, radians.
        .turnHeadingErrorThreshold(0.01)
        // Closest-point Newton iterations. 10 is plenty; lower only if CPU-bound.
        .BEZIER_CURVE_SEARCH_LIMIT(10)
        // Stuck detector: speed < stuckVelocity (in/s) for stuckTimeout (ms) while closest-t is in
        // (stuckTValueLow, stuckTValueHigh) ends the path. Lower stuckTimeout for wall/gate pushes.
        .stuckVelocity(1.0)
        .stuckTValueLow(0.1)
        .stuckTValueHigh(0.8)
        .stuckTimeout(500.0)
    // PIDF-mode constants (inert while predictive braking is on; set as chained setters or public fields
    // if you switch algorithms): translationalPIDFCoefficients (0.1,0,0,0.015), drivePIDFCoefficients
    // FilteredPIDFCoefficients(0.025,0,0.00001,0.6,0.01), secondaryTranslational/Drive coefficients and
    // switches (3 in, 20 in), forward/lateralZeroPowerAcceleration (ZPA tuners),
    // driveKalmanFilterModelCovariance 6 / DataCovariance 1 (public fields).

    // ---------------------------------------------------------------- PathConstraints
    // 8-arg form so nothing is silently defaulted.
    // (tValue, velocity in/s, translational in, heading rad, timeout ms, brakingStrength, searchLimit, brakingStart)
    @JvmField
    val pathConstraints: PathConstraints = PathConstraints(
        0.97,   // tValueConstraint: closest-t at which a path counts as "at parametric end". 0.95-0.97 for predictive; <0.9 cuts braking short.
        2.0,    // velocityConstraint (in/s): below this AND translational AND heading => finish early. Default 0.1 almost never satisfied.
        0.5,    // translationalConstraint (in): CROSS-TRACK distance to the closest path point (not to the end). Default 0.1.
        0.03,   // headingConstraint (rad, ~1.7 deg): heading error to finish early. Default 0.007.
        60.0,   // timeoutConstraint (ms): max dwell after reaching tValue before finishing regardless. Default 100.
        1.0,    // brakingStrength: PIDF mode only (multiplies ZPA*4). Inert with predictive braking.
        10,     // BEZIER_CURVE_SEARCH_LIMIT
        1.0     // brakingStart: PIDF + global deceleration only. Inert with predictive braking.
    )

    // ---------------------------------------------------------------- MecanumConstants
    @JvmField
    val driveConstants: MecanumConstants = MecanumConstants()
        // Max wheel-power magnitude for all follower output, 0..1. Lower globally to cap speed.
        .maxPower(1.0)
        // Full-power cruise speeds (Forward/Lateral Velocity tuners), in/s. Inert for predictive braking
        // and do NOT update frontLeftVector (fixed below).
        .xVelocity(76.983)                             // jimmy-2
        .yVelocity(60.55)                              // jimmy-2
        .leftFrontMotorName("fl").leftRearMotorName("bl")
        .rightFrontMotorName("fr").rightRearMotorName("br")
        .leftFrontMotorDirection(DcMotorSimple.Direction.REVERSE)
        .leftRearMotorDirection(DcMotorSimple.Direction.REVERSE)
        .rightFrontMotorDirection(DcMotorSimple.Direction.FORWARD)
        .rightRearMotorDirection(DcMotorSimple.Direction.FORWARD)
        // Only affects teleop startTeleopDrive(); autos run in FLOAT with active braking power.
        .useBrakeModeInTeleOp(true)
        // A wheel power is only re-sent if it changed by more than this (default 0.01). Lower = finer holds, more hub writes.
        .motorCachingThreshold(0.01)
        // Scale wheel powers for battery sag: (V0 - V0*k)/(V - V0^2*k/V). Tune PredictiveBrakingTuner with the same setting.
        .useVoltageCompensation(false)
        .nominalVoltage(12.0)                          // V0
        .staticFrictionCoefficient(0.1)                // k

    // OPTIONAL, left off: make the mecanum wheel mix use the TUNED speed ratio (the xVelocity()/yVelocity()
    // setters do not). MecanumConstants.java:19-21 says this vector "should not be changed", and jimmy-2's
    // ratio differs from the default by only 2%, so skip unless your ratio is far from 81.34/65.43 and a
    // diagonal Line test shows systematic cross-track error. Must run before createFollower() (Mecanum copies it).
    // init {
    //     val polar = Pose.cartesianToPolar(driveConstants.xVelocity, -driveConstants.yVelocity)
    //     driveConstants.frontLeftVector = Vector(polar[0], polar[1]).normalize()
    // }

    // ---------------------------------------------------------------- PinpointConstants
    @JvmField
    val localizerConstants: PinpointConstants = PinpointConstants()
        // Offsets from the robot's turning center, in distanceUnit (Offsets Tuner or calipers).
        // forwardPodY: Y position of the FORWARD-facing pod (+ = left of center).
        .forwardPodY(-85.6 / 25.4)                     // jimmy-2 (mm -> in)
        // strafePodX: X position of the STRAFE pod (+ = forward of center).
        .strafePodX(63.44591 / 25.4)                   // jimmy-2
        .distanceUnit(DistanceUnit.INCH)
        .hardwareMapName("pinpoint")
        // Pod type sets ticks/mm. Use .customEncoderResolution(ticksPerMM) after a tape-measure push test.
        .encoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD)
        // Verify with Localization Test: push forward => x up, push left => y up.
        .forwardEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD)
        .strafeEncoderDirection(GoBildaPinpointDriver.EncoderDirection.REVERSED)
        // .yawScalar(x): do NOT set; it overrides the factory IMU calibration.

    // ---------------------------------------------------------------- Follower
    @JvmStatic
    fun createFollower(hardwareMap: HardwareMap): Follower =
        FollowerBuilder(followerConstants, hardwareMap)
            .pathConstraints(pathConstraints)          // REQUIRED: sets the static default PathConstraints too
            .mecanumDrivetrain(driveConstants)
            .pinpointLocalizer(localizerConstants)
            .build()
}
```
Caveats for the skeleton: (1) Not compiled here. Every chained setter used was grepped in `FollowerConstants.java` (setters from line 304; `BEZIER_CURVE_SEARCH_LIMIT` :320, `automaticHoldEnd` :355, `stuck*` :385-400), `MecanumConstants.java` (:97-118), `PinpointConstants.java` (:67-107) @v2.1.2 and match the team's working `Constants.java`. (2) `Pose.cartesianToPolar` is static (`Pose.java:353`); `frontLeftVector` is a public field with a setter (`MecanumConstants.java:22,142`). (3) The `frontLeftVector` block is commented out on purpose (see its note). Compile and run the Line test before relying on it.

---

## 7. Pedro 3 delta (for a future migration; not verified on hardware)

Source: `docs3/pedro3.mdx`, `docs3/tuning/*`, `docs3/reference/*`, `PedroPathing-v3.0.2/core/.../algorithm/ForesightConfig.java`.
- **Foresight replaces predictive braking.** Claims a 36% top-speed gain in the authors' line test (`docs3/pedro3.mdx`). Config is `ForesightConfig`: controllers for translational (piecewise primary/secondary at 2.5 in), coast/brake feedforward, heading feedback, per-axis `linearBrakeCoefficients`/`quadraticBrakeCoefficients` matrices, `maxAchievableForward/StrafeVelocity`, `naturalForward/StrafeDeceleration`, `headingDriveRatio` (0.5), `brakeAtEnd` (true), deviation tolerances (2.5 in, 11.25 deg), `cosineScale`, `brakeAggression`, `maxBrakingPower` (0.2), velocity/acceleration/deceleration caps, `holdPointTranslationalScaling` 0.45 and `holdPointHeadingScaling` 0.35 (`ForesightConfig.java:28-33`), `pathSkip` (true, `:90`). Defaults for end constraints: `parametricTConstraint` 0.025 (meaning t >= 0.975), velocity 0.1, translational 0.1, heading 0.007, timeout 100 ms (`ForesightConfig.java:129-133`).
- **No more `FollowerConstants`/`PathConstraints`/`MecanumConstants`.** `new Follower(localizer, drivetrain, algorithm)` (`Follower.java:40`), `Mecanum(h, MecanumConfig)`, `PinpointLocalizer(h, PinpointConfig)` with `xPodOffset/yPodOffset/xPodDirection/yPodDirection/resetMode` (`PinpointConfig.java`). `holdEnd` is a `ConfigVar` on the follower (`Follower.java:29`).
- **AutoTune** web UI at `http://192.168.43.1:10158` runs velocity, deceleration, braking, heading, and translational identification and prints a `ForesightConfig` to paste (`docs3/tuning/foresight.mdx`). Requires the `tuning` artifact and a `@Tuner` procedure in your `Tuning` class.
- New path API (`Paths`, `PoseFactory` with built-in mirroring and degree/radian handling) and per-follower loggers (`docs3/pathing/guide`, `docs3/reference/api.mdx`).
- Expect more churn: ~20 open issues (section 5.2), the Quickstart `Constants` is unfinished, and main already changes controllers and accel ramping.

---

## 8. Version decision: Pedro 2.1.2 vs 3.0.2 (researched 2026-12-21)

This section supersedes section 0 line 13 ("stay on 2.1.2", "~20 open issues") and the 3.x list in 5.2. Correction: `gh issue list` shows 21 issues filed against `PedroPathing` since 3.0.0 (#176 to #213, 2026-09-13 to 12-19); 20 are closed, the median closed within days, and the only open one is #213 (a tuner feature request). Quickstart `Constants.create()` returning `null` is an intentional template, not a defect; section 8.5 fills it in. Tags: [code] read in source, [issue] GitHub issue/PR, [docs], [inference]. Source for 3.x is `PedroPathing-v3.0.2/` (tag) and `PedroPathing/` (main, 6 commits past the tag). Paths below are relative to `core/src/main/java/com/pedropathing/` unless noted.

### 8.1 Recommendation

**Use Pedro 3.0.2 (`core`/`revhub` 3.0.2) with Quickstart-master tuners. Confidence about 65%.** Not a landslide: 2.1.2 is frozen and fully documented in sections 2 to 6, and 3.x has real regressions (8.3). It wins on (a) where the community and bug fixes are now, (b) guided AutoTune for a January tuner on a short clock, (c) design fixes to every 2.1.2 pitfall in section 5, (d) a stronger end-of-path hold and a per-axis brake model, which matter for a shooting robot.

What would flip it to 2.1.2:
- By about Jan 3 the Foresight tuner does not give a Line Test (48 in, 10 runs) landing within about 1 in on this robot, or AutoTune is unusable on the Control Hub (AutoTune #7 "tuning server disconnected" is still open).
- Panels `@Configurable` edits stop applying once `tuning` is on the classpath and the Sloth-variant Panels fix does not work (8.4).
- The January tuner already knows the 2.x procedure and cannot spend time learning AutoTune (unknown, cannot verify from here).

Cost to the orchestrator: choosing 3.x discards the running 2.1.2 work (`pedroPathing/Constants.kt`, `Tuning.kt`, any 2.x `PathBuilder` code). There is no 2.x-to-3.x shim: `com.pedropathing.follower.Follower` exists in both artifacts, so both cannot be on the classpath. A fallback to 2.1.2 means re-doing the path/follower call sites, so keep Pedro calls behind one thin file (8.5) from day one.

### 8.2 Algorithm diff, 2.1.2 (predictive braking) vs 3.0.2 (Foresight)

Improved [code]:
- **Brake model is per axis and body-frame.** `Foresight.getBrakeDisplacement` (`algorithm/Foresight.java`) applies separate forward and strafe linear and quadratic coefficients (`Matrix.diag`) plus heading coefficients to the current twist, then computes everything (closest t, tangent, remaining distance, heading error) from the **projected stop pose**, not the current pose. 2.1.2 used one scalar `kLinear/kQuadratic` along the path tangent (section 2.1). Mecanum strafes about 20% slower and brakes differently, so this should land straighter on diagonals and sideways moves. [inference on magnitude]
- **Direction-aware speed limits** replace the 2.1.2 `frontLeftVector` hack: `maxAchievableForward/StrafeVelocity` are interpolated by travel angle (`Mecanum.interpolateVelocity`). Section 5.3 item 1 no longer exists.
- **Power allocation is exact.** `ForesightPowerAllocator` adds vectors in a priority order and, for each, asks the drivetrain for the exact feasible scale (`Mecanum.maxScaling`), instead of 2.1.2's corrective > heading > drive subtraction. Heading is split into feedback and feedforward from the projected heading error, with `headingDriveRatio` and priority flips at 2.5 in / 11.25 deg.
- **Path end.** The path is "done" at closest-t >= 0.975 (`parametricTConstraint` 0.025), then `Follower.update` calls `hold(endPose)` with `useScaling=false` (`follower/Follower.java:75`), i.e. a full-strength hold computed from the projected pose. 2.1.2 holds at 0.45/0.35 scale by default (section 4 item 3). `isBusy` clears on the same velocity/translational/heading AND or the 100 ms timer, which starts when the hold begins (`Foresight.calculateHold`).
- **Chains keep momentum.** `pathSkip` (default true) advances to the next segment as soon as the projected brake point passes the segment end, so multi-segment `Paths.path(a, b, ...)` do not stop between segments and do not need `setGlobalDeceleration` (section 2.3 is replaced).
- **Coast profile.** Optional accel/decel/velocity caps (`maxAccelerationConstraint`, `maxDecelerationScale`, `maxPathSpeed`) and `coast`/`brake` kV feedforward from the tuner. Per-path overrides via `Path.with(config.maxPathSpeed.at(0.5))`, auto-reverted by `PathTracker`.
- **Localization.** Pinpoint read cost is the same (one `update()` per `Follower.update()`); velocity is still the Pinpoint's own. `PinpointLocalizer.setPose` writes the pose into the motion state immediately (fixes the 2.1.2 first-`update()` stale pose). `ResetMode.NONE` lets the Pinpoint keep its pose across Auto to TeleOp (2.1.2 always reset the IMU). Neither version uses the SDK 12 driver's new `setBulkReadScope`/`update(ReadData)`; that is a possible own-code speedup [inference, untested].
- **Kalman / voltage.** 3.x has no drive-vector Kalman (it was inert under predictive braking anyway). `FusionLocalizer` (Kalman fusion of dead reckoning with vision) exists but is not used for Pinpoint-only. There is no voltage compensation in `Mecanum` (swerve only).

Regressed or missing in 3.x [code]:
1. **No stuck detection** (`grep -i stuck` is empty). A blocked robot never reaches t >= 0.975, so `isBusy()` stays true forever. The auto step runner needs its own per-path timeout and a bail-out. 2.1.2 ended the path after 500 ms below 1 in/s.
2. **No path callbacks** (parametric, temporal, pose callbacks are gone). Poll `follower.completion()` (per curve, intentionally, #200 closed as designed) and `atParametricEnd()` from the step runner.
3. **No voltage compensation** for mecanum. The team had it off in 2.1.2, so no practical loss, but Foresight values (max velocity, kV, brake coefficients) are fit at the tuning-time battery voltage. Tune on a charged battery and start matches charged.
4. **Hold under a push is clamped** to `maxBrakingPower` (0.2): `getDrivePowers` clamps any power that opposes current motion (`ForesightPowerAllocator.java:115-118`). Resisting a shove while holding is weak. PRs #206 and #209 are open and not merged. A shooter holding still is fine; defence contact is not.
5. **No algorithm fallback**: no PIDF mode, no centripetal term (`normalFeedforward` is `Vector2D.zero()`; moot, the team ran centripetal 0). No `followPath(chain, maxPower)`; the default speed cap is none (`Constraint.NONE`), where 2.x forced 1.0.
6. **Tuner values are coupled to Foresight's model**; you cannot hand-tune from physical constants as easily. Every `ForesightConfig` field marked `required` must be set or construction throws (8.5).

Honest limit: I found **no independent accuracy or speed comparison** of Foresight vs predictive braking. The only number is the authors' 36% top-speed gain on one robot (`docs3/pedro3.mdx`). 2.1.0 notes say a heavily tuned PIDF can edge predictive braking on some robots. Treat accuracy as unproven until the team's own Line Test.

### 8.3 What happened to each 2.1.2 bug and pitfall

| 2.1.2 item (section) | 3.0.2 status |
|---|---|
| #160 `getPose()` returns (0,0,0) after OpMode end (5.2) | Closed 09-10. Pose lives in the localizer `MotionState`. Still recreate the `Follower` per OpMode; hand pose over via a static or `ResetMode.NONE`. |
| #155 `setStartingPose` not applied until update (5.2) | Fixed by design, `setPose` writes the motion state. |
| #172 teleop centripetal buffers (5.2) | Gone with centripetal. |
| #152 TwoWheel offsets (5.2) | Not relevant to Pinpoint. |
| 5.3.1 `xVelocity/yVelocity` do not reach `frontLeftVector` | Gone, direction-interpolated max velocities. |
| 5.3.2 `maximumBrakingPower` dead | Replaced by live `maxBrakingPower` (0.2). |
| 5.3.3 shared static `PathConstraints` | Gone. Per-path `Modifier`s apply on segment entry and revert on exit. |
| 5.3.4 hidden 4-arg constraint defaults | Replaced by named `ForesightConfig` defaults, all visible. |
| 5.3.5 weak hold (0.45/0.35) | Auto-hold at path end is unscaled. Push-hold is clamped (8.2 item 4). |
| 5.3.6 stuck detector ends slow paths | Removed (8.2 item 1). |
| 5.3.7 Follower construct blocks 300 ms | Still blocks, now 500 ms (`PinpointLocalizer.reset`). Do not construct in a hot path. |
| 5.3.10 `Pose.mirror()` 141.5 in | Replaced by `PoseFactory.mirrorX(axis)`, explicit axis. |
| 5.1 docs "five criteria" | Same OR-of-(timeout, AND of three) semantics, now correct in `endconstraints.mdx` [docs]. |

3.x bugs, all from the issue list [issue]: fixed in **3.0.2** (verified by commit range v3.0.1..v3.0.2): #189 integral reset, #190 coast decel min, #191 `isBusy` after `holdEnd=false`, #192 `Controller.sum`/piecewise derivative, #193 and PR #194 piecewise heading. Fixed in 3.0.1: #176/#180/#181 `linear()` heading reversal, #179 tuner distance runaway (dc254af). Fixed **only on main (not on Maven Central)**: #207 `PiecewiseInterpolator` NPE, #199 `ManualDrive` heading lock asymmetry, PR #210 accel ramping (only matters if `maxAccelerationConstraint` is set), PR #211 controller refactor (API change, so do not mix main with 3.0.2 tuners). **Reachability of #207 in 3.0.2:** `PiecewiseInterpolator` is built only by `Path.linear(start, end, endT)` (3-arg, `Path.java:83-87`) or an explicit `Interpolator.piecewise()`. Plain `Paths.line/curve/through` with `.constant()`, `.linear(a, b)`, `.tangent()`, `.facingPoint()` never touch it. Rule: do not use the 3-arg `linear` or `piecewise` on 3.0.2, and avoid `ManualDrive.headingLock` (use your own heading hold). Not a blocker.

PinpointLocalizer notes: Pinpoint offset convention is unchanged: 2.x `forwardPodY` = 3.x `xPodOffset`, 2.x `strafePodX` = 3.x `yPodOffset` (both pass `setOffsets(x, y)` straight to the driver); direction fields map forward to x, strafe to y. #185 (reversed strafe offset/direction) was a tuner bug fixed in Quickstart commit 3494d7a and is not a library bug.

### 8.4 Maturity, adoption, compatibility

- **Release cadence:** 3.0.0 2026-09-10, 3.0.1 09-18, 3.0.2 10-15 (nothing since; 6 commits on main). 2.1.2 was 2026-05-07, no 2.x since. Live docs (pedropathing.com) are 3.x only; 2.x docs survive only in the Docs git history.
- **Adoption** (GitHub code search, one sample of at most 300 hits per query, so a lower-confidence estimate; the first cut by `pushed_at` was confounded by last season's repos, so this is re-cut by `created_at`). Of repos created on or after 2026-08-01 that reference Pedro artifacts in gradle files: 193 use `com.pedropathing:revhub`, 19 use `com.pedropathing:ftc` (91% on 3.x). Created on or after 2026-09-01: 175 vs 12 (94%). Of those also pushed since 2026-12-01: 143 vs 7. Total hit counts in `build.dependencies.gradle`: `revhub` 237 (143 on 3.0.2), `ftc` 423 (56 on 2.1.2; older seasons included). Several team PRs migrated 2.1.2 to 3.0.x in September and merged: [Mona-Shores biobuzz PR 12](https://github.com/Mona-Shores-FTC-Robotics/biobuzz/pull/12), [aarit55/decode PR 1](https://github.com/aarit55/decode/pull/1), [ngi-collective PR 46](https://github.com/ngi-collective/FtcRobotController2026-2027/pull/46). None reports a regression in accuracy; they report API renames and a missing-`coast`/`brake` crash.
- **No Discord/forum access.** WebSearch found no Chief Delphi or Reddit threads on Foresight accuracy ([releases](https://github.com/Pedro-Pathing/PedroPathing/releases), [Quickstart PR 112](https://github.com/Pedro-Pathing/Quickstart/pull/112)). Ask in the Pedro Discord `#tuning-help` before relying on a claim here. Discussions are not enabled on the repo.
- **Quickstart/tuner quality:** the tuner is the least mature part. Quickstart master `d06a187` (2026-12-16) is **13 commits past v3.0.2**: direction read-before-stop fix (3494d7a), brake-condition fix (727d2cf), NaN/runaway safety (PR 112), auto offsets and swapped-pod detection (c2bc75d, acf375e), and a rewritten `ForesightTuner` (+368 lines) with changed trial parameters on 12-16. Copy tuners from master, not the tag. Expect more change (#213 proposes merging the max-velocity steps into the braking steps). The 2026-09 reports of the tuner driving the robot away (#179, Quickstart PR 112) are fixed but show the failure mode: keep a hand on the e-stop and 6 ft of clear floor. Open: AutoTune #7 (disconnects), #5 fixed in 1.0.3, #1 (package must be `org.firstinspires.ftc.teamcode`; biobuzz is).
- **SDK 12 compatibility:** `revhub:3.0.2` is compiled against `Hardware/RobotCore 12.0.0` and Quickstart ships SDK 12.0.0 [code]. 2.1.2 was compiled against 11.1.0; I checked every `GoBildaPinpointDriver` method either version calls against `Hardware-12.0.0.aar` with `javap` and all exist with the same signatures, so **2.1.2 also runs on SDK 12** (it also already builds in this project). The SDK 12 driver gained `setBulkReadScope` and `update(ReadData)`, unused by both. `tuning:1.0.3` is compiled against 11.2.1 but runs in the Quickstart on 12.0.0.
- **Biobuzz stack check:** Kotlin 2.5.0, AGP 8.13.2, SDK 12.0.0, `google()` present. `revhub` ships `kotlin-stdlib:2.3.21`; Kotlin 2.5.0 reads it, so the Kotlin-metadata worry in section 1 applies only to jimmy-2 (plugin 2.0.0). `fullpanels:1.0.21` already brings Sloth 0.3.2 at runtime (via `opmodecontrol`/`configurables` POMs), the version `tuning:1.0.3` requires. `telemetry:1.0.0` has no Pedro dependency, so it does not conflict, but 3.x has `Follower.withLogger` and it is not needed.
- **Panels/Sloth risk (#188):** teams report that with `tuning` on the classpath, regular Panels `@Configurable` edits silently stop applying (the reporter's fix: Sloth-variant Panels/Dashboard, `com.bylazar.sloth:fullpanels:0.3.2+...`, which also pins appcompat to 1.2.0 and needs the Sloth `Load` plugin). Panels' own issue (#19) shows mixed reports on SDK 12. Not verified on this stack: it is a hardware smoke test, not a blocker. Mitigation: keep `tuning` out of the competition build (8.5, option B).

### 8.5 Build lines, Constants skeleton, tuning order (3.0.2)

**Migration cost** with no legacy code is learning only. Renames you will meet in docs and PRs: `geometry.Pose` to `math.Pose` (`pose.x()`, `.heading()`), `follower.getPose()` to `pose()`, `followPath` to `follow`, `PathChain`/`PathBuilder` to `Paths.line/curve/through/path` plus `.constant/.linear/.tangent`, `breakFollowing` to `stop()`, `holdPoint` to `hold(pose)`, `startTeleopDrive` to `manual(f, l, h)`, `FollowerConstants` to `ForesightConfig`, `setMaxPower` to a per-path `Path.with(cfg.maxPathSpeed.at(x))` (a fraction of achievable velocity, not motor power). Estimated learning: one day for API, one session for `ForesightConfig` semantics. Build poses with `PoseFactory.degrees().mirrorX(144.0)` style factories for alliance mirroring (axis value is your own field convention, check it).

**Gradle** (`TeamCode/build.gradle`; remove `com.pedropathing:ftc:2.1.2`, which clashes with `core:3.0.2`):
```groovy
dependencies {
    implementation 'com.pedropathing:core:3.0.2'
    implementation 'com.pedropathing:revhub:3.0.2'
    // Option A (single project): AutoTune lives in the competition build. Needs the Panels smoke test in 8.4.
    implementation 'com.pedropathing:tuning:1.0.3'
}
```
Option B (recommended default, removes the Panels/Sloth interaction from the match build): leave `tuning` out of biobuzz; clone `Pedro-Pathing/Quickstart` master (SDK 12.0.0 pinned, Java, includes `Tuning.java` and `procedures/`), put the team's motor and Pinpoint names in its `Constants`, tune there, paste the generated `MecanumConfig`/`PinpointConfig`/`ForesightConfig` into biobuzz. `repo.dairy.foundation` is already in biobuzz and harmless; Pedro artifacts are on Maven Central.

**Constants.kt** (not compiled here; API verified against 3.0.2 source and `docs3/tuning/constants.mdx`). All `ConfigVar.required` fields must be set or the config constructor throws. Foresight numbers below are the docs' example values from another robot: placeholders only, **replace with ForesightTuner output before the robot moves under power**. Pinpoint offsets and directions are carried from the 2.1.2 constants (section 6) with the mapping in 8.3; the 2.1.2 directions were `forward=FORWARD, strafe=REVERSED`, re-verify with the Pinpoint tuner.
```kotlin
package org.firstinspires.ftc.teamcode.pedro

import com.pedropathing.algorithm.Foresight
import com.pedropathing.algorithm.ForesightConfig
import com.pedropathing.controllers.Controller
import com.pedropathing.follower.Follower
import com.pedropathing.math.Matrix
import com.pedropathing.math.Vector2D
import com.pedropathing.revhub.drivetrains.Mecanum
import com.pedropathing.revhub.drivetrains.MecanumConfig
import com.pedropathing.revhub.localizers.PinpointConfig
import com.pedropathing.revhub.localizers.PinpointLocalizer
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.GoBildaOdometryPods
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap

object Constants {
    @JvmField
    val drivetrainConfig = MecanumConfig { c ->
        c.frontLeftName.set("fl"); c.backLeftName.set("bl")
        c.frontRightName.set("fr"); c.backRightName.set("br")
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE)
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE)
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD)
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD)
        c.manualBrakeMode.set(true)          // BRAKE only in manual/teleop; auto runs FLOAT + active braking
        c.powerThreshold.set(0.01)           // min change that triggers a motor write
    }

    @JvmField
    val localizerConfig = PinpointConfig { c ->
        c.name.set("pinpoint")
        c.xPodOffset.set(-85.6 / 25.4)       // = 2.x forwardPodY, inches (+ = left of center); Pinpoint tuner replaces
        c.yPodOffset.set(63.44591 / 25.4)    // = 2.x strafePodX, inches (+ = forward of center)
        c.xPodDirection.set(EncoderDirection.FORWARD)    // forward pod
        c.yPodDirection.set(EncoderDirection.REVERSED)   // strafe pod, verify
        c.podType.set(GoBildaOdometryPods.goBILDA_4_BAR_POD)
        c.resetMode.set(PinpointLocalizer.ResetMode.RECALIBRATE_IMU) // NONE keeps Auto pose into TeleOp
    }

    @JvmField
    val foresightConfig = ForesightConfig { c ->
        // PLACEHOLDERS from docs3 constants.mdx. Replace with ForesightTuner output.
        val fwdBig = Controller.proportional(0.3);  val fwdSmall = Controller.proportional(0.1)
        val strBig = Controller.proportional(0.3);  val strSmall = Controller.proportional(0.1)
        c.forwardTranslational.set(Controller.piecewise(fwdSmall).put(2.5, fwdBig))
        c.strafeTranslational.set(Controller.piecewise(strSmall).put(2.5, strBig))
        c.coast.set(Controller.proportionalFeedforward(0.010978))
        c.brake.set(Controller.proportionalFeedforward(0.008732))
        c.headingFeedback.set(Controller.proportional(5.2587))
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05642, 0.006383))
        c.linearBrakeCoefficients.set(Matrix.diag(0.10606, 0.08719))
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.0014664, 0.0013837))
        c.maxAchievableForwardVelocity.set(72.73)   // in/s
        c.maxAchievableStrafeVelocity.set(52.34)
        c.naturalForwardDeceleration.set(85.01)     // in/s^2
        c.naturalStrafeDeceleration.set(104.50)
        // Optional, after tuning: c.maxPathSpeed (per path via Path.with(...at(x))), c.brakeAggression (<1 undershoots),
        // c.holdPointTranslationalScaling/HeadingScaling (only used with hold(pose, true)).
        // End constraints (3.x defaults): parametricTConstraint 0.025, velocity 0.1, translational 0.1, heading 0.007, timeout 100 ms.
    }

    @JvmStatic
    fun create(h: HardwareMap): Follower = Follower(
        PinpointLocalizer(h, localizerConfig),
        Mecanum(h, drivetrainConfig),
        Foresight(foresightConfig)
    )
}
```
Notes: `Controller.piecewise(...).put(threshold, controller)` is used as in the docs; if `put`'s generic/return type trips Kotlin inference, write the Constants block in Java (the Quickstart is Java and mixes fine). `@JvmField` makes the fields static so Quickstart's Java `Tuning.java` can read `Constants.localizerConfig`. Keep the Quickstart `procedures/` package in Java as copied, and give `Tuning.java` four `@Tuner` methods (`MecanumTuner`, `PinpointTuner`, `ForesightTuner(localizerFn, drivetrainFn)`, `Tests(drivetrainFn, localizerFn, algorithmFn)`), exact bodies in `docs3/tuning/*.mdx`.

**Wrapper to keep the fallback cheap:** one Kotlin file (`Nav.kt`) that exposes `start(pose)`, `follow(path)`, `hold(pose)`, `isDone()`, `pose()`, `velocity()`, `stop()` and owns the per-path timeout (8.2 item 1). Nothing else in the codebase imports `com.pedropathing`.

**Tuning order (3.x, robot final weight, charged battery, comp-field tiles, 6 ft clear in all directions):**
1. Mecanum procedure: names, motor directions (or confirm the table above). Wheels spin forward with the stick forward.
2. Pinpoint procedure: pod type, auto offsets (use master's `AutoOffsets`), forward then strafe direction. Pinpoint on an I2C port other than 0, sticker side up. Check scale: Tests > Odometry Test, then push 96 in on a tape measure and spin 10x by hand; if off, use `ticksPerUnit` after the custom-scalar identification. Leave the IMU at factory calibration.
3. Foresight procedure (about 15 to 25 min): heading braking, heading tuner, forward/strafe max velocity, forward/strafe deceleration, forward/strafe braking, forward/strafe translational. Run it 2 to 3 times and average (docs `troubleshooting.mdx`). Paste the generated Java values into `foresightConfig`.
4. Tests: Hold Test (nudge it), Line Test 48 in, Curved Test, Interpolation Test. Then 10 tape-mark landings from full speed; target under 1 in and under 3 deg.
5. Per-path polish: `maxPathSpeed` on risky segments, `brakeAggression` slightly under 1 if it overshoots, tighten `timeoutConstraint` only if the step runner gates on real velocity and pose error instead of `isBusy()` alone.
6. Re-run step 3 after any mass, wheel, or battery-type change, and before the event on a match-charged battery.

### 8.6 Open items

- #206/#209 (hold clamp) and the main-only fixes (#199, #207, #210, #211) arrive in an unknown release; do not pin to a snapshot.
- Run the Panels smoke test (8.4) on the robot the first day `tuning` or Sloth is added.
- Unverified: all [inference] items, absolute accuracy, and Discord reports.

### 8.7 As migrated in biobuzz (branch `pedro-3`, 2026-12-21)

Build: `core:3.0.2`, `revhub:3.0.2`, `tuning:1.0.3` (option A, AutoTune in the competition build; `ftc` and `telemetry` removed). Pedro calls live in `pedroPathing/Constants.kt`, `pedroPathing/LatchedLocalizer.kt`, `pedroPathing/Tuning.kt` + `pedroPathing/tuning/`, `auto/PathFactory.kt`, `subsystem/Drive.kt`; other files only use `com.pedropathing.math.Pose`.

What 3.x dropped and where biobuzz covers it:
- Stuck detection, path callbacks: already team code before the migration (`auto/AutoGuards.kt` ProgressWatch, `auto/AutoCommands.kt` DriveTo with per-step deadlines from `auto/builder` StepTimes). No Pedro callback was used.
- `isLocalizationNAN`: `PoseGuard.isPlausible` (finite and not the exact origin) in `PedroPathFollower.poseValid`, plus Drive's watchdog.
- `setMaxPower` / `followPath(chain, maxPower)`: `PedroPathFollower.follow` applies `maxPathSpeed.at(x)` to the path. Semantics changed from a wheel-power cap to a fraction of top speed (braking keeps full authority).
- Field-centric `setTeleOpDrive(f, s, t, robotCentric, offset)`: `subsystem/DriveLogic.kt` TeleopFrame reproduces the 2.1.2 rotation (by offset minus heading) and feeds `follower.manual(...)`. Do not use `ManualDrive.fieldCentric` (rotates by minus heading plus offset) or `ManualDrive.headingLock` (#199).
- `FTCCoordinates`: `field/Geometry.kt` FtcFieldFrame. FTC to Pedro is unchanged from 2.1.2; the inverse is now exact (2.1.2's `convertFromPedro` was 180 deg off, which only affected the MT2 yaw seed, off by default).
- Voltage compensation: not re-implemented; it was off in 2.1.2. Foresight values are fit at tuning-time voltage, so tune and play on charged batteries.
- Separate read and drive: 3.x `Follower.update()` reads the Pinpoint and writes the wheels in one call. `LatchedLocalizer` lets `core/Robot` read in its read phase and call `follower.update()` at the end of its write phase, so Drive's watchdog and fallback act before Pedro drives on a pose.

Kept hyper-optimizations: end constraints (velocity 2.0 in/s, translational 0.5 in, heading 0.03 rad, tValue 0.97 as `parametricTConstraint` 0.03), motor cache threshold 0.005 (`powerThreshold`), narrowed Pinpoint bulk read, one follower update per loop, fresh config objects per OpMode. Hold-point scalings 0.6/0.35 now apply only to `hold(pose, true)`; the end-of-path hold is full strength.

Safety: until AutoTune's Foresight procedure has saved (`pedro.foresightTuned`), every auto path is capped at `untunedMaxPathSpeed` (0.5) of top speed, because the Foresight numbers are the docs' example robot.

