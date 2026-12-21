# Loop-time optimizations (FTC SDK 12.0, REV Control Hub + optional Expansion Hub)

Researched 2026-12-21. Every ms figure carries its source and year. Figures marked EST are my estimates, not measurements. Nothing here has run on a Benadryl robot, so confirm each item with `LoopTimer` before and after.

## Ground truth about the hub (read this first)

- Every hub call (motor power, servo pulse, bulk read, current read, I2C transaction) is one serialized Lynx command and round trip. Only one transaction per bus is in flight at a time (Windwoes, openftc/revextensions2 #9, 2019, old firmware).
- Cost per round trip: 2-3 ms (Mona Shores biobuzz PR #281, Oct 2026, measured on Expansion Hub round trips). Hub placement is a measure-first item: put high-rate writes and I2C on the Control Hub, which costs nothing. Older figure: 3 ms per setPower (2019). Treat 2-3 ms as the planning number.
- A bulk read is one such command and returns all non-I2C data on that hub: encoder position and velocity, digital inputs, analog inputs, motor status (gm0 Bulk Reads page).
- Not in the bulk packet: motor current (`getCurrent`), I2C devices, all writes. `getCurrent()` costs 1.5-2 ms per call even with manual caching on (FtcRobotController issue #2170, SDK 11.1, closed "not planned", behavior intended).
- Loop time is roughly (number of uncached hub commands per loop) x (2-3 ms) + your math. Optimize by deleting commands, not by making code faster.

## Legality (BIOBUZZ Competition Manual TU14, checked)

- R702 covers coprocessor software (hub firmware, OctoQuad, Pinpoint firmware, etc.). It does not cover Robot Controller app code or SDK-side Java. Photon-style libs do not touch hub firmware, so R702 does not forbid them. The premise that R702/R704 restrict modifying the SDK is wrong: I found no rule in TU14 that forbids modifying or wrapping SDK classes. R304 allows custom software. R706 is about physical tampering with the RC device.
- R711 (Android device config: Wi-Fi password, Bluetooth off) and the rest of section 12.7 do not restrict app code or version. No official Q&A ruling on Photon exists that I could find. Residual risk is an inspector or head referee reading R702 loosely. Do not adopt Photon-style bypasses without a written Q&A answer.
- R704D is the real software rule: Wi-Fi streaming other than the Driver Station app is prohibited. FTC Dashboard and FTControl Panels are named as prohibited. Panels must not run in Match opmodes. This makes the architecture rule "Panels only in tuning opmodes" a legality requirement, not just a speed choice. Enforce it with a gradle or opmode-group check.
- R707C explicitly allows a REV Expansion Hub on USB. R701C allows one extra Expansion Hub. Both are legal.

## Ranked techniques

Expected savings assume a typical BIOBUZZ robot: 4 drive motors, 3-5 mechanism motors, several servos, Pinpoint, one or two hubs.

### 1. Manual bulk caching, one clear per loop (ADOPT NOW)
- Saves: roughly (N-1) x 2-3 ms, where N is the number of separate encoder/status reads per loop. With 6+ motors expect 8-15 ms vs OFF (EST, derived from the Mona Shores per-trip figure). AUTO is the fallback: it still re-reads on each repeat read of the same motor.
- Legal: yes. Risk: low. Stale data if you forget to clear, and a loop inside a loop that reads sensors needs its own clear.
```kotlin
// once, in init, before hardwareMap.get() of any device
val hubs = hardwareMap.getAll(LynxModule::class.java)
hubs.forEach { it.bulkCachingMode = LynxModule.BulkCachingMode.MANUAL }

// first statement of every loop() / init_loop() / any waiting loop
for (i in hubs.indices) hubs[i].clearBulkCache()   // index loop: no iterator allocation
```
- Rule: exactly one clear per loop, at the top, owned by `Robot.read()`. Never inside subsystems.

### 2. Throttle and stagger `getCurrent()` (ADOPT NOW)
- Saves: 1.5-2 ms per eliminated call per loop (issue #2170, 2025). Four current reads per loop is 6-8 ms. Mona Shores moved current reads to 10 Hz, phased so two reads never share a loop.
- Legal: yes. Risk: low (current-limit reaction lags up to 100 ms; use `isOverCurrent()` reported as cached in #2170 (the SDK team did not confirm); verify before relying on it).
```kotlin
class Throttle(private val periodMs: Double, private val phaseMs: Double = 0.0) {
    private var next = phaseMs
    fun ready(nowMs: Double): Boolean {
        if (nowMs < next) return false
        next = nowMs + periodMs
        return true
    }
}
// usage: if (launcherCurrentThrottle.ready(t)) launcherAmps = motor.getCurrent(CurrentUnit.AMPS)
```

### 3. Cache-and-compare writes with threshold (ADOPT NOW, amend ARCHITECTURE.md)
- Saves: 2-3 ms per skipped write (PR #281, 2026, measured on Expansion Hub round trips). Steady-state mechanisms (holding turret, idle intake, flywheel at target) drop to near zero writes. Drive wheels change every loop in teleop, so expect little there.
- Legal: yes. Risk: low-medium.
- SDK facts: `setPower` repeats are already suppressed inside the SDK (`LynxDcMotorController` keeps last-known values; `forgetLastKnown()` exists), `setVelocity` repeats are not (PR #281). Pedro's `CachedMotor` already skips changes under 0.01.
- Resend caveat: PR #281 resends velocity and servo power every 250 ms to recover a motor the hub zeroed. For `setPower` through the SDK a same-value resend is likely swallowed by the SDK's own last-known cache, so a resend there does nothing. I did not verify whether hub reset invalidates that cache. Limit the periodic resend to `setVelocity` and servos, and verify on hardware (unplug-and-replug or hub failsafe test) before trusting it for servos.
- Servos: quantize before comparing, using an eps from tuning (start 0.002 position). I did not check the SDK default PWM range, so no us-per-step arithmetic here. Never call `PwmControl.setPwmRange` or enable/disable per loop.
```kotlin
class CachedVelocityMotor(private val m: DcMotorEx, private val resendMs: Double = 250.0) {
    private var last = Double.NaN
    private var lastT = 0.0
    fun velocity(v: Double, nowMs: Double) {
        if (last.isNaN() || v != last || nowMs - lastT >= resendMs) {
            m.velocity = v; last = v; lastT = nowMs
        }
    }
}
class CachedServo(private val s: Servo, private val eps: Double = 0.002, private val resendMs: Double = 250.0) {
    private var last = Double.NaN
    private var lastT = 0.0
    fun position(p: Double, nowMs: Double) {
        if (last.isNaN() || kotlin.math.abs(p - last) >= eps || nowMs - lastT >= resendMs) {
            s.position = p; last = p; lastT = nowMs
        }
    }
}
```
- For `setPower`, a threshold-only cache is enough (skip when `abs(p - last) < 0.01`, always send transitions to and from 0).

### 4. One follower tick and one scheduler tick per loop (ADOPT NOW)
- Saves: not a hub cost but CPU plus duplicate writes. jimmy-2 BUGS.md B1 found the scheduler running twice and the follower updating up to 4x per loop. Savings scale with Pedro update cost (EST 1-4 ms per extra update).
- Legal: yes. Risk: none. Rule: `scheduler.run()` once, `follower.update()` once, per loop.

### 5. Telemetry: default interval or slower, no string churn, no Panels in Match (ADOPT NOW)
- The default transmission interval is 250 ms. Lowering it sends MORE often and costs more loop time, so do not lower it in Match. The cost is paid per send, not per loop. jimmy-2 uses 100 ms in Match for driver feedback, which is a UX choice, not a speed one. Use 250 ms or higher in Match; 20-50 ms only in debug opmodes.
- No source quantifies telemetry.update() cost. Treat it as measure-it.
- Do not build strings every loop. Gate telemetry lines with a `Throttle`, because Kotlin string templates and `String.format` allocate on every call.
- HTML display format only changes Driver Station rendering. No evidence it reduces loop cost. Skip.
- Panels, Dashboard: tuning opmodes only (R704D).
```kotlin
telemetry.msTransmissionInterval = if (Globals.DEBUG_TELEMETRY) 50 else 250
```

### 6. Pinpoint and I2C: one read per loop, minimal scope (ADOPT NOW, verify with Pedro)
- SDK 12.0 `GoBildaPinpointDriver` (verified in Hardware-12.0.0 jar) has `update()`, `update(ReadData)` with `ONLY_UPDATE_HEADING`, and `setBulkReadScope(Register...)`. Registers include X_POSITION, Y_POSITION, H_ORIENTATION, X_VELOCITY, Y_VELOCITY, H_VELOCITY, X/Y_ENCODER_VALUE, LOOP_TIME, QUATERNION_*, PITCH, ROLL.
- Cut the scope to what the localizer needs. No ms figures published for this; I could not find any. Measure `update()` with `LoopTimer`.
```kotlin
pinpoint.setBulkReadScope(
    GoBildaPinpointDriver.Register.X_POSITION, GoBildaPinpointDriver.Register.Y_POSITION,
    GoBildaPinpointDriver.Register.H_ORIENTATION, GoBildaPinpointDriver.Register.X_VELOCITY,
    GoBildaPinpointDriver.Register.Y_VELOCITY, GoBildaPinpointDriver.Register.H_VELOCITY)
```
- Unverified: whether Pedro's `PinpointLocalizer` uses the SDK driver or its own copy, and whether it already narrows the scope. Read the Pedro source in the chosen version before adding this.
- I2C is excluded from hub bulk reads (gm0). Rules: position and velocity getters return fields filled by `update()` (javap shows private fields); I did not verify whether configuration getters (offsets, yaw scalar, device version) do their own I2C transaction, so call those at init only. Never poll hub IMU or color sensors in the loop when Pinpoint heading exists. Old figure: IMU read about 7 ms (2019, BNO055, not current hardware). Read color/distance sensors at 20-50 Hz via `Throttle`, not every loop.
- SDK 11.0 users reported old non-USB Pinpoint units updating randomly or not at all (ftc-community thread 1288, no fix posted). Confirm on the real unit with SDK 12.

### 7. Expansion Hub on USB, then parallel hub threads (NEXT, MEASURE FIRST)
- Legal per R707C. Idea: each hub has its own serial path, so two threads (one per hub) can issue commands concurrently, halving the serialized time when both hubs are busy. Eeshwar's Photon write-up says RS-485 has no collision avoidance and USB is the workable path. The Control Hub's own internal hub is on its own link.
- Saves: up to ~50% of hub time on a two-hub robot (EST, unproven). Risk: high (threading bugs, stale data, SDK per-module locks, hub comms are not documented as thread-safe across modules). Not for January. Revisit only after items 1-6 and only if the loop is still over budget.

### 8. Kotlin allocation and GC (DO CHEAP PARTS)
- No source measured this. Android ART GC pauses are typically sub-millisecond to a few ms, so the win is removing rare spikes, not average time (EST).
- Cheap rules: index loops (`for (i in list.indices)`), not `for (x in list)` over collections in the hot path; no `map/filter/forEach` chains on collections per loop; no capturing lambdas created per loop; avoid `Double?`, `List<Double>`, and generics in math (boxing); reuse Pose/Vector objects where Pedro allows; no `String.format` or string templates outside throttled telemetry.
- Verify instead of guessing: use Android Studio allocation profiler, or `Debug.startAllocCounting()` and `Debug.getThreadAllocCount()` (deprecated but present), target near 0 per loop in steady state.
- FTCLib commands allocate by design. Keep command creation out of the loop (build once, reschedule).

### 9. Thread priority (SKIP)
- Unmeasured. The OpMode loop thread shares CPU with SDK USB, RS-485 and Wi-Fi comms threads. Raising priority risks starving them and causing comms timeouts. Do not do this.

### 10. Photon / PhotonCore (LEGAL BUT DO NOT ADOPT)
- What it does: swaps motor, servo and voltage-sensor controllers for versions that send commands without waiting for each ACK, keeping multiple packets in flight (Eeshwar blog). Writes become asynchronous. Claimed benefit: six packets at about 1.5 ms each serialized to about 9 ms in stock.
- Facts: repo archived 2025-01-07, author says it is unstable and unmaintained. Uses reflection on private SDK fields (`deviceNames`, `module`) and internal packages, so any SDK internal change can break it, and SDK 12.0 compatibility is unverified. Known random motor/servo reversal bug. Hub can crash above about 15 packets in flight. RS-485 hubs unsupported. The InfinityDevTech fork's last commit is Jan 2023. Open issue #18 is "Prevent unnecessary writes".
- If ever tried (practice only, never a competition build):
```gradle
repositories { maven { url = 'https://jitpack.io' } }
dependencies { implementation 'com.github.Eeshwar-Krishnan:PhotonFTC:v3.0.3-ALPHA' }
```
```kotlin
@Photon class MyOpMode : OpMode() { ... }
```
- Verdict: items 1-3 capture most of the same win with no reflection and no failure modes. A reversed motor or hub crash in a match costs more than any ms.

### 11. Other libraries (INFORMATION ONLY)
- Dairy Sloth: hot code reload for development (deploys teamcode in under 2 s). Not a runtime speed library. Dev convenience only; keep it out of the competition build path unless the team confirms it is harmless.
- Dairy Mercurial, Util, Sinister, Pasteurized: command and utility frameworks. No hub-level optimization found. Not evaluated for loop time.
- SolversLib: command-based library with its own caching hardware wrappers, per its docs (not verified in this pass). The project already uses FTCLib 2.1.1; migrating is churn with no proven loop gain.
- KookyBotz, Watt-OS, other 300+ Hz teams: I could not locate public code or writeups that I could read. Their reported speeds come from the same four techniques (bulk MANUAL, write caching, throttled slow reads, trimmed I2C), not from private tricks I could confirm. Marked unverified.

## Compatibility

- SDK 12.0: items 1-6 use only public API (`LynxModule`, `DcMotorEx`, `Telemetry`, SDK Pinpoint driver, verified present in Hardware-12.0.0). Photon (item 10) is unverified.
- Pedro Pathing: the project doc says "latest 2.x". The Pedro releases page shows v3.0.2 as latest (v3.0.0 introduced Foresight, new Path API, PoseFactory) and v2.1.2 as the last 2.x. Pick one before writing `pedroPathing/` code; this file's advice is the same for both. I could not fetch the Quickstart gradle lines (404). Copy the dependency and repository lines from the Quickstart of the chosen version rather than from memory.
- Pedro caches motor writes under 0.01 (`CachedMotor`, per PR #281). Do not double-wrap drive motors.

## Adopt now (in order)
1. Bulk MANUAL, one `clearBulkCache()` at the top of the loop, in `Robot.read()`.
2. Throttled and staggered `getCurrent()`; use `isOverCurrent()` for trips.
3. Threshold-cached `setPower`; `setVelocity` and servos cached with epsilon plus 250 ms resend.
4. One `scheduler.run()` and one `follower.update()` per loop.
5. `msTransmissionInterval` at the 250 ms default or higher in Match, throttled telemetry strings, no Panels or Dashboard in Match opmodes (R704D).
6. Narrow the Pinpoint bulk-read scope after reading Pedro's localizer source.

Then measure with `LoopTimer` (avg and worst case, per subsystem ms). Only if still over budget: USB Expansion Hub plus per-hub threads (item 7).

## Sources
- Competition Manual BIOBUZZ TU14, R701, R702, R704, R706, R707, R304 (ftc-resources.firstinspires.org/ftc/game/manual)
- gm0 Bulk Reads: https://gm0.org/en/latest/docs/software/tutorials/bulk-reads.html
- FtcRobotController issue #2170 (getCurrent cost): https://github.com/FIRST-Tech-Challenge/FtcRobotController/issues/2170
- openftc/revextensions2 #9 (per-command timing, serialized bus, 2019): https://github.com/openftc/revextensions2/issues/9
- Mona Shores biobuzz PR #281 (2-3 ms round trip, resend rationale): https://github.com/Mona-Shores-FTC-Robotics/biobuzz/pull/281
- PhotonFTC repo and blog: https://github.com/Eeshwar-Krishnan/PhotonFTC, http://blog.eeshwark.com/blog/photonftc-basic-explanation
- Dairy Sloth README: https://github.com/Dairy-Foundation/Sloth
- Pedro Pathing releases: https://github.com/Pedro-Pathing/PedroPathing/releases
- ftc-community thread 1288 (Pinpoint on SDK 11.0)
- Local: Hardware-12.0.0 jar (Pinpoint driver API), ~/StudioProjects/jimmy-2/BUGS.md B1
